#!/usr/bin/env python3
"""hw_spike.py - hardware spike for the CoDrone EDU controller (hardware checks 1 to 4).

talks to the real controller over USB serial, normally with the drone switched
off, and measures what the simulator needs to know: does the controller answer
joystick requests by itself, how fast and how reliably, what the raw sticks and
buttons look like, and what the Mode button does. it prints a report to paste
back and writes every raw packet to hw_spike_report_<timestamp>.json.

safety: the only packets this script can send are controller mode switches
(LINK / remote control) and data requests. Link.send() is the single write path
and check_outgoing() refuses anything else. no flight, motor, trim, buzzer or
display packets, ever. remote-control mode (0x10) is restored on every exit.

two ways to drive the interactive steps:
  default    prompts on the terminal, Enter to go on
  --remote   no stdin at all, every step is a timed window with PHASE START/END
             lines, for running over ssh while someone else holds the controller

needs python 3.9+ and pyserial, nothing else (not codrone_edu, its pair() wants a
drone). the frame format and ids were read from codrone_edu 2.11 and the tests in
tools/tests compare our bytes with that library. how to run it: docs/hw-spike.md
"""

from __future__ import annotations

import argparse
import errno
import json
import math
import os
import platform
import queue
import statistics
import struct
import sys
import threading
import time
import traceback
from collections import Counter, deque
from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # still importable so it can tell people what to install
    serial = None

SCRIPT_VERSION = "1.0"

# ---------------------------------------------------------------------------
# protocol numbers (from codrone_edu 2.11 protocol.py / system.py / drone.py)
# ---------------------------------------------------------------------------

SOF = b"\x0a\x55"            # every frame starts with these two bytes
MAX_PAYLOAD = 128            # the library's receiver rejects longer payloads
BAUD = 57600
STM_VID = 0x0483             # 1155, the vendor id codrone_edu looks for
STM_VCP_PID = 0x5740

DEV_DRONE = 0x10
DEV_CONTROLLER = 0x20
DEV_BASE = 0x70              # the pc

DT_ACK = 0x02
DT_ERROR = 0x03
DT_REQUEST = 0x04
DT_INFORMATION = 0x07
DT_COMMAND = 0x11
DT_STATE = 0x40
DT_BUTTON = 0x70
DT_JOYSTICK = 0x71

CMD_MODE_CONTROLLER = 0x0A
MODE_CONTROL = 0x10          # normal remote-control (flying) mode
MODE_LINK = 0x80             # link mode, the pc talks through the controller

# the allowlist. nothing outside these two shapes can leave the script
REQUESTABLE = frozenset((DT_JOYSTICK, DT_INFORMATION, DT_STATE))
MODE_OPTIONS = frozenset((MODE_CONTROL, MODE_LINK))
REQUEST_TARGETS = frozenset((DEV_DRONE, DEV_CONTROLLER))

# link timing
READ_TIMEOUT_S = 0.002       # longest a single serial read blocks
SPIN_S = 0.0002              # sleep step when a deadline is closer than that
WRITE_TIMEOUT_S = 0.5
RESTORE_COPIES = 3           # mode switches are absolute, so repeats are harmless
RESTORE_GAP_S = 0.020

# ---------------------------------------------------------------------------
# names, only used to make the report readable
# ---------------------------------------------------------------------------

DEVICE_NAMES = {
    0x00: "None", 0x10: "Drone", 0x20: "Controller", 0x30: "Link", 0x31: "LinkServer",
    0x32: "BleClient", 0x33: "BleServer", 0x40: "Range", 0x70: "Base",
    0x80: "ByScratch", 0x81: "Scratch", 0x82: "Entry", 0xA0: "Tester", 0xA1: "Monitor",
    0xA2: "Updater", 0xA3: "Encrypter", 0xFE: "Whispering", 0xFF: "Broadcasting",
}

DATA_TYPE_NAMES = {
    0x01: "Ping", 0x02: "Ack", 0x03: "Error", 0x04: "Request", 0x05: "Message",
    0x06: "Address", 0x07: "Information", 0x08: "Update", 0x09: "UpdateLocation",
    0x0A: "Encrypt", 0x0B: "SystemCount", 0x0C: "SystemInformation", 0x0D: "Registration",
    0x0E: "Administrator", 0x0F: "Monitor", 0x10: "Control", 0x11: "Command",
    0x12: "Pairing", 0x13: "Rssi", 0x14: "TimeSync", 0x15: "TransmissionPower",
    0x16: "Configuration", 0x17: "Echo", 0x1E: "CpuID", 0x1F: "Battle",
    0x20: "LightManual", 0x21: "LightMode", 0x22: "LightEvent", 0x23: "LightDefault",
    0x24: "LED_rainbow", 0x25: "LED_flicker", 0x26: "LED_random", 0x27: "LED_individual",
    0x30: "RawMotion", 0x31: "RawFlow",
    0x40: "State", 0x41: "Attitude", 0x42: "Position", 0x43: "Altitude", 0x44: "Motion",
    0x45: "Range", 0x46: "Flow",
    0x50: "Count", 0x51: "Bias", 0x52: "Trim", 0x53: "Weight", 0x54: "LostConnection",
    0x60: "Motor", 0x61: "MotorSingle", 0x62: "Buzzer", 0x63: "Vibrator", 0x64: "Battery",
    0x70: "Button", 0x71: "Joystick",
    0x80: "DisplayClear", 0x81: "DisplayInvert", 0x82: "DisplayDrawPoint",
    0x83: "DisplayDrawLine", 0x84: "DisplayDrawRect", 0x85: "DisplayDrawCircle",
    0x86: "DisplayDrawString", 0x87: "DisplayDrawStringAlign", 0x88: "DisplayDrawImage",
    0x90: "CardClassify", 0x91: "CardRange", 0x92: "CardRaw", 0x93: "CardColor",
    0x94: "CardList", 0x95: "CardFunctionList",
    0xA0: "InformationAssembledForController", 0xA1: "InformationAssembledForEntry",
    0xA2: "InformationAssembledForByBlocks",
    0xD0: "NavigationTarget", 0xD1: "NavigationLocation", 0xD2: "NavigationMonitor",
    0xD3: "NavigationHeading", 0xD4: "NavigationCounter", 0xD5: "NavigationSatellite",
    0xD6: "NavigationLocationAdjust", 0xD8: "NavigationTargetEcef",
    0xD9: "NavigationLocationEcef", 0xDA: "GpsRtkNavigationState",
    0xDB: "GpsRtkExtendedRawMeasurementData",
}

# bit -> the name the library's helpers use (l1_pressed() checks 1, p_pressed() 2048).
# which physical button really sends which bit is what the buttons step finds out
BUTTON_NAMES = {
    0x0001: "L1", 0x0002: "L2", 0x0004: "R1", 0x0008: "R2", 0x0010: "H", 0x0020: "Power",
    0x0040: "Up", 0x0080: "Left", 0x0100: "Right", 0x0200: "Down", 0x0400: "S", 0x0800: "P",
}
BUTTON_EVENTS = {0: "None", 1: "Down", 2: "Press", 3: "Up", 4: "EndContinuePress"}

MODE_SYSTEM = {0x10: "Boot", 0x11: "Start", 0x12: "Running", 0x13: "ReadyToReset", 0xA0: "Error"}
MODE_FLIGHT = {
    0x10: "Ready", 0x11: "Start", 0x12: "TakeOff", 0x13: "Flight", 0x14: "Landing",
    0x15: "Flip", 0x16: "Reverse", 0x20: "Stop", 0x30: "Accident", 0x31: "Error", 0x40: "Test",
}
MODEL_NAMES = {
    0x00081001: "CoDrone EDU drone (Drone_8_Drone_P1)",
    0x00081003: "CoDrone EDU drone with IMU (Drone_8_Drone_P3)",
    0x000C1002: "CoDrone EDU JROTC drone (Drone_12_Drone_P1)",
    0x000C1003: "CoDrone EDU JROTC drone with IMU (Drone_12_Drone_P3)",
    0x00042002: "controller (Drone_4_Controller_P2)",
    0x00042003: "controller (Drone_4_Controller_P3)",
    0x00042004: "controller (Drone_4_Controller_P4)",
    0x000C2001: "CoDrone EDU JROTC controller (Drone_12_Controller_P1)",
}


def dev_name(dev):
    return DEVICE_NAMES.get(dev, "0x%02X" % dev)


def type_name(dtype):
    return DATA_TYPE_NAMES.get(dtype, "0x%02X" % dtype)


def button_names(code):
    names = [name for bit, name in sorted(BUTTON_NAMES.items()) if code & bit]
    unknown = code & ~sum(BUTTON_NAMES)
    if unknown:
        names.append("0x%04X" % unknown)
    return "+".join(names) if names else "none"


# ---------------------------------------------------------------------------
# crc and framing
#   frame = 0x0A 0x55 | type len from to | payload | crc16 (little endian)
#   the crc covers the 4 header bytes and the payload
# ---------------------------------------------------------------------------

def crc16(data, crc=0):
    """crc16-ccitt as the link uses it: poly 0x1021, start 0, msb first (xmodem flavour)"""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(dtype, src, dst, payload=b""):
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long: %d bytes" % len(payload))
    body = bytes((dtype, len(payload), src, dst)) + payload
    return SOF + body + struct.pack("<H", crc16(body))


def request_frame(dst, dtype):
    """ask dst for one packet of dtype"""
    return build_frame(DT_REQUEST, DEV_BASE, dst, bytes((dtype,)))


def mode_frame(option):
    """Command / ModeController to the controller, option MODE_LINK or MODE_CONTROL"""
    return build_frame(DT_COMMAND, DEV_BASE, DEV_CONTROLLER, bytes((CMD_MODE_CONTROLLER, option)))


@dataclass
class Frame:
    t: float            # clock time the last byte was read
    dtype: int
    src: int
    dst: int
    payload: bytes
    phase: str = ""


@dataclass
class SentPacket:
    t: float
    t_done: float
    phase: str
    frame: bytes


class FrameParser:
    """turns a byte stream into Frames. bad crc or junk just resyncs on the next 0x0A 0x55"""

    def __init__(self):
        self.buf = bytearray()
        self.garbage = 0
        self.crc_errors = 0
        self.garbage_sample = bytearray()   # first junk bytes, in case the format differs

    def _junk(self, data):
        self.garbage += len(data)
        room = 256 - len(self.garbage_sample)
        if room > 0:
            self.garbage_sample += data[:room]

    def feed(self, data, t):
        self.buf += data
        frames = []
        while True:
            start = self.buf.find(SOF)
            if start < 0:
                keep = 1 if self.buf.endswith(SOF[:1]) else 0   # maybe half a start marker
                self._junk(bytes(self.buf[:len(self.buf) - keep]))
                del self.buf[:len(self.buf) - keep]
                return frames
            if start:
                self._junk(bytes(self.buf[:start]))
                del self.buf[:start]
            if len(self.buf) < 6:
                return frames
            length = self.buf[3]
            if length > MAX_PAYLOAD:
                self._junk(bytes(self.buf[:1]))
                del self.buf[:1]
                continue
            total = 2 + 4 + length + 2
            if len(self.buf) < total:
                return frames
            body = bytes(self.buf[2:6 + length])
            got = self.buf[6 + length] | (self.buf[7 + length] << 8)
            if got != crc16(body):
                self.crc_errors += 1
                self._junk(bytes(self.buf[:1]))
                del self.buf[:1]
                continue
            frames.append(Frame(t, body[0], body[2], body[3], body[4:]))
            del self.buf[:total]


# ---------------------------------------------------------------------------
# payload decoders (layouts from codrone_edu protocol.py, all little endian)
# ---------------------------------------------------------------------------

def decode_joystick(p):
    lx, ly, ldir, lev, rx, ry, rdir, rev = struct.unpack("<bbBBbbBB", p)
    return {"left_x": lx, "left_y": ly, "left_dir": ldir, "left_event": lev,
            "right_x": rx, "right_y": ry, "right_dir": rdir, "right_event": rev}


def decode_button(p):
    code, event = struct.unpack("<HB", p)
    return {"code": code, "names": button_names(code), "event": event,
            "event_name": BUTTON_EVENTS.get(event, "0x%02X" % event)}


def decode_information(p):
    mode_update, model, build, minor, major, year, month, day = struct.unpack("<BIHBBHBB", p)
    kind = (model >> 8) & 0xFF     # the library sorts drone/controller replies this way
    return {"mode_update": mode_update, "model_number": "0x%08X" % model,
            "model": MODEL_NAMES.get(model, "unknown"), "device_kind": dev_name(kind),
            "device_kind_id": kind, "firmware": "%d.%d.%d" % (major, minor, build),
            "release_date": "%04d-%02d-%02d" % (year, month, day)}


def decode_state(p):
    system, flight, control, movement, headless, speed, orient, battery = struct.unpack("<8B", p)
    return {"mode_system": MODE_SYSTEM.get(system, "0x%02X" % system),
            "mode_flight": MODE_FLIGHT.get(flight, "0x%02X" % flight),
            "mode_control_flight": "0x%02X" % control, "mode_movement": movement,
            "headless": headless, "control_speed": speed, "sensor_orientation": orient,
            "battery_pct": battery}


def decode_ack(p):
    system_time, dtype, crc = struct.unpack("<QBH", p)
    return {"system_time": system_time, "acked_type": type_name(dtype), "crc16": "0x%04X" % crc}


def decode_error(p):
    system_time, sensor, state = struct.unpack("<QII", p)
    return {"system_time": system_time, "sensor_flags": "0x%08X" % sensor,
            "state_flags": "0x%08X" % state}


DECODERS = {
    DT_JOYSTICK: decode_joystick, DT_BUTTON: decode_button, DT_INFORMATION: decode_information,
    DT_STATE: decode_state, DT_ACK: decode_ack, DT_ERROR: decode_error,
}


def decode(dtype, payload):
    fn = DECODERS.get(dtype)
    if fn is None:
        return None
    try:
        return fn(bytes(payload))
    except struct.error:
        return {"error": "unexpected length %d" % len(payload)}


# ---------------------------------------------------------------------------
# safety allowlist
# ---------------------------------------------------------------------------

class UnsafePacket(Exception):
    """a packet that is not a mode switch or a data request tried to leave the script"""


def check_outgoing(frame):
    """raise UnsafePacket unless frame is exactly one allowed packet:
    a Request (joystick, information, state) to the drone or controller, or
    Command/ModeController LINK or remote-control to the controller."""
    frame = bytes(frame)
    if len(frame) < 8 or frame[:2] != SOF:
        raise UnsafePacket("not a frame: %s" % frame.hex())
    dtype, length, src, dst = frame[2:6]
    if len(frame) != 8 + length:
        raise UnsafePacket("frame length does not match its header (one packet per write)")
    body = frame[2:6 + length]
    if struct.unpack("<H", frame[-2:])[0] != crc16(body):
        raise UnsafePacket("bad crc")
    payload = body[4:]
    if src != DEV_BASE:
        raise UnsafePacket("sender must be Base (the pc), got %s" % dev_name(src))
    if dtype == DT_REQUEST and length == 1 and payload[0] in REQUESTABLE and dst in REQUEST_TARGETS:
        return
    if (dtype == DT_COMMAND and length == 2 and payload[0] == CMD_MODE_CONTROLLER
            and payload[1] in MODE_OPTIONS and dst == DEV_CONTROLLER):
        return
    raise UnsafePacket("refusing to send %s (len %d) to %s: only mode switches and data "
                       "requests are allowed" % (type_name(dtype), length, dev_name(dst)))


def describe_outgoing(frame):
    dtype, dst, payload = frame[2], frame[5], frame[6:-2]
    if dtype == DT_REQUEST:
        return "Request %s -> %s" % (type_name(payload[0]), dev_name(dst))
    mode = {MODE_LINK: "LINK", MODE_CONTROL: "remote control"}.get(payload[1], "?")
    return "Command ModeController 0x%02X (%s) -> %s" % (payload[1], mode, dev_name(dst))


# ---------------------------------------------------------------------------
# the serial link
# ---------------------------------------------------------------------------

class LinkLost(Exception):
    """the port stopped working, usually because the controller was unplugged"""


class Link:
    """the port plus pacing, parsing and packet logs. send() is the only way out."""

    def __init__(self, ser, clock=time.perf_counter, sleep=time.sleep, gap_s=0.006):
        self.ser = ser
        self.clock = clock
        self.sleep = sleep
        self.gap_s = gap_s
        self.parser = FrameParser()
        self.t0 = clock()
        self.last_send = None
        self.phase = "-"
        self.sent = []
        self.received = []
        self.inbox = deque()   # frames nobody has looked at yet
        try:
            ser.timeout = READ_TIMEOUT_S
        except (AttributeError, ValueError):
            pass

    def rel(self, t=None):
        return (self.clock() if t is None else t) - self.t0

    def send(self, frame, gap_s=None):
        """check the frame against the allowlist, keep the gap, write it. returns the send time"""
        frame = bytes(frame)
        check_outgoing(frame)   # raises before anything is written
        gap = self.gap_s if gap_s is None else gap_s
        if self.last_send is not None:
            self.pump(self.last_send + gap)
        t = self.clock()
        try:
            self.ser.write(frame)
        except OSError as e:   # pyserial's SerialException is an OSError
            raise LinkLost("write failed: %s" % e) from e
        self.last_send = t
        self.sent.append(SentPacket(t, self.clock(), self.phase, frame))
        return t

    def _in_waiting(self):
        try:
            return self.ser.in_waiting
        except OSError as e:
            raise LinkLost("port failed: %s" % e) from e

    def _read(self, n):
        try:
            data = self.ser.read(n)
        except OSError as e:
            raise LinkLost("read failed: %s" % e) from e
        if not data:
            return
        t = self.clock()
        for f in self.parser.feed(data, t):
            f.phase = self.phase
            self.received.append(f)
            self.inbox.append(f)

    def step(self, until):
        """read what is waiting or wait a little. False once until has passed and nothing waits"""
        waiting = self._in_waiting()
        if waiting:
            self._read(waiting)
            return True
        left = until - self.clock()
        if left <= 0:
            return False
        if left > READ_TIMEOUT_S:
            self._read(1)   # wakes on the first byte, so reply times stay sharp
        else:
            self.sleep(min(left, SPIN_S))
        return True

    def pump(self, until):
        while self.step(until):
            pass

    def drain(self):
        self.pump(self.clock())

    def take_inbox(self):
        frames = list(self.inbox)
        self.inbox.clear()
        return frames

    def wait_for(self, dtype, deadline):
        while True:
            while self.inbox:
                f = self.inbox.popleft()
                if f.dtype == dtype:
                    return f
            if not self.step(deadline):
                return None

    def exchange(self, dst, dtype, timeout_s, retries):
        """one sample: request, wait for the reply, retry on a miss. misses are kept, not hidden.
        replies carry no sequence number, so a very late reply would count for the next try;
        the late counter shows when that might be happening"""
        attempts = []
        late = 0
        reply = None
        for _ in range(retries + 1):
            self.drain()
            t = self.send(request_frame(dst, dtype))
            late += sum(1 for f in self.take_inbox() if f.dtype == dtype)
            reply = self.wait_for(dtype, t + timeout_s)
            attempt = {"t": round(self.rel(t), 6), "ok": reply is not None, "rtt_ms": None, "src": None}
            if reply is not None:
                attempt["rtt_ms"] = round((reply.t - t) * 1000.0, 3)
                attempt["src"] = dev_name(reply.src)
            attempts.append(attempt)
            if reply is not None:
                break
        return {"t": attempts[0]["t"], "ok": reply is not None, "attempts": attempts, "late": late,
                "decoded": decode(reply.dtype, reply.payload) if reply is not None else None}


# ---------------------------------------------------------------------------
# small stats helpers
# ---------------------------------------------------------------------------

def nearest_rank(sorted_vals, pct):
    k = math.ceil(pct / 100.0 * len(sorted_vals)) - 1
    return sorted_vals[max(0, min(len(sorted_vals) - 1, k))]


def rtt_stats(values):
    if not values:
        return {"n": 0}
    v = sorted(values)
    return {"n": len(v), "min": round(v[0], 3), "median": round(statistics.median(v), 3),
            "p95": round(nearest_rank(v, 95), 3), "max": round(v[-1], 3),
            "mean": round(statistics.fmean(v), 3)}


def pct(part, whole):
    return round(100.0 * part / whole, 1) if whole else None


def series_stats(samples, t_start, t_end, gave_up):
    attempts = [a for s in samples for a in s["attempts"]]
    answered = [a for a in attempts if a["ok"]]
    ok_samples = sum(1 for s in samples if s["ok"])
    elapsed = t_end - t_start
    return {
        "samples": len(samples), "samples_answered": ok_samples,
        "sample_rate_pct": pct(ok_samples, len(samples)),
        "attempts": len(attempts), "attempts_answered": len(answered),
        "attempt_rate_pct": pct(len(answered), len(attempts)),
        "misses": len(attempts) - len(answered),
        "late_replies": sum(s["late"] for s in samples),
        "rtt_ms": rtt_stats([a["rtt_ms"] for a in answered]),
        "elapsed_s": round(elapsed, 3),
        "effective_hz": round(ok_samples / elapsed, 1) if elapsed > 0 else None,
        "reply_from": dict(Counter(a["src"] for a in answered)),
        "gave_up": gave_up,
    }


def frame_summary(frames):
    groups = {}
    for f in frames:
        key = (type_name(f.dtype), dev_name(f.src), dev_name(f.dst))
        g = groups.setdefault(key, {"type": key[0], "from": key[1], "to": key[2], "count": 0, "lengths": set()})
        g["count"] += 1
        g["lengths"].add(len(f.payload))
    out = []
    for g in groups.values():
        g["lengths"] = sorted(g["lengths"])
        out.append(g)
    return sorted(out, key=lambda g: -g["count"])


def summary_text(summary):
    if not summary:
        return "nothing"
    return ", ".join("%s %s->%s x%d" % (g["type"], g["from"], g["to"], g["count"]) for g in summary)


def analyse_axis(centre, travel):
    """raw range, step size and any visible deadzone for one stick axis"""
    out = {}
    if centre:
        out["centre"] = {"min": min(centre), "max": max(centre),
                         "mean": round(statistics.fmean(centre), 2),
                         "most_common": Counter(centre).most_common(1)[0][0]}
    if travel:
        out["travel"] = {"min": min(travel), "max": max(travel)}
    values = sorted(set(centre) | set(travel))
    out["distinct_values"] = len(values)
    diffs = [b - a for a, b in zip(values, values[1:])]
    typical = statistics.median(diffs) if diffs else None
    out["smallest_step"] = min(diffs) if diffs else None
    out["typical_step"] = typical
    pos = [v for v in values if v > 0]
    neg = [v for v in values if v < 0]
    out["smallest_positive"] = min(pos) if pos else None
    out["largest_negative"] = max(neg) if neg else None
    out["deadzone_guess"] = None
    # a hole around zero clearly wider than the usual step looks like a deadzone
    if pos and neg and typical is not None:
        if min(pos) > 2 * typical or -max(neg) > 2 * typical:
            out["deadzone_guess"] = "no values seen between %d and %d except 0" % (max(neg), min(pos))
    return out


def analyse_holds(events):
    """pair Down..Up per button code: hold time and how the Press events repeat"""
    holds = []
    by_code = {}
    for e in events:
        by_code.setdefault(e["code"], []).append(e)
    for code, evs in sorted(by_code.items()):
        down = None
        presses = []
        for e in sorted(evs, key=lambda e: e["t"]):
            if e["event"] == 1:
                down, presses = e["t"], []
            elif e["event"] == 2 and down is not None:
                presses.append(e["t"])
            elif e["event"] == 3 and down is not None:
                gaps = [round((b - a) * 1000, 1) for a, b in zip(presses, presses[1:])]
                holds.append({
                    "code": "0x%04X" % code, "names": button_names(code), "down_t": down,
                    "held_s": round(e["t"] - down, 3), "press_events": len(presses),
                    "first_press_after_ms": round((presses[0] - down) * 1000, 1) if presses else None,
                    "press_interval_ms": statistics.median(gaps) if gaps else None,
                })
                down = None
    return holds


# ---------------------------------------------------------------------------
# user interface: console prompts, or timed windows with no stdin (--remote)
# ---------------------------------------------------------------------------

def out(text=""):
    print(text, flush=True)


class ConsoleUI:
    """prompts on the terminal. a reader thread keeps stdin from blocking the serial reads."""

    interactive = True
    timed = False
    tick_s = 1.0

    def __init__(self):
        self._lines = queue.Queue()
        self._thread = None
        self._eof = False
        self._status = False

    def say(self, text=""):
        if self._status:
            print(flush=True)
            self._status = False
        out(text)

    def status(self, text):
        print("\r" + text + "   ", end="", flush=True)
        self._status = True

    def _start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._read_stdin, daemon=True)
            self._thread.start()

    def _read_stdin(self):
        while True:
            line = sys.stdin.readline()
            self._lines.put(line)
            if line == "":
                return

    def _next_line(self, block):
        if self._eof:
            return ""
        self._start()
        while True:
            try:
                line = self._lines.get(timeout=0.2) if block else self._lines.get_nowait()
            except queue.Empty:
                if not block:
                    return None
                continue
            if line == "":
                self._eof = True
            return line

    def ask(self, text):
        self.say(text)
        line = self._next_line(block=True)
        return line.strip()

    def enter_pressed(self):
        return self._next_line(block=False) is not None

    def clear(self):
        while self._next_line(block=False) not in (None, ""):
            pass


class TimedUI:
    """--remote: never touches stdin. every interactive step is a fixed window"""

    interactive = True
    timed = True
    tick_s = 10.0

    def say(self, text=""):
        out(text)

    def status(self, text):
        out(text)

    def ask(self, text):
        raise RuntimeError("timed mode never reads stdin (asked: %r)" % text)

    def enter_pressed(self):
        return False

    def clear(self):
        pass


class QuietUI(TimedUI):
    """--no-interactive: same as timed, the interactive steps are just not run"""

    interactive = False


# ---------------------------------------------------------------------------
# steps (phases)
# ---------------------------------------------------------------------------

STEP_ORDER = ("listen", "link", "joystick-controller", "joystick-drone", "info",
              "centre", "travel", "buttons", "hold", "mode")
STEP_LETTER = {"listen": "a", "link": "b", "joystick-controller": "c", "joystick-drone": "d",
               "info": "e", "centre": "f", "travel": "f", "buttons": "g", "hold": "g", "mode": "h"}
INTERACTIVE_STEPS = frozenset(("centre", "travel", "buttons", "hold", "mode"))
STEP_ALIASES = {
    "a": ("listen",), "b": ("link",), "c": ("joystick-controller",), "d": ("joystick-drone",),
    "e": ("info",), "f": ("centre", "travel"), "g": ("buttons", "hold"), "h": ("mode",),
    "sticks": ("centre", "travel"), "center": ("centre",), "auto": STEP_ORDER[:5],
    "all": STEP_ORDER,
}
STEP_TITLES = {
    "listen": "passive listen",
    "link": "switch the controller to LINK mode",
    "joystick-controller": "joystick requests addressed to the controller",
    "joystick-drone": "joystick requests addressed to the drone",
    "info": "information and state requests",
    "centre": "sticks centred",
    "travel": "sticks at full travel",
    "buttons": "button presses",
    "hold": "L1 hold",
    "mode": "Mode button",
}

# what the person holding the controller does in each interactive step
STEP_INSTRUCTIONS = {
    "centre": "Leave both sticks centred. Hands off the sticks for the whole window.",
    "travel": ("Move both sticks to full travel in every direction (up, down, left, right, "
               "the four corners), then slow full circles, until the window ends."),
    "buttons": ("Press and release each button once, slowly, about 2 s apart, in this order: "
                "L1, L2, R1, R2, H, S, P, D-pad up, down, left, right, then any other button "
                "(flip, return home) except Power and Mode. Do NOT press Power."),
    "hold": "Hold L1 down for about 3 seconds, then release it. Once.",
    "mode": ("Press the controller's Mode button once (the one that switches between LINK and "
             "flying mode). Press it only once. Note what the controller screen shows."),
}
BUTTON_ORDER = ("L1", "L2", "R1", "R2", "H", "S", "P", "D-pad up", "D-pad down",
                "D-pad left", "D-pad right")
BUTTON_EXTRA_PROMPTS = (
    "the flip button (if it has its own)",
    "the return-home button (if it has its own)",
    "any other button not pressed yet (not Power, not Mode)",
)

CONSOLE_WINDOWS = {"centre": 3.0, "travel": 10.0, "buttons": 8.0, "hold": 12.0, "mode": 15.0}
TIMED_WINDOWS = {"centre": 30.0, "travel": 60.0, "buttons": 60.0, "hold": 45.0, "mode": 60.0}


def resolve_steps(phases=None, phase=None, interactive=True):
    """--phases letters and/or --phase names -> steps in run order"""
    wanted = [ch for ch in (phases or "").lower() if ch.strip(", ")]
    if phase:
        wanted += [p.strip().lower() for p in phase.split(",") if p.strip()]
    if not wanted:
        wanted = ["all"]
    steps = set()
    for token in wanted:
        if token in STEP_ALIASES:
            steps.update(STEP_ALIASES[token])
        elif token in STEP_ORDER:
            steps.add(token)
        else:
            raise ValueError("unknown phase %r (use letters a-h or names: %s, sticks, auto)"
                             % (token, ", ".join(STEP_ORDER)))
    if not interactive:
        steps -= INTERACTIVE_STEPS
    return tuple(s for s in STEP_ORDER if s in steps)


@dataclass
class Config:
    steps: tuple = STEP_ORDER
    gap_s: float = 0.006
    timeout_s: float = 0.040
    retries: int = 1
    count: int = 100
    info_count: int = 10
    sweep_gaps_s: tuple = (0.002, 0.004, 0.006, 0.010, 0.020)
    sweep_count: int = 30
    give_up: int = 20
    listen_s: float = 3.0
    drone_on: bool = False
    windows: dict = field(default_factory=lambda: dict(CONSOLE_WINDOWS))
    mode_side_s: float = 3.0     # polling before the Mode press and after the pc forces LINK
    mode_poll_s: float = 0.025   # one joystick request per 25 ms during the Mode step


class Spike:
    """runs the steps against a Link and fills in the report dict"""

    def __init__(self, link, cfg, ui, report):
        self.link = link
        self.cfg = cfg
        self.ui = ui
        self.report = report
        self.report.setdefault("phases", {})
        self.report.setdefault("warnings", [])
        self._interactive_ok = None
        self._warned_drone = False
        self.current = None   # the step that is running, for error messages

    # -- plumbing ---------------------------------------------------------
    def say(self, text=""):
        self.ui.say(text)

    def stamp(self):
        return "%9.3f s" % self.link.rel()

    def section(self, letter):
        return self.report["phases"].setdefault(letter, {})

    @contextmanager
    def step(self, name, window_s=None):
        letter = STEP_LETTER[name]
        self.link.phase = letter
        self.link.drain()
        self.link.take_inbox()
        info = {"step": name, "title": STEP_TITLES[name], "started_at": iso_now(),
                "t_start": round(self.link.rel(), 6)}
        if window_s is not None:
            info["window_s"] = window_s
        line = "PHASE %s START %s [%s] (%s) %s" % (name, info["started_at"], self.stamp(), letter,
                                                  STEP_TITLES[name])
        if window_s is not None:
            line += ", window %g s" % window_s
        self.say("")
        self.say(line)
        if name in STEP_INSTRUCTIONS and self.ui.timed:
            self.say("  DO NOW: " + STEP_INSTRUCTIONS[name])
        try:
            yield info
        finally:
            info["t_end"] = round(self.link.rel(), 6)
            info["ended_at"] = iso_now()
            self.say("PHASE %s END %s [%s]" % (name, info["ended_at"], self.stamp()))

    def countdown(self, t_end, label, extra=None):
        """returns a tick() that prints the time left every ui.tick_s"""
        state = {"next": self.link.clock()}

        def tick():
            now = self.link.clock()
            if now >= state["next"] and now < t_end:
                text = "  %s: %d s left" % (label, math.ceil(t_end - now))
                if extra is not None:
                    text += ", " + extra()
                self.ui.status(text)
                state["next"] = now + self.ui.tick_s
        return tick

    def series(self, dst, dtype, count=None, until=None, retries=None, give_up=None, tick=None):
        """requests one at a time, each waiting for its reply. stops after count samples,
        at until, or after give_up missed attempts in a row"""
        retries = self.cfg.retries if retries is None else retries
        samples = []
        in_row = 0
        gave_up = False
        t_start = self.link.clock()
        while (count is None or len(samples) < count) and (until is None or self.link.clock() < until):
            s = self.link.exchange(dst, dtype, self.cfg.timeout_s, retries)
            samples.append(s)
            for a in s["attempts"]:
                in_row = 0 if a["ok"] else in_row + 1
            if give_up and in_row >= give_up:
                gave_up = True
                break
            if tick is not None:
                tick()
        return series_stats(samples, t_start, self.link.clock(), gave_up), samples

    def paced_burst(self, dst, dtype, gap_s, n):
        """open loop: a request every gap_s without waiting for replies, then count the replies.
        shows how close together the far end still takes packets"""
        self.link.drain()
        self.link.take_inbox()
        sends = []
        replies = []
        for _ in range(n):
            sends.append(self.link.send(request_frame(dst, dtype), gap_s=gap_s))
            replies += [f for f in self.link.take_inbox() if f.dtype == dtype]
        self.link.pump(sends[-1] + self.cfg.timeout_s)
        replies += [f for f in self.link.take_inbox() if f.dtype == dtype]
        intervals = [(b - a) * 1000 for a, b in zip(sends, sends[1:])]
        span = sends[-1] - sends[0] + gap_s
        self.link.pump(self.link.clock() + 0.1)   # let the far end settle before the next gap
        self.link.take_inbox()
        return {"gap_ms": round(gap_s * 1000, 3), "sent": n, "replies": len(replies),
                "answer_rate_pct": pct(min(len(replies), n), n),
                "send_interval_ms": rtt_stats(intervals),
                "replies_per_s": round(len(replies) / span, 1) if span > 0 else None}

    # -- steps a to e: no human needed ------------------------------------------
    def step_listen(self):
        with self.step("listen") as info:
            self.report["phases"]["a"] = info
            first = len(self.link.received)
            self.link.pump(self.link.clock() + self.cfg.listen_s)
            frames = self.link.received[first:]
            info.update(listen_s=self.cfg.listen_s, packets=len(frames), summary=frame_summary(frames))
            self.say("  Heard %d packets without asking: %s" % (len(frames), summary_text(info["summary"])))

    def step_link(self):
        with self.step("link") as info:
            self.report["phases"]["b"] = info
            info["copies"] = []
            for listen_s in (1.0, 0.5):   # a second copy in case the first one was dropped
                first = len(self.link.received)
                t = self.link.send(mode_frame(MODE_LINK))
                self.link.pump(t + listen_s)
                after = [f for f in self.link.received[first:] if f.t >= t]
                info["copies"].append({
                    "t": round(self.link.rel(t), 6), "listen_s": listen_s, "packets_after": len(after),
                    "first_packet_ms": round((after[0].t - t) * 1000, 3) if after else None,
                    "summary": frame_summary(after),
                    "acks": [decode(f.dtype, f.payload) for f in after if f.dtype == DT_ACK]})
                self.say("  Sent LINK (Command ModeController 0x80). Got back within %.1f s: %s"
                         % (listen_s, summary_text(info["copies"][-1]["summary"])))
            self.link.take_inbox()
        self.linked = True

    def ensure_link(self):
        """the hands-on steps need LINK mode: the real controller only pushes Button packets
        to the pc in LINK (seen on hardware 2026-12-08), so switch even if the link step
        wasnt picked for this run"""
        if not getattr(self, "linked", False):
            self.say("Switching the controller to LINK mode first (button presses only reach the pc in LINK).")
            self.step_link()

    def _joystick_step(self, name, dst, sweep=False):
        with self.step(name) as info:
            self.report["phases"][STEP_LETTER[name]] = info
            stats, samples = self.series(dst, DT_JOYSTICK, count=self.cfg.count, give_up=self.cfg.give_up)
            info.update(request="Joystick", to=dev_name(dst), stats=stats, samples=samples,
                        settings={"gap_ms": self.cfg.gap_s * 1000, "timeout_ms": self.cfg.timeout_s * 1000,
                                  "retries": self.cfg.retries})
            self.say("  " + series_line("Joystick -> " + dev_name(dst), stats))
            if sweep:
                self.gap_sweep(info, dst)

    def gap_sweep(self, info, dst):
        if not self.cfg.sweep_gaps_s:
            info["gap_sweep_skipped"] = "disabled"
            return
        if not info["stats"]["attempts_answered"]:
            info["gap_sweep_skipped"] = "no joystick replies at all"
            self.say("  Gap sweep skipped: no joystick replies at all.")
            return
        info["gap_sweep"] = []
        for g in self.cfg.sweep_gaps_s:
            r = self.paced_burst(dst, DT_JOYSTICK, g, self.cfg.sweep_count)
            info["gap_sweep"].append(r)
            self.say("  gap sweep %5.1f ms: %d/%d answered" % (r["gap_ms"], r["replies"], r["sent"]))

    def step_joystick_controller(self):
        self._joystick_step("joystick-controller", DEV_CONTROLLER, sweep=True)

    def step_joystick_drone(self):
        self._joystick_step("joystick-drone", DEV_DRONE)

    def step_info(self):
        with self.step("info") as info:
            self.report["phases"]["e"] = info
            info["series"] = []
            for dst in (DEV_CONTROLLER, DEV_DRONE):
                for dtype in (DT_INFORMATION, DT_STATE):
                    stats, samples = self.series(dst, dtype, count=self.cfg.info_count, give_up=self.cfg.give_up)
                    values = []
                    for s in samples:
                        if s["decoded"] is not None and s["decoded"] not in values:
                            values.append(s["decoded"])
                    info["series"].append({"request": type_name(dtype), "to": dev_name(dst), "stats": stats,
                                           "samples": samples, "values": values[:5]})
                    self.say("  " + series_line("%s -> %s" % (type_name(dtype), dev_name(dst)), stats))
                    for v in values[:2]:
                        self.say("      " + short_value(v))
            self.record_versions()
            evidence = self.drone_evidence()
            info["drone_evidence"] = evidence
            if evidence:
                self.warn_drone(evidence)

    # -- drone detection ------------------------------------------------------------
    def evidence_in(self, frames):
        ev = []
        from_drone = Counter(type_name(f.dtype) for f in frames if f.src == DEV_DRONE)
        if from_drone:
            ev.append("packets with from=Drone: " + ", ".join("%s x%d" % kv for kv in sorted(from_drone.items())))
        models = set()
        for f in frames:
            if f.dtype == DT_INFORMATION:
                d = decode(f.dtype, f.payload) or {}
                if d.get("device_kind_id") == DEV_DRONE:
                    models.add("%s, firmware %s" % (d["model"], d["firmware"]))
        for m in sorted(models):
            ev.append("an Information reply describes a drone: " + m)
        return ev

    def drone_evidence(self):
        ev = self.evidence_in(self.link.received)
        for s in self.report["phases"].get("e", {}).get("series", []):
            if s["to"] == "Drone" and s["request"] == "State" and s["stats"]["attempts_answered"]:
                ev.append("State requests addressed to the drone were answered %d times"
                          % s["stats"]["attempts_answered"])
        return ev

    def warn_drone(self, evidence):
        if self.cfg.drone_on:
            head = ["A DRONE ANSWERED. Expected for check 2 (--drone-on).",
                    "Make sure the PROPELLERS ARE REMOVED."]
        else:
            head = ["WARNING: A DRONE ANSWERED. A drone seems to be powered on and paired.",
                    "Checks 1, 3 and 4 need the drone switched OFF.",
                    "The simulator's safety rule depends on knowing this, so please",
                    "switch the drone off and run the script again."]
        lines = head + ["Evidence:"] + ["  - " + e for e in evidence]
        if not self._warned_drone:
            self.report["warnings"].append(" ".join(head) + " Evidence: " + "; ".join(evidence))
            self._warned_drone = True
        self.loud(lines)

    def loud(self, lines):
        bar = "!" * 72
        self.say(bar)
        for line in lines:
            self.say("!! " + line)
        self.say(bar)

    def record_versions(self):
        versions = self.report.setdefault("versions", {})
        for f in self.link.received:
            if f.dtype == DT_INFORMATION:
                d = decode(f.dtype, f.payload) or {}
                if "device_kind" in d:
                    versions[d["device_kind"].lower()] = {k: d[k] for k in
                                                          ("model", "model_number", "firmware", "release_date")}

    def drone_answers_now(self):
        first = len(self.link.received)
        answered = 0
        for dtype in (DT_INFORMATION, DT_STATE):
            stats, _ = self.series(DEV_DRONE, dtype, count=3, give_up=6)
            if dtype == DT_STATE:
                answered = stats["attempts_answered"]
        ev = self.evidence_in(self.link.received[first:])
        if answered:
            ev.append("State requests addressed to the drone were answered %d times" % answered)
        return ev

    def interactive_allowed(self):
        """safety gate before anything that has a human move sticks or hold L1"""
        if self._interactive_ok is not None:
            return self._interactive_ok
        gate = {"run": True, "reason": None}
        if not self.ui.interactive:
            gate = {"run": False, "reason": "--no-interactive"}
        elif self.cfg.drone_on:
            gate = {"run": False, "reason": "skipped with --drone-on: run checks 3 and 4 with the drone off"}
        else:
            self.link.phase = "gate"
            ev = self.drone_evidence()
            if not ev and "e" not in self.report["phases"]:
                ev = self.drone_answers_now()   # step e did not run in this process, ask now
            gate["drone_evidence"] = ev
            if ev:
                self.warn_drone(ev)
                self.loud(["The next steps move the sticks and hold L1 for 3 s. With a paired",
                           "drone in flying mode that can start the motors."])
                if self.ui.timed:
                    gate.update(run=False, reason="a drone answered; switch it off and run again")
                else:
                    self.ui.ask("Switch the drone OFF now, then press Enter.")
                    ev = self.drone_answers_now()
                    gate["recheck_evidence"] = ev
                    if ev:
                        answer = self.ui.ask("A drone still answers. Type CONTINUE to run the interactive "
                                             "steps anyway (only if the drone is really off or has no "
                                             "propellers), or just press Enter to skip them:")
                        if answer.strip().upper() != "CONTINUE":
                            gate.update(run=False, reason="a drone kept answering")
                        else:
                            gate["reason"] = "user typed CONTINUE"
        if not gate["run"]:
            self.say("Skipping the interactive steps: %s" % gate["reason"])
        self.report["interactive_gate"] = gate
        self._interactive_ok = gate["run"]
        return gate["run"]

    def best_joystick_dst(self):
        best, best_rate = DEV_CONTROLLER, 0
        for letter, dst in (("c", DEV_CONTROLLER), ("d", DEV_DRONE)):
            rate = self.report["phases"].get(letter, {}).get("stats", {}).get("sample_rate_pct") or 0
            if rate > best_rate:
                best, best_rate = dst, rate
        return best

    # -- steps f to h: a human with the controller ---------------------------------
    def window_s(self, name):
        return self.cfg.windows[name]

    def capture_sticks(self, dst, seconds, label):
        t_end = self.link.clock() + seconds
        tick = self.countdown(t_end, label)
        samples = []
        requests = 0
        while self.link.clock() < t_end:
            s = self.link.exchange(dst, DT_JOYSTICK, self.cfg.timeout_s, 0)
            requests += 1
            d = s["decoded"] or {}
            if s["ok"] and "left_x" in d:
                samples.append([s["t"], d["left_x"], d["left_y"], d["right_x"], d["right_y"],
                                d["left_dir"], d["right_dir"]])
            tick()
        return {"seconds": seconds, "requests_to": dev_name(dst), "requests": requests,
                "answered": len(samples), "samples": samples}

    def _stick_step(self, name):
        info_f = self.section("f")
        dst = self.best_joystick_dst()
        seconds = self.window_s(name)
        if not self.ui.timed:
            self.ui.ask("%s Press Enter to start (%g s)." % (STEP_INSTRUCTIONS[name], seconds))
        with self.step(name, seconds) as info:
            info.update(self.capture_sticks(dst, seconds, name))
            self.say("  %d of %d joystick requests answered" % (info["answered"], info["requests"]))
        info_f[name] = info
        self.analyse_sticks()

    def step_centre(self):
        self._stick_step("centre")

    def step_travel(self):
        self._stick_step("travel")

    def analyse_sticks(self):
        f = self.section("f")
        cols = {"left_x": 1, "left_y": 2, "right_x": 3, "right_y": 4}
        centre = f.get("centre", {}).get("samples", [])
        travel = f.get("travel", {}).get("samples", [])
        f["axes"] = {axis: analyse_axis([s[i] for s in centre], [s[i] for s in travel])
                     for axis, i in cols.items()}
        f["directions_seen"] = {
            "left": sorted({"0x%02X" % s[5] for s in centre + travel}),
            "right": sorted({"0x%02X" % s[6] for s in centre + travel}),
        }

    def button_events_since(self, first, t_from=None):
        events = []
        for f in self.link.received[first:]:
            if f.dtype != DT_BUTTON or (t_from is not None and f.t < t_from):
                continue
            d = decode(f.dtype, f.payload) or {}
            if "code" in d:
                events.append({"t": round(self.link.rel(f.t), 6), "code": d["code"], "names": d["names"],
                               "event": d["event"], "event_name": d["event_name"], "from": dev_name(f.src)})
        return events

    def listen_window(self, seconds, label, stop_on_enter=False):
        """listen only, printing button events as they come. returns how it ended"""
        t_end = self.link.clock() + seconds
        first = len(self.link.received)
        shown = [0]

        def count():
            return "%d button events" % len(self.button_events_since(first))
        tick = self.countdown(t_end, label, count)
        self.ui.clear()
        ended = "timeout"
        while self.link.clock() < t_end:
            self.link.pump(min(t_end, self.link.clock() + 0.05))
            self.show_new_buttons(first, shown)
            tick()
            if stop_on_enter and self.ui.enter_pressed():
                self.link.pump(self.link.clock() + 0.3)   # catch a late Up
                ended = "enter"
                break
        self.show_new_buttons(first, shown)
        self.link.take_inbox()
        return ended

    def show_new_buttons(self, first, shown):
        events = self.button_events_since(first)
        for e in events[shown[0]:]:
            if e["event"] != 2:   # Press repeats every ~100 ms while held, too chatty to print
                self.say("    button %s (0x%04X) %s at %.3f s" % (e["names"], e["code"], e["event_name"], e["t"]))
        shown[0] = len(events)

    def step_buttons(self):
        g = self.section("g")
        seconds = self.window_s("buttons")
        windows = []
        first = len(self.link.received)
        if self.ui.timed:
            with self.step("buttons", seconds) as info:
                self.say("  Order: " + ", ".join(BUTTON_ORDER) + ", then any other button except Power and Mode")
                t0 = self.link.rel()
                ended = self.listen_window(seconds, "buttons")
                windows.append({"label": "all buttons in order", "t_start": t0, "t_end": self.link.rel(),
                                "ended": ended})
        else:
            self.ui.ask("For each prompt press the named button once and let go, then press Enter "
                        "(or wait %g s to skip it). Do NOT press Power. Press Enter to start." % seconds)
            with self.step("buttons") as info:
                for label in BUTTON_ORDER + BUTTON_EXTRA_PROMPTS:
                    self.say("  -> Press %s once, then press Enter." % label)
                    t0 = self.link.rel()
                    ended = self.listen_window(seconds, label, stop_on_enter=True)
                    windows.append({"label": label, "t_start": t0, "t_end": self.link.rel(), "ended": ended})
        events = self.button_events_since(first)
        for w in windows:
            codes = []
            for e in events:
                if w["t_start"] <= e["t"] <= w["t_end"] and e["code"] not in codes:
                    codes.append(e["code"])
            w["codes"] = ["0x%04X %s" % (c, button_names(c)) for c in codes]
        order = []
        for e in events:
            if e["event"] in (1, 2, 3) and e["code"] not in order:
                order.append(e["code"])
        info.update(windows=windows, events=events, holds=analyse_holds(events),
                    codes_in_order=["0x%04X %s" % (c, button_names(c)) for c in order],
                    expected_order=list(BUTTON_ORDER))
        g["buttons"] = info
        self.say("  %d button events, codes in the order first seen: %s"
                 % (len(events), ", ".join(info["codes_in_order"]) or "none"))

    def step_hold(self):
        g = self.section("g")
        seconds = self.window_s("hold")
        if not self.ui.timed:
            self.ui.ask("Next: hold L1 for about 3 seconds, then let go and press Enter. "
                        "Press Enter now, then start holding.")
        first = len(self.link.received)
        with self.step("hold", seconds) as info:
            info["ended"] = self.listen_window(seconds, "hold L1", stop_on_enter=not self.ui.timed)
        events = self.button_events_since(first)
        holds = analyse_holds(events)
        info.update(events=events, holds=holds)
        l1 = [h for h in holds if h["code"] == "0x0001"]
        longest = max(l1 or holds, key=lambda h: h["held_s"]) if holds else None
        info["longest_hold"] = longest
        g["hold"] = info
        if longest:
            self.say("  Longest hold: " + hold_text(longest))
        else:
            self.say("  No complete Down..Up button hold was seen.")

    def poll_segment(self, dst, seconds, label, stop_on_enter=False):
        t_start = self.link.clock()
        t_end = t_start + seconds
        tick = self.countdown(t_end, label)
        first = len(self.link.received)
        results = []
        ended = "timeout"
        self.ui.clear()
        while self.link.clock() < t_end:
            s = self.link.exchange(dst, DT_JOYSTICK, self.cfg.timeout_s, 0)
            results.append([s["t"], s["ok"]])
            tick()
            if stop_on_enter and self.ui.enter_pressed():
                ended = "enter"
                break
            # this only has to show when answers stop, so no need for the full rate
            self.link.pump(min(t_end, self.link.t0 + s["t"] + self.cfg.mode_poll_s))
        frames = [f for f in self.link.received[first:] if f.dtype != DT_JOYSTICK]
        ok = sum(1 for _, good in results if good)
        return {"label": label, "t_start": round(self.link.rel(t_start), 6), "t_end": round(self.link.rel(), 6),
                "ended": ended, "requests": len(results), "answered": ok, "answer_rate_pct": pct(ok, len(results)),
                "timeline": results, "other_packets": frame_summary(frames),
                "button_events": self.button_events_since(first)}

    def step_mode(self):
        h = self.section("h")
        dst = self.best_joystick_dst()
        side = self.cfg.mode_side_s
        seconds = self.window_s("mode")
        if not self.ui.timed:
            self.ui.ask("Next: the Mode button. The script polls the sticks for %g s first; don't press "
                        "anything yet. Press Enter to start." % side)
        with self.step("mode", seconds) as info:
            segs = [self.poll_segment(dst, side, "before (don't press yet)")]
            if self.ui.timed:
                self.say("  Now: press the Mode button once.")
            else:
                self.say("  -> Now press the controller's Mode button ONCE, then press Enter.")
            segs.append(self.poll_segment(dst, seconds, "press Mode now", stop_on_enter=not self.ui.timed))
            if not self.ui.timed:
                info["note_after_press"] = self.ui.ask("What does the controller screen show now? "
                                                       "(a few words, or just Enter)")
            self.say("  Forcing LINK mode from the PC again (Command ModeController 0x80)...")
            info["pc_link_sent_t"] = round(self.link.rel(self.link.send(mode_frame(MODE_LINK))), 6)
            segs.append(self.poll_segment(dst, side, "after the PC forced LINK"))
            if not self.ui.timed:
                info["note_after_pc_link"] = self.ui.ask("And now? (a few words, or just Enter)")
        info["requests_to"] = dev_name(dst)
        info["segments"] = segs
        info["verdict"] = mode_verdict(segs)
        h.update(info)
        for s in segs:
            self.say("  %-26s %s answered, other packets: %s, button events: %d"
                     % (s["label"], frac(s["answered"], s["requests"]), summary_text(s["other_packets"]),
                        len(s["button_events"])))
        self.say("  " + info["verdict"]["text"])

    # -- running and restoring ---------------------------------------------------
    def run(self):
        """run the configured steps. remote-control mode is restored whatever happens"""
        try:
            for name in self.cfg.steps:
                self.current = name
                if name in INTERACTIVE_STEPS:
                    if not self.interactive_allowed():
                        continue
                    self.ensure_link()
                getattr(self, "step_" + name.replace("-", "_"))()
        finally:
            self.restore()

    def restore(self):
        """put the controller back in remote-control mode (0x10). runs in a finally"""
        self.link.phase = "i"
        result = {"mode": "0x%02X" % MODE_CONTROL, "copies_wanted": RESTORE_COPIES, "sent": 0,
                  "errors": [], "started_at": iso_now()}
        self.report["restore"] = result
        interrupted = False
        for _ in range(RESTORE_COPIES):
            try:
                self.link.send(mode_frame(MODE_CONTROL), gap_s=max(self.cfg.gap_s, RESTORE_GAP_S))
                result["sent"] += 1
            except LinkLost as e:
                result["errors"].append(str(e))
                break
            except KeyboardInterrupt:   # a second ctrl+c should not cut the restore short
                interrupted = True
                result["errors"].append("ctrl+c during restore, kept going")
        try:
            self.link.pump(self.link.clock() + 0.2)
        except (LinkLost, KeyboardInterrupt):
            pass
        result["ok"] = result["sent"] > 0
        if result["ok"]:
            self.say("Restored remote-control mode (sent %d copies of Command ModeController 0x10)." % result["sent"])
        else:
            self.say("COULD NOT restore remote-control mode: %s. Unplug the controller and switch it "
                     "off and on again." % "; ".join(result["errors"]))
        if interrupted:
            raise KeyboardInterrupt

    def finish(self):
        """copy the logs into the report and add any late warnings"""
        link = self.link
        ev = self.evidence_in(link.received)
        if ev and not self._warned_drone:
            self.warn_drone(ev)
        self.record_versions()
        self.report["parser"] = {"garbage_bytes": link.parser.garbage, "crc_errors": link.parser.crc_errors,
                                 "garbage_sample": link.parser.garbage_sample.hex()}
        self.report["sent"] = [{"t": round(link.rel(p.t), 6), "phase": p.phase, "what": describe_outgoing(p.frame),
                                "hex": p.frame.hex(), "write_ms": round((p.t_done - p.t) * 1000, 3)}
                               for p in link.sent]
        self.report["received"] = [{"t": round(link.rel(f.t), 6), "phase": f.phase, "type": type_name(f.dtype),
                                    "type_id": "0x%02X" % f.dtype, "from": dev_name(f.src), "to": dev_name(f.dst),
                                    "len": len(f.payload), "payload": f.payload.hex(),
                                    "decoded": decode(f.dtype, f.payload)} for f in link.received]


def mode_verdict(segs):
    before, press, after = segs[0], segs[1], segs[2]
    rate_b = before["answer_rate_pct"] or 0
    rate_p = press["answer_rate_pct"] or 0
    rate_a = after["answer_rate_pct"] or 0
    types_before = {g["type"] for g in before["other_packets"]}
    new_types = sorted({g["type"] for g in press["other_packets"]} - types_before - {"Button"})
    buttons = press["button_events"]
    seen = []
    if abs(rate_b - rate_p) >= 30:
        seen.append("joystick answers went from %.0f%% to %.0f%%" % (rate_b, rate_p))
    if buttons:
        codes = sorted({"0x%04X %s" % (e["code"], e["names"]) for e in buttons})
        seen.append("button events in the press window: " + ", ".join(codes))
    if new_types:
        seen.append("new packet types: " + ", ".join(new_types))
    if rate_b == 0 and rate_p == 0 and rate_a == 0:
        forced = "unknown (the controller never answered joystick requests here)"
    elif rate_a >= 50 and rate_a >= rate_p:
        forced = "yes, joystick answers at %.0f%% after the PC sent LINK" % rate_a
    else:
        forced = "not clearly, joystick answers at %.0f%% after the PC sent LINK" % rate_a
    text = ("PC sees the Mode press: %s. PC can force LINK again: %s."
            % ("yes (" + "; ".join(seen) + ")" if seen else "no change seen", forced))
    return {"pc_sees_change": bool(seen), "evidence": seen, "pc_can_force_link": forced, "text": text}


# ---------------------------------------------------------------------------
# report text
# ---------------------------------------------------------------------------

def iso_now():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def frac(part, whole):
    if not whole:
        return "0/0"
    return "%d/%d (%.0f%%)" % (part, whole, 100.0 * part / whole)


def hold_text(h):
    text = "%s held %.2f s, %d Press events" % (h["names"], h["held_s"], h["press_events"])
    if h["press_events"]:
        text += ", first %s ms after Down" % h["first_press_after_ms"]
    if h["press_interval_ms"] is not None:
        text += ", then every %s ms" % h["press_interval_ms"]
    return text


def hold_summary(holds):
    """per button: how many presses and the shortest/longest hold"""
    by_code = {}
    for h in holds:
        by_code.setdefault((h["code"], h["names"]), []).append(h)
    lines = []
    for (code, names), hs in sorted(by_code.items()):
        held = [h["held_s"] for h in hs]
        lines.append("%-10s %s  x%d, held %.2f to %.2f s, Press events %d to %d"
                     % (names, code, len(hs), min(held), max(held), min(h["press_events"] for h in hs),
                        max(h["press_events"] for h in hs)))
    return lines


def rtt_text(r):
    if not r or not r.get("n"):
        return "no replies"
    return "%.1f / %.1f / %.1f / %.1f ms" % (r["min"], r["median"], r["p95"], r["max"])


def series_line(label, st):
    text = "%-24s attempts %s, samples %s" % (label, frac(st["attempts_answered"], st["attempts"]),
                                              frac(st["samples_answered"], st["samples"]))
    if st["rtt_ms"].get("n"):
        text += ", round trip min/med/p95/max %s, %.1f Hz" % (rtt_text(st["rtt_ms"]), st["effective_hz"] or 0)
    else:
        text += ", no replies"
    if st["gave_up"]:
        text += " (stopped after %d misses in a row)" % st["misses"]
    return text


def short_value(v):
    if "model" in v:
        return "%s %s, firmware %s, %s" % (v["device_kind"], v["model_number"], v["firmware"], v["model"])
    if "battery_pct" in v:
        return "system %s, flight %s, battery %d%%" % (v["mode_system"], v["mode_flight"], v["battery_pct"])
    return json.dumps(v)


def answer_rows(r):
    rows = []
    phases = r.get("phases", {})
    for letter in ("c", "d"):
        p = phases.get(letter)
        if p and "stats" in p:
            rows.append(("Joystick", p["to"], p["stats"]))
    for s in phases.get("e", {}).get("series", []):
        rows.append((s["request"], s["to"], s["stats"]))
    return rows


def format_report(r):
    lines = []
    add = lines.append
    bar = "=" * 76
    add(bar)
    add("CoDrone EDU hardware spike report  (paste everything between the ==== lines)")
    add(bar)
    env = r.get("environment", {})
    port = r.get("port") or {}
    st = r.get("settings", {})
    add("Script     hw_spike.py %s, started %s, mode %s" % (r.get("script_version"), r.get("created_at"),
                                                           r.get("ui_mode")))
    add("Setup      %s" % ("check 2: drone ON, propellers removed (--drone-on)" if r.get("setup", {}).get("drone_on")
                           else "drone switched OFF (checks 1, 3, 4)"))
    add("System     %s, Python %s, pyserial %s" % (env.get("os", env.get("platform")), env.get("python"),
                                                  env.get("pyserial")))
    if port:
        add("Port       %s \"%s\" VID:PID %s:%s serial %s" % (port.get("device"), port.get("description"),
                                                             port.get("vid"), port.get("pid"),
                                                             port.get("serial_number")))
    add("Settings   gap %s ms, timeout %s ms, retries %s, steps %s" % (st.get("gap_ms"), st.get("timeout_ms"),
                                                                     st.get("retries"), ",".join(st.get("steps", []))))
    add("Result     %s" % r.get("result"))
    for kind, v in sorted(r.get("versions", {}).items()):
        add("Version    %s: %s, firmware %s (%s)" % (kind, v["model_number"], v["firmware"], v["model"]))
    phases = r.get("phases", {})

    rows = answer_rows(r)
    if rows:
        add("")
        add("Which requests get answers (one at a time, each waits for its reply)")
        add("  %-12s %-11s %-15s %-15s %-30s %s" % ("request", "to", "attempts", "samples",
                                                   "round trip min/med/p95/max", "rate"))
        for req, to, s in rows:
            rate = "%.1f Hz" % s["effective_hz"] if s["rtt_ms"].get("n") and s["effective_hz"] else "-"
            note = "  gave up after %d misses" % s["misses"] if s["gave_up"] else ""
            add("  %-12s %-11s %-15s %-15s %-30s %s%s" % (req, to, frac(s["attempts_answered"], s["attempts"]),
                                                         frac(s["samples_answered"], s["samples"]),
                                                         rtt_text(s["rtt_ms"]), rate, note))
            if s.get("reply_from"):
                add("  %-12s replies came from: %s" % ("", ", ".join("%s x%d" % kv for kv in s["reply_from"].items())))
    a = phases.get("a", {})
    if "packets" in a:
        add("")
        add("(a) passive listen %.1f s: %d packets: %s" % (a["listen_s"], a["packets"], summary_text(a["summary"])))
    if "b" in phases:
        for i, c in enumerate(phases["b"]["copies"], 1):
            add("(b) LINK command copy %d: %d packets within %.1f s: %s" % (i, c["packets_after"], c["listen_s"],
                                                                          summary_text(c["summary"])))
    c = phases.get("c", {})
    if c.get("gap_sweep"):
        add("(c) gap sweep, open loop, joystick requests to the controller:")
        for g in c["gap_sweep"]:
            iv = g["send_interval_ms"]
            add("      gap %5.1f ms: %s answered, sent every %.1f ms (median)"
                % (g["gap_ms"], frac(min(g["replies"], g["sent"]), g["sent"]), iv.get("median") or 0))
    elif c.get("gap_sweep_skipped"):
        add("(c) gap sweep skipped: %s" % c["gap_sweep_skipped"])
    if "e" in phases:
        for s in phases["e"]["series"]:
            for v in s["values"][:2]:
                add("(e) %s from %s: %s" % (s["request"], s["to"], short_value(v)))
    gate = r.get("interactive_gate")
    if gate and not gate["run"]:
        add("")
        add("Interactive steps skipped: %s" % gate["reason"])
    if r.get("skipped_steps"):
        add("Steps not run: %s (%s)" % (", ".join(r["skipped_steps"]["steps"]), r["skipped_steps"]["reason"]))
    f = phases.get("f")
    if f and f.get("axes"):
        add("")
        add("(f) sticks: centre %s answered, travel %s answered" % (
            frac(f.get("centre", {}).get("answered", 0), f.get("centre", {}).get("requests", 0)),
            frac(f.get("travel", {}).get("answered", 0), f.get("travel", {}).get("requests", 0))))
        add("  %-8s %-22s %-14s %-9s %-6s %s" % ("axis", "centre min/max/mean", "travel range", "distinct",
                                                "step", "deadzone"))
        for axis, a in f["axes"].items():
            cen = a.get("centre")
            tra = a.get("travel")
            add("  %-8s %-22s %-14s %-9s %-6s %s" % (
                axis, "%d/%d/%.1f" % (cen["min"], cen["max"], cen["mean"]) if cen else "-",
                "%d..%d" % (tra["min"], tra["max"]) if tra else "-", a["distinct_values"],
                a["smallest_step"] if a["smallest_step"] is not None else "-", a["deadzone_guess"] or "none seen"))
    g = phases.get("g", {})
    if "buttons" in g:
        b = g["buttons"]
        add("")
        add("(g) buttons: %d events. Codes in the order first seen: %s" % (len(b["events"]),
                                                                          ", ".join(b["codes_in_order"]) or "none"))
        if len(b["windows"]) > 1:
            for w in b["windows"]:
                add("      %-58s %s" % (w["label"], ", ".join(w["codes"]) or "-"))
        for line in hold_summary(b["holds"]):
            add("      " + line)
    if "hold" in g:
        lh = g["hold"].get("longest_hold")
        add("(g) L1 hold: %s" % (hold_text(lh) if lh else "no complete hold seen"))
    h = phases.get("h")
    if h and "segments" in h:
        add("")
        add("(h) Mode button (joystick requests to %s):" % h["requests_to"])
        for s in h["segments"]:
            add("      %-28s %s answered, other packets: %s, button events: %d"
                % (s["label"], frac(s["answered"], s["requests"]), summary_text(s["other_packets"]),
                   len(s["button_events"])))
        add("      " + h["verdict"]["text"])
        for key in ("note_after_press", "note_after_pc_link"):
            if h.get(key):
                add("      %s: %s" % (key.replace("_", " "), h[key]))
    rs = r.get("restore")
    if rs:
        add("")
        add("(i) restore remote-control mode: %s" % ("sent %d of %d copies" % (rs["sent"], rs["copies_wanted"])
                                                    if rs.get("ok") else "FAILED: " + "; ".join(rs["errors"])))
    parser = r.get("parser")
    if parser and (parser["garbage_bytes"] or parser["crc_errors"]):
        add("Parser: %d bytes outside frames, %d crc errors" % (parser["garbage_bytes"], parser["crc_errors"]))
    for w in r.get("warnings", []):
        add("WARNING: " + w)
    for e in r.get("errors", []):
        add("ERROR: " + e.splitlines()[0])
    if r.get("json_path"):
        add("JSON: %s" % r["json_path"])
    add(bar)
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# ports, environment, main
# ---------------------------------------------------------------------------

NO_PORT_HELP = """\
No CoDrone EDU controller found (looking for USB vendor ID 0483, which is 1155).
  * Plug the controller in with a data USB cable (some cables only charge).
  * Run `lsusb` and look for "0483:5740 STMicroelectronics Virtual COM Port".
  * Run `ls -l /dev/serial/by-id/` to see which /dev/ttyACM* it got.
  * If you know the port, pass it: --port /dev/ttyACM0"""

PERMISSION_HELP = """\
This user may not open {device} (permission denied). Fix it once:

  Option 1: install the project's udev rule (from the repo root)
    sudo cp packaging/linux/99-codrone-edu.rules /etc/udev/rules.d/
    sudo udevadm control --reload-rules
    sudo udevadm trigger
    then unplug and replug the controller

  Option 2: join the dialout group
    sudo usermod -aG dialout $USER
    then log out and back in (or reboot); `groups` should list dialout

See docs/hw-spike.md, "One-time Linux setup"."""

BUSY_HELP = """\
{device} is in use by another program. Close anything else talking to the
controller (a codrone_edu script, the simulator, a serial monitor, Thonny)
and try again. On Linux, `fuser -v {device}` shows who has it open."""

BANNER = """\
========================================================================
 CoDrone EDU hardware spike (hardware checks 1 to 4)
------------------------------------------------------------------------
 SAFETY
  * Keep the drone switched OFF (checks 1, 3 and 4).
  * Check 2 only (--drone-on): drone ON, PROPELLERS REMOVED, on the desk.
  * Do not press the controller's Power button during the run.
  * This script only sends controller mode switches (LINK / remote
    control) and data requests. It never sends flight, motor, trim,
    buzzer or display commands, and it puts the controller back in
    remote-control mode when it ends.
========================================================================"""


def find_ports():
    if serial is None:
        return []
    return list(serial.tools.list_ports.comports())


def port_dict(p):
    def hexid(v):
        return "%04X" % v if isinstance(v, int) else None
    return {"device": p.device, "name": getattr(p, "name", None), "description": p.description,
            "hwid": p.hwid, "vid": hexid(p.vid), "pid": hexid(p.pid), "serial_number": p.serial_number,
            "manufacturer": p.manufacturer, "product": p.product, "location": p.location,
            "interface": getattr(p, "interface", None)}


def pick_port(ports, wanted=None):
    """the --port device, or the first port with the STM vendor id, like codrone_edu does"""
    if wanted:
        for p in ports:
            if p.device == wanted:
                return p, []
        return None, []
    matches = [p for p in ports if p.vid == STM_VID]
    return (matches[0] if matches else None), matches[1:]


def port_access_info(device):
    info = {}
    if os.name != "posix":
        return info
    try:
        import grp
        st = os.stat(device)
        info["mode"] = oct(st.st_mode & 0o777)
        info["group"] = grp.getgrgid(st.st_gid).gr_name
        info["user_groups"] = sorted({grp.getgrgid(g).gr_name for g in os.getgroups()})
    except (OSError, KeyError, ImportError) as e:
        info["error"] = str(e)
    by_id = "/dev/serial/by-id"
    if os.path.isdir(by_id):
        info["by_id"] = {n: os.path.realpath(os.path.join(by_id, n)) for n in sorted(os.listdir(by_id))}
    info["udev_rule_installed"] = os.path.exists("/etc/udev/rules.d/99-codrone-edu.rules")
    return info


def environment_info():
    env = {"python": platform.python_version(), "python_full": sys.version,
           "implementation": platform.python_implementation(), "executable": sys.executable,
           "platform": platform.platform(), "system": platform.system(), "release": platform.release(),
           "machine": platform.machine(),
           "pyserial": getattr(serial, "__version__", None) if serial is not None else None}
    try:
        from importlib.metadata import version
        env["codrone_edu"] = version("codrone-edu")
    except Exception:
        env["codrone_edu"] = None
    try:
        with open("/etc/os-release") as fh:
            for line in fh:
                if line.startswith("PRETTY_NAME="):
                    env["os"] = line.split("=", 1)[1].strip().strip('"')
    except OSError:
        pass
    return env


def open_serial(device):
    """open the port the way codrone_edu does (57600 baud), but never shared with another program"""
    kwargs = {"port": device, "baudrate": BAUD, "timeout": READ_TIMEOUT_S, "write_timeout": WRITE_TIMEOUT_S}
    if os.name == "posix":
        kwargs["exclusive"] = True
    ser = serial.Serial(**kwargs)
    ser.reset_input_buffer()
    return ser


def make_clock(ser):
    return time.perf_counter, time.sleep


def on_windows():
    # its own function so tests can fake the os without touching os.name (pathlib breaks)
    return os.name == "nt"


def classify_open_error(e):
    no = getattr(e, "errno", None)
    text = str(e)
    if isinstance(e, PermissionError) or no == errno.EACCES or "ermission denied" in text or "Access is denied" in text:
        return "port_busy" if on_windows() else "permission_denied"
    if no == errno.EBUSY or "exclusively lock" in text or "busy" in text.lower():
        return "port_busy"
    if no == errno.ENOENT or "No such file" in text:
        return "port_missing"
    return "open_failed"


def parse_sweep(text):
    gaps = []
    for part in text.split(","):
        if part.strip():
            value = float(part)
            if value < 0:
                raise argparse.ArgumentTypeError("gaps must be >= 0 ms")
            gaps.append(value / 1000.0)
    return tuple(gaps)


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="CoDrone EDU controller hardware spike (checks 1 to 4). See docs/hw-spike.md.")
    p.add_argument("--port", help="serial port, e.g. /dev/ttyACM0 (default: first USB device with VID 0483)")
    p.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    p.add_argument("--phases", help="phase letters to run, e.g. abcde (default: all, a-h)")
    p.add_argument("--phase", help="named step(s) to run, comma separated: listen, link, joystick-controller, "
                                    "joystick-drone, info, auto (= a-e), sticks (= centre,travel), centre, travel, "
                                    "buttons, hold, mode")
    p.add_argument("--no-interactive", action="store_true", help="skip the steps that need a person (f, g, h)")
    p.add_argument("--remote", "--timed", dest="remote", action="store_true",
                   help="never read stdin: every interactive step is a timed window with PHASE START/END lines")
    p.add_argument("--yes", action="store_true", help="don't wait for Enter after the safety banner")
    p.add_argument("--drone-on", action="store_true",
                   help="check 2: the drone is powered on with the propellers removed (skips f, g, h)")
    p.add_argument("--gap-ms", type=float, default=6.0, help="minimum gap between any two packets sent (6)")
    p.add_argument("--timeout-ms", type=float, default=40.0, help="how long to wait for each reply (40)")
    p.add_argument("--retries", type=int, default=1, help="retries after a missed reply (1)")
    p.add_argument("--count", type=int, default=100, help="joystick samples per destination (100)")
    p.add_argument("--info-count", type=int, default=10, help="samples per information/state request (10)")
    p.add_argument("--sweep", type=parse_sweep, default=parse_sweep("2,4,6,10,20"),
                   help="gap sweep for joystick requests to the controller, in ms (2,4,6,10,20); empty to skip")
    p.add_argument("--sweep-count", type=int, default=30, help="requests per gap in the sweep (30)")
    p.add_argument("--give-up", type=int, default=20, help="stop a series after this many misses in a row (20)")
    p.add_argument("--listen-s", type=float, default=3.0, help="passive listen time (3)")
    p.add_argument("--phase-seconds", type=float, help="window length for every interactive step")
    for name in ("centre", "travel", "buttons", "hold", "mode"):
        p.add_argument("--%s-s" % name, type=float, dest="%s_s" % name,
                       help="window for the %s step (console %g s, --remote %g s)"
                            % (name, CONSOLE_WINDOWS[name], TIMED_WINDOWS[name]))
    p.add_argument("--out-dir", default=".", help="where to write the JSON report (current directory)")
    return p.parse_args(argv)


def config_from_args(args):
    interactive = not args.no_interactive and not args.drone_on
    steps = resolve_steps(args.phases, args.phase, interactive=interactive)
    windows = dict(TIMED_WINDOWS if args.remote else CONSOLE_WINDOWS)
    for name in windows:
        if args.phase_seconds is not None:
            windows[name] = args.phase_seconds
        if getattr(args, name + "_s") is not None:
            windows[name] = getattr(args, name + "_s")
    return Config(steps=steps, gap_s=args.gap_ms / 1000.0, timeout_s=args.timeout_ms / 1000.0,
                  retries=max(0, args.retries), count=max(1, args.count), info_count=max(1, args.info_count),
                  sweep_gaps_s=args.sweep, sweep_count=max(1, args.sweep_count), give_up=max(1, args.give_up),
                  listen_s=args.listen_s, drone_on=args.drone_on, windows=windows)


def new_report(cfg, ui_mode, argv):
    return {
        "script": "tools/hw_spike.py", "script_version": SCRIPT_VERSION, "created_at": iso_now(),
        "argv": list(argv) if argv is not None else sys.argv[1:], "ui_mode": ui_mode, "result": "started",
        "setup": {"drone_on": cfg.drone_on, "check": "2" if cfg.drone_on else "1/3/4"},
        "environment": environment_info(),
        "settings": {"gap_ms": cfg.gap_s * 1000, "timeout_ms": cfg.timeout_s * 1000, "retries": cfg.retries,
                     "count": cfg.count, "info_count": cfg.info_count,
                     "sweep_gaps_ms": [g * 1000 for g in cfg.sweep_gaps_s], "sweep_count": cfg.sweep_count,
                     "give_up": cfg.give_up, "listen_s": cfg.listen_s, "windows_s": cfg.windows,
                     "steps": list(cfg.steps), "baud": BAUD},
        "phases": {}, "warnings": [], "errors": [],
    }


def report_json(report):
    """json with one line per top-level key and one line per logged packet.
    indent=1 would put every number of every sample on its own line (megabytes)"""
    def compact(value):
        return json.dumps(value, separators=(",", ":"), default=str)
    lines = ["{"]
    items = list(report.items())
    for i, (key, value) in enumerate(items):
        comma = "," if i < len(items) - 1 else ""
        if key in ("sent", "received") and isinstance(value, list) and value:
            lines.append(" %s: [" % json.dumps(key))
            lines += ["  %s%s" % (compact(row), "," if j < len(value) - 1 else "") for j, row in enumerate(value)]
            lines.append(" ]" + comma)
        else:
            lines.append(" %s: %s%s" % (json.dumps(key), compact(value), comma))
    lines.append("}")
    return "\n".join(lines) + "\n"


def write_report(report, out_dir):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    path = out_dir / ("hw_spike_report_%s.json" % stamp)
    n = 1
    while path.exists():
        n += 1
        path = out_dir / ("hw_spike_report_%s-%d.json" % (stamp, n))
    report["json_path"] = str(path.resolve())
    path.write_text(report_json(report), encoding="utf-8")
    return path


def run(ser, cfg, ui, report, clock=time.perf_counter, sleep=time.sleep):
    """run the spike on an open port. returns the exit code. never raises for link trouble"""
    link = Link(ser, clock=clock, sleep=sleep, gap_s=cfg.gap_s)
    spike = Spike(link, cfg, ui, report)
    code = 0
    try:
        spike.run()
        report["result"] = "ok"
    except KeyboardInterrupt:
        report["result"] = "interrupted"
        report["errors"].append("stopped with ctrl+c during step %s" % spike.current)
        ui.say("Stopped with Ctrl+C. Writing what was measured so far.")
        code = 130
    except LinkLost as e:
        report["result"] = "link_lost"
        report["errors"].append("the controller stopped responding at the USB level during step %s: %s"
                                % (spike.current, e))
        ui.say("The serial port failed (%s). Was the controller unplugged? Plug it back in; if its screen "
               "still shows LINK, switch it off and on." % e)
        code = 4
    except Exception:
        report["result"] = "error"
        report["errors"].append(traceback.format_exc())
        ui.say("Unexpected error, please send the JSON file:\n" + traceback.format_exc())
        code = 1
    finally:
        spike.finish()
    return code


def main(argv=None):
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass
    args = parse_args(argv)
    try:
        cfg = config_from_args(args)
    except ValueError as e:
        out("error: %s" % e)
        return 2
    ui_mode = "no-interactive" if (args.no_interactive or args.drone_on) else ("remote" if args.remote else "console")
    if ui_mode == "console" and not any(s in INTERACTIVE_STEPS for s in cfg.steps):
        ui_mode = "no-interactive"
    ui = {"console": ConsoleUI, "remote": TimedUI, "no-interactive": QuietUI}[ui_mode]()
    report = new_report(cfg, ui_mode, argv)
    skipped = [s for s in resolve_steps(args.phases, args.phase) if s not in cfg.steps]
    if skipped:
        reason = ("--drone-on: run checks 3 and 4 with the drone switched off" if args.drone_on
                  else "--no-interactive")
        report["skipped_steps"] = {"steps": skipped, "reason": reason}
    out(BANNER)
    if serial is None:
        out("pyserial is not installed. In your virtual environment run: pip install pyserial")
        return 2
    ports = find_ports()
    report["ports_seen"] = [port_dict(p) for p in ports]
    if args.list_ports:
        for p in ports:
            out("%s  %s  VID:PID %s:%s  %s" % (p.device, p.description, port_dict(p)["vid"], port_dict(p)["pid"],
                                              p.serial_number))
        return 0
    port, others = pick_port(ports, args.port)
    device = args.port or (port.device if port else None)
    if device is None:
        out(NO_PORT_HELP)
        out("Serial ports seen: " + (", ".join("%s (%s)" % (p.device, p.description) for p in ports) or "none"))
        report["result"] = "no_port"
        out("JSON: %s" % write_report(report, args.out_dir))
        return 2
    report["port"] = port_dict(port) if port else {"device": device}
    report["port_access"] = port_access_info(device)
    if others:
        report["warnings"].append("more than one STM32 serial device; using %s, pass --port to choose (others: %s)"
                                  % (device, ", ".join(p.device for p in others)))
    out("Controller port: %s (%s)" % (device, report["port"].get("description")))
    out("Steps: %s. The automatic steps take about 20 s; the interactive ones need a person."
        % ", ".join(cfg.steps))
    if ui_mode == "console" and not args.yes:
        try:
            ui.ask("Press Enter to start, or Ctrl+C to quit.")
        except KeyboardInterrupt:
            return 130
    try:
        ser = open_serial(device)
    except (OSError, ValueError) as e:
        kind = classify_open_error(e)
        report["result"] = kind
        report["errors"].append("could not open %s: %s" % (device, e))
        out("Could not open %s: %s" % (device, e))
        if kind == "permission_denied":
            out(PERMISSION_HELP.format(device=device))
        elif kind == "port_busy":
            out(BUSY_HELP.format(device=device))
        elif kind == "port_missing":
            out("The port disappeared. Check the cable and run with --list-ports.")
        out("JSON: %s" % write_report(report, args.out_dir))
        return 3
    report["input_buffer_reset"] = True
    clock, sleep = make_clock(ser)
    try:
        code = run(ser, cfg, ui, report, clock=clock, sleep=sleep)
    finally:
        try:
            ser.close()
        except Exception:
            pass
    path = write_report(report, args.out_dir)
    out("")
    out(format_report(report))
    out("Paste the report above (between the ==== lines) and attach %s" % path)
    return code


if __name__ == "__main__":
    sys.exit(main())
