"""a fake CoDrone EDU controller for the hw_spike tests.

it looks like a pyserial port (read, write, in_waiting, timeout, close) but runs on
a virtual clock, so a 3 s phase takes milliseconds and every timing is exact.
it answers the way the real one might, and all of that is configurable:
replies come latency_ms after a request, a packet closer than min_gap_ms to the
previous one is dropped, every lose_every-th answer goes missing, and button
events can be pushed at any time.

it builds and parses frames with struct + binascii.crc_hqx, not with hw_spike's
own encoder, so the tests don't just check the script against itself.
"""

import binascii
import struct

try:
    from serial import SerialException
except ImportError:  # pragma: no cover
    SerialException = OSError

SOF = b"\x0a\x55"
REQUEST, COMMAND, CONTROL = 0x04, 0x11, 0x10
ACK, INFORMATION, STATE, BUTTON, JOYSTICK = 0x02, 0x07, 0x40, 0x70, 0x71
DRONE, CONTROLLER, BASE = 0x10, 0x20, 0x70
MODE_CONTROL, MODE_LINK = 0x10, 0x80

CONTROLLER_MODEL = 0x00042003   # Drone_4_Controller_P3
DRONE_MODEL = 0x00081003        # Drone_8_Drone_P3


def frame(dtype, src, dst, payload=b""):
    body = bytes([dtype, len(payload), src, dst]) + bytes(payload)
    return SOF + body + struct.pack("<H", binascii.crc_hqx(body, 0))


def split_frames(data):
    """strict parser for what the script writes. returns (frames, leftover junk)"""
    frames, junk = [], bytearray()
    i = 0
    while i < len(data):
        if data[i:i + 2] != SOF or len(data) - i < 8:
            junk.append(data[i])
            i += 1
            continue
        length = data[i + 3]
        end = i + 8 + length
        body = bytes(data[i + 2:i + 6 + length])
        if end > len(data) or struct.unpack("<H", data[end - 2:end])[0] != binascii.crc_hqx(body, 0):
            junk.append(data[i])
            i += 1
            continue
        frames.append((body[0], body[2], body[3], body[4:]))
        i = end
    return frames, bytes(junk)


class FakeController:
    """serial-like fake. answers maps (requested type, addressed to) -> reply source"""

    def __init__(self, answers=None, latency_ms=6.5, min_gap_ms=3.0, lose_every=0, need_link=False,
                 ack_commands=False, mode=MODE_CONTROL, unplug_at=None, interrupt_at=None,
                 battery=87, buttons_need_link=False):
        self.t = 1000.0
        self.t_start = self.t
        self.timeout = None
        self.write_timeout = None
        self.is_open = True
        self.answers = {(JOYSTICK, CONTROLLER): CONTROLLER, (INFORMATION, CONTROLLER): CONTROLLER} \
            if answers is None else dict(answers)
        self.latency = latency_ms / 1000.0
        self.min_gap = min_gap_ms / 1000.0
        self.lose_every = lose_every
        self.need_link = need_link
        # real controller (2026-12-08 on bebian): joystick requests get answered in either mode,
        # but no Button packets reached the pc while it wasnt in LINK mode
        self.buttons_need_link = buttons_need_link
        self.buttons_swallowed = 0
        self.ack_commands = ack_commands
        self.mode = mode
        self.unplug_at = unplug_at
        self.interrupt_at = interrupt_at
        self.battery = battery
        self.sticks = lambda t: (0, 0, 0, 0)
        self.pending = []          # [arrival time, seq, bytes] sorted by time
        self._seq = 0
        self.last_rx = None
        self.answerable = 0
        self.lost = 0
        self.replies = 0
        self.got = []              # (t, dtype, src, dst, payload, dropped)
        self.writes = []           # (t, raw bytes)
        self.junk = b""
        self.mode_log = []         # (t, mode)

    # -- clock -----------------------------------------------------------
    def now(self):
        return self.t

    def sleep(self, s):
        self.t += max(0.0, s)

    # -- things the tests poke ------------------------------------------
    def push(self, delay_s, data):
        self._seq += 1
        self.pending.append([self.t + delay_s, self._seq, bytearray(data)])
        self.pending.sort(key=lambda p: (p[0], p[1]))

    def push_button(self, delay_s, code, event, src=CONTROLLER):
        if self.buttons_need_link and self.mode != MODE_LINK:
            self.buttons_swallowed += 1
            return
        self.push(delay_s, frame(BUTTON, src, BASE, struct.pack("<HB", code, event)))

    def press(self, delay_s, code, hold_s=0.1, press_every=0.0):
        """Down, Press events while held, Up"""
        self.push_button(delay_s, code, 1)
        if press_every:
            n = 1
            while n * press_every < hold_s:
                self.push_button(delay_s + n * press_every, code, 2)
                n += 1
        self.push_button(delay_s + hold_s, code, 3)

    def requests_seen(self, dtype=None, dst=None):
        return [g for g in self.got if g[1] == REQUEST and (dtype is None or g[4][0] == dtype)
                and (dst is None or g[3] == dst)]

    def commands_seen(self):
        return [g for g in self.got if g[1] == COMMAND]

    # -- serial api ------------------------------------------------------
    def _check(self):
        if self.interrupt_at is not None and self.t >= self.interrupt_at:
            self.interrupt_at = None
            raise KeyboardInterrupt
        if self.unplug_at is not None and self.t >= self.unplug_at:
            raise SerialException("device reports readiness to read but returned no data "
                                  "(device disconnected or multiple access on port?)")

    def _ready(self):
        return sum(len(p[2]) for p in self.pending if p[0] <= self.t)

    @property
    def in_waiting(self):
        self._check()
        return self._ready()

    def read(self, size=1):
        self._check()
        if not self._ready():
            limit = self.t + (self.timeout if self.timeout else 0.001)
            nxt = self.pending[0][0] if self.pending else None
            self.t = limit if nxt is None else min(max(nxt, self.t), limit)
            self._check()
        out = bytearray()
        while self.pending and self.pending[0][0] <= self.t and len(out) < size:
            chunk = self.pending[0][2]
            take = chunk[:size - len(out)]
            out += take
            del chunk[:len(take)]
            if not chunk:
                self.pending.pop(0)
        return bytes(out)

    def write(self, data):
        self._check()
        data = bytes(data)
        self.writes.append((self.t, data))
        frames, junk = split_frames(data)
        self.junk += junk
        for f in frames:
            self._on_frame(*f)
        return len(data)

    def reset_input_buffer(self):
        self.pending = [p for p in self.pending if p[0] > self.t]

    def close(self):
        self.is_open = False

    # -- the controller model -------------------------------------------
    def _on_frame(self, dtype, src, dst, payload):
        gap = None if self.last_rx is None else self.t - self.last_rx
        self.last_rx = self.t
        dropped = gap is not None and gap < self.min_gap
        self.got.append((self.t, dtype, src, dst, bytes(payload), dropped))
        if dropped:
            return
        if dtype == COMMAND and payload[0] == 0x0A:
            self.mode = payload[1]
            self.mode_log.append((self.t, self.mode))
            if self.ack_commands:
                ack = struct.pack("<QBH", 1234, COMMAND, 0)
                self.push(self.latency, frame(ACK, CONTROLLER, BASE, ack))
        elif dtype == REQUEST:
            self._on_request(payload[0], dst)

    def _on_request(self, wanted, dst):
        src = self.answers.get((wanted, dst))
        if src is None:
            return
        if self.need_link and wanted == JOYSTICK and self.mode != MODE_LINK:
            return
        self.answerable += 1
        if self.lose_every and self.answerable % self.lose_every == 0:
            self.lost += 1
            return
        self.replies += 1
        self.push(self.latency, frame(wanted, src, BASE, self._payload(wanted, src)))

    def _payload(self, wanted, src):
        if wanted == JOYSTICK:
            lx, ly, rx, ry = self.sticks(self.t - self.t_start)
            return struct.pack("<bbBBbbBB", lx, ly, 0x22, 2, rx, ry, 0x22, 2)
        if wanted == INFORMATION:
            model = CONTROLLER_MODEL if src == CONTROLLER else DRONE_MODEL
            return struct.pack("<BIHBBHBB", 6, model, 1, 2, 25, 2025, 3, 4)   # firmware 25.2.1
        if wanted == STATE:
            return bytes([0x12, 0x10, 0x11, 0x01, 0x02, 2, 0x01, self.battery])
        return b""
