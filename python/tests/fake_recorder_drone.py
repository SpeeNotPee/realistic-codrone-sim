"""a fake CoDrone EDU (drone plus controller) behind a serial-like port, for the recorder tests.

it plugs into the real codrone_edu Drone as `drone._serialport`, so the library's own
receive thread, parsers and send functions all run unmodified; only the transport is
fake. it runs on real time with short, configurable timings:

    write(frame) -> parse -> drop if closer than min_gap_s to the previous packet
                          -> firmware model (states, sticks, position moves, e-stop)
                          -> reply after latency_s, unless lose(kind) says it's lost
    read()       -> the reply bytes whose delivery time has come (blocks up to 20 ms)

frames are built and parsed with struct + binascii.crc_hqx, not with the recorder's code.
"""

import binascii
import math
import struct
import threading
import time

SOF = b"\x0a\x55"
REQUEST, CONTROL, COMMAND = 0x04, 0x10, 0x11
STATE, ATTITUDE, POSITION, ALTITUDE, MOTION, RANGE, RAW_MOTION, RAW_FLOW = (
    0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x30, 0x31)
TRIM, COUNT, CARD_COLOR, JOYSTICK, BUTTON, INFORMATION = 0x52, 0x50, 0x93, 0x71, 0x70, 0x07
DRONE, CONTROLLER, BASE = 0x10, 0x20, 0x70

READY, TAKEOFF, FLIGHT, LANDING = 0x10, 0x12, 0x13, 0x14
MOVE_READY, MOVE_HOVERING, MOVE_MOVING = 0x01, 0x02, 0x03

CMD_STOP, CMD_SPEED, CMD_FLIGHT_EVENT, CMD_MODE_CONTROLLER = 0x01, 0x04, 0x07, 0x0A
EVENT_TAKEOFF, EVENT_LANDING = 0x11, 0x12

DRONE_MODEL, CONTROLLER_MODEL = 0x00081003, 0x00042003


def frame(dtype, src, dst, payload=b""):
    body = bytes([dtype, len(payload), src, dst]) + bytes(payload)
    return SOF + body + struct.pack("<H", binascii.crc_hqx(body, 0))


def split_frames(data):
    """(dtype, src, dst, payload) for every complete frame in data."""
    out, i = [], 0
    data = bytes(data)
    while i + 8 <= len(data):
        if data[i:i + 2] != SOF:
            i += 1
            continue
        length = data[i + 3]
        end = i + 8 + length
        body = data[i + 2:i + 6 + length]
        if end > len(data) or struct.unpack("<H", data[end - 2:end])[0] != binascii.crc_hqx(body, 0):
            i += 1
            continue
        out.append((body[0], body[2], body[3], body[4:]))
        i = end
    return out


class Packet(object):
    __slots__ = ("t", "dtype", "src", "dst", "payload", "dropped")

    def __init__(self, t, dtype, src, dst, payload, dropped):
        self.t, self.dtype, self.src, self.dst = t, dtype, src, dst
        self.payload, self.dropped = payload, dropped

    def is_stop(self):
        return self.dtype == COMMAND and self.payload[:1] == bytes([CMD_STOP])

    def is_zero_control(self):
        return self.dtype == CONTROL and self.payload == bytes(4)

    def __repr__(self):
        return "Packet(t={:.4f}, {:#04x} -> {:#04x}, {}{})".format(
            self.t, self.dtype, self.dst, self.payload.hex(), " DROPPED" if self.dropped else "")


class FakeDrone(object):
    """serial-like fake with a tiny drone firmware model. thread-safe."""

    def __init__(self, latency_s=0.0065, min_gap_s=0.004, battery=90, takeoff_s=0.25, land_s=0.25,
                 hover_z=0.75, v_max=1.0, vz_max=0.5, yaw_rate=180.0, drain_pct_s=0.0,
                 lose=None, front_mm=None, answer=True, firmware=(25, 2, 1), drone_on=True):
        self.drone_on = drone_on      # False: only the controller answers (the drone is switched off)
        self.latency_s = latency_s
        self.min_gap_s = min_gap_s
        self.battery = float(battery)
        self.takeoff_s = takeoff_s
        self.land_s = land_s
        self.hover_z = hover_z
        self.v_max = v_max
        self.vz_max = vz_max
        self.yaw_rate = yaw_rate
        self.drain_pct_s = drain_pct_s
        self.lose = lose or (lambda kind: False)
        self.front_mm = front_mm      # None: 9999 when flying above 0.3 m, 150 on the ground
        self.answer = answer
        self.firmware = firmware
        self.on_packet = None         # callback(Packet) after the model handled it
        self.is_open = True
        self.timeout = None
        self.received = []            # every Packet, dropped ones included
        self.speed_level = 2
        self.mode_controller = 0x10
        self.sticks = (0, 0, 0, 0)    # roll, pitch, yaw, throttle the drone holds
        self.joystick = (0, 0, 0, 0)  # lx, ly, rx, ry the physical controller reads
        self.flight = READY
        self.pos = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.move = None              # (t0, duration, start, delta)
        self.estops = 0
        self.takeoffs = 0
        self.landings = 0
        self._phase_t = 0.0
        self._last_rx = None
        self._t_model = time.perf_counter()
        self._pending = []            # [deliver at, bytes]
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)

    # ---------------------------------------------------------------- pyserial surface

    def isOpen(self):
        return self.is_open

    def write(self, data):
        if not self.is_open:
            raise OSError("port closed")
        with self._lock:
            now = time.perf_counter()
            for dtype, src, dst, payload in split_frames(data):
                gap = None if self._last_rx is None else now - self._last_rx
                self._last_rx = now
                dropped = gap is not None and gap < self.min_gap_s
                pkt = Packet(now, dtype, src, dst, bytes(payload), dropped)
                self.received.append(pkt)
                if not dropped:
                    self._advance(now)
                    self._handle(now, pkt)
                if self.on_packet is not None:
                    self.on_packet(pkt)
        return len(data)

    def read(self, size=1):
        deadline = time.perf_counter() + 0.02
        with self._cond:
            while self.is_open:
                now = time.perf_counter()
                due = [p for p in self._pending if p[0] <= now]
                if due:
                    out = bytearray()
                    for p in due:
                        out += p[1]
                        self._pending.remove(p)
                    return bytes(out)
                if now >= deadline:
                    return b""
                nxt = min([p[0] for p in self._pending] + [deadline])
                self._cond.wait(max(0.0, nxt - now))
        return b""

    def close(self):
        with self._cond:
            self.is_open = False
            self._cond.notify_all()

    # ---------------------------------------------------------------- helpers for tests

    def push(self, dtype, payload, src=CONTROLLER, delay_s=0.0):
        with self._cond:
            self._pending.append([time.perf_counter() + delay_s, frame(dtype, src, BASE, payload)])
            self._cond.notify_all()

    def sent(self, dtype=None, delivered_only=False):
        with self._lock:
            return [p for p in self.received if (dtype is None or p.dtype == dtype)
                    and not (delivered_only and p.dropped)]

    def requests(self):
        return [(p.payload[0], p.dst) for p in self.sent(REQUEST)]

    def advance(self):
        with self._lock:
            self._advance(time.perf_counter())

    def flight_state(self):
        self.advance()
        return self.flight

    # ---------------------------------------------------------------- the model

    def _advance(self, now):
        dt = max(0.0, now - self._t_model)
        self._t_model = now
        if self.flight in (TAKEOFF, FLIGHT, LANDING):
            self.battery = max(0.0, self.battery - self.drain_pct_s * dt)
        if self.flight == TAKEOFF:
            self.pos[2] = min(self.hover_z, self.pos[2] + self.hover_z / self.takeoff_s * dt)
            if now - self._phase_t >= self.takeoff_s:
                self.flight = FLIGHT
        elif self.flight == LANDING:
            self.pos[2] = max(0.0, self.pos[2] - self.hover_z / self.land_s * dt)
            if now - self._phase_t >= self.land_s:
                self.flight = READY
                self.pos[2] = 0.0
                self.sticks = (0, 0, 0, 0)
        elif self.flight == FLIGHT:
            if self.move is not None:
                t0, dur, start, delta = self.move
                f = min(1.0, (now - t0) / dur) if dur > 0 else 1.0
                self.pos = [s + d * f for s, d in zip(start, delta)]
                if f >= 1.0:
                    self.move = None
            else:
                roll, pitch, yaw, throttle = self.sticks
                c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
                fwd, left = pitch / 100.0 * self.v_max, -roll / 100.0 * self.v_max
                self.pos[0] += (fwd * c - left * s) * dt
                self.pos[1] += (fwd * s + left * c) * dt
                self.pos[2] = max(0.0, self.pos[2] + throttle / 100.0 * self.vz_max * dt)
                self.yaw = ((self.yaw + yaw / 100.0 * self.yaw_rate * dt + 180.0) % 360.0) - 180.0

    def _handle(self, now, pkt):
        p = pkt.payload
        if pkt.dtype == REQUEST and len(p) == 1:
            self._on_request(now, p[0], pkt.dst)
        elif pkt.dtype == CONTROL and len(p) == 4:
            if self.flight in (TAKEOFF, FLIGHT):
                self.sticks = struct.unpack("<4b", p)
        elif pkt.dtype == CONTROL and len(p) == 20:
            x, y, z, v, _heading, _rot = struct.unpack("<4f2h", p)
            if self.flight == FLIGHT and v > 0:
                dist = math.sqrt(x * x + y * y + z * z)
                self.move = (now, dist / v, list(self.pos), [x, y, z])
        elif pkt.dtype == COMMAND and len(p) >= 2:
            ctype, option = p[0], p[1]
            if ctype == CMD_STOP:
                self.estops += 1
                self.flight = READY
                self.pos[2] = 0.0
                self.move = None
                self.sticks = (0, 0, 0, 0)
            elif ctype == CMD_SPEED:
                self.speed_level = option
            elif ctype == CMD_MODE_CONTROLLER and pkt.dst == CONTROLLER:
                self.mode_controller = option
            elif ctype == CMD_FLIGHT_EVENT and option == EVENT_TAKEOFF and self.flight == READY:
                self.takeoffs += 1
                self.flight = TAKEOFF
                self._phase_t = now
                self.pos = [0.0, 0.0, 0.0]
                self.yaw = 0.0
            elif ctype == CMD_FLIGHT_EVENT and option == EVENT_LANDING and self.flight in (TAKEOFF, FLIGHT):
                self.landings += 1
                self.flight = LANDING
                self.move = None
                self._phase_t = now

    def _on_request(self, now, kind, dst):
        if not self.answer:
            return
        payload = self._payload(kind, dst)
        if payload is None or self.lose(kind):
            return
        src = CONTROLLER if (dst == CONTROLLER or kind == JOYSTICK) else DRONE
        if src == DRONE and not self.drone_on:
            return
        self._pending.append([now + self.latency_s, frame(kind, src, BASE, payload)])
        self._cond.notify_all()

    def _payload(self, kind, dst):
        movement = MOVE_MOVING if self.move is not None else (
            MOVE_HOVERING if self.flight == FLIGHT else MOVE_READY)
        z = self.pos[2]
        if kind == STATE and dst == DRONE:
            return bytes([0x12, self.flight, 0x11, movement, 0x02, self.speed_level, 0x01,
                          int(round(self.battery))])
        if kind == POSITION:
            return struct.pack("<3f", *self.pos)
        if kind == ATTITUDE:
            return struct.pack("<3h", 0, 0, int(round(self.yaw)))
        if kind == MOTION:
            return struct.pack("<9h", 0, 0, -98, 0, 0, 0, 0, 0, int(round(self.yaw)))
        if kind == RANGE:
            front = self.front_mm
            if front is None:
                front = 9999 if (self.flight != READY and z > 0.3) else 150
            if callable(front):
                front = front(self)
            return struct.pack("<6h", 0, int(front), 0, 0, 0, int(round(z * 1000)))
        if kind == ALTITUDE:
            return struct.pack("<4f", 22.5, 101000.0, 120.0 + z, z)
        if kind == RAW_FLOW:
            return struct.pack("<2f", self.pos[0], self.pos[1])
        if kind == RAW_MOTION:
            return struct.pack("<6h", 0, 0, -980, 0, 0, 0)
        if kind == TRIM:
            return struct.pack("<4h", 0, 0, 0, 0)
        if kind == COUNT:
            return struct.pack("<IIHHH", 100, 10, self.takeoffs, self.landings, 0)
        if kind == CARD_COLOR:
            return struct.pack("<8h2BB", 0, 80, 60, 40, 0, 80, 60, 40, 2, 2, 0x22)
        if kind == JOYSTICK:
            lx, ly, rx, ry = self.joystick
            return struct.pack("<bbBBbbBB", lx, ly, 0x22, 0, rx, ry, 0x22, 0)
        if kind == INFORMATION:
            model = CONTROLLER_MODEL if dst == CONTROLLER else DRONE_MODEL
            major, minor, build = self.firmware
            return struct.pack("<BIHBBHBB", 0x06, model, build, minor, major, 2026, 12, 8)
        return None


def attach(fake, show_version=False):
    """a real codrone_edu Drone whose port is the fake, with the library's receive thread running."""
    from threading import Thread

    from codrone_edu.drone import Drone

    drone = Drone(flagShowDepLibraryVersion=show_version)
    drone._serialport = fake
    drone._flagThreadRun = True
    drone._thread = Thread(target=drone._receiving, daemon=True)
    drone._thread.start()
    return drone


def detach(drone):
    drone._flagThreadRun = False
    if drone._thread is not None:
        drone._thread.join(timeout=1)
    try:
        drone._serialport.close()
    except Exception:  # noqa: BLE001
        pass


class TcpFront(object):
    """the fake on a localhost TCP port, the way the simulator serves a drone (for --sim tests)."""

    def __init__(self, fake):
        import socket

        self.fake = fake
        self.connections = 0
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen(2)
        self.port = self._listener.getsockname()[1]
        self._open = True
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while self._open:
            try:
                conn, _ = self._listener.accept()
            except OSError:
                return
            self.connections += 1
            threading.Thread(target=self._pump_out, args=(conn,), daemon=True).start()
            threading.Thread(target=self._pump_in, args=(conn,), daemon=True).start()

    def _pump_in(self, conn):
        buf = b""
        while self._open:
            try:
                data = conn.recv(4096)
            except OSError:
                return
            if not data:
                return
            buf += data
            # hand over whole frames only, one write per frame, so gaps are measured per packet
            while True:
                frames = _take_frame(buf)
                if frames is None:
                    break
                one, buf = frames
                self.fake.write(one)

    def _pump_out(self, conn):
        while self._open and self.fake.is_open:
            data = self.fake.read()
            if data:
                try:
                    conn.sendall(data)
                except OSError:
                    return

    def close(self):
        self._open = False
        self._listener.close()
        self.fake.close()


def _take_frame(buf):
    i = buf.find(SOF)
    if i < 0 or len(buf) < i + 4:
        return None
    end = i + 8 + buf[i + 3]
    if len(buf) < end:
        return None
    return buf[i:end], buf[end:]
