"""a tiny stand-in for codrone-sim-headless, for the unit tests.

it speaks just enough of the CoDrone protocol for the real codrone_edu
library to pair(): it answers State (Ready) and Information requests and
records every frame it receives. the control side answers `stats`. this is
NOT a simulator; the conformance suite runs against the real binary.
"""

import binascii
import json
import socket
import struct
import threading

REQUEST, STATE, INFORMATION, CONTROL, COMMAND = 0x04, 0x40, 0x07, 0x10, 0x11
DRONE, CONTROLLER, BASE = 0x10, 0x20, 0x70

# State: system Running, flight Ready, control Position, movement Ready,
# headless Normal, speed 2, orientation Normal, battery 87 %
STATE_PAYLOAD = bytes([0x12, 0x10, 0x11, 0x01, 0x02, 0x02, 0x01, 87])
DRONE_MODEL, CONTROLLER_MODEL = 0x00081003, 0x00042003


def frame(dtype, payload, src, dst):
    header = bytes([dtype, len(payload), src, dst])
    crc = binascii.crc_hqx(header + payload, 0)
    return b"\x0a\x55" + header + payload + struct.pack("<H", crc)


def information_payload(model):
    # modeUpdate RunApplication, model, version 25.2.1 (build, minor, major), 2026-12-08
    return struct.pack("<BIHBBHBB", 0x06, model, 1, 2, 25, 2026, 12, 8)


class FrameParser(object):
    """turns a byte stream into (dtype, src, dst, payload) tuples."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        out = []
        while True:
            start = self.buf.find(b"\x0a\x55")
            if start < 0:
                del self.buf[:-1]
                return out
            del self.buf[:start]
            if len(self.buf) < 6:
                return out
            length = self.buf[3]
            if len(self.buf) < 8 + length:
                return out
            raw = bytes(self.buf[:8 + length])
            del self.buf[:8 + length]
            out.append((raw[2], raw[4], raw[5], raw[6:6 + length]))


class FakeDroneServer(object):
    """one drone port: accepts a client, answers pair() requests, records frames."""

    def __init__(self, answer=True):
        self.answer = answer
        self.received = []
        self.clients = []
        self.connected = threading.Event()
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen(4)
        self.port = self._listener.getsockname()[1]
        self._stop = False
        threading.Thread(target=self._accept_loop, daemon=True).start()

    def _accept_loop(self):
        while not self._stop:
            try:
                conn, _ = self._listener.accept()
            except OSError:
                return
            self.clients.append(conn)
            self.connected.set()
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        parser = FrameParser()
        while True:
            try:
                data = conn.recv(4096)
            except OSError:
                return
            if not data:
                return
            for dtype, src, dst, payload in parser.feed(data):
                self.received.append((dtype, src, dst, payload))
                if self.answer and dtype == REQUEST and payload:
                    self._reply(conn, payload[0], dst)

    def _reply(self, conn, wanted, dst):
        if wanted == STATE and dst == DRONE:
            reply = frame(STATE, STATE_PAYLOAD, DRONE, BASE)
        elif wanted == INFORMATION:
            model = DRONE_MODEL if dst == DRONE else CONTROLLER_MODEL
            reply = frame(INFORMATION, information_payload(model), dst, BASE)
        else:
            return
        try:
            conn.sendall(reply)
        except OSError:
            pass

    def push(self, data):
        """send raw bytes to the newest client."""
        self.clients[-1].sendall(data)

    def drop_clients(self):
        for c in self.clients:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            c.close()

    def commands(self):
        return [(p[0], p[1]) for d, s, t, p in self.received if d == COMMAND and len(p) == 2]

    def close(self):
        self._stop = True
        self._listener.close()
        self.drop_clients()


class FakeControlServer(object):
    """the control port: answers stats, ok:false for anything unknown."""

    def __init__(self):
        self.calls = []
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen(4)
        self.port = self._listener.getsockname()[1]
        threading.Thread(target=self._accept_loop, daemon=True).start()

    def _accept_loop(self):
        while True:
            try:
                conn, _ = self._listener.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        reader = conn.makefile("rb")
        for line in reader:
            msg = json.loads(line)
            self.calls.append(msg)
            if msg.get("cmd") == "stats":
                reply = {"ok": True, "tick": 1234, "drones": 1}
            else:
                reply = {"ok": False, "error": "unknown command"}
            try:
                conn.sendall((json.dumps(reply) + "\n").encode())
            except OSError:
                return

    def close(self):
        self._listener.close()


def write_discovery(path, drone_ports, control_port, capture=True):
    data = {"event": "ready", "version": "fake", "pid": 1,
            "drones": [{"id": i + 1, "port": p} for i, p in enumerate(drone_ports)],
            "control_port": control_port, "realism": "ideal", "capture": capture}
    with open(str(path), "w", encoding="utf-8") as f:
        json.dump(data, f)
    return data
