"""the recorder's hold on the codrone_edu Drone: paced, logged sends and logged replies.

install() swaps two attributes on the library's Drone instance and nothing else:

    drone.transfer  -> every packet the library builds goes through _transfer():
                       allowlist / e-stop latch check, the 6 ms gap, the write, a
                       commands.csv row. one lock, so threads can't interleave.
    drone._handler  -> every frame the library's receive thread parses goes through
                       _handler(): arrival time, a <kind>.csv row with the time of the
                       request it answers, then the library's own handler.

the library's own functions (pair, speed_change, sendStop, emergency_stop ...) keep
working unchanged, so the bytes on the wire are the library's.

link pacing (docs/hardware-notes.md, measured on the real drone): a packet sent within
a few ms of the previous one is lost, so every packet waits GAP_S after the last one.
replies come about 6.5 ms after a request or never (about 1 in 8), so the poller asks one
kind at a time and moves on after REPLY_TIMEOUT_S.
"""

import collections
import threading
import time

from codrone_sim.record import wire

GAP_S = 0.006            # measured: 6 ms between packets gets 40/40 through, 2 ms gets 0/40
REPLY_TIMEOUT_S = 0.030  # measured: replies arrive after ~6.5 ms or never; 30 ms covers jitter
STOP_COPIES = 3          # e-stop: Stop is a single packet and packets can be lost, so send it 3 times
POLL_KINDS = ("State", "Position", "Attitude", "Motion", "Range", "Altitude", "RawFlow")  # contract 5

REQUEST = wire.DATA_TYPE_BYTES["Request"]
CONTROL = wire.DATA_TYPE_BYTES["Control"]
COMMAND = wire.DATA_TYPE_BYTES["Command"]
INFORMATION = wire.DATA_TYPE_BYTES["Information"]
DRONE = 0x10
CONTROLLER = 0x20

# (command type, to) -> options the no-motion allowlist lets through
_SAFE_COMMANDS = {
    (wire.CMD_STOP, DRONE): (0,),
    (0x02, DRONE): (0x11,),            # ModeControlFlight Position (pair)
    (0x03, DRONE): (0x02,),            # Headless Normal (pair)
    (0x04, DRONE): (1, 2, 3),          # ControlSpeed (pair, speed_change)
    (wire.CMD_MODE_CONTROLLER, CONTROLLER): (0x10, 0x80),  # remote control / link mode
}


class EStopped(Exception):
    """the e-stop latch refused a packet: after an e-stop only Stop, requests and centred sticks go out."""


class UnsafePacket(Exception):
    """the allowlist of a no-motion command (check, capture) refused a packet."""


def no_motion_allowed(dtype, to, payload):
    """packets that can't make the drone move: requests, centred sticks, the settings pair()
    sends, Stop, and the controller's mode switch."""
    payload = bytes(payload)
    if dtype == REQUEST:
        return len(payload) == 1
    if dtype == CONTROL:
        return payload == bytes(4)
    if dtype == COMMAND and len(payload) == 2:
        return payload[1] in _SAFE_COMMANDS.get((payload[0], to), ())
    return False


def _allowed_after_estop(dtype, to, payload):
    """after an e-stop: Stop, requests, centred sticks, and giving the controller back (remote
    control mode), so a pilot-mode LINK switch doesn't leave the person's controller dead."""
    payload = bytes(payload)
    if dtype == COMMAND and to == CONTROLLER and payload == bytes([wire.CMD_MODE_CONTROLLER, 0x10]):
        return True
    return dtype == REQUEST or wire.is_zero_control(dtype, payload) or wire.is_stop(dtype, payload)


class Sample(collections.namedtuple("Sample", "kind t t_ask values")):
    """one decoded telemetry reply: session times and the raw wire values."""

    def get(self, field):
        return self.values[wire.COLUMNS[self.kind].index(field)]

    def as_dict(self):
        return dict(zip(wire.COLUMNS[self.kind], self.values))


class RecorderLink(object):

    def __init__(self, drone, writer, gap_s=GAP_S, reply_timeout_s=REPLY_TIMEOUT_S):
        self.drone = drone
        self.writer = writer
        self.clock = writer.now
        self.gap_s = gap_s
        self.reply_timeout_s = reply_timeout_s
        self.allowlist = None          # callable(dtype, to, payload) -> bool, None = anything
        self.info = {}                 # "Drone" / "Controller" -> Information
        self.library_errors = 0
        self.sent_count = 0
        self.estops = 0
        self._tx = threading.RLock()
        self._last_send = None
        self._last_sent_t = None
        self._estopped = False
        self.estop_reason = None
        self._estop_lock = threading.RLock()
        self._estop_done = threading.Event()
        self._estop_done.set()
        self._cond = threading.Condition()
        self._latest = {}
        self._asks = {}                # requested type byte -> time of the newest unanswered request
        self._listeners = []
        self._estop_listeners = []
        self._orig_transfer = None
        self._orig_handler = None
        self._poller = None
        self._poll_stop = threading.Event()

    # ---------------------------------------------------------------- install

    def install(self):
        self._orig_transfer = self.drone.transfer
        self._orig_handler = self.drone._handler
        self.drone.transfer = self._transfer
        self.drone._handler = self._handler
        return self

    def uninstall(self):
        self.stop_poller()
        if self._orig_transfer is not None:
            self.drone.transfer = self._orig_transfer
            self.drone._handler = self._orig_handler

    def add_listener(self, fn):
        """fn(sample) runs on the receive thread after each telemetry reply. keep it short."""
        self._listeners.append(fn)

    def add_estop_listener(self, fn):
        self._estop_listeners.append(fn)

    def remove_listener(self, fn):
        if fn in self._listeners:
            self._listeners.remove(fn)

    def remove_estop_listener(self, fn):
        if fn in self._estop_listeners:
            self._estop_listeners.remove(fn)

    @property
    def estopped(self):
        return self._estopped

    @property
    def last_sent_t(self):
        """session time of the newest packet sent."""
        return self._last_send

    @property
    def tx_lock(self):
        """the transmit lock (re-entrant): hold it to send and read last_sent_t as one step."""
        return self._tx

    # ---------------------------------------------------------------- sending

    def _check(self, dtype, to, payload):
        if self._estopped and not _allowed_after_estop(dtype, to, payload):
            raise EStopped("emergency stop: refused {}".format(wire.summary(dtype, payload)))
        if self.allowlist is not None and not self.allowlist(dtype, to, payload):
            raise UnsafePacket("refused {} to {}: this command may not move the drone".format(
                wire.summary(dtype, payload), wire.DEVICE_TYPES.get(to, to)))

    def _transfer(self, header, data):
        dtype = header.dataType.value
        to = header.to_.value
        payload = bytes(data.toArray()) if hasattr(data, "toArray") else bytes(data)
        with self._tx:
            self._check(dtype, to, payload)
            if self._last_send is not None:
                _wait_until(self._last_send + self.gap_s, self.clock)
            self._check(dtype, to, payload)  # an e-stop may have latched during the gap
            t = self.clock()
            result = self._orig_transfer(header, payload)
            if result is None:
                return None  # port not open: nothing went out
            self._last_send = t
            self._last_sent_t = t
            self.sent_count += 1
            if dtype == REQUEST and len(payload) == 1:
                with self._cond:
                    self._asks[payload[0]] = t
            self.writer.command(t, dtype, to, payload)
            return result

    def request(self, kind, to="Drone"):
        """send one Request; returns its session time (None if the port is closed)."""
        from codrone_edu.protocol import DataType, DeviceType

        with self._tx:
            self._last_sent_t = None
            self.drone.sendRequest(DeviceType[to], DataType[kind])
            return self._last_sent_t

    def ask(self, kind, timeout=None, to="Drone"):
        """request one kind and wait for a reply that arrived after the request."""
        t = self.request(kind, to=to)
        if t is None:
            return None
        return self.wait_for(kind, t, self.reply_timeout_s if timeout is None else timeout)

    def read_information(self, timeout=0.2):
        """ask the drone and the controller for Information (firmware, model number)."""
        for to in ("Drone", "Controller"):
            t = self.request("Information", to=to)
            deadline = time.perf_counter() + timeout
            while t is not None and time.perf_counter() < deadline:
                info = self.info.get(to)
                if info is not None and info["t"] > t:
                    break
                time.sleep(0.005)
        return self.info

    def controller_mode(self, option):
        """ModeController to the controller: 0x80 link, 0x10 remote control."""
        from codrone_edu.protocol import Command, CommandType, DataType, DeviceType, Header

        header = Header()
        header.dataType = DataType.Command
        header.length = Command.getSize()
        header.from_ = DeviceType.Base
        header.to_ = DeviceType.Controller
        data = Command()
        data.commandType = CommandType.ModeController
        data.option = option
        return self.drone.transfer(header, data)

    # ---------------------------------------------------------------- e-stop

    def estop(self, why):
        """latch, then Stop x3 and the library's emergency_stop(), then tell the flight code.
        safe from any thread; the latch already refuses every other packet while the Stops go out."""
        t = self.clock()
        with self._estop_lock:
            first = not self._estopped
            if first:
                self.estop_reason = why
            self._estopped = True
            self.estops += 1
            self._estop_done.clear()
        try:
            for _ in range(STOP_COPIES):
                self.drone.sendStop()
            self.drone.emergency_stop()  # the library's own: reset_move_values() then Stop
        finally:
            self._estop_done.set()
            try:
                self.writer.event(t, "estop", why)
            except Exception:  # noqa: BLE001
                pass
            if first:
                for fn in list(self._estop_listeners):
                    try:
                        fn(why)
                    except Exception:  # noqa: BLE001 - a listener must not undo the stop
                        pass

    def wait_estop_done(self, timeout=2.0):
        """wait until an e-stop in progress on another thread has sent its packets."""
        return self._estop_done.wait(timeout)

    # ---------------------------------------------------------------- receiving

    def _handler(self, header, data):
        t = self.clock()
        try:
            dtype = header.dataType.value
            src = header.from_.value
        except AttributeError:
            dtype, src = None, None
        payload = bytes(data)
        result = None
        try:
            result = self._orig_handler(header, data)
        except Exception as e:  # noqa: BLE001 - an unparseable reply would end the receive thread
            self.library_errors += 1
            try:
                self.drone._receiver.checked()
            except Exception:  # noqa: BLE001
                pass
            if self.library_errors <= 5:
                try:
                    self.writer.event(t, "warning", "the library could not parse a {} reply: {}".format(
                        wire.DATA_TYPES.get(dtype, dtype), e))
                except Exception:  # noqa: BLE001
                    pass
        if dtype is not None:
            self._record(t, dtype, src, payload)
        return result

    def _record(self, t, dtype, src, payload):
        decoded = wire.decode(dtype, payload)
        if decoded is None:
            if dtype == INFORMATION:
                info = wire.decode_information(payload)
                if info is not None:
                    info["t"] = t
                    with self._cond:
                        self._asks.pop(dtype, None)
                        self.info[info["device"]] = info
                        self._cond.notify_all()
            return
        kind, values = decoded
        with self._cond:
            t_ask = self._asks.pop(dtype, None)
            sample = Sample(kind, t, t_ask, values)
            self._latest[kind] = sample
            self._cond.notify_all()
        self.writer.telemetry(kind, t, t_ask, values)
        for fn in self._listeners:
            try:
                fn(sample)
            except Exception:  # noqa: BLE001 - a listener bug must not stop the logging
                pass

    def latest(self, kind):
        with self._cond:
            return self._latest.get(kind)

    def wait_for(self, kind, after_t, timeout):
        """the first `kind` reply that arrived after after_t, waiting up to timeout s."""
        deadline = time.perf_counter() + timeout
        with self._cond:
            while True:
                s = self._latest.get(kind)
                if s is not None and s.t > after_t:
                    return s
                left = deadline - time.perf_counter()
                if left <= 0:
                    return None
                self._cond.wait(left)

    # ---------------------------------------------------------------- the poller

    def start_poller(self, kinds=POLL_KINDS, to="Drone"):
        self.stop_poller()
        self._poll_stop = threading.Event()
        self._poller = threading.Thread(target=self._poll, args=(tuple(kinds), to, self._poll_stop),
                                        name="recorder-poller", daemon=True)
        self._poller.start()

    def stop_poller(self):
        poller, self._poller = self._poller, None
        if poller is not None:
            self._poll_stop.set()
            poller.join(timeout=1.0)

    def _poll(self, kinds, to, stop):
        while not stop.is_set():
            for kind in kinds:
                if stop.is_set():
                    return
                try:
                    t = self.request(kind, to=to)
                except Exception:  # noqa: BLE001 - port gone: stop polling, the flight code reports it
                    return
                if t is None:
                    return
                self.wait_for(kind, t, self.reply_timeout_s)


def _wait_until(deadline, clock):
    while True:
        left = deadline - clock()
        if left <= 0:
            return
        time.sleep(left)
