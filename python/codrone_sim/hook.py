"""the pyserial hook that points codrone_edu at the simulator.

in sim mode the library has to see the simulator and nothing else:

    serial.tools.list_ports.comports()  ->  SIM-DRONE-1, SIM-DRONE-2   (real ports hidden)
    serial.Serial(port="SIM-DRONE-1")   ->  SimSerial, a tcp socket to 127.0.0.1:<drone port>
    serial.Serial(port="/dev/ttyACM0")  ->  refused, with a message on stderr

codrone_edu.drone does `from serial.tools.list_ports import comports` when it is
imported, so install() patches pyserial *and* any codrone_edu module that
already holds the old comports. serial.Serial is looked up at call time, so
patching the module attribute is enough there.

the socket carries exactly the bytes the controller's usb port would, so
SimSerial only pipes bytes. it follows pyserial's semantics (blocking read,
read timeouts, PortNotOpenError after close, SerialException when the other
end goes away, the same way an unplugged controller behaves).
"""

import select
import socket
import sys
import threading

import serial
import serial.tools.list_ports as list_ports
from serial.serialutil import (
    PortNotOpenError,
    SerialBase,
    SerialException,
    SerialTimeoutException,
    Timeout,
    to_bytes,
)
from serial.tools.list_ports_common import ListPortInfo

HOST = "127.0.0.1"
PORT_PREFIX = "SIM-DRONE-"
VID = 1155  # 0x0483, what codrone_edu looks for
PID = 0x5740
CONNECT_TIMEOUT_S = 3.0
BANNER = "[codrone-sim] Flying the SIMULATOR (drone {drone})"

# names of the platform list_ports modules that also export comports
_PLATFORM_LIST_PORTS = ("serial.tools.list_ports_posix", "serial.tools.list_ports_windows",
                        "serial.tools.list_ports_linux", "serial.tools.list_ports_osx")

_state = None
_lock = threading.Lock()


class _HookState(object):
    """everything install() changed, so uninstall() can put it back."""

    def __init__(self, drones, only, blocked_reason):
        self.drones = dict(drones)          # drone id -> tcp port
        self.only = only
        self.blocked_reason = blocked_reason  # set in strict mode with no simulator
        self.originals = []                 # (object, attribute name, old value)
        self.open_errors = []               # messages for failed opens, `run` reads them
        self.opened = []                    # drone ids opened so far

    def visible(self):
        if self.blocked_reason is not None:
            return []
        ids = sorted(self.drones)
        if self.only is not None:
            ids = [i for i in ids if i == self.only]
        return ids


def port_name(drone):
    return "{}{}".format(PORT_PREFIX, drone)


def parse_port_name(name):
    """'SIM-DRONE-2' -> 2, anything else -> None."""
    if not isinstance(name, str) or not name.upper().startswith(PORT_PREFIX):
        return None
    tail = name[len(PORT_PREFIX):]
    return int(tail) if tail.isdigit() else None


def _say(message, err=False):
    stream = sys.stderr if err else sys.stdout
    try:
        stream.write(message + "\n")
        stream.flush()
    except (OSError, ValueError):
        pass  # a closed stdout must never break the script


# ---------------------------------------------------------------- port listing

def _port_info(drone):
    info = ListPortInfo(port_name(drone), skip_link_detection=True)
    info.vid = VID
    info.pid = PID
    info.serial_number = "SIM{}".format(drone)
    info.location = "codrone-sim"
    info.manufacturer = "codrone-sim"
    info.product = "CoDrone EDU simulator drone {}".format(drone)
    info.description = info.product
    info.hwid = info.usb_info()
    return info


def comports(include_links=False):
    """the patched comports(): only the simulated drones, never real hardware."""
    state = _state
    if state is None:
        return []
    return [_port_info(d) for d in state.visible()]


# ---------------------------------------------------------------- the serial object

def _resolve(port):
    """which drone a port name means, or raise with a clear message."""
    state = _state
    drone = parse_port_name(port)
    if state is None:
        raise SerialException("codrone-sim hook is not installed")
    if state.blocked_reason is not None:
        message = "[codrone-sim] Refusing to open {}: {}".format(port, state.blocked_reason)
    elif drone is None:
        message = ("[codrone-sim] Refusing to open {}: in simulator mode only {} can be "
                   "opened, so the real controller is never used.".format(
                       port, ", ".join(port_name(d) for d in state.visible()) or "no port"))
    elif drone not in state.visible():
        message = "[codrone-sim] Refusing to open {}: drone {} is not available in this run.".format(
            port, drone)
    else:
        return drone
    state.open_errors.append(message)
    _say(message, err=True)
    raise SerialException(message)


class SimSerial(SerialBase):
    """a pyserial-compatible port backed by a tcp socket to the simulator."""

    def __init__(self, *args, **kwargs):
        self._sock = None
        self._rx = bytearray()
        self._rx_lock = threading.Lock()
        self._wake_r = None
        self._wake_w = None
        self._closing = False
        self._eof = False
        self._cancel = False
        self.drone = None
        SerialBase.__init__(self, *args, **kwargs)

    # -- open / close

    def open(self):
        if self._port is None:
            raise SerialException("Port must be configured before it can be used.")
        if self.is_open:
            raise SerialException("Port is already open.")
        drone = _resolve(self._port)
        sock = self._connect(drone)
        sock.setblocking(False)
        self._sock = sock
        self._rx = bytearray()
        self._closing = False
        self._eof = False
        self._cancel = False
        if self._wake_r is None:
            self._wake_r, self._wake_w = socket.socketpair()
            self._wake_r.setblocking(False)
        self._drain_wake()  # a wake byte left over from an earlier close
        self.drone = drone
        self.is_open = True
        _state.opened.append(drone)
        _say(BANNER.format(drone=drone))

    def _connect(self, drone):
        tcp_port = _state.drones[drone]
        try:
            sock = socket.create_connection((HOST, tcp_port), timeout=CONNECT_TIMEOUT_S)
        except OSError as e:
            message = ("[codrone-sim] Could not reach the simulator's drone {} at {}:{} ({}). "
                       "Is the simulator still running?".format(drone, HOST, tcp_port, e))
            _state.open_errors.append(message)
            _say(message, err=True)
            raise SerialException(message)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return sock

    def close(self):
        if not self.is_open:
            return
        self.is_open = False
        self._closing = True
        self._wake()
        sock, self._sock = self._sock, None
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()

    def _wake(self):
        try:
            self._wake_w.send(b"x")
        except (OSError, AttributeError):
            pass

    def __del__(self):
        try:
            self.close()
            for s in (self._wake_r, self._wake_w):
                if s is not None:
                    s.close()
        except Exception:
            pass

    # -- reading

    @property
    def in_waiting(self):
        self._check_open()
        self._pull_all()
        return len(self._rx)

    def read(self, size=1):
        self._check_open()
        timeout = Timeout(self._timeout)
        while len(self._rx) < size and not (self._closing or self._cancel or self._eof):
            if self._wait(timeout.time_left()):
                self._pull_all()
            elif timeout.expired():
                break
        if self._cancel:
            self._cancel = False
            self._drain_wake()
        with self._rx_lock:
            data = bytes(self._rx[:size])
            del self._rx[:size]
        if not data and size > 0 and self._eof and not self._closing:
            raise SerialException("The simulator closed the connection to drone {}.".format(self.drone))
        return data

    def _wait(self, time_left):
        """wait until the socket (or a close/cancel) is readable. None waits forever."""
        sock = self._sock
        if sock is None:
            return False
        try:
            ready, _, _ = select.select([sock, self._wake_r], [], [], time_left)
        except (OSError, ValueError, TypeError):
            if self._closing:
                return False
            raise SerialException("Lost the connection to the simulator.")
        return bool(ready)

    def _pull(self):
        """one non-blocking recv into the buffer. True if bytes arrived."""
        with self._rx_lock:
            sock = self._sock
            if sock is None:
                return False
            try:
                chunk = sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                return False
            except OSError as e:
                if self._closing:
                    return False
                self._eof = True
                raise SerialException("Lost the connection to the simulator: {}".format(e))
            if not chunk:
                if not self._eof:
                    self._eof = True
                    _say("[codrone-sim] The simulator closed the connection to drone {}.".format(
                        self.drone), err=True)
                return False
            self._rx.extend(chunk)
            return True

    def _pull_all(self):
        while not self._eof and self._pull():
            pass

    def _drain_wake(self):
        try:
            while self._wake_r.recv(64):
                pass
        except (BlockingIOError, InterruptedError, OSError):
            pass

    def reset_input_buffer(self):
        self._check_open()
        self._pull_all()
        with self._rx_lock:
            del self._rx[:]

    def cancel_read(self):
        if self.is_open:
            self._cancel = True
            self._wake()

    # -- writing

    def write(self, data):
        self._check_open()
        view = memoryview(to_bytes(data))
        total = len(view)
        timeout = Timeout(self._write_timeout)
        while len(view):
            try:
                sent = self._sock.send(view)
            except (BlockingIOError, InterruptedError):
                if timeout.expired():
                    raise SerialTimeoutException("Write timeout")
                select.select([], [self._sock], [], timeout.time_left())
                continue
            except OSError as e:
                raise SerialException("Could not send to the simulator: {}".format(e))
            view = view[sent:]
        return total

    def flush(self):
        self._check_open()  # tcp_nodelay already sends every write at once

    def reset_output_buffer(self):
        self._check_open()

    def cancel_write(self):
        pass

    @property
    def out_waiting(self):
        self._check_open()
        return 0

    # -- modem lines and settings, which a socket doesn't have

    @property
    def cts(self):
        self._check_open()
        return True

    @property
    def dsr(self):
        self._check_open()
        return True

    @property
    def ri(self):
        self._check_open()
        return False

    @property
    def cd(self):
        self._check_open()
        return True

    def _reconfigure_port(self, *args, **kwargs):
        pass

    def _update_rts_state(self):
        pass

    def _update_dtr_state(self):
        pass

    def _update_break_state(self):
        pass

    def _check_open(self):
        if not self.is_open:
            raise PortNotOpenError()


def serial_for_url(url, *args, **kwargs):
    """patched serial.serial_for_url: sim ports only."""
    do_open = not kwargs.pop("do_not_open", False)
    port = SimSerial(None, *args, **kwargs)
    port.port = url
    if do_open:
        port.open()
    return port


# ---------------------------------------------------------------- install / uninstall

def _patch(state, owner, name, value):
    if not hasattr(owner, name):
        return
    state.originals.append((owner, name, getattr(owner, name)))
    setattr(owner, name, value)


def _patch_everything(state):
    original_comports = list_ports.comports
    _patch(state, list_ports, "comports", comports)
    for module_name in _PLATFORM_LIST_PORTS:
        module = sys.modules.get(module_name)
        if module is not None:
            _patch(state, module, "comports", comports)
    _patch(state, serial, "Serial", SimSerial)
    _patch(state, serial, "serial_for_url", serial_for_url)
    # codrone_edu modules imported before us hold their own comports name
    for module_name, module in list(sys.modules.items()):
        if module is None or not module_name.startswith("codrone_edu"):
            continue
        current = getattr(module, "comports", None)
        if current is not None and current is not comports:
            _patch(state, module, "comports", comports)
    return original_comports


def install(drones, only=None):
    """switch this process to simulator mode.

    drones: iterable of (drone id, tcp port) pairs, as listed in the discovery file.
    only:   a drone id, so comports() lists just that drone and a plain pair() picks it.
    """
    global _state
    drones = [(int(d), int(p)) for d, p in drones]
    if not drones:
        raise ValueError("the simulator reported no drones")
    if only is not None and only not in dict(drones):
        raise ValueError("drone {} is not running in the simulator (running: {})".format(
            only, ", ".join(str(d) for d, _ in drones)))
    with _lock:
        if _state is not None:
            _restore(_state)
        state = _HookState(drones, only, None)
        _patch_everything(state)
        _state = state
    return state


def install_blocker(reason):
    """strict mode with no simulator: list no ports and refuse every open."""
    global _state
    with _lock:
        if _state is not None:
            _restore(_state)
        state = _HookState([], None, reason)
        _patch_everything(state)
        _state = state
    return state


def _restore(state):
    for owner, name, value in reversed(state.originals):
        setattr(owner, name, value)
    state.originals = []


def uninstall():
    """undo install(). only tests need this; a real run keeps the hook until exit."""
    global _state
    with _lock:
        if _state is not None:
            _restore(_state)
        _state = None


def is_installed():
    return _state is not None


def current():
    """the active hook state, or None."""
    return _state
