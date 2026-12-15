"""the recorder's safety layer: flight limits, the Space key and Ctrl+C.

    LimitWatch  fed every telemetry reply; says when to stop and land:
                height and boundary on the drone's own Position, front range while
                flying clear of the floor, battery under the owner's floor for 1 s
    KeyWatcher  reads single keys without Enter (termios cbreak on posix, msvcrt on
                windows) on a background thread; Space -> e-stop. the terminal is
                restored on exit, also when the flight ends with an exception
    CtrlC       a SIGINT handler that asks for a landing instead of raising
                KeyboardInterrupt in the middle of a send; the old handler comes back
                on exit

what happens on a trip (centre, land, e-stop if the land fails) is the flight runner's
job (flight.py); this module only decides and reports.
"""

import os
import signal
import sys
import threading
import time

HEIGHT_LIMIT_M = 2.0       # contract section 7: height limit 2.0 m (routine keeps 0.4-2.0 m)
BOUNDARY_MARGIN_M = 0.3    # contract section 7: boundary = routine area half-width minus 0.3 m
FRONT_LIMIT_MM = 200       # contract section 7: front range under 20 cm while airborne
# the front sensor sees the floor 10-25 cm ahead when the drone is low (hardware notes), so the
# front limit only counts with the bottom range above this (codrone-tui's watchdog used 30 cm)
FRONT_MIN_BOTTOM_MM = 300
LOW_BATTERY_PCT = 35       # the owner's floor (contract section 5, the battery phase lands at 35 %)
LOW_BATTERY_HOLD_S = 1.0   # in-flight % dips under load; land after a full second below the floor

FLIGHT_STATE = 0x13
READ_POLL_S = 0.05         # how often the key thread checks for a key and for the stop flag


class Limits(object):

    def __init__(self, half_x, half_y, height_m=HEIGHT_LIMIT_M, front_mm=FRONT_LIMIT_MM,
                 front_min_bottom_mm=FRONT_MIN_BOTTOM_MM, battery_floor=LOW_BATTERY_PCT,
                 battery_hold_s=LOW_BATTERY_HOLD_S):
        self.half_x = half_x
        self.half_y = half_y
        self.height_m = height_m
        self.front_mm = front_mm
        self.front_min_bottom_mm = front_min_bottom_mm
        self.battery_floor = battery_floor
        self.battery_hold_s = battery_hold_s

    @classmethod
    def for_area(cls, area_m, **kw):
        """limits for a routine area (x, y in m) with the takeoff mark at its centre."""
        return cls(area_m[0] / 2.0 - BOUNDARY_MARGIN_M, area_m[1] / 2.0 - BOUNDARY_MARGIN_M, **kw)

    def describe(self):
        return ("height {:.1f} m, boundary +-{:.2f} m x +-{:.2f} m from the takeoff mark, front range "
                "{} cm, battery {} %".format(self.height_m, self.half_x, self.half_y, self.front_mm // 10,
                                             self.battery_floor))


class LimitWatch(object):
    """feed() every telemetry sample; it returns (event kind, detail) once when a limit trips."""

    def __init__(self, limits):
        self.limits = limits
        self.flight_state = None
        self.tripped = None
        self._low_since = None

    def feed(self, sample):
        trip = self._check(sample)
        if trip is None or self.tripped is not None:
            return None
        self.tripped = trip
        return trip

    def _check(self, s):
        lim = self.limits
        if s.kind == "State":
            self.flight_state = s.get("mode_flight")
            battery = s.get("battery")
            if battery < lim.battery_floor:
                if self._low_since is None:
                    self._low_since = s.t
                elif s.t - self._low_since >= lim.battery_hold_s:
                    return ("low_battery", "battery {} % below the {} % floor for {:.1f} s".format(
                        battery, lim.battery_floor, s.t - self._low_since))
            else:
                self._low_since = None
        elif s.kind == "Position":
            x, y, z = s.values
            if z > lim.height_m:
                return ("limit", "height {:.2f} m above the {:.1f} m limit".format(z, lim.height_m))
            if abs(x) > lim.half_x or abs(y) > lim.half_y:
                return ("limit", "boundary: x {:+.2f} m, y {:+.2f} m from the takeoff mark (limit +-{:.2f} "
                                 "m, +-{:.2f} m)".format(x, y, lim.half_x, lim.half_y))
        elif s.kind == "Range":
            front, bottom = s.get("front"), s.get("bottom")
            if (self.flight_state == FLIGHT_STATE and 0 < front < lim.front_mm
                    and bottom > lim.front_min_bottom_mm):
                return ("limit", "front range {} cm, under the {} cm limit".format(
                    front / 10.0, lim.front_mm // 10))
        return None


# ---------------------------------------------------------------- keys

class TerminalKeys(object):
    """single keys from a terminal: termios cbreak on posix, msvcrt on windows."""

    def __init__(self, fd=None, stream=None):
        self.stream = stream if stream is not None else sys.stdin
        self.fd = fd
        self._saved = None
        self._windows = sys.platform == "win32"

    def open(self):
        if self._windows:
            try:
                import msvcrt  # noqa: F401
                return self.stream.isatty()
            except (ImportError, AttributeError, ValueError):
                return False
        try:
            import termios
            import tty
            fd = self.fd if self.fd is not None else self.stream.fileno()
            if not os.isatty(fd):
                return False
            self.fd = fd
            self._saved = termios.tcgetattr(fd)
            tty.setcbreak(fd)  # no echo, no line buffering, signals (Ctrl+C) still work
            return True
        except (ImportError, AttributeError, ValueError, OSError):
            self._saved = None
            return False

    def close(self):
        if self._saved is not None:
            import termios
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self._saved)
            except (OSError, ValueError):
                pass
            self._saved = None

    def read_key(self, timeout):
        if self._windows:
            import msvcrt
            deadline = time.perf_counter() + timeout
            while time.perf_counter() < deadline:
                if msvcrt.kbhit():
                    return msvcrt.getwch()
                time.sleep(0.01)
            return None
        import select
        ready, _, _ = select.select([self.fd], [], [], timeout)
        if not ready:
            return None
        data = os.read(self.fd, 1)
        return data.decode("latin-1") if data else None


class KeyWatcher(object):
    """Space -> on_space(), read on a background thread. a no-op without a terminal."""

    def __init__(self, on_space, on_ctrl_c=None, source=None):
        self.on_space = on_space
        self.on_ctrl_c = on_ctrl_c
        self.source = source if source is not None else TerminalKeys()
        self.active = False
        self._stop = threading.Event()
        self._thread = None

    def __enter__(self):
        self.active = bool(self.source.open())
        if self.active:
            self._thread = threading.Thread(target=self._run, name="recorder-keys", daemon=True)
            self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self.active:
            self.source.close()
        return False

    def _run(self):
        while not self._stop.is_set():
            try:
                key = self.source.read_key(READ_POLL_S)
            except (OSError, ValueError):
                return
            if key == " ":
                _call(self.on_space)
            elif key == "\x03" and self.on_ctrl_c is not None:
                _call(self.on_ctrl_c)


def _call(fn):
    try:
        fn()
    except Exception:  # noqa: BLE001 - the watcher must keep watching
        pass


class CtrlC(object):
    """while active, Ctrl+C calls on_first() once (land) and then only explains."""

    FIRST = "\n[record] Ctrl+C: landing now. Space = emergency stop.\n"
    AGAIN = "\n[record] Already landing. Press Space for an emergency stop.\n"

    def __init__(self, on_first, out=None):
        self.on_first = on_first
        self.out = out
        self.presses = 0
        self._old = None
        self._installed = False

    def _handler(self, signum, frame):
        self.presses += 1
        out = self.out or sys.stderr
        try:
            out.write(self.FIRST if self.presses == 1 else self.AGAIN)
            out.flush()
        except (OSError, ValueError):
            pass
        if self.presses == 1:
            _call(self.on_first)

    def __enter__(self):
        if threading.current_thread() is threading.main_thread():
            self._old = signal.getsignal(signal.SIGINT)
            signal.signal(signal.SIGINT, self._handler)
            self._installed = True
        return self

    def __exit__(self, *exc):
        if self._installed:
            signal.signal(signal.SIGINT, self._old)
            self._installed = False
        return False
