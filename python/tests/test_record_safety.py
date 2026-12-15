"""codrone_sim.record.safety: limit checks, the Space key watcher and the Ctrl+C handler."""

import io
import os
import signal
import sys
import threading
import time

import pytest

from codrone_sim.record import safety
from codrone_sim.record.link import Sample

READY, TAKEOFF, FLIGHT, LANDING = 0x10, 0x12, 0x13, 0x14


def state(t, flight=FLIGHT, battery=80):
    return Sample("State", t, t - 0.007, [0x12, flight, 0x11, 0x02, 0x02, 2, 0x01, battery])


def position(t, x=0.0, y=0.0, z=0.75):
    return Sample("Position", t, t - 0.007, [x, y, z])


def rng(t, front=9999, bottom=750):
    return Sample("Range", t, t - 0.007, [0, front, 0, 0, 0, bottom])


def watch(**kw):
    w = safety.LimitWatch(safety.Limits.for_area([3.0, 3.0], **kw))
    w.feed(state(0.0))
    return w


def test_limits_from_the_routine_area():
    lim = safety.Limits.for_area([3.0, 3.0])
    assert lim.half_x == pytest.approx(1.2) and lim.half_y == pytest.approx(1.2)
    assert lim.height_m == 2.0 and lim.front_mm == 200 and lim.battery_floor == 35
    assert safety.Limits.for_area([4.0, 3.0]).half_x == pytest.approx(1.7)


def test_a_normal_hover_trips_nothing():
    w = watch()
    for i in range(50):
        t = i * 0.05
        assert w.feed(position(t, 0.1, -0.1, 0.8)) is None
        assert w.feed(rng(t)) is None
        assert w.feed(state(t, battery=60)) is None


@pytest.mark.parametrize("pos,why", [((0.0, 0.0, 2.05), "height"), ((1.25, 0.0, 0.8), "boundary"),
                                     ((0.0, -1.21, 0.8), "boundary"), ((-1.3, 0.0, 0.8), "boundary")])
def test_height_and_boundary_trip_a_limit(pos, why):
    w = watch()
    trip = w.feed(position(1.0, *pos))
    assert trip is not None and trip[0] == "limit" and why in trip[1]


def test_front_range_trips_only_while_flying_clear_of_the_floor():
    w = watch()
    # landed or taking off: the floor reads 10-25 cm ahead (hardware notes), not an obstacle
    w.feed(state(0.1, flight=TAKEOFF))
    assert w.feed(rng(0.2, front=150, bottom=200)) is None
    w.feed(state(0.3, flight=FLIGHT))
    assert w.feed(rng(0.4, front=150, bottom=200)) is None      # still low over the floor
    trip = w.feed(rng(0.5, front=150, bottom=700))
    assert trip is not None and trip[0] == "limit" and "front" in trip[1]
    w2 = watch()
    assert w2.feed(rng(0.5, front=0, bottom=700)) is None        # 0 is no reading, not a wall
    assert w2.feed(rng(0.6, front=250, bottom=700)) is None


def test_low_battery_must_hold_for_a_second():
    w = watch()
    assert w.feed(state(1.0, battery=34)) is None
    assert w.feed(state(1.5, battery=36)) is None                # back above: the clock restarts
    assert w.feed(state(2.0, battery=34)) is None
    assert w.feed(state(2.9, battery=34)) is None
    trip = w.feed(state(3.05, battery=33))
    assert trip is not None and trip[0] == "low_battery" and "35" in trip[1]


def test_a_limit_trips_once():
    w = watch()
    assert w.feed(position(1.0, 0, 0, 2.5)) is not None
    assert w.feed(position(1.1, 0, 0, 2.6)) is None


# ---------------------------------------------------------------- the key watcher

class FakeKeys(object):
    """a key source: read_key(timeout) returns the next key or None."""

    def __init__(self):
        self.keys = []
        self.opened = self.closed = 0
        self.lock = threading.Lock()

    def press(self, key):
        with self.lock:
            self.keys.append(key)

    def open(self):
        self.opened += 1
        return True

    def close(self):
        self.closed += 1

    def read_key(self, timeout):
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            with self.lock:
                if self.keys:
                    return self.keys.pop(0)
            time.sleep(0.002)
        return None


def test_space_calls_the_estop_and_other_keys_do_nothing():
    keys = FakeKeys()
    hits = []
    with safety.KeyWatcher(on_space=lambda: hits.append(time.perf_counter()), source=keys) as kw:
        assert kw.active
        keys.press("a")
        keys.press("\n")
        time.sleep(0.05)
        assert hits == []
        pressed = time.perf_counter()
        keys.press(" ")
        deadline = time.perf_counter() + 1
        while not hits and time.perf_counter() < deadline:
            time.sleep(0.002)
        assert len(hits) == 1 and hits[0] - pressed < 0.1
    assert keys.opened == 1 and keys.closed == 1


def test_ctrl_c_read_as_a_key_asks_for_a_landing():
    keys = FakeKeys()
    lands = []
    with safety.KeyWatcher(on_space=lambda: None, on_ctrl_c=lambda: lands.append(1), source=keys):
        keys.press("\x03")
        time.sleep(0.1)
    assert lands == [1]


def test_a_crashing_estop_callback_does_not_stop_the_watcher():
    keys = FakeKeys()
    calls = []

    def boom():
        calls.append(1)
        raise RuntimeError("x")

    with safety.KeyWatcher(on_space=boom, source=keys):
        keys.press(" ")
        time.sleep(0.05)
        keys.press(" ")
        time.sleep(0.05)
    assert calls == [1, 1]


@pytest.mark.skipif(sys.platform == "win32", reason="termios")
def test_the_terminal_goes_to_cbreak_and_comes_back(tmp_path):
    import pty
    import termios

    master, slave = pty.openpty()
    try:
        before = termios.tcgetattr(slave)
        hits = []
        source = safety.TerminalKeys(fd=slave)
        with safety.KeyWatcher(on_space=lambda: hits.append(1), source=source) as kw:
            assert kw.active
            during = termios.tcgetattr(slave)
            assert not during[3] & termios.ICANON and not during[3] & termios.ECHO
            assert during[3] & termios.ISIG          # Ctrl+C still raises SIGINT
            os.write(master, b" ")
            deadline = time.perf_counter() + 1
            while not hits and time.perf_counter() < deadline:
                time.sleep(0.005)
        assert hits == [1]
        assert termios.tcgetattr(slave) == before
    finally:
        os.close(master)
        os.close(slave)


def test_no_terminal_means_no_watcher():
    # StringIO, not os.devnull: on windows NUL is a character device and can claim to be a tty
    source = safety.TerminalKeys(fd=None, stream=io.StringIO())
    with safety.KeyWatcher(on_space=lambda: None, source=source) as kw:
        assert not kw.active


# ---------------------------------------------------------------- Ctrl+C

@pytest.mark.skipif(sys.platform == "win32", reason="os.kill(SIGINT) ends the process on windows")
def test_ctrl_c_handler_asks_once_then_explains(capsys):
    if threading.current_thread() is not threading.main_thread():
        pytest.skip("signals need the main thread")
    asked = []
    before = signal.getsignal(signal.SIGINT)
    with safety.CtrlC(lambda: asked.append(1)) as cc:
        os.kill(os.getpid(), signal.SIGINT)
        time.sleep(0.05)
        os.kill(os.getpid(), signal.SIGINT)
        time.sleep(0.05)
        assert cc.presses == 2
    assert asked == [1]
    err = capsys.readouterr().err
    assert "landing" in err.lower() and "space" in err.lower()
    assert signal.getsignal(signal.SIGINT) is before
