"""harness for the protocol conformance suite.

each test gets its own codrone-sim-headless process (fresh ports, fixed seed),
writes its scenario as a real user script and runs it through
`python -m codrone_sim run --port ...` in a subprocess, so the real hook, the
real codrone_edu library and real time are all in play:

    pytest ──spawns──> codrone-sim-headless  (ready line: ports)
       │                  ▲ drone port (CoDrone frames)   ▲ control port (json)
       │                  │                                │
       └──spawns──> python -m codrone_sim run script.py    │
       └──────────── monitor thread: snapshot every 50 ms ─┘

the script reports results as `@@CDE {json}` lines. `checkpoint(name)` in a
script pauses it until the test has done something on the control port
(add a wall, press a button, read the screen).
"""

import json
import os
import queue
import subprocess
import sys
import textwrap
import threading
import time
import zlib
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "python"))  # codrone_sim, when it isn't installed

from codrone_sim.control import ControlClient  # noqa: E402

READY_TIMEOUT_S = 20
SNAPSHOT_PERIOD_S = 0.05
EVENT_PREFIX = "@@CDE "
BANNER = "[codrone-sim] Flying the SIMULATOR (drone {})"


# ---------------------------------------------------------------- the binary

def binary_name():
    return "codrone-sim-headless" + (".exe" if sys.platform == "win32" else "")


def find_binary():
    """CODRONE_SIM_HEADLESS, else target/release, else target/debug. None if missing."""
    explicit = os.environ.get("CODRONE_SIM_HEADLESS")
    if explicit:
        return Path(explicit) if Path(explicit).is_file() else None
    for profile in ("release", "debug"):
        candidate = REPO / "target" / profile / binary_name()
        if candidate.is_file():
            return candidate
    return None


def missing_binary_message():
    explicit = os.environ.get("CODRONE_SIM_HEADLESS")
    where = "CODRONE_SIM_HEADLESS={} does not exist".format(explicit) if explicit else \
        "no {} in target/release or target/debug".format(binary_name())
    return ("CONFORMANCE SUITE NOT RUN: {}. Build it with "
            "`cargo build --release -p device-emulator --bin codrone-sim-headless`.".format(where))


def seed_for(nodeid):
    return zlib.crc32(nodeid.encode("utf-8")) % 1000000 + 1


# ---------------------------------------------------------------- one simulator process

class Sim(object):
    """a running codrone-sim-headless with its control connection."""

    def __init__(self, binary, log_path, drones=1, realism="ideal", seed=1, edition=None):
        self.binary = binary
        self.log_path = Path(log_path)
        self.drones = drones
        self.realism = realism
        self.seed = seed
        self.edition = edition
        self.proc = None
        self.ready = None
        self.control = None

    def command(self):
        cmd = [str(self.binary), "--no-discovery", "--port-base", "0", "--control-port", "0",
               "--seed", str(self.seed), "--drones", str(self.drones), "--realism", self.realism]
        if self.edition:
            cmd += ["--edition", self.edition]
        return cmd

    def start(self):
        self._log = open(str(self.log_path), "wb")
        self.proc = subprocess.Popen(self.command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=self._log)
        line = _read_line(self.proc.stdout, READY_TIMEOUT_S)
        if not line:
            self.stop()
            raise RuntimeError("codrone-sim-headless printed no ready line within {} s. stderr:\n{}".format(
                READY_TIMEOUT_S, self.log_tail()))
        try:
            self.ready = json.loads(line)
        except ValueError:
            self.stop()
            raise RuntimeError("the ready line is not json: {!r}".format(line))
        self.control = ControlClient(self.ready["control_port"], timeout=10)
        return self

    @property
    def ports(self):
        return [d["port"] for d in sorted(self.ready["drones"], key=lambda d: d["id"])]

    def call(self, cmd, **params):
        return self.control.call(cmd, **params)

    def snapshot(self, drone=1):
        return self.call("snapshot", drone=drone)

    def log_tail(self, limit=4000):
        try:
            self._log.flush()
            data = self.log_path.read_bytes()
        except (OSError, AttributeError, ValueError):
            return ""
        return data[-limit:].decode("utf-8", "replace")

    def stop(self):
        if self.proc is None:
            return
        try:
            if self.control is not None:
                try:
                    self.control.call("shutdown")
                except Exception:  # noqa: BLE001 - it may already be gone
                    pass
                self.control.close()
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(5)
        finally:
            self._log.close()
            self.proc = None


def _read_line(stream, timeout):
    """readline with a timeout that also works on windows pipes."""
    box = queue.Queue()
    threading.Thread(target=lambda: box.put(stream.readline()), daemon=True).start()
    try:
        raw = box.get(timeout=timeout)
    except queue.Empty:
        return None
    return raw.decode("utf-8", "replace").strip()


# ---------------------------------------------------------------- snapshot helpers

def flight_state(snap):
    return _name(snap.get("flight_state"))


def movement_state(snap):
    return _name(snap.get("movement_state"))


def _name(value):
    if isinstance(value, dict):
        value = value.get("name", value.get("value"))
    return value if isinstance(value, str) else str(value)


def _vec(value):
    if isinstance(value, dict):
        return [float(value[k]) for k in ("x", "y", "z")]
    return [float(v) for v in value]


def truth_pos(snap):
    """true position (m) as [x, y, z]."""
    if "truth" in snap and isinstance(snap["truth"], dict):
        return _vec(snap["truth"].get("pos", snap["truth"].get("position")))
    return _vec(snap["truth_pos"])


def estimate_pos(snap):
    if "estimate" in snap and isinstance(snap["estimate"], dict):
        return _vec(snap["estimate"].get("pos", snap["estimate"].get("position")))
    return _vec(snap["estimate_pos"])


def yaw_deg(snap):
    """true yaw (deg). the snapshot keeps attitude as [roll, pitch, yaw] under truth."""
    for source in (snap.get("truth"), snap):
        if not isinstance(source, dict):
            continue
        att = source.get("attitude_deg", source.get("attitude"))
        if isinstance(att, dict):
            return float(att.get("yaw"))
        if att is not None:
            return float(att[2])
    raise KeyError("no attitude in the snapshot: {}".format(sorted(snap)))


def is_headless(snap):
    value = snap.get("headless")
    return value if isinstance(value, bool) else "headless" in str(value).lower()


def motor_duties(snap):
    """the four motor commands (0..1) from a snapshot."""
    motors = snap["motors"]
    if isinstance(motors, dict):
        motors = motors.get("duty", motors.get("speed_rad_s"))
    return [float(v) for v in motors]


# ---------------------------------------------------------------- script results

class ScriptResult(object):
    def __init__(self, cmd, returncode, stdout, stderr, events, samples, checkpoint_errors, timed_out):
        self.cmd = cmd
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr
        self.events = events
        self.samples = samples  # [(time.time(), snapshot)]
        self.checkpoint_errors = checkpoint_errors
        self.timed_out = timed_out

    def explain(self):
        return "command: {}\nexit code: {}\n--- stdout ---\n{}\n--- stderr ---\n{}".format(
            " ".join(self.cmd), self.returncode, self.stdout[-6000:], self.stderr[-6000:])

    def all(self, name):
        return [e for e in self.events if e["name"] == name]

    def event(self, name, **match):
        """the last event called `name` (whose fields equal `match`, if given)."""
        found = [e for e in self.all(name) if all(e.get(k) == v for k, v in match.items())]
        assert found, "the script never reported {!r} {}\n{}".format(name, match or "", self.explain())
        return found[-1]

    def checkpoint(self, step):
        """what the handler for checkpoint(step) returned."""
        return self.event("@checkpoint", step=step).get("outcome")

    def called(self):
        names = set()
        for e in self.all("__called__"):
            names.update(e["names"])
        return names

    def window(self, event, before=0.0, after=0.0):
        """snapshots taken while a timed() call ran."""
        start, end = event["start"] - before, event["end"] + after
        return [s for t, s in self.samples if start <= t <= end]

    def states(self, event=None, key=flight_state, before=0.0, after=0.0):
        """the distinct consecutive states seen (optionally inside one call)."""
        snaps = self.window(event, before, after) if event else [s for _, s in self.samples]
        return collapse(key(s) for s in snaps)

    def first_time(self, predicate, start=0.0):
        for t, s in self.samples:
            if t >= start and predicate(s):
                return t
        return None

    def snap_at(self, when):
        """the snapshot closest to a wall-clock time."""
        best = min(self.samples, key=lambda ts: abs(ts[0] - when))
        return best[1]


def collapse(values):
    out = []
    for v in values:
        if not out or out[-1] != v:
            out.append(v)
    return out


def is_subsequence(wanted, seen):
    it = iter(seen)
    return all(any(w == s for s in it) for w in wanted)


# ---------------------------------------------------------------- running scripts

PRELUDE = r'''
# ---- conformance instrumentation (prints results; the scenario starts below) ----
import atexit as _atexit, enum as _enum, json as _json, os as _os, sys as _sys, time as _time
_CALLED = set()
_SYNC = _os.environ.get("CDE_SYNC_DIR", ".")
_STEP = [0]

def _jsonable(v):
    if isinstance(v, _enum.Enum):
        return v.name
    if isinstance(v, (bytes, bytearray)):
        return v.hex()
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if v is None or isinstance(v, (bool, int, float, str)):
        return v
    if hasattr(v, "item"):
        try:
            return v.item()
        except Exception:
            pass
    if hasattr(v, "__dict__"):
        return {k: _jsonable(x) for k, x in vars(v).items() if not k.startswith("_")}
    return repr(v)

def report(name, **data):
    data["name"] = name
    data["t"] = _time.time()
    print("@@CDE " + _json.dumps(_jsonable(data)), flush=True)

def timed(name, fn, *args, **kwargs):
    start = _time.time()
    t0 = _time.perf_counter()
    value = fn(*args, **kwargs)
    dt = _time.perf_counter() - t0
    report(name, dt=dt, start=start, end=_time.time(), value=value)
    return value

def checkpoint(step, timeout=60):
    """pause until the test has acted on the control port."""
    _STEP[0] += 1
    token = "{}-{}".format(_STEP[0], step)
    report("@checkpoint", step=step, token=token)
    path = _os.path.join(_SYNC, token + ".done")
    deadline = _time.time() + timeout
    while not _os.path.exists(path):
        if _time.time() > deadline:
            raise RuntimeError("the test never answered checkpoint " + step)
        _time.sleep(0.005)

def fresh(getter, *args, tries=6):
    """call a get_*_data() until a reply has landed (a lost reply now and then is normal)."""
    value = getter(*args)
    for _ in range(tries):
        if value[0]:
            break
        value = getter(*args)
    return list(value)

_SEEN = {}

def latest(getter, *args, tries=6):
    """a get_*_data() reply that arrived after we asked for it.

    when a reply is lost (about 1 in 8 on the real link, and in realistic mode) the
    library returns its cache. [0] is the arrival time (time.time() - timeStartProgram),
    so anything older than the moment we asked is stale, even if the library itself
    refreshed the cache inside an earlier call like land(). ask again in that case.
    """
    key = getattr(getter, "__name__", repr(getter))
    # track() wraps the drone's methods, so a getter may not be a bound method any more
    owner = getattr(getter, "__self__", None) or globals().get("drone")
    start = getattr(owner, "timeStartProgram", None)
    if start is None:
        raise RuntimeError("latest() can't tell fresh replies from the cache without the drone")
    value = None
    for _ in range(tries + 1):
        asked = _time.time() - start if start is not None else None
        value = list(getter(*args))
        fresh = value[0] and (value[0] >= asked if asked is not None
                              else value[0] != _SEEN.get(key))
        if fresh:
            break
    _SEEN[key] = value[0]
    return value

def pos_cm():
    """x, y, z in cm from a fresh Position reply."""
    return [round(v * 100, 1) for v in latest(drone.get_position_data)[1:4]]

def yaw_now():
    return latest(drone.get_motion_data)[9]

def flight_now():
    return latest(drone.get_state_data)[2]

def _wrap(name, fn):
    def wrapper(*a, **k):
        _CALLED.add(name)
        return fn(*a, **k)
    wrapper.__name__ = name
    return wrapper

def track(drone):
    """record which public Drone methods the scenario really calls."""
    for name in dir(type(drone)):
        if name.startswith("_"):
            continue
        attr = getattr(drone, name, None)
        if callable(attr) and not isinstance(attr, type):
            setattr(drone, name, _wrap(name, attr))
    handlers = drone._eventHandler.d
    for key, fn in list(handlers.items()):
        name = getattr(fn, "__name__", "")
        if fn is not None and name and not name.startswith("_"):
            handlers[key] = _wrap(name, fn)
    return drone

_atexit.register(lambda: report("__called__", names=sorted(_CALLED)))

import time
from codrone_edu.drone import *
from codrone_edu.protocol import *
from codrone_edu.system import *
'''

DEFAULT_SETUP = "drone = track(Drone())\n"


class Runner(object):
    """runs scenario scripts against one Sim and collects what they report."""

    def __init__(self, sim, tmp_path, monitor_drones=(1,)):
        self.sim = sim
        self.tmp = Path(tmp_path)
        self.monitor_drones = monitor_drones
        self.count = 0
        self.called = set()
        self.results = []
        self._lock = threading.Lock()  # two scripts may run at once (alliance tests)

    def run(self, body, timeout=60, drone=1, args=(), handlers=None, setup=DEFAULT_SETUP, raw=False,
            allow=(), env=None, check=True):
        """write the scenario to a .py file and run it as a real script.

        handlers: {checkpoint name: fn(sim)} run when the script reaches checkpoint(name).
        raw: run the body exactly as given, with no instrumentation at all.
        allow: output fragments that are expected here (e.g. "Could not connect").
        """
        with self._lock:
            self.count += 1
            number = self.count
        sync = self.tmp / "sync{}".format(number)
        sync.mkdir()
        source = textwrap.dedent(body) if raw else PRELUDE + setup + textwrap.dedent(body) + \
            "\nreport('__done__')\n"
        script = self.tmp / "scenario{}.py".format(number)
        script.write_text(source, encoding="utf-8")
        cmd = [sys.executable, "-m", "codrone_sim", "run"]
        for port in self.sim.ports:
            cmd += ["--port", str(port)]
        if len(self.sim.ports) > 1 or drone != 1:
            cmd += ["--drone", str(drone)]
        cmd += [str(script)] + list(args)
        result = self._execute(cmd, sync, handlers or {}, timeout, env)
        with self._lock:
            self.results.append(result)
            self.called |= result.called()
        if check:
            check_clean(result, drone=drone, allow=allow, raw=raw)
        return result

    def _execute(self, cmd, sync, handlers, timeout, extra_env):
        env = dict(os.environ)
        env.update({"PYTHONUNBUFFERED": "1", "PYTHONDONTWRITEBYTECODE": "1", "PYTHONIOENCODING": "utf-8",
                    "CDE_SYNC_DIR": str(sync),
                    "CODRONE_SIM_DISCOVERY": str(self.tmp / "no-discovery.json")})
        env.pop("CODRONE_SIM_DRONE", None)
        env.update(extra_env or {})
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, cwd=str(self.tmp),
                                env=env)
        monitor = Monitor(self.sim, self.monitor_drones)
        monitor.start()
        out_lines, events, errors = [], [], []
        err_box = []
        err_thread = threading.Thread(target=lambda: err_box.append(proc.stderr.read()), daemon=True)
        err_thread.start()
        reader = threading.Thread(target=self._read_stdout,
                                  args=(proc, out_lines, events, errors, handlers, sync), daemon=True)
        reader.start()
        timed_out = False
        try:
            proc.wait(timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
            proc.kill()
            proc.wait(10)
        reader.join(10)
        err_thread.join(10)
        monitor.stop()
        stderr = err_box[0].decode("utf-8", "replace") if err_box else ""
        if timed_out:
            stderr += "\n[conformance] the script did not finish within {} s and was killed".format(timeout)
        return ScriptResult(cmd, proc.returncode, "".join(out_lines), stderr, events, monitor.samples,
                            errors, timed_out)

    def _read_stdout(self, proc, out_lines, events, errors, handlers, sync):
        for raw in iter(proc.stdout.readline, b""):
            line = raw.decode("utf-8", "replace")
            out_lines.append(line)
            if not line.startswith(EVENT_PREFIX):
                continue
            event = json.loads(line[len(EVENT_PREFIX):])
            events.append(event)
            if event["name"] == "@checkpoint":
                self._answer(event, handlers, errors, sync)

    def _answer(self, event, handlers, errors, sync):
        step = event["step"]
        try:
            handler = handlers[step]
            outcome = handler(self.sim)
            event["outcome"] = outcome
        except Exception as e:  # noqa: BLE001 - reported by the test
            errors.append("checkpoint {}: {!r}".format(step, e))
        (sync / (event["token"] + ".done")).write_text("ok")


class Monitor(object):
    """polls snapshots in the background while a script runs."""

    def __init__(self, sim, drones):
        self.sim = sim
        self.drones = drones
        self.samples = []
        self.errors = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    def _loop(self):
        while not self._stop.is_set():
            for drone in self.drones:
                try:
                    snap = self.sim.snapshot(drone)
                except Exception as e:  # noqa: BLE001
                    self.errors.append(repr(e))
                    continue
                snap["_drone"] = drone
                self.samples.append((time.time(), snap))
            self._stop.wait(SNAPSHOT_PERIOD_S)

    def stop(self):
        self._stop.set()
        self._thread.join(5)


# ---------------------------------------------------------------- the common pass criteria

BAD_OUTPUT = (
    ("Traceback", "an exception escaped"),
    ("Exception in thread", "the library's receive thread died"),
    ("Could not connect", "the library could not connect"),
    ("Serial device not available", "the port did not open"),
    ("[codrone-sim] Refusing", "the hook refused a port"),
    ("[codrone-sim] The simulator closed", "the simulator dropped the connection"),
)


def check_clean(result, drone=1, allow=(), raw=False):
    """no exceptions, timeouts or connection errors, and the banner was shown."""
    problems = []
    if result.timed_out:
        problems.append("the script timed out")
    if result.returncode != 0:
        problems.append("exit code {}".format(result.returncode))
    text = result.stdout + result.stderr
    for fragment, meaning in BAD_OUTPUT:
        if fragment in text and not any(a in fragment or fragment in a for a in allow):
            problems.append("{} ({!r} in the output)".format(meaning, fragment))
    if BANNER.format(drone) not in result.stdout:
        problems.append("no simulator banner for drone {}".format(drone))
    if not raw and not result.all("__done__"):
        problems.append("the scenario did not reach its end")
    problems.extend(result.checkpoint_errors)
    assert not problems, "; ".join(problems) + "\n" + result.explain()


def assert_between(value, low, high, what):
    assert low <= value <= high, "{} = {!r}, expected between {} and {}".format(what, value, low, high)


# a sleep can end this much early against perf_counter (seen on windows, python < 3.11)
SLEEP_EARLY_S = 0.002


def assert_duration(event, low, high, why):
    """a library call took as long as its own sleeps plus the drone's timing."""
    dt = event["dt"]
    assert low - SLEEP_EARLY_S <= dt <= high, "{} took {:.4f} s, expected {:.2f} to {:.2f} s ({})".format(
        event["name"], dt, low, high, why)
