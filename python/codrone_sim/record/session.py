"""session folders: session.json plus csv files, written as the recording happens.

the format is pinned in the m6 contract (section 4) and docs/log-format.md; the rust
side (crates/calibration/src/session.rs) reads and writes the same thing. meta records
are plain dicts with exactly the SessionMeta field names, in the struct's order.

rows are written and flushed as they arrive, so a crash or a pulled cable keeps
everything up to that moment. session.json is rewritten (atomically) after each change.
"""

import csv
import datetime
import json
import ntpath
import os
import posixpath
import re
import sys
import threading
import time

from codrone_sim import discovery
from codrone_sim.record import wire

FORMAT = 1
COMMANDS_HEADER = ["t", "data_type", "to", "payload", "summary"]
EVENTS_HEADER = ["t", "kind", "detail"]
EVENT_KINDS = ("phase_start", "phase_end", "segment_start", "segment_end", "estop", "limit",
               "low_battery", "abort", "note", "warning", "go", "truth")
SESSIONS_FOLDER = "sessions"

# model numbers from codrone_edu system.ModelNumber (family byte 0x08 standard, 0x0C jrotc)
_JROTC_MODELS = (0x000C1002, 0x000C1003)
_STANDARD_FAMILY = 0x08


class SessionError(Exception):
    """a session folder can't be created, resumed or read."""


# ---------------------------------------------------------------- names and places

def session_name(when, drone_name):
    """YYYY-MM-DD_HHMMSS_<drone-name>, local time; the drone name made file-system safe."""
    safe = re.sub(r"[^A-Za-z0-9_.+-]+", "-", drone_name or "").strip("-.")
    return "{}_{}".format(when.strftime("%Y-%m-%d_%H%M%S"), safe or "drone")


def sessions_dir(platform=None, env=None, home=None):
    """<data>/sessions, with <data> resolved like the simulator does (discovery.data_dir)."""
    base = discovery.data_dir(platform=platform, env=env, home=home)
    join = ntpath.join if discovery.is_windows(platform) else posixpath.join
    return join(base, SESSIONS_FOLDER)


def now_rfc3339():
    """local time with microseconds; the resume clock reads it back."""
    return datetime.datetime.now().astimezone().isoformat(timespec="microseconds")


def parse_rfc3339(text):
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    return datetime.datetime.fromisoformat(text)


# ---------------------------------------------------------------- meta records (session.rs)

def edition(model_number):
    if model_number is None:
        return "unknown"
    if model_number in _JROTC_MODELS:
        return "jrotc"
    if (model_number >> 16) & 0xFF == _STANDARD_FAMILY:
        return "standard"
    return "unknown"


def drone_info(name, battery_id="", model_number=None, firmware=None, controller_firmware=None):
    return {"name": name, "battery_id": battery_id, "edition": edition(model_number),
            "firmware": firmware, "controller_firmware": controller_firmware,
            "model_number": model_number}


def venue(floor, lighting="", temperature_c=None, elevation_m=None, lux=None, humidity_pct=None,
          notes=""):
    return {"floor": floor, "lighting": lighting, "lux": lux, "temperature_c": temperature_c,
            "elevation_m": elevation_m, "humidity_pct": humidity_pct, "notes": notes}


def new_meta(source, drone, venue_, software, sim=None, routine=None, created=None, notes=""):
    if source not in ("real", "sim"):
        raise ValueError("source must be real or sim")
    return {"format": FORMAT, "source": source, "created": created or now_rfc3339(),
            "drone": drone, "venue": venue_, "software": dict(software), "sim": sim,
            "routine": routine, "phases": [], "segments": [], "truth": [], "captures": [],
            "notes": notes}


def routine_ref(name, format_, sha256):
    return {"name": name, "format": format_, "sha256": sha256}


def phase_record(id_, t_start, t_end, ended, battery_start=None, battery_end=None, notes=""):
    return {"id": id_, "t_start": t_start, "t_end": t_end, "battery_start": battery_start,
            "battery_end": battery_end, "ended": ended, "notes": notes}


def segment_record(id_, phase, kind, params, t_start, t_end, ok, notes=""):
    return {"id": id_, "phase": phase, "kind": kind, "params": dict(params), "t_start": t_start,
            "t_end": t_end, "ok": bool(ok), "notes": notes}


def truth_record(segment, t, commanded_cm, estimated_cm, measured_cm, notes=""):
    return {"segment": segment, "t": t, "commanded_cm": list(commanded_cm),
            "estimated_cm": None if estimated_cm is None else list(estimated_cm),
            "measured_cm": None if measured_cm is None else list(measured_cm), "notes": notes}


def capture_record(kind, label, t_start, t_end, params):
    return {"kind": kind, "label": label, "t_start": t_start, "t_end": t_end, "params": dict(params)}


# ---------------------------------------------------------------- the writer

class SessionWriter(object):
    """one session folder open for writing. every method is thread-safe."""

    def __init__(self, folder, meta, clock=time.perf_counter, t_offset=0.0):
        self.folder = str(folder)
        self.meta = meta
        self._clock = clock
        self._clock0 = clock()
        self._t_offset = t_offset
        self._lock = threading.RLock()
        self._files = {}
        self._writers = {}
        self.rows = {}  # kind -> rows written by this process, for summaries

    @classmethod
    def create(cls, folder, meta, clock=time.perf_counter):
        folder = str(folder)
        if os.path.exists(os.path.join(folder, "session.json")):
            raise SessionError("{} already holds a session; use --session to add to it".format(folder))
        try:
            os.makedirs(folder, exist_ok=True)
        except OSError as e:
            raise SessionError("can't create {}: {}".format(folder, e))
        w = cls(folder, meta, clock=clock)
        w.save_meta()
        w._open("commands", "commands.csv", COMMANDS_HEADER)
        w._open("events", "events.csv", EVENTS_HEADER)
        return w

    @classmethod
    def resume(cls, folder, clock=time.perf_counter, wall_now=None):
        """reopen a session to add phases. the clock carries on from `created`."""
        folder = str(folder)
        meta = load_meta(folder)
        try:
            started = parse_rfc3339(meta["created"])
        except (KeyError, TypeError, ValueError):
            raise SessionError("{}: session.json has no readable \"created\" time".format(folder))
        now = wall_now or datetime.datetime.now().astimezone()
        if started.tzinfo is None:
            started = started.astimezone()
        w = cls(folder, meta, clock=clock, t_offset=(now - started).total_seconds())
        w._open("commands", "commands.csv", COMMANDS_HEADER)
        w._open("events", "events.csv", EVENTS_HEADER)
        return w

    def now(self):
        """seconds since the session started."""
        return self._clock() - self._clock0 + self._t_offset

    def _open(self, key, file_name, header):
        path = os.path.join(self.folder, file_name)
        fresh = not os.path.exists(path) or os.path.getsize(path) == 0
        f = open(path, "a", newline="", encoding="utf-8")
        writer = csv.writer(f, lineterminator="\n")
        if fresh:
            writer.writerow(header)
            f.flush()
        self._files[key] = f
        self._writers[key] = writer
        return writer

    def _row(self, key, row):
        with self._lock:
            writer = self._writers.get(key)
            if writer is None:
                if key in ("commands", "events"):
                    raise SessionError("the session is closed")
                writer = self._open(key, wire.file_stem(key) + ".csv",
                                    ["t", "t_ask"] + wire.COLUMNS[key])
            writer.writerow(row)
            self._files[key].flush()
            self.rows[key] = self.rows.get(key, 0) + 1

    def command(self, t, dtype, to, payload):
        payload = bytes(payload)
        self._row("commands", [wire.fmt_t(t), wire.DATA_TYPES.get(dtype, "0x{:02X}".format(dtype)),
                               wire.DEVICE_TYPES.get(to, "0x{:02X}".format(to)), payload.hex(),
                               wire.summary(dtype, payload)])

    def telemetry(self, kind, t, t_ask, values):
        if kind not in wire.COLUMNS:
            raise KeyError("{} is not a telemetry kind of the session format".format(kind))
        self._row(kind, [wire.fmt_t(t), "" if t_ask is None else wire.fmt_t(t_ask)]
                  + wire.format_row(kind, values))

    def event(self, t, kind, detail=""):
        if kind not in EVENT_KINDS:
            raise ValueError("unknown event kind {}".format(kind))
        self._row("events", [wire.fmt_t(t), kind, detail])

    def save_meta(self):
        with self._lock:
            path = os.path.join(self.folder, "session.json")
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8", newline="\n") as f:
                json.dump(self.meta, f, indent=2, ensure_ascii=False, allow_nan=False)
                f.write("\n")
            os.replace(tmp, path)

    def close(self):
        with self._lock:
            for f in self._files.values():
                try:
                    f.close()
                except OSError:
                    pass
            self._files.clear()
            self._writers.clear()


class NullWriter(object):
    """the writer interface for commands that keep no session (record check)."""

    folder = None
    meta = None

    def __init__(self, clock=time.perf_counter):
        self._clock = clock
        self._clock0 = clock()
        self.rows = {}

    def now(self):
        return self._clock() - self._clock0

    def command(self, t, dtype, to, payload):
        self.rows["commands"] = self.rows.get("commands", 0) + 1

    def telemetry(self, kind, t, t_ask, values):
        self.rows[kind] = self.rows.get(kind, 0) + 1

    def event(self, t, kind, detail=""):
        pass

    def save_meta(self):
        pass

    def close(self):
        pass


def load_meta(folder):
    path = os.path.join(str(folder), "session.json")
    try:
        with open(path, encoding="utf-8") as f:
            meta = json.load(f)
    except FileNotFoundError:
        raise SessionError("{} is not a session folder (no session.json)".format(folder))
    except (OSError, ValueError) as e:
        raise SessionError("{}: {}".format(path, e))
    if not isinstance(meta, dict):
        raise SessionError("{} does not hold a json object".format(path))
    fmt = meta.get("format")
    if not isinstance(fmt, int) or fmt > FORMAT:
        raise SessionError("{}: session format {} is newer than this recorder writes ({})".format(
            path, fmt, FORMAT))
    return meta


def list_sessions(folder):
    """one summary dict per sub-folder that has a session.json, sorted by name."""
    try:
        names = sorted(os.listdir(folder))
    except OSError:
        return []
    out = []
    for name in names:
        path = os.path.join(folder, name)
        if not os.path.isfile(os.path.join(path, "session.json")):
            continue
        try:
            meta = load_meta(path)
        except SessionError as e:
            out.append({"name": name, "path": path, "error": str(e)})
            continue
        drone = meta.get("drone") or {}
        out.append({"name": name, "path": path, "source": meta.get("source"),
                    "created": meta.get("created"), "drone": drone.get("name"),
                    "firmware": drone.get("firmware"),
                    "phases": [p.get("id") for p in meta.get("phases") or []],
                    "segments": len(meta.get("segments") or []),
                    "truth": len(meta.get("truth") or []),
                    "captures": len(meta.get("captures") or [])})
    return out


def software_versions():
    """versions for SessionMeta.software."""
    import platform

    from codrone_sim import __version__

    out = {"codrone_sim": __version__, "python": platform.python_version(),
           "os": "{} {}".format(platform.system(), platform.release()), "platform": sys.platform}
    try:
        from importlib.metadata import PackageNotFoundError, version
        for dist, key in (("codrone-edu", "codrone_edu"), ("pyserial", "pyserial")):
            try:
                out[key] = version(dist)
            except PackageNotFoundError:
                pass
    except ImportError:  # pragma: no cover
        pass
    return out
