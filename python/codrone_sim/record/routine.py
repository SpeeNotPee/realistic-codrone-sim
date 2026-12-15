"""the calibration routine as the recorder flies it (assets/calibration/routine.json).

the rust side (crates/calibration/src/routine.rs, Routine::check) owns the format and the
excursion limits. this module reads the same file and refuses anything the recorder
couldn't fly safely or doesn't understand, before any packet goes out: unknown segment
kinds, flights that don't start with takeoff and end with land, values out of range.
"""

import hashlib
import json
import math
import os

FORMAT = 1
ENV_ROUTINE = "CODRONE_SIM_ROUTINE"
RELATIVE_PATH = os.path.join("assets", "calibration", "routine.json")

FLIGHT_KINDS = ("takeoff", "land", "hover", "speed", "step", "move", "turn", "truth")
CAPTURE_KINDS = ("color", "range", "controller")
AXES = ("roll", "pitch", "yaw", "throttle")
# move direction -> unit vector in the takeoff frame (x forward, y left, z up)
DIRECTIONS = {"forward": (1, 0, 0), "backward": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0),
              "up": (0, 0, 1), "down": (0, 0, -1)}

MIN_FLIGHT_BATTERY = 40   # contract section 5: min_battery at least 40 on flight phases
OWNER_FLOOR_PCT = 35      # contract section 5: the owner's floor, the battery phase lands here
MAX_MOVE_SPEED = 2.0      # the library caps move speed at 2 m/s
MAX_TURN_DEG = 360        # the library's turn_left / turn_right cap


class RoutineError(Exception):
    """the routine file can't be used; the message says why."""


class Routine(object):

    def __init__(self, data, path, sha256):
        self.data = data
        self.path = path
        self.sha256 = sha256
        self.format = data["format"]
        self.name = data["name"]
        self.area_m = list(data["area_m"])
        self.checklist = list(data.get("checklist") or [])
        self.phases = data["phases"]

    def phase(self, phase_id):
        for p in self.phases:
            if p["id"] == phase_id:
                return p
        raise RoutineError("no phase {!r} in the routine. phases: {}".format(
            phase_id, ", ".join(p["id"] for p in self.phases)))

    def ref(self):
        return {"name": self.name, "format": self.format, "sha256": self.sha256}


def find(explicit=None, env=None, package_dir=None, cwd=None):
    """--routine > $CODRONE_SIM_ROUTINE > the repo's copy next to this package > ./assets/..."""
    env = os.environ if env is None else env
    if explicit:
        return explicit
    if env.get(ENV_ROUTINE):
        return env[ENV_ROUTINE]
    package_dir = package_dir or os.path.dirname(os.path.abspath(__file__))
    repo = os.path.normpath(os.path.join(package_dir, os.pardir, os.pardir, os.pardir))
    candidates = [os.path.join(repo, RELATIVE_PATH), os.path.join(cwd or os.getcwd(), RELATIVE_PATH)]
    for c in candidates:
        if os.path.isfile(c):
            return c
    raise RoutineError("can't find {} (looked in {}). Pass --routine PATH or run from the folder that "
                       "holds assets/.".format(RELATIVE_PATH, " and ".join(candidates)))


def load(path):
    try:
        with open(path, "rb") as f:
            raw = f.read()
    except OSError as e:
        raise RoutineError("can't read {}: {}".format(path, e))
    try:
        data = json.loads(raw.decode("utf-8"))
    except ValueError as e:
        raise RoutineError("{} is not valid json: {}".format(path, e))
    check(data)
    return Routine(data, path, hashlib.sha256(raw).hexdigest())


# ---------------------------------------------------------------- checks

def _number(seg_id, seg, key, low=None, high=None, low_open=False, required=True):
    if key not in seg:
        if required:
            raise RoutineError("{}: {} is missing".format(seg_id, key))
        return None
    v = seg[key]
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise RoutineError("{}: {} must be a number, not {!r}".format(seg_id, key, v))
    if low is not None and (v <= low if low_open else v < low):
        raise RoutineError("{}: {} = {} is below {}".format(seg_id, key, v, low))
    if high is not None and v > high:
        raise RoutineError("{}: {} = {} is above {}".format(seg_id, key, v, high))
    return v


def _check_segment(phase, seg, ids):
    sid = "{}.{}".format(phase["id"], seg.get("id"))
    kind = seg.get("kind")
    if kind == "capture":
        if phase["flight"]:
            raise RoutineError("{}: a capture inside a flight phase".format(sid))
        if seg.get("capture") not in CAPTURE_KINDS:
            raise RoutineError("{}: capture must be one of {}".format(sid, ", ".join(CAPTURE_KINDS)))
        _number(sid, seg, "duration_s", 0, 600, low_open=True)
        for key in ("label", "prompt"):
            if not isinstance(seg.get(key), str) or not seg[key]:
                raise RoutineError("{}: {} must be a non-empty string".format(sid, key))
        if not isinstance(seg.get("params", {}), dict):
            raise RoutineError("{}: params must be an object".format(sid))
        return
    if kind not in FLIGHT_KINDS:
        raise RoutineError("{}: unknown kind {!r}".format(sid, kind))
    if not phase["flight"]:
        raise RoutineError("{}: a no-fly phase may only hold capture segments".format(sid))
    if kind == "hover":
        _number(sid, seg, "duration_s", 0, 3600, low_open=True)
        _number(sid, seg, "until_battery", OWNER_FLOOR_PCT, 100, required=False)
    elif kind == "speed":
        if seg.get("level") not in (1, 2, 3) or isinstance(seg.get("level"), bool):
            raise RoutineError("{}: speed level must be 1, 2 or 3".format(sid))
    elif kind == "step":
        if seg.get("axis") not in AXES:
            raise RoutineError("{}: axis must be one of {}".format(sid, ", ".join(AXES)))
        amount = _number(sid, seg, "amount", -100, 100)
        if int(amount) != amount:
            raise RoutineError("{}: amount must be a whole number".format(sid))
        _number(sid, seg, "duration_s", 0, 10, low_open=True)
        _number(sid, seg, "rest_s", 0, 60)
    elif kind == "move":
        if seg.get("direction") not in DIRECTIONS:
            raise RoutineError("{}: direction must be one of {}".format(sid, ", ".join(DIRECTIONS)))
        _number(sid, seg, "distance_cm", 0, 1000, low_open=True)
        _number(sid, seg, "speed_m_s", 0, MAX_MOVE_SPEED, low_open=True)
        _number(sid, seg, "rest_s", 0, 60, required=False)
    elif kind == "turn":
        deg = _number(sid, seg, "degrees", -MAX_TURN_DEG, MAX_TURN_DEG)
        if deg == 0:
            raise RoutineError("{}: degrees must not be 0".format(sid))
        _number(sid, seg, "rest_s", 0, 60, required=False)
    elif kind == "truth":
        target = seg.get("move_segment")
        moves = [s.get("id") for s in phase["segments"] if s.get("kind") == "move"]
        if target not in moves:
            raise RoutineError("{}: move_segment {!r} is not a move of this phase".format(sid, target))


def check(data):
    if not isinstance(data, dict):
        raise RoutineError("the routine is not a json object")
    fmt = data.get("format")
    if not isinstance(fmt, int) or fmt > FORMAT:
        raise RoutineError("routine format {} is newer than this recorder reads ({})".format(fmt, FORMAT))
    for key in ("name", "area_m", "phases"):
        if key not in data:
            raise RoutineError("the routine has no {}".format(key))
    area = data["area_m"]
    if (not isinstance(area, list) or len(area) != 2
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0 for v in area)):
        raise RoutineError("area_m must be [x, y] in metres")
    seen = set()
    for phase in data["phases"]:
        pid = phase.get("id")
        if not isinstance(pid, str) or not pid:
            raise RoutineError("a phase has no id")
        if pid in seen:
            raise RoutineError("phase id {} used twice".format(pid))
        seen.add(pid)
        if not isinstance(phase.get("flight"), bool):
            raise RoutineError("{}: flight must be true or false".format(pid))
        segs = phase.get("segments")
        if not isinstance(segs, list) or not segs:
            raise RoutineError("{}: no segments".format(pid))
        ids = set()
        for seg in segs:
            if not isinstance(seg, dict) or not isinstance(seg.get("id"), str) or not seg["id"]:
                raise RoutineError("{}: a segment has no id".format(pid))
            if seg["id"] in ids:
                raise RoutineError("segment id {}.{} used twice".format(pid, seg["id"]))
            ids.add(seg["id"])
            _check_segment(phase, seg, ids)
        if phase["flight"]:
            if phase.get("min_battery", 0) < MIN_FLIGHT_BATTERY:
                raise RoutineError("{}: min_battery must be at least {} on a flight phase".format(
                    pid, MIN_FLIGHT_BATTERY))
            kinds = [s["kind"] for s in segs]
            while kinds and kinds[-1] == "truth":
                kinds = kinds[:-1]
            if not kinds or kinds[0] != "takeoff":
                raise RoutineError("{}: a flight phase must start with takeoff".format(pid))
            if kinds[-1] != "land":
                raise RoutineError("{}: a flight phase must end with land (truth segments may follow)".format(pid))
            if "takeoff" in kinds[1:] or "land" in kinds[:-1] or "truth" in kinds:
                raise RoutineError("{}: one takeoff first, one land last, truth only after the land".format(pid))


def segment_params(seg):
    """a segment's parameters for SegmentRecord.params (everything but id and kind)."""
    return {k: v for k, v in seg.items() if k not in ("id", "kind")}


def commanded_cm(phase, move_segment):
    """the displacement the moves of a phase ask for, up to and including move_segment (cm)."""
    total = [0.0, 0.0, 0.0]
    for seg in phase["segments"]:
        if seg["kind"] == "move":
            vec = DIRECTIONS[seg["direction"]]
            total = [a + b * float(seg["distance_cm"]) for a, b in zip(total, vec)]
            if seg["id"] == move_segment:
                break
    return total
