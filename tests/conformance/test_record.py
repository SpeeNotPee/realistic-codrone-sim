"""`codrone-sim record fly --sim` against the headless simulator: the recorder's sessions.

the recorder runs as a separate process, the way the team runs it, through the
codrone-sim hook and a discovery file that points at this test's simulator. the
phases come from the bundled routine (assets/calibration/routine.json).

checked: the session folder, the column names against L's columns.json, every
command row decodes to a packet of the right size, segment times, the flight state
going Flight then Ready, and (if codrone-sim-calibrate is built) that the rust side
loads the folder.
"""

import csv
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
ROUTINE = REPO / "assets" / "calibration" / "routine.json"
COLUMNS = REPO / "crates" / "calibration" / "tests" / "fixtures" / "columns.json"
PYTHON_DIR = REPO / "python"
READY, FLIGHT = 0x10, 0x13
# payload sizes the recorder may send (cde-protocol packets.rs): Request is the type byte,
# Control is the 4-byte sticks or the 20-byte ControlPosition, Command is type + option
PAYLOAD_SIZES = {"Request": {1}, "Control": {4, 20}, "Command": {2}}
RUN_TIMEOUT_S = 240


def _routine():
    return json.loads(ROUTINE.read_text(encoding="utf-8"))


def _phase(pid):
    return next(p for p in _routine()["phases"] if p["id"] == pid)


def _step_phase():
    """the shortest step phase of the routine (they all fly the same segment kinds)."""
    steps = [p for p in _routine()["phases"] if p["flight"] and any(s["kind"] == "step" for s in p["segments"])]
    return min(steps, key=lambda p: sum(s.get("duration_s", 0) + s.get("rest_s", 0) for s in p["segments"]))["id"]


def _move_phase():
    moves = [p for p in _routine()["phases"] if any(s["kind"] == "truth" for s in p["segments"])]
    return min(moves, key=lambda p: sum(s.get("distance_cm", 0) for s in p["segments"]))["id"]


def _calibrate_binary():
    env = os.environ.get("CODRONE_SIM_CALIBRATE")
    if env:
        return Path(env)
    headless = os.environ.get("CODRONE_SIM_HEADLESS")
    candidates = [Path(headless).parent / "codrone-sim-calibrate"] if headless else []
    candidates += [REPO / "target" / "release" / "codrone-sim-calibrate"]
    for c in candidates:
        for name in (c, c.with_suffix(".exe")):
            if name.is_file():
                return name
    return None


def record(sim, tmp_path, *phases):
    proc, out = start_record(sim, tmp_path, *phases)
    stdout, stderr = proc.communicate(timeout=RUN_TIMEOUT_S)
    text = stdout.decode("utf-8", "replace") + stderr.decode("utf-8", "replace")
    assert proc.returncode == 0, text
    folders = [p for p in out.iterdir() if p.is_dir()]
    assert len(folders) == 1, text
    return folders[0], text


def start_record(sim, tmp_path, *phases):
    discovery = tmp_path / "running.json"
    discovery.write_text(json.dumps(sim.ready), encoding="utf-8")
    out = tmp_path / "sessions"
    env = dict(os.environ)
    env["CODRONE_SIM_DISCOVERY"] = str(discovery)
    env["PYTHONPATH"] = str(PYTHON_DIR) + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    env.pop("CODRONE_SIM_DRONE", None)
    cmd = [sys.executable, "-m", "codrone_sim", "record", "fly", "--sim", "--yes", "--out", str(out),
           "--drone-name", "conformance", "--routine", str(ROUTINE)]
    for p in phases:
        cmd += ["--phase", p]
    proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=env, cwd=str(tmp_path))
    return proc, out


def read_csv(path):
    with open(str(path), newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    return rows[0], rows[1:]


def check_session(folder, phases):
    meta = json.loads((folder / "session.json").read_text(encoding="utf-8"))
    assert meta["format"] == 1 and meta["source"] == "sim" and meta["sim"]["realism"]
    assert meta["drone"]["firmware"], "no firmware from the Information reply"
    assert meta["routine"]["name"] == _routine()["name"]

    # columns: exactly L's lists, t and t_ask first
    columns = json.loads(COLUMNS.read_text(encoding="utf-8"))
    stems = {}
    for kind in columns:
        stem = "".join("_" + c.lower() if c.isupper() and i else c.lower() for i, c in enumerate(kind))
        stems[stem] = kind
    tables = sorted(p.stem for p in folder.glob("*.csv") if p.stem not in ("commands", "events", "truth"))
    assert {"state", "position", "attitude", "motion", "range", "altitude", "raw_flow"} <= set(tables)
    for stem in tables:
        header, rows = read_csv(folder / (stem + ".csv"))
        assert header == ["t", "t_ask"] + columns[stems[stem]], stem
        assert rows, stem
        times = [float(r[0]) for r in rows]
        assert times == sorted(times), stem

    # every command row decodes to a packet of the right size
    header, rows = read_csv(folder / "commands.csv")
    assert header == ["t", "data_type", "to", "payload", "summary"]
    kinds = set()
    for r in rows:
        assert r[1] in PAYLOAD_SIZES and r[2] in ("Drone", "Controller"), r
        assert len(bytes.fromhex(r[3])) in PAYLOAD_SIZES[r[1]], r
        kinds.add(r[1])
    assert kinds == {"Request", "Control", "Command"}
    times = [float(r[0]) for r in rows]
    gaps = sorted(b - a for a, b in zip(times, times[1:]))
    assert gaps[0] >= 0.0055, "two packets closer than the 6 ms link gap: {:.4f} s".format(gaps[0])

    # phases and segments in routine order, with times
    assert [p["id"] for p in meta["phases"]] == list(phases)
    assert all(p["ended"] == "done" for p in meta["phases"]), meta["phases"]
    want = ["{}.{}".format(pid, s["id"]) for pid in phases for s in _phase(pid)["segments"]]
    assert [s["id"] for s in meta["segments"]] == want
    for s in meta["segments"]:
        assert s["t_start"] < s["t_end"] and s["ok"], s
    starts = [s["t_start"] for s in meta["segments"]]
    assert starts == sorted(starts)

    # the flight state went Flight and then Ready, once per phase
    header, rows = read_csv(folder / "state.csv")
    col = header.index("mode_flight")
    states = [int(r[col]) for r in rows]
    collapsed = [s for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
    assert collapsed.count(FLIGHT) == len(phases), collapsed
    assert collapsed[-1] == READY

    # events: go before every phase, start and end around it
    header, rows = read_csv(folder / "events.csv")
    events = [(r[1], r[2]) for r in rows]
    for pid in phases:
        assert events.index(("go", pid)) < events.index(("phase_start", pid)) < events.index(("phase_end", pid))
    return meta


def rust_loads(folder):
    binary = _calibrate_binary()
    if binary is None:
        return None
    profile = REPO / "profiles" / "cde-default.toml"
    proc = subprocess.run([str(binary), "check", str(profile), str(folder)], stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, timeout=60)
    # 0 same firmware, 1 different firmware; 3 = the session did not load
    assert proc.returncode in (0, 1), proc.stdout.decode() + proc.stderr.decode()
    return True


def test_record_hover_and_a_step_phase(sim, tmp_path):
    phases = ("hover", _step_phase())
    folder, text = record(sim, tmp_path, *phases)
    assert "SIMULATOR" in text and "REAL DRONE" not in text
    meta = check_session(folder, phases)
    controls = [r for r in read_csv(folder / "commands.csv")[1] if r[1] == "Control"]
    assert any(bytes.fromhex(r[3]) not in (bytes(4),) and len(bytes.fromhex(r[3])) == 4 for r in controls)
    assert meta["drone"]["name"] == "conformance"
    if rust_loads(folder) is None:
        # not a skip: everything above passed. CI has only the headless binary (see the docstring)
        sys.stderr.write("note: codrone-sim-calibrate not built, the rust load check did not run "
                         "(set CODRONE_SIM_CALIBRATE)\n")


def test_record_a_move_phase_with_truth_from_the_simulator(sim, tmp_path):
    pid = _move_phase()
    folder, _ = record(sim, tmp_path, pid)
    meta = check_session(folder, (pid,))
    (truth,) = meta["truth"]
    move = next(s for s in _phase(pid)["segments"] if s["kind"] == "truth")["move_segment"]
    assert truth["segment"] == "{}.{}".format(pid, move)
    assert truth["measured_cm"] is not None, "no landing point from the simulator's snapshot"
    commanded = truth["commanded_cm"][:2]
    # an ideal simulator lands within a few cm of the commanded point
    assert abs(truth["measured_cm"][0] - commanded[0]) < 15 and abs(truth["measured_cm"][1] - commanded[1]) < 15
    assert truth["estimated_cm"] is not None
    rust_loads(folder)


@pytest.mark.skipif(sys.platform == "win32", reason="SIGINT to a child process is posix only")
def test_ctrl_c_mid_hover_lands_and_keeps_the_session(sim, tmp_path):
    import signal
    import time

    proc, out = start_record(sim, tmp_path, "hover")
    try:
        deadline = time.monotonic() + 60
        hold = None
        while time.monotonic() < deadline and hold is None:
            for events in out.glob("*/events.csv"):
                hold = next((line for line in events.read_text(encoding="utf-8").splitlines()
                             if line.endswith(",segment_start,hover.hold")), None)
            time.sleep(0.2)
        assert hold is not None, "the hover never started"
        time.sleep(1.0)
        assert flight_state_now(sim) == "Flight"
        proc.send_signal(signal.SIGINT)
        stdout, stderr = proc.communicate(timeout=60)
    finally:
        if proc.poll() is None:
            proc.kill()
    text = stdout.decode("utf-8", "replace") + stderr.decode("utf-8", "replace")
    assert proc.returncode == 1, text
    assert "landing now" in text
    folder = next(p for p in out.iterdir() if p.is_dir())
    meta = json.loads((folder / "session.json").read_text(encoding="utf-8"))
    (phase,) = meta["phases"]
    assert phase["ended"] == "aborted" and phase["notes"] == "Ctrl+C"
    hold_seg = next(s for s in meta["segments"] if s["id"] == "hover.hold")
    assert hold_seg["ok"] is False
    assert "hover.land" not in [s["id"] for s in meta["segments"]]
    header, rows = read_csv(folder / "events.csv")
    assert ["abort", "Ctrl+C"] in [r[1:] for r in rows]
    assert flight_state_now(sim) == "Ready"
    header, rows = read_csv(folder / "state.csv")
    assert int(rows[-1][header.index("mode_flight")]) == READY


def flight_state_now(sim):
    import cde_harness

    return cde_harness.flight_state(sim.snapshot())
