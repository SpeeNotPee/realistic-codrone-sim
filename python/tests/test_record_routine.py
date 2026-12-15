"""codrone_sim.record.routine: loading and checking the shared routine (assets/calibration/routine.json)."""

import copy
import hashlib
import json
import os

import pytest

import support
from codrone_sim.record import routine as routine_mod

REPO = os.path.dirname(support.PYTHON_DIR)
BUNDLED = os.path.join(REPO, "assets", "calibration", "routine.json")

MINI = {
    "format": 1, "name": "mini", "area_m": [3.0, 3.0], "checklist": ["clear area"],
    "phases": [
        {"id": "hover", "title": "Hover", "instructions": "on the mark", "flight": True, "min_battery": 40,
         "segments": [{"id": "takeoff", "kind": "takeoff"},
                      {"id": "hold", "kind": "hover", "duration_s": 1.0},
                      {"id": "land", "kind": "land"}]},
        {"id": "moves", "title": "Move", "flight": True, "min_battery": 40,
         "segments": [{"id": "takeoff", "kind": "takeoff"},
                      {"id": "pre", "kind": "move", "direction": "backward", "distance_cm": 50,
                       "speed_m_s": 0.5, "rest_s": 0.2},
                      {"id": "move", "kind": "move", "direction": "forward", "distance_cm": 100,
                       "speed_m_s": 0.5, "rest_s": 0.2},
                      {"id": "land", "kind": "land"},
                      {"id": "truth", "kind": "truth", "move_segment": "move"}]},
        {"id": "colors", "title": "Colours", "flight": False,
         "segments": [{"id": "red", "kind": "capture", "capture": "color", "label": "pad_red",
                       "prompt": "on red", "duration_s": 1.0, "params": {"surface": "red"}}]},
    ],
}


def write_routine(tmp_path, data, name="routine.json"):
    path = tmp_path / name
    path.write_text(json.dumps(data), encoding="utf-8")
    return str(path)


def broken(mutate):
    data = copy.deepcopy(MINI)
    mutate(data)
    return data


def test_the_bundled_routine_loads_and_every_phase_passes_the_recorder_checks():
    r = routine_mod.load(BUNDLED)
    with open(BUNDLED, "rb") as f:
        assert r.sha256 == hashlib.sha256(f.read()).hexdigest()
    assert r.format == 1 and r.area_m == [3.0, 3.0] and r.checklist
    ids = [p["id"] for p in r.phases]
    assert "hover" in ids and "battery" in ids and "turns" in ids
    flights = [p for p in r.phases if p["flight"]]
    assert flights and all(p["segments"][0]["kind"] == "takeoff" for p in flights)
    assert any(not p["flight"] for p in r.phases)


def test_phase_lookup_names_the_known_ids(tmp_path):
    r = routine_mod.load(write_routine(tmp_path, MINI))
    assert r.phase("moves")["title"] == "Move"
    with pytest.raises(routine_mod.RoutineError, match="hover, moves, colors"):
        r.phase("nope")


def test_ref_for_the_session(tmp_path):
    path = write_routine(tmp_path, MINI)
    r = routine_mod.load(path)
    assert r.ref() == {"name": "mini", "format": 1, "sha256": r.sha256}


def test_truth_commanded_displacement_sums_the_moves_up_to_the_named_one(tmp_path):
    r = routine_mod.load(write_routine(tmp_path, MINI))
    phase = r.phase("moves")
    assert routine_mod.commanded_cm(phase, "move") == [50.0, 0.0, 0.0]
    assert routine_mod.commanded_cm(phase, "pre") == [-50.0, 0.0, 0.0]


@pytest.mark.parametrize("direction,vec", [("forward", (1, 0, 0)), ("backward", (-1, 0, 0)),
                                           ("left", (0, 1, 0)), ("right", (0, -1, 0)),
                                           ("up", (0, 0, 1)), ("down", (0, 0, -1))])
def test_move_directions_in_the_takeoff_frame(direction, vec):
    assert routine_mod.DIRECTIONS[direction] == vec


@pytest.mark.parametrize("mutate,message", [
    (lambda d: d.update(format=2), "format 2"),
    (lambda d: d["phases"][0]["segments"].insert(1, {"id": "x", "kind": "flip"}), "unknown kind"),
    (lambda d: d["phases"][0]["segments"].append({"id": "hold", "kind": "land"}), "used twice"),
    (lambda d: d["phases"].append(copy.deepcopy(d["phases"][0])), "phase id hover used twice"),
    (lambda d: d["phases"][0]["segments"].pop(0), "start with takeoff"),
    (lambda d: d["phases"][0]["segments"].pop(), "end with land"),
    (lambda d: d["phases"][0].update(min_battery=30), "min_battery"),
    (lambda d: d["phases"][0]["segments"][1].update(duration_s=-1), "duration_s"),
    (lambda d: d["phases"][0]["segments"][1].update(duration_s=float("nan")), "duration_s"),
    (lambda d: d["phases"][0]["segments"][1].update(duration_s=True), "duration_s"),
    (lambda d: d["phases"][0]["segments"][1].update(until_battery=20), "until_battery"),
    (lambda d: d["phases"][0]["segments"].insert(1, {"id": "s", "kind": "step", "axis": "pitch", "amount": 120,
                                                     "duration_s": 0.5, "rest_s": 2.5}), "amount"),
    (lambda d: d["phases"][0]["segments"].insert(1, {"id": "s", "kind": "step", "axis": "spin", "amount": 20,
                                                     "duration_s": 0.5, "rest_s": 2.5}), "axis"),
    (lambda d: d["phases"][0]["segments"].insert(1, {"id": "s", "kind": "speed", "level": 4}), "level"),
    (lambda d: d["phases"][0]["segments"].insert(1, {"id": "t", "kind": "turn", "degrees": 400}), "degrees"),
    (lambda d: d["phases"][1]["segments"][2].update(speed_m_s=3.0), "speed_m_s"),
    (lambda d: d["phases"][1]["segments"][2].update(direction="sideways"), "direction"),
    (lambda d: d["phases"][1]["segments"][4].update(move_segment="nope"), "move_segment"),
    (lambda d: d["phases"][2]["segments"][0].update(capture="smell"), "capture"),
    (lambda d: d["phases"][2]["segments"].append({"id": "t", "kind": "takeoff"}), "no-fly phase"),
    (lambda d: d["phases"][0]["segments"][1].pop("duration_s"), "duration_s"),
])
def test_bad_routines_are_refused_with_a_reason(tmp_path, mutate, message):
    path = write_routine(tmp_path, broken(mutate))
    with pytest.raises(routine_mod.RoutineError, match=message):
        routine_mod.load(path)


def test_not_json_is_refused(tmp_path):
    path = tmp_path / "r.json"
    path.write_text("{", encoding="utf-8")
    with pytest.raises(routine_mod.RoutineError, match="json"):
        routine_mod.load(str(path))


def test_find_prefers_the_explicit_path_then_the_environment(tmp_path):
    a = write_routine(tmp_path, MINI, "a.json")
    b = write_routine(tmp_path, MINI, "b.json")
    assert routine_mod.find(a, env={routine_mod.ENV_ROUTINE: b}) == a
    assert routine_mod.find(None, env={routine_mod.ENV_ROUTINE: b}) == b


def test_find_falls_back_to_the_repo_copy_then_the_working_folder(tmp_path):
    assert os.path.samefile(routine_mod.find(None, env={}), BUNDLED)
    (tmp_path / "assets" / "calibration").mkdir(parents=True)
    here = write_routine(tmp_path / "assets" / "calibration", MINI)
    assert routine_mod.find(None, env={}, package_dir=str(tmp_path / "nowhere"), cwd=str(tmp_path)) == here
    with pytest.raises(routine_mod.RoutineError, match="--routine"):
        routine_mod.find(None, env={}, package_dir=str(tmp_path / "nowhere"), cwd=str(tmp_path / "nowhere"))
