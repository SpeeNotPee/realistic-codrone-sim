"""conformance: courses and scoring (M5).

the real codrone_edu library flies a script against codrone-sim-headless
started with --course (a practice drill: an arch 1 m ahead of the start and a
landing pad 2 m ahead), while the match runs on the simulator's physics
thread. the control port's match_state must then show the take off, the pass
under the arch and the landing on the pad, scored by the drill's rules
(assets/courses/rules/drill-auto-move-and-land.json).
"""

import time
from pathlib import Path

import pytest

import cde_harness
from cde_harness import truth_pos
from codrone_sim.control import ControlError

ROOT = Path(__file__).resolve().parents[2]
COURSE = ROOT / "assets" / "courses" / "drills" / "auto-move-and-land.json"

FLY = '''
drone.pair()
timed("takeoff", drone.takeoff)
timed("forward", drone.move_forward, 200, "cm", 0.5)
timed("land", drone.land)
drone.close()
'''


class CourseSim(cde_harness.Sim):
    """a headless simulator with a course loaded at start."""

    def __init__(self, *args, **kwargs):
        self.course = kwargs.pop("course")
        super(CourseSim, self).__init__(*args, **kwargs)

    def command(self):
        return super(CourseSim, self).command() + ["--course", str(self.course)]


@pytest.fixture
def course_sim(headless_binary, request, tmp_path, realism):
    s = CourseSim(headless_binary, tmp_path / "headless.log", realism=realism,
                  seed=cde_harness.seed_for(request.node.nodeid), course=COURSE)
    s.start()
    yield s
    s.stop()


def match_state(sim):
    r = sim.call("match_state")
    assert r.get("has_course") is True, r
    return r


def wait_phase(sim, phase, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        st = match_state(sim)
        if st["phase"] == phase:
            return st
        time.sleep(0.05)
    raise AssertionError("match never reached {}: {}".format(phase, match_state(sim)["phase"]))


def scored(st, task):
    return [e for e in st["events"] if e["kind"] == "score" and e.get("task") == task and e["points"] > 0]


def fly_the_drill(course_sim, tmp_path):
    loaded = course_sim.call("course")["course"]
    assert loaded["mission"] == "drill_auto_move_and_land"
    assert loaded["missing_triggers"] == []
    st = match_state(course_sim)
    assert st["phase"] == "setup"
    course_sim.call("match_start", countdown_s=0)
    wait_phase(course_sim, "running")
    runner = cde_harness.Runner(course_sim, tmp_path)
    runner.run(FLY, timeout=60)
    # the drill ends itself at the touchdown on the pad; a miss leaves it running
    time.sleep(0.5)
    st = match_state(course_sim)
    if st["phase"] == "running":
        course_sim.call("match_stop")
        st = wait_phase(course_sim, "ended")
    return st


def test_a_script_scores_takeoff_arch_and_pad_ideal(course_sim, tmp_path):
    st = fly_the_drill(course_sim, tmp_path)
    assert st["phase"] == "ended", st["phase"]
    assert st["ended"] == "done", "the drill ends when its landing task is done"
    assert st["tally"]["counts"].get("takeoff") == 1, st["events"]
    assert st["tally"]["counts"].get("arch") == 1, st["events"]
    land = scored(st, "land")
    assert len(land) == 1, st["events"]
    # ideal: within a few cm of the pad centre, so near the full 50 points
    assert land[0]["points"] >= 40, land
    assert st["score"]["total"] == 5 + 10 + land[0]["points"], st["score"]
    # the events are in time order and the timeline ends at the total
    times = [e["t"] for e in st["events"]]
    assert times == sorted(times)
    assert st["timeline"][-1]["total"] == st["score"]["total"]
    x, y, _ = truth_pos(course_sim.snapshot())
    assert abs(x - 2.0) < 0.1 and abs(y) < 0.1, (x, y)


@pytest.mark.parametrize("realism", ["realistic"])
def test_a_script_scores_takeoff_and_arch_realistic(course_sim, tmp_path):
    st = fly_the_drill(course_sim, tmp_path)
    assert st["phase"] == "ended"
    assert st["tally"]["counts"].get("takeoff") == 1, st["events"]
    # the arch is 1.5 m wide, far more than the drift
    assert st["tally"]["counts"].get("arch") == 1, st["events"]
    assert st["score"]["total"] >= 15, st["score"]


def test_match_state_without_a_course(sim):
    r = sim.call("match_state")
    assert r["has_course"] is False
    with pytest.raises(ControlError):
        sim.call("match_start")
