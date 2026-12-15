"""codrone_sim.record.flight: flying one routine phase with the safety layer.

the real codrone_edu Drone talks to fake_recorder_drone.FakeDrone; the library's
waits that take seconds on the drone are shortened through the module constants.
"""

import csv
import struct
import threading
import time

import pytest

import support
from codrone_sim.record import flight, link as link_mod, safety, session

pytestmark = support.needs_codrone_edu

fake_drone = pytest.importorskip("fake_recorder_drone")
F = fake_drone


def phase(pid, *segments, min_battery=40):
    return {"id": pid, "title": pid, "instructions": "", "flight": True, "min_battery": min_battery,
            "segments": [dict(s) for s in segments]}


TAKEOFF = {"id": "takeoff", "kind": "takeoff"}
LAND = {"id": "land", "kind": "land"}


def hover(sid="hold", duration=0.6, **kw):
    return dict({"id": sid, "kind": "hover", "duration_s": duration}, **kw)


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    for name, value in (("TAKEOFF_TIMEOUT_S", 0.6), ("TAKEOFF_SETTLE_S", 0.15), ("LAND_TIMEOUT_S", 0.6),
                        ("LAND_SETTLE_S", 0.15), ("LAND_READY_TIMEOUT_S", 0.8), ("MOVE_SETTLE_EXTRA_S", 0.1),
                        ("MOVE_START_TIMEOUT_S", 0.8), ("TURN_HOVER_AFTER_S", 0.1), ("TURN_BLIND_S", 0.3)):
        monkeypatch.setattr(flight, name, value)


class Rig(object):
    def __init__(self, tmp_path, **fake_kw):
        # the fake takes off and lands faster than the shortened settle times, like the real
        # drone does against the library's 4 s waits
        fake_kw.setdefault("takeoff_s", 0.1)
        fake_kw.setdefault("land_s", 0.1)
        self.fake = F.FakeDrone(**fake_kw)
        self.drone = F.attach(self.fake)
        meta = session.new_meta("sim", session.drone_info("t"), session.venue("x"), {})
        self.writer = session.SessionWriter.create(tmp_path / "session", meta)
        self.link = link_mod.RecorderLink(self.drone, self.writer).install()
        self.link.start_poller()
        self.truth_answers = []

    def runner(self, ph, limits=None, truth=None):
        lim = limits or safety.Limits.for_area([3.0, 3.0])
        return flight.FlightRunner(self.drone, self.link, self.writer, ph, lim, truth=truth)

    def fly(self, ph, **kw):
        r = self.runner(ph, **kw)
        return r, r.run()

    def events(self):
        with open(self.writer.folder + "/events.csv", newline="", encoding="utf-8") as f:
            return [(r["kind"], r["detail"]) for r in csv.DictReader(f)]

    def close(self):
        self.link.stop_poller()
        F.detach(self.drone)
        self.writer.close()


@pytest.fixture
def rig(tmp_path):
    made = []

    def make(**kw):
        r = Rig(tmp_path / str(len(made)), **kw)
        made.append(r)
        return r

    yield make
    for r in made:
        r.close()


def after(pkts, t):
    return [p for p in pkts if p.t >= t]


def controls(pkts):
    return [struct.unpack("<4b", p.payload) for p in pkts if p.dtype == F.CONTROL and len(p.payload) == 4]


def in_thread_after(delay, fn):
    def run():
        time.sleep(delay)
        fn()
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


# ---------------------------------------------------------------- normal flights

def test_a_hover_phase_flies_and_records_everything(rig):
    r = rig()
    ph = phase("hover", TAKEOFF, {"id": "speed", "kind": "speed", "level": 1}, hover(duration=0.6), LAND)
    runner, result = r.fly(ph)
    assert result.ended == "done", result.notes
    assert r.fake.takeoffs == 1 and r.fake.landings == 1
    assert r.fake.flight_state() == F.READY and r.fake.speed_level == 1
    meta = r.writer.meta
    assert [s["id"] for s in meta["segments"]] == ["hover.takeoff", "hover.speed", "hover.hold", "hover.land"]
    assert all(s["ok"] and s["t_start"] < s["t_end"] and s["phase"] == "hover" for s in meta["segments"])
    hold = meta["segments"][2]
    assert hold["kind"] == "hover" and hold["params"] == {"duration_s": 0.6}
    assert hold["t_end"] - hold["t_start"] == pytest.approx(0.6, abs=0.08)
    (p,) = meta["phases"]
    assert p["id"] == "hover" and p["ended"] == "done" and p["battery_start"] == 90
    ev = r.events()
    assert ev[0] == ("phase_start", "hover") and ev[-1] == ("phase_end", "hover")
    assert ("segment_start", "hover.hold") in ev and ("segment_end", "hover.hold") in ev


def test_hover_sends_centred_sticks_every_50_ms(rig):
    r = rig()
    runner, result = r.fly(phase("hover", TAKEOFF, hover(duration=1.0), LAND))
    seg = r.writer.meta["segments"][1]
    t0 = r.fake.received[0].t - r.writer.meta["segments"][0]["t_start"]  # fake clock - session clock
    pkts = [p for p in r.fake.sent(F.CONTROL) if seg["t_start"] + 0.001 < p.t - t0 < seg["t_end"] - 0.001]
    assert all(p.payload == bytes(4) for p in pkts)
    gaps = [b.t - a.t for a, b in zip(pkts, pkts[1:])]
    assert len(pkts) == pytest.approx(20, abs=2)
    assert sum(gaps) / len(gaps) == pytest.approx(flight.TICK_S, abs=0.005)


def test_a_step_is_the_pulse_then_three_quick_centres_then_rest(rig):
    r = rig()
    step = {"id": "p", "kind": "step", "axis": "pitch", "amount": 50, "duration_s": 0.3, "rest_s": 0.3}
    runner, result = r.fly(phase("steps", TAKEOFF, step, LAND))
    assert result.ended == "done"
    sticks = controls(r.fake.sent())
    pulse = [i for i, s in enumerate(sticks) if s == (0, 50, 0, 0)]
    assert len(pulse) == pytest.approx(6, abs=1)
    assert pulse == list(range(pulse[0], pulse[-1] + 1))
    pkts = [p for p in r.fake.sent(F.CONTROL) if len(p.payload) == 4]
    last = pkts[pulse[-1]]
    centres = [p for p in pkts[pulse[-1] + 1:pulse[-1] + 4]]
    assert all(p.payload == bytes(4) for p in centres)
    assert centres[0].t - last.t <= flight.TICK_S + 0.016   # at the end of the pulse
    # three centres back to back: two link gaps, each up to a 15.6 ms timer tick on old windows pythons
    assert centres[2].t - centres[0].t < 2 * 0.0157 + 0.012
    pkts_all = r.fake.sent()
    first, third = pkts_all.index(centres[0]), pkts_all.index(centres[2])
    assert third - first == 2                               # no request in between
    seg = r.writer.meta["segments"][1]
    assert seg["kind"] == "step" and seg["ok"]
    assert seg["t_end"] - seg["t_start"] == pytest.approx(0.6, abs=0.1)


def test_the_three_centres_are_sent_under_one_hold_of_the_transmit_lock(rig, monkeypatch):
    # deterministic: a timing race can't show this, python locks let the holder take them again
    # before a waiting poller wakes. so check that the lock is already held for every copy.
    r = rig()
    r.link.stop_poller()
    runner = r.runner(phase("p", TAKEOFF, LAND))
    held = []
    original = r.drone.sendControl

    def send(*args):
        held.append(r.link.tx_lock._is_owned())
        return original(*args)

    monkeypatch.setattr(r.drone, "sendControl", send)
    runner._centre()
    assert held == [True] * flight.CENTRE_COPIES
    assert [p.is_zero_control() for p in r.fake.sent(F.CONTROL)] == [True] * flight.CENTRE_COPIES


@pytest.mark.parametrize("axis,index", [("roll", 0), ("pitch", 1), ("yaw", 2), ("throttle", 3)])
def test_step_axes_map_to_control_fields(rig, axis, index):
    r = rig()
    step = {"id": "s", "kind": "step", "axis": axis, "amount": -25, "duration_s": 0.1, "rest_s": 0.0}
    r.fly(phase("steps", TAKEOFF, step, LAND))
    want = [0, 0, 0, 0]
    want[index] = -25
    assert tuple(want) in controls(r.fake.sent())


def test_battery_hover_stops_at_until_battery(rig):
    r = rig(battery=49)
    runner, result = r.fly(phase("battery", TAKEOFF, hover(duration=30, until_battery=50), LAND))
    assert result.ended == "done"
    seg = r.writer.meta["segments"][1]
    assert seg["ok"] and seg["t_end"] - seg["t_start"] < 1.0 and "battery" in seg["notes"]


# ---------------------------------------------------------------- the safety layer

def test_space_estops_mid_hover_and_nothing_flies_after_the_stop(rig):
    r = rig()
    in_thread_after(0.8, lambda: r.link.estop("Space"))
    runner, result = r.fly(phase("hover", TAKEOFF, hover(duration=3.0), LAND))
    assert result.ended == "estop"
    assert r.fake.landings == 0
    pkts = [p for p in r.fake.sent() if not p.dropped]
    first_stop = next(i for i, p in enumerate(pkts) if p.is_stop())
    tail = pkts[first_stop:]
    assert all(p.dtype == F.REQUEST or p.is_stop() or p.is_zero_control() for p in tail)
    assert [p for p in tail if p.dtype != F.REQUEST][-1].is_stop()
    hold = r.writer.meta["segments"][1]
    assert hold["ok"] is False and "Space" in hold["notes"]
    assert ("estop", "Space") in r.events()


def test_ctrl_c_lands_at_once(rig):
    r = rig()
    asked = []

    def press():
        asked.append(time.perf_counter())
        runner.request_abort("abort", "Ctrl+C")

    runner = r.runner(phase("hover", TAKEOFF, hover(duration=5.0), LAND))
    in_thread_after(0.8, press)
    result = runner.run()
    assert result.ended == "aborted"
    landing = [p for p in r.fake.sent(F.COMMAND) if p.payload == bytes([F.CMD_FLIGHT_EVENT, F.EVENT_LANDING])]
    # a 50 ms pause slice, a reply wait of up to 30 ms and the link gaps; 0.2 s leaves room for
    # a 15.6 ms timer tick on windows
    assert landing and landing[0].t - asked[0] < 0.2
    assert r.fake.flight_state() == F.READY
    hold = r.writer.meta["segments"][1]
    assert hold["ok"] is False and "Ctrl+C" in hold["notes"]
    assert ("abort", "Ctrl+C") in r.events()
    assert [s["id"] for s in r.writer.meta["segments"]] == ["hover.takeoff", "hover.hold"]


@pytest.mark.parametrize("pos,kind", [([0.0, 0.0, 2.2], "height"), ([1.3, 0.0, 0.8], "boundary"),
                                      ([0.0, -1.25, 0.8], "boundary")])
def test_height_and_boundary_limits_land(rig, pos, kind):
    r = rig()

    def wander():
        with r.fake._lock:
            r.fake.pos = list(pos)

    in_thread_after(0.7, wander)
    runner, result = r.fly(phase("hover", TAKEOFF, hover(duration=5.0), LAND))
    assert result.ended == "limit"
    assert r.fake.landings == 1 and r.fake.flight_state() == F.READY
    limits = [d for k, d in r.events() if k == "limit"]
    assert len(limits) == 1 and kind in limits[0]
    assert r.writer.meta["segments"][1]["ok"] is False


def test_front_range_under_20_cm_while_flying_lands(rig):
    r = rig()
    in_thread_after(0.7, lambda: setattr(r.fake, "front_mm", 150))
    runner, result = r.fly(phase("hover", TAKEOFF, hover(duration=5.0), LAND))
    assert result.ended == "limit"
    assert any(k == "limit" and "front" in d for k, d in r.events())
    assert r.fake.landings == 1


def test_low_battery_lands(rig):
    r = rig()
    in_thread_after(0.6, lambda: setattr(r.fake, "battery", 30.0))
    lim = safety.Limits.for_area([3.0, 3.0], battery_hold_s=0.2)
    runner, result = r.fly(phase("hover", TAKEOFF, hover(duration=5.0), LAND), limits=lim)
    assert result.ended == "low_battery"
    assert any(k == "low_battery" for k, _ in r.events())
    assert r.fake.landings == 1 and r.fake.flight_state() == F.READY


def test_nothing_lands_when_no_takeoff_was_sent(rig):
    r = rig()
    runner = r.runner(phase("hover", TAKEOFF, hover(), LAND))
    runner.request_abort("abort", "Ctrl+C")
    result = runner.run()
    assert result.ended == "aborted"
    assert not [p for p in r.fake.sent(F.COMMAND) if p.payload[0] == F.CMD_FLIGHT_EVENT]


def test_a_landing_that_never_happens_ends_with_an_estop(rig, monkeypatch):
    r = rig()
    orig = r.fake._handle

    def deaf_to_landing(now, pkt):
        if pkt.dtype == F.COMMAND and pkt.payload == bytes([F.CMD_FLIGHT_EVENT, F.EVENT_LANDING]):
            return
        orig(now, pkt)

    monkeypatch.setattr(r.fake, "_handle", deaf_to_landing)
    runner, result = r.fly(phase("hover", TAKEOFF, hover(duration=0.3), LAND))
    assert result.ended == "error"
    assert r.fake.estops >= 1
    sent = [p for p in r.fake.sent() if p.dtype != F.REQUEST and not p.dropped]
    assert sent[-1].is_stop()
    ev = r.events()
    assert any(k == "estop" and "land" in d.lower() for k, d in ev)
    landings = [p for p in r.fake.sent(F.COMMAND) if p.payload == bytes([F.CMD_FLIGHT_EVENT, F.EVENT_LANDING])]
    assert landings  # it tried, more than once
    assert r.writer.meta["segments"][-1]["ok"] is False


def test_a_takeoff_that_never_starts_is_an_error_and_still_lands_safely(rig, monkeypatch):
    r = rig()
    orig = r.fake._handle

    def deaf_to_takeoff(now, pkt):
        if pkt.dtype == F.COMMAND and pkt.payload == bytes([F.CMD_FLIGHT_EVENT, F.EVENT_TAKEOFF]):
            return
        orig(now, pkt)

    monkeypatch.setattr(r.fake, "_handle", deaf_to_takeoff)
    runner, result = r.fly(phase("hover", TAKEOFF, hover(), LAND))
    assert result.ended == "error" and "TakeOff" in result.notes
    assert r.fake.estops == 0       # it is on the ground and Ready: no e-stop needed
    assert r.writer.meta["segments"][0]["ok"] is False


def test_takeoff_is_refused_unless_the_drone_is_ready_on_the_ground(rig):
    r = rig()
    with r.fake._lock:
        r.fake.flight = F.FLIGHT
    runner, result = r.fly(phase("hover", TAKEOFF, hover(), LAND))
    assert result.ended == "error" and "Ready" in result.notes
    assert not [p for p in r.fake.sent(F.COMMAND) if p.payload == bytes([F.CMD_FLIGHT_EVENT, F.EVENT_TAKEOFF])]


# ---------------------------------------------------------------- moves and turns

def move(direction="forward", cm=30, speed=0.5, rest=0.2, sid="move"):
    return {"id": sid, "kind": "move", "direction": direction, "distance_cm": cm, "speed_m_s": speed,
            "rest_s": rest}


def positions(pkts):
    return [struct.unpack("<4f2h", p.payload) for p in pkts if p.dtype == F.CONTROL and len(p.payload) == 20]


def test_a_move_that_starts_is_sent_once(rig):
    r = rig()
    runner, result = r.fly(phase("moves", TAKEOFF, move("left", 30), LAND))
    assert result.ended == "done"
    sent = positions(r.fake.sent())
    assert len(sent) == 1
    x, y, z, v, heading, rot = sent[0]
    assert (x, round(y, 3), z, v, heading, rot) == (0.0, 0.3, 0.0, 0.5, 0, 0)
    seg = r.writer.meta["segments"][1]
    # library: 0.1 s, the look, then distance / speed + 1 s (shortened here to + 0.1 s), then the rest
    assert seg["t_end"] - seg["t_start"] == pytest.approx(0.1 + 0.6 + 0.1 + 0.2, abs=0.15)


def test_a_lost_move_is_resent_only_after_two_answered_looks(rig, monkeypatch):
    r = rig()
    orig = r.fake._handle
    dropped = []

    def lose_first_move(now, pkt):
        if pkt.dtype == F.CONTROL and len(pkt.payload) == 20 and not dropped:
            dropped.append(now)
            return
        orig(now, pkt)

    monkeypatch.setattr(r.fake, "_handle", lose_first_move)
    runner, result = r.fly(phase("moves", TAKEOFF, move("forward", 30), LAND))
    assert result.ended == "done"
    sent = [p for p in r.fake.sent() if p.dtype == F.CONTROL and len(p.payload) == 20]
    assert len(sent) == 2
    looks = [p for p in r.fake.sent(F.REQUEST) if p.payload[0] == F.STATE and sent[0].t < p.t < sent[1].t]
    assert len(looks) >= 2


def test_a_move_that_never_starts_gives_up_with_capped_copies_and_lands(rig, monkeypatch):
    r = rig()
    orig = r.fake._handle

    def no_moves(now, pkt):
        if pkt.dtype == F.CONTROL and len(pkt.payload) == 20:
            return
        orig(now, pkt)

    monkeypatch.setattr(r.fake, "_handle", no_moves)
    runner, result = r.fly(phase("moves", TAKEOFF, move("forward", 30), LAND))
    assert result.ended == "error" and "move" in result.notes.lower()
    assert 1 <= len(positions(r.fake.sent())) <= flight.MOVE_MAX_COPIES
    assert r.fake.landings == 1


def test_a_turn_runs_the_library_loop_left_then_right(rig):
    r = rig()
    turns = [{"id": "left", "kind": "turn", "degrees": 90, "rest_s": 0.1},
             {"id": "right", "kind": "turn", "degrees": -90, "rest_s": 0.1}]
    runner, result = r.fly(phase("turns", TAKEOFF, *turns, LAND))
    assert result.ended == "done", result.notes
    yaws = [s[2] for s in controls(r.fake.sent()) if s[2] != 0]
    assert yaws and max(yaws) <= 100 and min(yaws) >= -100
    first_neg = next(i for i, y in enumerate(yaws) if y < 0)
    assert all(y > 0 for y in yaws[:first_neg]) and all(y < 0 for y in yaws[first_neg:])
    assert 5 <= abs(yaws[first_neg - 1]) < 100     # slows down near the target, at least 5 %
    segs = r.writer.meta["segments"]
    assert [s["id"] for s in segs][1:3] == ["turns.left", "turns.right"] and segs[1]["ok"]


def test_a_turn_without_motion_replies_centres_and_lands(rig):
    r = rig(lose=lambda kind: kind == F.MOTION)
    runner, result = r.fly(phase("turns", TAKEOFF, {"id": "left", "kind": "turn", "degrees": 360}, LAND))
    assert result.ended == "error" and "Motion" in result.notes
    assert r.fake.landings == 1
    seg = r.writer.meta["segments"][1]
    assert seg["ok"] is False


# ---------------------------------------------------------------- ground truth

def test_truth_after_a_move_phase(rig):
    r = rig()
    got = []

    def truth(seg_id, commanded, estimated):
        got.append((seg_id, commanded, estimated))
        return [98.0, -3.0], "tape"

    ph = phase("moves", TAKEOFF, move("backward", 20, sid="pre"), move("forward", 50), LAND,
               {"id": "truth", "kind": "truth", "move_segment": "move"})
    runner, result = r.fly(ph, truth=truth)
    assert result.ended == "done"
    (rec,) = r.writer.meta["truth"]
    assert rec["segment"] == "moves.move" and rec["commanded_cm"] == [30.0, 0.0, 0.0]
    assert rec["measured_cm"] == [98.0, -3.0] and rec["notes"] == "tape"
    assert rec["estimated_cm"][0] == pytest.approx(30.0, abs=3.0)
    assert ("truth", "moves.move") in r.events()
    assert [s["id"] for s in r.writer.meta["segments"]][-1] == "moves.truth"


def test_truth_can_be_skipped(rig):
    r = rig()
    ph = phase("moves", TAKEOFF, move("forward", 20), LAND, {"id": "truth", "kind": "truth", "move_segment": "move"})
    runner, result = r.fly(ph, truth=lambda *a: (None, "skipped"))
    (rec,) = r.writer.meta["truth"]
    assert rec["measured_cm"] is None and rec["notes"] == "skipped"


def test_no_truth_prompt_after_an_aborted_move(rig):
    r = rig()
    asked = []
    runner = r.runner(phase("moves", TAKEOFF, hover(duration=3.0), move(), LAND,
                            {"id": "truth", "kind": "truth", "move_segment": "move"}),
                      truth=lambda *a: asked.append(a) or (None, ""))
    in_thread_after(0.7, lambda: runner.request_abort("abort", "Ctrl+C"))
    result = runner.run()
    assert result.ended == "aborted" and asked == [] and r.writer.meta["truth"] == []


# ---------------------------------------------------------------- pilot pass-through

def test_pilot_passes_the_sticks_through_and_logs_the_delay(rig):
    r = rig()
    r.fake.joystick = (20, 10, 30, -40)          # lx, ly, rx, ry
    ph = phase("pilot", TAKEOFF, {"id": "fly", "kind": "pilot", "duration_s": 1.2}, LAND)
    runner, result = r.fly(ph)
    assert result.ended == "done", result.notes
    sticks = controls(r.fake.sent())
    # roll = right x, pitch = right y, yaw = pilot.yaw_sign * left x, throttle = left y
    assert (30, -40, flight.PILOT_YAW_SIGN * 20, 10) in sticks
    asked = [k for k, dst in r.fake.requests() if k == F.JOYSTICK and dst == F.CONTROLLER]
    assert len(asked) >= 10
    seg = r.writer.meta["segments"][1]
    assert seg["kind"] == "pilot" and seg["ok"] and "delay" in seg["notes"]
    notes = [d for k, d in r.events() if k == "note" and d.startswith("pilot delay")]
    assert len(notes) >= 1


def test_pilot_without_stick_readings_centres_and_lands(rig):
    r = rig(lose=lambda kind: kind == F.JOYSTICK)
    ph = phase("pilot", TAKEOFF, {"id": "fly", "kind": "pilot", "duration_s": 3.0}, LAND)
    runner, result = r.fly(ph)
    assert result.ended == "error" and "stick" in result.notes
    assert r.fake.landings == 1 and r.fake.flight_state() == F.READY


# ---------------------------------------------------------------- same packets as the library

def _kinds(pkts):
    """the distinct commands on the wire in the order they first appear. how many TakeOff or
    (centred Control, Landing) copies go out depends on when the State replies arrive."""
    out = []
    for p in pkts:
        k = (p.dtype, p.payload)
        if p.dtype != F.REQUEST and not p.dropped and k not in out:
            out.append(k)
    return out


def test_takeoff_and_land_send_the_library_packets(rig, monkeypatch):
    """the vendor's takeoff()/land() and ours put the same commands on the wire."""
    real_sleep = time.sleep
    monkeypatch.setattr(time, "sleep", lambda s: real_sleep(0.1 if s >= 4 else s))
    lib = rig()
    lib.link.stop_poller()
    lib.drone.takeoff()
    lib.fake.advance()
    lib.drone.land()
    ours = rig()
    ours.link.stop_poller()
    ours.fly(phase("p", TAKEOFF, LAND))
    assert _kinds(lib.fake.sent()) == _kinds(ours.fake.sent())
