"""conformance: connection group (pair, connect, open, close, disconnect, isOpen, isConnected).

also the headline check from SPEC must-have 3: a student's script, unmodified
and without any test instrumentation, flies the simulator.
"""

import pytest

from cde_harness import assert_between, assert_duration, is_headless, truth_pos

# pair() on the desktop: one State poll answered Ready (0.01 s), Information from
# drone and controller (2 x 0.05 s), speed_change (0.01 + 0.2 s), control_change
# (2 x 0.03 + 0.2 s), headless_change (3 x 0.03 + 0.2 s), a zero Control and 0.2 s.
# that is 1.07 s; every lost first State reply adds 0.1 s + 0.01 s
# (drone.py _open_desktop, protocol.md "Connecting: pair()").
PAIR_S = (1.05, 1.75)


@pytest.mark.covers("pair", "connect", "open", "close", "disconnect", "isOpen", "isConnected")
def test_pair_close_and_reconnect(cde, sim):
    r = cde.run('''
        report("before", is_open=drone.isOpen(), connected=drone.isConnected())
        timed("pair", drone.pair)
        report("paired", is_open=drone.isOpen(), connected=drone.isConnected(),
               flight=drone.get_flight_state(), speed=drone.get_control_speed(),
               info=drone.get_information_data())
        timed("close", drone.close)
        report("closed", is_open=drone.isOpen(), connected=drone.isConnected())
        timed("connect", drone.connect)
        report("connected", is_open=drone.isOpen(), flight=drone.get_flight_state())
        timed("disconnect", drone.disconnect)
        timed("open", drone.open)
        report("reopened", is_open=drone.isOpen(), battery=drone.get_battery())
        drone.close()
    ''', timeout=40)
    assert r.event("before")["is_open"] is False
    assert_duration(r.event("pair"), *PAIR_S, why="the library's own sleeps in pair()")
    paired = r.event("paired")
    assert paired["is_open"] is True
    # desktop _isConnected checks _flagConnected, which only the browser path ever sets:
    # isConnected() is False on the real drone too, so it must be False here
    assert paired["connected"] is False
    assert paired["flight"] == "Ready"
    assert paired["speed"] == 2  # pair() selects speed level 2
    info = paired["info"]
    assert info[1].startswith("Drone_8_Drone") or info[1].startswith("Drone_12_Drone"), info
    assert info[3].startswith("Drone_4_Controller") or info[3].startswith("Drone_12_Controller"), info
    assert info[2].strip().count(".") == 2, "firmware version like '25.2.1 ': {!r}".format(info[2])

    # disconnect: sleep 0.1 s, join the receive thread for up to 1 s (it sits in a blocking
    # read when nothing arrives), close, sleep 0.2 s (drone.py _disconnect_desktop)
    assert_duration(r.event("close"), 0.29, 1.6, "the library's own sleeps in disconnect()")
    assert r.event("closed")["is_open"] is False
    assert_duration(r.event("connect"), *PAIR_S, why="a second pair on a freed port")
    assert r.event("connected")["flight"] == "Ready"
    assert r.event("reopened")["is_open"] is True
    assert r.stdout.count("Connected to CoDrone EDU") == 3
    assert r.stdout.count("[codrone-sim] Flying the SIMULATOR (drone 1)") == 3
    assert "Detected CoDrone EDU controller at port SIM-DRONE-1" in r.stdout
    battery = r.event("reopened")["battery"]
    assert_between(battery, 1, 100, "battery after reconnect")

    snap = sim.snapshot(1)  # pair() left speed 2, Position mode, headless Normal
    assert snap["speed_level"] == 2
    assert "position" in str(snap["control_mode"]).lower()
    assert not is_headless(snap)


STUDENT_SCRIPT = """
from codrone_edu.drone import *

drone = Drone()
drone.pair()
drone.takeoff()
drone.hover(1)
drone.land()
drone.close()
"""


def test_an_unmodified_student_script_flies_the_simulator(cde, sim):
    before = sim.snapshot(1)
    r = cde.run(STUDENT_SCRIPT, raw=True, timeout=40)
    assert "Connected to CoDrone EDU" in r.stdout
    states = r.states()
    assert "TakeOff" in states and "Flight" in states and "Landing" in states, states
    assert states[-1] == "Ready", states
    peak = max(truth_pos(s)[2] for _, s in r.samples if s["_drone"] == 1)
    assert_between(peak, 0.6, 1.0, "highest true height (m)")
    after = sim.snapshot(1)
    assert _count(after, "takeoff") == _count(before, "takeoff") + 1


@pytest.mark.drones(2)
def test_drone_2_only_sees_its_own_script(cde, sim):
    r = cde.run('''
        drone.pair()
        drone.speed_change(3)
        report("speed", speed=drone.get_control_speed())
        drone.close()
    ''', drone=2)
    assert "Detected CoDrone EDU controller at port SIM-DRONE-2" in r.stdout
    assert r.event("speed")["speed"] == 3
    assert sim.snapshot(2)["speed_level"] == 3
    assert sim.snapshot(1)["speed_level"] != 3, "drone 1 must not hear drone 2's script"


@pytest.mark.drones(2)
def test_two_scripts_fly_two_drones_at_once(cde, sim):
    import threading

    results, errors = {}, []

    def fly(drone_id, level):
        try:
            results[drone_id] = cde.run('''
                drone.pair()
                drone.speed_change({level})
                drone.takeoff()
                report("up", flight=drone.get_flight_state())
                drone.land()
                drone.close()
            '''.format(level=level), drone=drone_id, timeout=40)
        except BaseException as e:  # noqa: BLE001 - re-raised in the test thread
            errors.append(e)

    threads = [threading.Thread(target=fly, args=(1, 1)), threading.Thread(target=fly, args=(2, 3))]
    for t in threads:
        t.start()
    for t in threads:
        t.join(60)
    if errors:
        raise errors[0]
    assert results[1].event("up")["flight"] == "Flight"
    assert results[2].event("up")["flight"] == "Flight"
    assert sim.snapshot(1)["speed_level"] == 1
    assert sim.snapshot(2)["speed_level"] == 3


def _library_knows_jrotc_p3():
    system = pytest.importorskip("codrone_edu.system")
    return hasattr(system.ModelNumber, "Drone_12_Drone_P3")


@pytest.mark.edition("jrotc")
def test_jrotc_edition_is_recognised_by_the_library(cde):
    if not _library_knows_jrotc_p3():
        # the JROTC edition answers Drone_12_Drone_P3 (0x000C1003). codrone-edu 2.10 has no such
        # ModelNumber, so its receive thread dies parsing Information, as it would on that drone
        pytest.skip("this codrone-edu predates Drone_12_Drone_P3, the model the JROTC edition reports")
    r = cde.run('''
        timed("pair", drone.pair)
        info = drone.get_information_data()
        # is_jrotc_drone is new in codrone-edu 2.11; 2.10 compares with Drone_12_Drone_P1
        jrotc = globals().get("is_jrotc_drone", lambda m: m == ModelNumber.Drone_12_Drone_P1)(info[1])
        report("info", model=info[1], jrotc=jrotc, address=drone.get_address_data())
        timed("speed", drone.speed_change, 1)
        drone.close()
    ''')
    info = r.event("info")
    assert info["model"].startswith("Drone_12_Drone"), info
    if info["jrotc"]:
        assert "Connected to CoDrone EDU (JROTC ed.)." in r.stdout
        # JROTC: speed_change sleeps 0.03 s instead of 0.01 s (drone.py _speed_change_desktop)
        assert_duration(r.event("speed"), 0.03, 0.08, "JROTC speed_change sleep")
    else:  # codrone-edu 2.10 only knows Drone_12_Drone_P1 as JROTC
        assert "Connected to CoDrone EDU." in r.stdout


def _count(snap, kind):
    counts = snap.get("counts", {})
    for key in (kind, kind + "s", "count_" + kind, kind + "_count"):
        if key in counts:
            return counts[key]
    raise KeyError("no {} count in {}".format(kind, counts))
