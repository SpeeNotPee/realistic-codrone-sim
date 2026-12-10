"""conformance: flight group.

every expected duration below is the library's own sleeps (read in
codrone_edu/drone.py, desktop paths) plus the drone timing measured on the
real CoDrone EDU (docs/hardware-notes.md), with a tolerance. lower bounds are
tight on purpose: a call that returns faster than the library's sleeps means
the emulator answered something the real drone wouldn't (e.g. TakeOff at once).
"""

import pytest

from cde_harness import (assert_between, assert_duration, estimate_pos, flight_state, is_headless, is_subsequence,
                         motor_duties, movement_state, truth_pos, yaw_deg)

# takeoff(): 3 zero Controls (3 x hover(0.01)), TakeOff resent every ~20 ms until State
# reads TakeOff, then sleep(4). hardware-notes: Ready -> TakeOff about 0.5 s after the
# command, so 0.03 + ~0.5 + 4.0 s. TakeOff then lasts 1.1 to 2.2 s before Flight.
TAKEOFF_S = (4.4, 5.2)
TAKEOFF_STATE_AFTER_S = (0.3, 0.9)
TAKEOFF_TO_FLIGHT_S = (1.0, 2.6)
# land(): 3 zero Controls, 2 Position + 1 Motion request (0.01 s each), Landing resent until
# State reads Landing, then sleep(4). hardware-notes: Landing -> Ready 1.2 to 1.8 s.
LAND_S = (4.05, 4.7)
LANDING_TO_READY_S = (0.8, 2.2)
# move_* (desktop): one ControlPosition, sleep(0.1), resend every 0.1 s until Moving, then
# sleep(distance / speed + 1.0). each lost State reply adds 0.11 s.
MOVE_TAIL_S = 1.0
# hover height: hardware-notes, settles at 73 to 77 cm after peaking near 85 cm.
HOVER_HEIGHT_M = (0.6, 0.95)

POS_TOL_M = {"ideal": 0.06, "realistic": 0.20}
YAW_TOL_DEG = {"ideal": 15, "realistic": 25}
TAKEOFF = "drone.pair()\ntimed('takeoff', drone.takeoff)\n"
LAND = "\ntimed('land', drone.land)\ndrone.close()\n"


def first_after(r, start, state, key=flight_state):
    return r.first_time(lambda s: s["_drone"] == 1 and key(s) == state, start)


def truth_at(r, when):
    return truth_pos(r.snap_at(when))


def check_takeoff(r):
    ev = r.event("takeoff")
    assert_duration(ev, *TAKEOFF_S, why="TakeOff seen ~0.5 s after the command, then sleep(4)")
    t_takeoff = first_after(r, ev["start"], "TakeOff")
    assert t_takeoff is not None, "never reported TakeOff: {}".format(r.states(ev))
    assert_between(t_takeoff - ev["start"], *TAKEOFF_STATE_AFTER_S, what="Ready -> TakeOff delay (s)")
    t_flight = first_after(r, t_takeoff, "Flight")
    assert t_flight is not None, "never reached Flight: {}".format(r.states(ev))
    assert_between(t_flight - t_takeoff, *TAKEOFF_TO_FLIGHT_S, what="TakeOff -> Flight (s)")
    assert is_subsequence(["Ready", "TakeOff", "Flight"], r.states(ev, before=0.2)), r.states(ev)


def check_land(r):
    ev = r.event("land")
    assert_duration(ev, *LAND_S, why="Landing seen promptly, then sleep(4)")
    t_landing = first_after(r, ev["start"], "Landing")
    assert t_landing is not None, "never reported Landing: {}".format(r.states(ev))
    assert t_landing - ev["start"] < 0.5, "Landing reported {:.2f} s after land()".format(t_landing - ev["start"])
    t_ready = first_after(r, t_landing, "Ready")
    assert t_ready is not None, "never back to Ready: {}".format(r.states(ev))
    assert_between(t_ready - t_landing, *LANDING_TO_READY_S, what="Landing -> Ready (s)")
    assert truth_at(r, ev["end"])[2] < 0.05, "still in the air after land()"


@pytest.mark.parametrize("realism", ["ideal", "realistic"])
@pytest.mark.covers("takeoff", "hover", "land")
def test_takeoff_hover_land(cde, realism):
    r = cde.run(TAKEOFF + '''
report("airborne", flight=flight_now(), movement=latest(drone.get_state_data)[7],
       height=latest(drone.get_range_data)[2] / 10.0, z=pos_cm()[2], counts=fresh(drone.get_count_data))
timed("hover", drone.hover, 2)
timed("land", drone.land)
report("landed", flight=flight_now(), counts=latest(drone.get_count_data))
drone.close()
''', timeout=45)
    check_takeoff(r)
    up = r.event("airborne")
    assert up["flight"] == "Flight"  # TakeOff lasts at most ~2.2 s, takeoff() waits 4 s
    assert_between(up["height"] / 100.0, *HOVER_HEIGHT_M, what="bottom range after takeoff (m)")
    assert_between(up["z"] / 100.0, *HOVER_HEIGHT_M, what="position z after takeoff (m)")
    hover = r.event("hover")
    assert_duration(hover, 2.0, 2.15, "hover(2) = one zero Control + sleep(2)")
    heights = [truth_pos(s)[2] for s in r.window(hover)]
    spread = {"ideal": 0.03, "realistic": 0.12}[realism]
    assert max(heights) - min(heights) <= spread, "height wandered {:.3f} m in hover".format(
        max(heights) - min(heights))
    check_land(r)
    landed = r.event("landed")
    assert landed["flight"] == "Ready"
    assert landed["counts"][2] == up["counts"][2], "takeoff count changed during landing"
    assert landed["counts"][3] >= 1, "landing count did not go up"


@pytest.mark.covers("emergency_stop")
def test_emergency_stop_cuts_the_motors(cde):
    r = cde.run(TAKEOFF + '''
timed("estop", drone.emergency_stop)
time.sleep(2)
# flight_now(): a fresh reply, not the library's cache (a late reply on a busy machine
# leaves the cached Flight in place, the same as a lost reply on the real link)
report("after", flight=flight_now(), height=drone.get_height())
drone.close()
''', timeout=30)
    check_takeoff(r)
    stop = r.event("estop")
    # 3 x hover(0.01) then one Stop command, no waiting (drone.py _emergency_stop_desktop)
    assert_duration(stop, 0.03, 0.12, "three zero Controls and a Stop")
    # free fall from ~0.75 m takes ~0.4 s; give the motors' spin-down some room
    t_floor = r.first_time(lambda s: truth_pos(s)[2] < 0.03, stop["start"])
    assert t_floor is not None and t_floor - stop["start"] < 1.2, "the drone did not drop"
    assert "Stop" in r.states(stop, after=1.5) or r.event("after")["flight"] == "Ready"
    assert r.event("after")["flight"] in ("Ready", "Stop")


@pytest.mark.covers("stop_motors")
def test_stop_motors_is_an_emergency_stop(cde):
    r = cde.run(TAKEOFF + '''
timed("stop", drone.stop_motors)
time.sleep(2)
report("after", flight=flight_now())
drone.close()
''', timeout=30)
    assert_duration(r.event("stop"), 0.03, 0.12, "same as emergency_stop()")
    t_floor = r.first_time(lambda s: truth_pos(s)[2] < 0.03, r.event("stop")["start"])
    assert t_floor is not None and t_floor - r.event("stop")["start"] < 1.2


@pytest.mark.parametrize("realism", ["ideal", "realistic"])
@pytest.mark.covers("set_roll", "set_pitch", "set_yaw", "set_throttle", "move", "get_move_values",
                    "print_move_values", "reset_move_values", "reset_move")
def test_sticks_with_move(cde, realism):
    r = cde.run(TAKEOFF + '''
def pose():
    x, y, z = pos_cm()
    return dict(x=x, y=y, z=z, yaw=yaw_now())

report("start", **pose())
drone.set_roll(0); drone.set_yaw(0); drone.set_throttle(0); drone.set_pitch(30)
report("values", v=drone.get_move_values())
drone.print_move_values()  # before move(): hover() and sendControl overwrite the values
timed("move_pitch", drone.move, 1)
drone.hover(1.2)
report("after_pitch", **pose())
timed("reset", drone.reset_move_values)
report("values_reset", v=drone.get_move_values())
drone.set_roll(-30)
timed("move_roll", drone.move, 1)
drone.reset_move()
drone.hover(1.2)
report("after_roll", **pose())
drone.set_roll(0); drone.set_throttle(40)
timed("move_throttle", drone.move, 0.7)
drone.reset_move_values()
drone.hover(1.2)
report("after_throttle", **pose())
drone.set_throttle(0); drone.set_yaw(50)
timed("move_yaw", drone.move, 1)
drone.reset_move_values()
drone.hover(1.2)
report("after_yaw", **pose())
drone.set_roll(500); drone.set_pitch(-500)
report("clamped", v=drone.get_move_values())
drone.set_roll(0); drone.set_pitch(0); drone.set_yaw(0)
timed("move_once", drone.move)
''' + LAND, timeout=60)
    check_takeoff(r)
    assert r.event("values")["v"] == [0, 30, 0, 0]  # roll, pitch, yaw, throttle
    assert r.event("values_reset")["v"] == [0, 0, 0, 0]
    assert r.event("clamped")["v"] == [100, -100, 0, 0]  # set_* clamp to -100..100
    assert "0 30 0 0" in r.stdout  # print_move_values
    for name, seconds in (("move_pitch", 1), ("move_roll", 1), ("move_throttle", 0.7), ("move_yaw", 1)):
        # move(d): sendControl every 3 ms for d seconds (drone.py _sendControlWhile_desktop)
        assert_duration(r.event(name), seconds, seconds + 0.08, "Control resent for {} s".format(seconds))
    assert_duration(r.event("move_once"), 0.003, 0.05, "move() without a duration sends once")
    assert_duration(r.event("reset"), 0.03, 0.08, "reset_move_values = 3 x hover(0.01)")
    s, p, rl, t, y = (r.event(n) for n in ("start", "after_pitch", "after_roll", "after_throttle", "after_yaw"))
    # positive pitch flies forward (+x), negative roll flies left (+y, y is left),
    # positive throttle climbs, positive yaw turns left (angle_z goes up, see turn_degree)
    assert p["x"] - s["x"] > 10, "pitch 30 for 1 s moved {:.1f} cm forward".format(p["x"] - s["x"])
    assert abs(p["y"] - s["y"]) < 15
    assert rl["y"] - p["y"] > 10, "roll -30 for 1 s moved {:.1f} cm left".format(rl["y"] - p["y"])
    assert t["z"] - rl["z"] > 8, "throttle 40 for 0.7 s climbed {:.1f} cm".format(t["z"] - rl["z"])
    turned = (y["yaw"] - t["yaw"] + 180) % 360 - 180
    assert turned > 10, "yaw 50 for 1 s turned {} degrees".format(turned)


@pytest.mark.covers("go")
def test_go_in_every_direction(cde):
    r = cde.run(TAKEOFF + '''
for direction in ("forward", "backward", "left", "right", "up", "down"):
    a = pos_cm()
    timed("go_" + direction, drone.go, direction, 30, 0.6)
    drone.hover(0.6)
    b = pos_cm()
    report("moved_" + direction, d=[b[i] - a[i] for i in range(3)])
timed("go_bad", drone.go, "sideways", 30, 0.6)
''' + LAND, timeout=60)
    check_takeoff(r)
    for direction in ("forward", "backward", "left", "right", "up", "down"):
        # go(): zero the sticks, move(duration), then hover(0.8) (drone.py _go_desktop)
        assert_duration(r.event("go_" + direction), 1.4, 1.5, "move(0.6) + hover(0.8)")
    axis_sign = {"forward": (0, 1), "backward": (0, -1), "left": (1, 1), "right": (1, -1),
                 "up": (2, 1), "down": (2, -1)}
    for direction, (axis, sign) in axis_sign.items():
        moved = r.event("moved_" + direction)["d"][axis] * sign
        assert moved > 5, "go({!r}) moved {:.1f} cm the right way".format(direction, moved)
    assert "Invalid arguments" in r.stdout  # an unknown direction warns and returns at once
    assert r.event("go_bad")["dt"] < 0.05


@pytest.mark.parametrize("realism", ["ideal", "realistic"])
@pytest.mark.covers("move_forward", "move_backward", "move_left", "move_right", "move_upward",
                    "move_downward")
def test_position_moves(cde, realism):
    r = cde.run(TAKEOFF + '''
pos = pos_cm  # a lost reply would make the library return a stale position

moves = [("forward", drone.move_forward, (0.3, "m")), ("backward", drone.move_backward, (1, "ft")),
         ("left", drone.move_left, (12, "in")), ("right", drone.move_right, (30, "cm")),
         ("upward", drone.move_upward, (20, "cm")), ("downward", drone.move_downward, (20, "cm"))]
for name, fn, args in moves:
    a = pos()
    timed(name, fn, *args)
    b = pos()
    report("moved_" + name, d=[b[i] - a[i] for i in range(3)])
a = pos()
timed("fast", drone.move_forward, 50, "cm", 1.0)
report("moved_fast", d=[pos()[i] - a[i] for i in range(3)])
timed("bad_unit", drone.move_forward, 1, "yards")
''' + LAND, timeout=70)
    check_takeoff(r)
    tol = POS_TOL_M[realism] * 100
    expected = {"forward": (0, 30.0), "backward": (0, -30.48), "left": (1, 30.48),
                "right": (1, -30.0), "upward": (2, 20.0), "downward": (2, -20.0)}
    for name, (axis, cm) in expected.items():
        ev = r.event(name)
        d = abs(cm) / 100.0
        low = 0.1 + 0.01 + d / 0.5 + MOVE_TAIL_S
        assert_duration(ev, low, low + 0.4, "sleep(0.1), poll Moving, sleep(d/v + 1)")
        moved = r.event("moved_" + name)["d"]
        assert abs(moved[axis] - cm) <= tol, "{} moved {} (cm), wanted {} on axis {}".format(name, moved, cm, axis)
        others = [abs(moved[i]) for i in range(3) if i != axis]
        assert max(others) <= tol, "{} drifted sideways: {}".format(name, moved)
        # Moving while the move runs, Hovering again before the 1 s tail wait ends
        seen = r.states(ev, key=movement_state)
        assert "Moving" in seen, "{}: movement states {}".format(name, seen)
        assert seen[-1] != "Moving", "{} still Moving when the call returned: {}".format(name, seen)
    fast = r.event("fast")
    assert_duration(fast, 0.11 + 0.5 + MOVE_TAIL_S, 0.11 + 0.5 + MOVE_TAIL_S + 0.4, "50 cm at 1 m/s")
    assert abs(r.event("moved_fast")["d"][0] - 50) <= tol
    assert "Not a valid unit" in r.stdout
    assert r.event("bad_unit")["dt"] < 0.05
    # the library's estimate and the true pose agree in ideal mode
    end = r.snap_at(r.event("fast")["end"])
    if realism == "ideal":
        assert all(abs(a - b) < 0.03 for a, b in zip(truth_pos(end), estimate_pos(end)))


@pytest.mark.covers("move_distance", "sendControlPosition")
def test_move_distance_and_raw_position_command(cde):
    r = cde.run(TAKEOFF + '''
pos = pos_cm

a = pos()
timed("move_distance", drone.move_distance, 0.3, 0.2, 0.1, 0.5)
report("moved", d=[pos()[i] - a[i] for i in range(3)])
a = pos()
timed("raw", drone.sendControlPosition, -0.3, 0.0, 0.0, 0.5, 0, 0)
time.sleep(2.0)
report("raw_moved", d=[pos()[i] - a[i] for i in range(3)])
report("rejected", value=drone.sendControlPosition(0.3, 0, 0, 0.5, 1.5, 0))
''' + LAND, timeout=45)
    check_takeoff(r)
    # move_distance: sleep(0.1), State poll (not Moving yet, nothing sent), send + sleep(0.1),
    # poll again (Moving), then sleep(sqrt(x2+y2+z2)/v + 1.25)
    d = (0.3 ** 2 + 0.2 ** 2 + 0.1 ** 2) ** 0.5
    low = 0.1 + 0.01 + 0.1 + 0.01 + d / 0.5 + 1.25
    assert_duration(r.event("move_distance"), low, low + 0.45, "move_distance's own waits")
    moved = r.event("moved")["d"]
    for got, want in zip(moved, (30, 20, 10)):
        assert abs(got - want) <= 6, "move_distance moved {}".format(moved)
    assert r.event("raw")["dt"] < 0.05  # one packet, no waiting
    assert abs(r.event("raw_moved")["d"][0] + 30) <= 6
    assert r.event("rejected")["value"] is None  # a float heading is refused by the library itself


@pytest.mark.covers("send_absolute_position", "set_waypoint", "goto_waypoint", "reset_previous_land")
def test_absolute_position_and_waypoints(cde):
    r = cde.run(TAKEOFF + '''
drone.set_waypoint()
z0 = latest(drone.get_position_data)[3]
timed("abs1", drone.send_absolute_position, 0.4, 0.0, z0 + 0.05, 0.5, 0, 0)
report("p1", p=latest(drone.get_position_data)[1:4])
drone.set_waypoint()
timed("abs2", drone.send_absolute_position, 0.4, 0.3, z0 + 0.05, 0.5, 0, 0)
report("p2", p=latest(drone.get_position_data)[1:4])
timed("goto", drone.goto_waypoint, drone.waypoint_data[0], 0.5)
report("p3", p=latest(drone.get_position_data)[1:4], waypoints=drone.waypoint_data)
timed("bad_abs", drone.send_absolute_position, "far", 0, 0, 0.5, 0, 0)
''' + LAND + '''
report("prev_land", value=list(drone.previous_land))
drone.reset_previous_land()
report("prev_land_reset", value=list(drone.previous_land))
''', timeout=60)
    check_takeoff(r)
    # send_absolute_position: 3 x (Position + Motion request + 0.05 s), one send, sleep(0.1),
    # poll until Moving, then sleep(wait + 1.25) with wait = d/v + 1 (drone.py, desktop path)
    for name, d in (("abs1", (0.4 ** 2 + 0.05 ** 2) ** 0.5), ("abs2", 0.3)):
        low = 3 * (0.02 + 0.05) + 0.1 + 0.01 + d / 0.5 + 1 + 1.25
        assert_duration(r.event(name), low, low + 0.45, "send_absolute_position's own waits")
    p1, p2, p3 = (r.event(n)["p"] for n in ("p1", "p2", "p3"))
    assert abs(p1[0] - 0.4) < 0.06 and abs(p1[1]) < 0.06
    assert abs(p2[0] - 0.4) < 0.06 and abs(p2[1] - 0.3) < 0.06
    # goto_waypoint: 2 Position requests, one send, sleep(d/v + 1). no state check at all
    assert_duration(r.event("goto"), 0.02 + 0.5 / 0.5 + 1, 0.02 + 0.5 / 0.5 + 1 + 0.2, "goto_waypoint's sleep")
    start = r.event("p3")["waypoints"][0]
    assert abs(p3[0] - start[0]) < 0.08 and abs(p3[1] - start[1]) < 0.08
    assert "positionX must be an int or float" in r.stdout
    assert r.event("prev_land_reset")["value"] == [0, 0, 0]


@pytest.mark.parametrize("realism", ["ideal", "realistic"])
@pytest.mark.covers("turn", "turn_degree", "turn_direction", "turn_left", "turn_right")
def test_turns(cde, realism):
    r = cde.run(TAKEOFF + '''
yaw = yaw_now  # a lost reply would make get_angle_z() return a stale angle

for name, call in (("turn_left", lambda: drone.turn_left(90)),
                   ("turn_right", lambda: drone.turn_right(90)),
                   ("turn_degree", lambda: drone.turn_degree(45)),
                   ("turn_direction", lambda: drone.turn_direction(-45)),
                   ("turn", lambda: drone.turn(30, 1))):
    a = yaw()
    timed(name, call)
    report("yaw_" + name, before=a, after=yaw())
timed("turn_once", drone.turn, -30)
drone.hover(1)
''' + LAND, timeout=60)
    check_takeoff(r)
    tol = YAW_TOL_DEG[realism]

    def turned(name):
        ev = r.event("yaw_" + name)
        return (ev["after"] - ev["before"] + 180) % 360 - 180

    # turn_left/right -> turn_direction: hover(0.1), loop up to 3 s adding up |delta yaw| until
    # the angle is covered, hover(0.1), then hover(0.8)
    assert abs(turned("turn_left") - 90) <= tol
    assert abs(turned("turn_right") + 90) <= tol
    assert abs(turned("turn_direction") + 45) <= tol
    for name in ("turn_left", "turn_right", "turn_direction"):
        assert_duration(r.event(name), 1.1, 0.1 + 3.0 + 0.9 + 0.3, "turn_direction's loop and hovers")
    # turn_degree(45): P control towards absolute 45 deg for up to 3 s, then hover(0.05); it
    # stops pushing inside ~3.6 deg (int(error / 3.6)), so the error stays small
    final = r.event("yaw_turn_degree")["after"]
    assert abs(final - 45) <= {"ideal": 6, "realistic": 12}[realism], "turn_degree(45) ended at {}".format(final)
    assert_duration(r.event("turn_degree"), 0.06, 3.35, "turn_degree's 3 s timeout")
    # turn(30, 1): yaw 30 for 1 s, then hover(0.5); positive yaw turns left
    assert_duration(r.event("turn"), 1.5, 1.6, "Control for 1 s + hover(0.5)")
    assert turned("turn") > 5
    assert r.event("turn_once")["dt"] < 0.05


def _add_wall(distance):
    def handler(sim):
        sim.call("clear_walls")
        return sim.call("add_wall", drone=1, distance_m=distance)
    return handler


@pytest.mark.covers("detect_wall", "avoid_wall", "keep_distance")
def test_wall_functions(cde):
    r = cde.run(TAKEOFF + '''
report("clear", front=drone.get_front_range(), wall=drone.detect_wall())
checkpoint("wall_40cm")
time.sleep(0.1)
report("near", front=drone.get_front_range(), wall=drone.detect_wall(), wall_30=drone.detect_wall(30))
checkpoint("wall_120cm")
time.sleep(0.1)
report("far", front=drone.get_front_range())
timed("avoid_wall", drone.avoid_wall)
time.sleep(1)
report("after_avoid", front=drone.get_front_range())
timed("keep_distance", drone.keep_distance, 2, 50)
time.sleep(1)
report("after_keep", front=drone.get_front_range())
checkpoint("no_wall")
''' + LAND, timeout=60, handlers={
        "wall_40cm": _add_wall(0.4),
        "wall_120cm": _add_wall(1.2),
        "no_wall": lambda sim: sim.call("clear_walls"),
    })
    check_takeoff(r)
    clear = r.event("clear")
    # nothing in view reads ~999.9 cm on the real drone (hardware-notes), never under 150
    assert clear["front"] > 150 and clear["wall"] is False
    near = r.event("near")
    assert_between(near["front"], 30, 50, "front range with a wall 40 cm ahead (cm)")
    assert near["wall"] is True and near["wall_30"] is False
    assert_between(r.event("far")["front"], 105, 135, "front range with a wall 120 cm ahead (cm)")
    # avoid_wall(timeout=2, distance=70): P control on pitch until 20 readings inside 70 +- 20 cm
    assert_duration(r.event("avoid_wall"), 0.3, 2.15, "avoid_wall's 2 s timeout")
    assert_between(r.event("after_avoid")["front"], 35, 100, "distance after avoid_wall (cm)")
    # keep_distance always runs its whole timeout
    assert_duration(r.event("keep_distance"), 2.0, 2.15, "keep_distance(2) runs 2 s")
    assert_between(r.event("after_keep")["front"], 30, 75, "distance after keep_distance(50) (cm)")


@pytest.mark.covers("flip", "sendFlip")
def test_flip_and_the_low_battery_refusal(cde):
    r = cde.run(TAKEOFF + '''
timed("flip", drone.flip, "back")
time.sleep(3)
report("after_flip", flight=flight_now())
timed("flip_bad", drone.flip, "sideways")  # checked after the battery, so only above 50 %
checkpoint("battery_40")
time.sleep(0.5)
report("battery", value=latest(drone.get_state_data)[6])
timed("flip_low", drone.flip, "front")
checkpoint("refusal_sounds")
time.sleep(1)
drone.sendFlip(FlightEvent.FlipLeft)
time.sleep(3)
''' + LAND, timeout=60, handlers={"battery_40": lambda sim: sim.call("set_battery", drone=1, pct=40),
                                  "refusal_sounds": lambda sim: sim.call("sounds", drone=1)})
    check_takeoff(r)
    flip = r.event("flip")
    # flip(): one State request (0.01 s) for the battery, then FlipRear with no waiting
    assert_duration(flip, 0.01, 0.06, "flip() returns at once")
    states = r.states(flip, after=3)
    assert "Flip" in states, "no Flip state after flip(): {}".format(states)
    assert states[-1] == "Flight", states
    assert r.event("after_flip")["flight"] == "Flight"
    assert r.event("battery")["value"] < 50
    low = r.event("flip_low")
    # under 50 %: a warning and four controller beeps of 100, 100, 100 and 150 ms
    assert_duration(low, 0.45, 0.6, "four controller_buzzer notes")
    assert "Unable to perform flip" in r.stdout
    assert "Flip" not in r.states(low, after=1)
    assert "Invalid flip direction." in r.stdout
    assert r.event("flip_bad")["dt"] < 0.06
    tones = [(e["value"], e["time_ms"]) for e in r.checkpoint("refusal_sounds")["events"]
             if e["device"] == "controller" and e["kind"] == "buzzer"]
    assert tones[-4:] == [(587, 100), (554, 100), (523, 100), (494, 150)], tones


SHAPES_A = ["square", "triangle", "triangle_turn", "sway"]
SHAPES_B = ["spiral", "circle", "circle_turn"]


@pytest.mark.covers(*SHAPES_A)
def test_shapes_square_triangle_sway(cde):
    r = cde.run(TAKEOFF + '''
timed("square", drone.square, 40, 0.5, 1)
drone.hover(0.5)
timed("triangle", drone.triangle, 40, 0.5, -1)
drone.hover(0.5)
timed("triangle_turn", drone.triangle_turn, 40, 0.5, 1)
drone.hover(0.5)
timed("sway", drone.sway, 30, 0.5, 1)
drone.hover(0.5)
''' + LAND, timeout=60)
    check_takeoff(r)
    # each side is sendControlWhile(seconds) plus a 50 ms counter-stick (drone.py _square_desktop)
    expected = {"square": 4 * 0.55, "triangle": 3 * 0.55, "triangle_turn": 3 * 0.5, "sway": 4 * 0.5}
    for name, seconds in expected.items():
        ev = r.event(name)
        assert_duration(ev, seconds, seconds + 0.12, "the shape's sendControlWhile legs")
        track = [truth_pos(s) for s in r.window(ev)]
        spread = max(max(p[i] for p in track) - min(p[i] for p in track) for i in (0, 1))
        assert spread > 0.05, "{} barely moved ({:.3f} m)".format(name, spread)
        assert min(p[2] for p in track) > 0.2, "{} came down near the floor".format(name)
        assert set(r.states(ev)) == {"Flight"}


@pytest.mark.covers(*SHAPES_B)
def test_shapes_spiral_circles(cde):
    r = cde.run(TAKEOFF + '''
timed("spiral", drone.spiral, 20, 1, 1)
drone.hover(0.8)
timed("circle", drone.circle, 20, 1)
drone.hover(0.8)
timed("circle_turn", drone.circle_turn, 30, 1, 1)
drone.hover(0.8)
# what time.sleep(0.003) really costs here (about 15 ms on windows before python 3.11)
_t0 = time.perf_counter()
for _ in range(20):
    time.sleep(0.003)
report("sleep_3ms", value=(time.perf_counter() - _t0) / 20)
''' + LAND, timeout=60)
    check_takeoff(r)
    spiral, circle, circle_turn = r.event("spiral"), r.event("circle"), r.event("circle_turn")
    # spiral: one Control (pitch, yaw -100 * direction, throttle -speed) then sleep(seconds).
    # the library relies on the drone holding the last Control (assumed, not measured), so it
    # turns hard and sinks
    assert_duration(spiral, 1.0, 1.08, "spiral sends once and sleeps")
    yaws = [yaw_deg(s) for s in r.window(spiral, after=0.3)]
    assert abs((yaws[-1] - yaws[0] + 180) % 360 - 180) > 20, "spiral did not turn"
    z = [truth_pos(s)[2] for s in r.window(spiral, after=0.3)]
    assert z[0] - min(z) > 0.02, "spiral did not descend"
    # circle: one Control (pitch speed, yaw -direction * speed) then sleep(5)
    assert_duration(circle, 5.0, 5.08, "circle sends once and sleeps 5 s")
    yaws = [yaw_deg(s) for s in r.window(circle)]
    assert abs((yaws[-1] - yaws[0] + 180) % 360 - 180) > 20 or max(yaws) - min(yaws) > 20
    # circle_turn: 16 legs of sendControlWhile(400 ms). each leg ends on the first 3 ms
    # sleep past 400 ms, so it can overshoot by one sleep as this os does it (measured)
    leg_overshoot = max(0.003, r.event("sleep_3ms")["value"])
    assert_duration(circle_turn, 6.4, 6.4 + 16 * leg_overshoot + 0.1,
                    "16 x 400 ms legs, measured 3 ms sleep {:.1f} ms".format(leg_overshoot * 1000))
    for ev in (spiral, circle, circle_turn):
        assert set(r.states(ev)) == {"Flight"}


@pytest.mark.covers("speed_change", "headless_change", "control_change", "sendModeControlFlight",
                    "sendHeadless")
def test_speed_headless_and_control_modes(cde, sim):
    r = cde.run('''
drone.pair()
for level in (1, 3, 2, 5, 0):
    timed("speed_" + str(level), drone.speed_change, level)
    report("speed_now_" + str(level), value=drone.get_control_speed())
checkpoint("snap_speed")
timed("headless_on", drone.headless_change, Headless.Headless)
report("headless_on_state", value=latest(drone.get_state_data)[4])
checkpoint("snap_headless")
timed("headless_off", drone.headless_change, Headless.Normal)
report("headless_off_state", value=latest(drone.get_state_data)[4])
timed("attitude", drone.control_change, ModeControlFlight.Attitude)
report("attitude_state", value=latest(drone.get_state_data)[3])
checkpoint("snap_attitude")
timed("position", drone.control_change, ModeControlFlight.Position)
report("position_state", value=latest(drone.get_state_data)[3])
report("rejected", value=drone.control_change("Attitude"))
# two packets back to back are lost on the radio (protocol.md), so space the raw sends
drone.sendModeControlFlight(ModeControlFlight.Attitude)
time.sleep(0.03)
drone.sendHeadless(Headless.Headless)
time.sleep(0.1)
report("raw_state", value=latest(drone.get_state_data))
drone.sendModeControlFlight(ModeControlFlight.Position)
time.sleep(0.03)
drone.sendHeadless(Headless.Normal)
time.sleep(0.1)
drone.close()
''', handlers={"snap_speed": lambda s: s.snapshot(1), "snap_headless": lambda s: s.snapshot(1),
               "snap_attitude": lambda s: s.snapshot(1)})
    # speed_change: one Command, sleep(0.01); clamps to 1..3
    for level, want in ((1, 1), (3, 3), (2, 2), (5, 3), (0, 1)):
        assert_duration(r.event("speed_{}".format(level)), 0.01, 0.05, "speed_change's sleep")
        assert r.event("speed_now_{}".format(level))["value"] == want
    # control_change: 2 Commands 0.03 s apart; headless_change: 3 Commands 0.03 s apart
    assert_duration(r.event("attitude"), 0.06, 0.1, "2 x (Command + 0.03 s)")
    assert_duration(r.event("headless_on"), 0.09, 0.13, "3 x (Command + 0.03 s)")
    assert r.event("headless_on_state")["value"] == "Headless"
    assert r.event("headless_off_state")["value"] == "Normal"
    assert r.event("attitude_state")["value"] == "Attitude"
    assert r.event("position_state")["value"] == "Position"
    assert r.event("rejected")["value"] is None
    raw = r.event("raw_state")["value"]
    assert raw[3] == "Attitude" and raw[4] == "Headless"
    snaps = {e["step"]: e["outcome"] for e in r.all("@checkpoint")}
    assert snaps["snap_speed"]["speed_level"] == 1
    assert is_headless(snaps["snap_headless"])
    assert "attitude" in str(snaps["snap_attitude"]["control_mode"]).lower()


@pytest.mark.covers("speed_change")
def test_speed_level_scales_the_stick_speed(cde):
    r = cde.run(TAKEOFF + '''
drone.speed_change(1)
a = pos_cm()[0]
drone.go("forward", 50, 1)
slow = pos_cm()[0] - a
drone.speed_change(3)
a = pos_cm()[0]
drone.go("backward", 50, 1)
fast = a - pos_cm()[0]
report("distances", slow=slow, fast=fast)
drone.speed_change(2)
''' + LAND, timeout=45)
    d = r.event("distances")
    # S1/S2/S3 = 30/70/100 % of the top speed (SPEC, firmware emulation)
    assert d["slow"] > 3 and d["fast"] > 1.6 * d["slow"], d


@pytest.mark.covers("set_trim", "reset_trim", "get_trim", "get_trim_data", "sendTrim", "sendClearTrim")
def test_trim(cde, sim):
    r = cde.run('''
drone.pair()
timed("set_trim", drone.set_trim, 10, -5)
report("trim", trim=drone.get_trim(), data=fresh(drone.get_trim_data))
checkpoint("snap")
timed("reset_trim", drone.reset_trim)
report("trim_reset", trim=drone.get_trim())
drone.sendTrim(3, 4, 0, 0)
time.sleep(0.2)
report("trim_raw", trim=drone.get_trim())
report("trim_rejected", value=drone.sendTrim(1.5, 0, 0, 0))
drone.sendClearTrim()
time.sleep(0.2)
report("trim_cleared", trim=drone.get_trim())
drone.close()
''', handlers={"snap": lambda s: s.snapshot(1)})
    # set_trim/reset_trim: 3 x (Trim + 0.2 s)
    assert_duration(r.event("set_trim"), 0.6, 0.7, "3 x (Trim + 0.2 s)")
    assert_duration(r.event("reset_trim"), 0.6, 0.7, "3 x (Trim + 0.2 s)")
    assert r.event("trim")["trim"] == [10, -5]
    assert r.event("trim")["data"][1:] == [10, -5, 0, 0]
    assert r.event("trim_reset")["trim"] == [0, 0]
    assert r.event("trim_raw")["trim"] == [3, 4]
    assert r.event("trim_rejected")["value"] is None
    assert r.event("trim_cleared")["trim"] == [0, 0]
    snap = next(e["outcome"] for e in r.all("@checkpoint") if e["step"] == "snap")
    assert "10" in str(snap["trim"]) and "-5" in str(snap["trim"])


@pytest.mark.covers("sendTakeOff", "sendLanding", "sendStop", "sendFlightEvent", "sendControl",
                    "sendControlWhile")
def test_low_level_flight_commands(cde):
    r = cde.run('''
drone.pair()

def wait_for(state, limit=6.0):
    end = time.time() + limit
    while time.time() < end:
        if drone.get_flight_state() == state:
            return True
        time.sleep(0.05)
    return False

drone.sendTakeOff()
report("took_off", ok=wait_for(ModeFlight.Flight))
x = pos_cm()[0]
timed("control_while", drone.sendControlWhile, 0, 30, 0, 0, 800)
drone.sendControl(0, 0, 0, 0)
time.sleep(1)
report("flew", dx=pos_cm()[0] - x, rejected=drone.sendControl(0.5, 0, 0, 0))
drone.sendFlightEvent(FlightEvent.Landing)
report("landing", ok=wait_for(ModeFlight.Landing, 1.0), ready=wait_for(ModeFlight.Ready, 4.0))
drone.sendTakeOff()
report("t2", ok=wait_for(ModeFlight.Flight))
time.sleep(0.3)  # long enough for the 50 ms snapshots to see Flight too
drone.sendLanding()
report("landing2", ok=wait_for(ModeFlight.Ready, 5.0))
drone.sendTakeOff()
report("t3", ok=wait_for(ModeFlight.Flight))
time.sleep(0.3)
drone.sendStop()
time.sleep(1.5)
report("stopped", flight=flight_now(), height=drone.get_height())
drone.close()
''', timeout=60)
    assert r.event("took_off")["ok"] is True
    assert_duration(r.event("control_while"), 0.8, 0.88, "Control every 3 ms for 800 ms")
    assert r.event("flew")["dx"] > 5
    assert r.event("flew")["rejected"] is None  # floats are refused by sendControl itself
    assert r.event("landing")["ok"] and r.event("landing")["ready"]
    assert r.event("t2")["ok"] and r.event("landing2")["ok"] and r.event("t3")["ok"]
    assert r.event("stopped")["flight"] in ("Ready", "Stop")
    states = r.states()
    assert is_subsequence(["TakeOff", "Flight", "Landing", "Ready", "TakeOff", "Flight", "Landing",
                           "Ready", "TakeOff", "Flight", "Stop"], states), " -> ".join(states)


MOTOR_SCRIPT = '''
drone.pair()
timed("motors_on", drone.set_motor_speed, 120, 120, 120, 120)
time.sleep(0.3)
checkpoint("spinning")
drone.set_motor_speed(0, 0, 0, 0)
time.sleep(0.3)
checkpoint("stopped")
drone.sendMotorSingle(0, 150)
time.sleep(0.3)
checkpoint("single")
drone.sendMotor(0, 0, 0, 0)
time.sleep(0.3)
checkpoint("off")
report("rejected", value=drone.sendMotor(1.0, 0, 0, 0))
drone.close()
'''
MOTOR_STEPS = ("spinning", "stopped", "single", "off")


@pytest.mark.covers("set_motor_speed", "sendMotor", "sendMotorSingle")
def test_motor_packets_reach_the_drone(cde):
    r = cde.run(MOTOR_SCRIPT, handlers={k: (lambda s: s.snapshot(1)) for k in MOTOR_STEPS})
    # set_motor_speed: one Motor packet + sleep(0.001)
    assert_duration(r.event("motors_on"), 0.001, 0.03, "Motor + sleep(0.001)")
    assert r.checkpoint("spinning")["motors"]["last_motor_packet"] == [120, 120, 120, 120]
    assert r.checkpoint("stopped")["motors"]["last_motor_packet"] == [0, 0, 0, 0]
    assert r.checkpoint("single")["motors"]["last_motor_single"] == [0, 150]
    for step in MOTOR_STEPS:
        assert truth_pos(r.checkpoint(step))[2] < 0.05, "low motor values must not lift the drone"
    assert r.event("rejected")["value"] is None  # floats are refused by sendMotor itself


def test_motor_packets_spin_the_motors(cde):
    r = cde.run(MOTOR_SCRIPT, handlers={k: (lambda s: s.snapshot(1)) for k in MOTOR_STEPS})
    assert all(v > 0 for v in motor_duties(r.checkpoint("spinning"))), r.checkpoint("spinning")["motors"]
    assert all(v == 0 for v in motor_duties(r.checkpoint("stopped")))
    single = motor_duties(r.checkpoint("single"))
    assert single[0] > 0 and all(v == 0 for v in single[1:]), single
    assert all(v == 0 for v in motor_duties(r.checkpoint("off")))
