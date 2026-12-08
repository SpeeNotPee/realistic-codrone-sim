"""conformance: sensors group, every get_*() the library has plus the helpers built on them.

ranges come from the library's own field docs (drone.py update_* docstrings),
the spec's sensor table and the hardware notes. getters never wait for the
reply (protocol.md, Requests and getters), so each check first makes sure a
reply landed (timestamp element [0] > 0) before judging the value.
"""

import base64

import pytest

from cde_harness import assert_between, assert_duration

GROUND_GETTERS = [
    "get_altitude_data", "get_range_data", "get_position_data", "get_flow_data", "get_motion_data",
    "get_raw_motion_data", "get_state_data", "get_count_data", "get_trim_data", "get_error_data",
    "get_ack_data", "get_information_data", "get_address_data", "get_cpu_id_data",
    "get_lostconnection_data", "get_sensor_data", "get_pressure", "get_elevation", "get_drone_temperature",
    "get_temperature", "get_front_range", "get_bottom_range", "get_height", "get_pos_x", "get_pos_y",
    "get_pos_z", "get_flow_velocity_x", "get_flow_velocity_y", "get_flow_x", "get_flow_y", "get_accel_x",
    "get_accel_y", "get_accel_z", "get_x_accel", "get_y_accel", "get_z_accel", "get_angular_speed_x",
    "get_angular_speed_y", "get_angular_speed_z", "get_x_gyro", "get_y_gyro", "get_z_gyro",
    "get_angle_x", "get_angle_y", "get_angle_z", "get_x_angle", "get_y_angle", "get_z_angle",
    "get_battery", "get_system_state", "get_flight_state", "get_movement_state", "get_control_speed",
    "get_flight_time", "get_takeoff_count", "get_landing_count", "get_accident_count", "get_trim",
    "get_move_values", "get_button_data", "update_altitude_data", "update_range_data",
    "update_position_data", "update_flow_data", "update_motion_data", "update_raw_motion_data",
    "update_state_data", "update_count_data", "update_trim_data", "update_error_data",
    "update_ack_data", "update_information", "update_address", "update_cpu_id_data", "receive_address_data", "receive_cpu_id_data", "convert_meter",
    "convert_millimeter",
]

# the default delay of each get_*_data (drone.py desktop paths); the call takes that long
DELAYS = {"get_altitude_data": 0.01, "get_range_data": 0.01, "get_position_data": 0.01,
          "get_flow_data": 0.01, "get_motion_data": 0.01, "get_raw_motion_data": 0.01,
          "get_state_data": 0.01, "get_count_data": 0.05, "get_trim_data": 0.08, "get_error_data": 0.2,
          "get_ack_data": 0.1, "get_information_data": 0.1, "get_address_data": 0.1,
          "get_cpu_id_data": 0.1, "get_lostconnection_data": 0.05, "get_sensor_data": 0.05,
          "get_control_speed": 0.03}

SCRIPT = '''
drone.pair()
data_getters = %r
for name in data_getters:
    getter = getattr(drone, name)
    timed(name + "_timing", getter)
    report(name, value=fresh(getter))
plain = ["get_pressure", "get_elevation", "get_drone_temperature", "get_temperature", "get_front_range",
         "get_bottom_range", "get_height", "get_pos_x", "get_pos_y", "get_pos_z", "get_flow_velocity_x",
         "get_flow_velocity_y", "get_flow_x", "get_flow_y", "get_accel_x", "get_accel_y", "get_accel_z",
         "get_x_accel", "get_y_accel", "get_z_accel", "get_angular_speed_x", "get_angular_speed_y",
         "get_angular_speed_z", "get_x_gyro", "get_y_gyro", "get_z_gyro", "get_angle_x", "get_angle_y",
         "get_angle_z", "get_x_angle", "get_y_angle", "get_z_angle", "get_battery", "get_system_state",
         "get_flight_state", "get_movement_state", "get_flight_time", "get_takeoff_count",
         "get_landing_count", "get_accident_count", "get_trim", "get_move_values", "get_button_data"]
for name in plain:
    timed(name, getattr(drone, name))
timed("get_control_speed_timing", drone.get_control_speed)
report("units", kpa=drone.get_pressure("kPa"), pa=drone.get_pressure(), ft=drone.get_elevation("ft"),
       m=drone.get_elevation(), f=drone.get_drone_temperature("F"), c=drone.get_drone_temperature(),
       front_mm=drone.get_front_range("mm"), front_m=drone.get_front_range("m"),
       x_mm=drone.get_pos_x("mm"), x_in=drone.get_pos_x("in"))
drone.close()
'''

DATA_GETTERS = [g for g in GROUND_GETTERS if g.endswith("_data") and g.startswith("get_")]


@pytest.mark.covers(*GROUND_GETTERS)
def test_every_getter_on_the_ground(cde, sim):
    r = cde.run(SCRIPT % DATA_GETTERS, timeout=60)
    for name, delay in DELAYS.items():
        assert_duration(r.event(name + "_timing"), delay, delay + 0.06, "the getter's own sleep")
    v = {name: r.event(name)["value"] for name in DATA_GETTERS}
    for name in DATA_GETTERS:
        if name not in ("get_button_data", "get_lostconnection_data"):
            assert v[name][0] > 0, "{}: no reply ever arrived: {}".format(name, v[name])

    ts, temp, pressure, altitude, range_height = v["get_altitude_data"]
    assert_between(temp, -10, 60, "drone temperature (C)")
    assert_between(pressure, 80000, 106000, "pressure (Pa)")
    assert_between(altitude, -500, 2600, "altitude from pressure (m)")
    assert_between(range_height, 0.0, 0.05, "range height on the ground (m)")

    _, front_mm, bottom_mm = v["get_range_data"]
    assert_between(front_mm, 1, 10000, "front range (mm); nothing in view reads ~9999")
    assert_between(bottom_mm, 0, 50, "bottom range on the ground (mm); the spec says 0 when landed")

    _, x, y, z = v["get_position_data"]
    assert abs(x) < 0.05 and abs(y) < 0.05 and abs(z) < 0.05, "position on the pad: {}".format(v["get_position_data"])
    _, fx, fy = v["get_flow_data"]
    assert abs(fx) < 0.05 and abs(fy) < 0.05

    _, ax, ay, az, gr, gp, gy, roll, pitch, yaw = v["get_motion_data"]
    assert abs(ax) <= 5 and abs(ay) <= 5, "level drone, accel x/y (m/s2 x 10)"
    assert_between(az, 85, 110, "accel z at rest (m/s2 x 10, about 98)")
    assert max(abs(gr), abs(gp), abs(gy)) <= 5, "gyro at rest (deg/s)"
    assert abs(roll) <= 3 and abs(pitch) <= 3
    assert_between(yaw, -180, 180, "yaw (deg)")
    raw = v["get_raw_motion_data"]
    assert all(-32768 <= value <= 32767 for value in raw[1:])

    state = v["get_state_data"]
    assert state[1] == "Running" and state[2] == "Ready" and state[3] == "Position"
    assert state[4] == "Normal" and state[5] == "Normal"
    assert_between(state[6], 50, 100, "battery on a fresh simulator (%)")
    assert state[7] == "Ready", "movement state on the ground: {}".format(state[7])
    assert state[8] == 2

    counts = v["get_count_data"]
    assert all(isinstance(c, int) and c >= 0 for c in counts[1:])
    assert v["get_trim_data"][1:] == [0, 0, 0, 0]
    errors = v["get_error_data"]
    assert errors[1] & 0x8 == 0, "Motion_Calibrating set on a fresh drone"
    assert "No sensor errors." in r.stdout or errors[1] != 0
    ack = v["get_ack_data"]
    assert isinstance(ack[2], str), "Ack.dataType should be a DataType name: {}".format(ack)

    info = v["get_information_data"]
    assert info[1].startswith("Drone_8_Drone") and info[3].startswith("Drone_4_Controller")
    address = v["get_address_data"]
    assert len(base64.b64decode(address[1])) == 16 and len(base64.b64decode(address[2])) == 16
    assert address[1] != address[2], "drone and controller need different addresses"
    cpu = v["get_cpu_id_data"]
    assert len(base64.b64decode(cpu[1])) == 12 and len(base64.b64decode(cpu[2])) == 12
    # the library's Parser (storage.py) has no LostConnection entry, so the controller's reply is
    # never stored and get_lostconnection_data() stays [0, 0], on the real drone too
    assert v["get_lostconnection_data"] == [0, 0]
    tx = sim.call("stats")["drones"][0]["tx"]
    assert tx.get("LostConnection", {}).get("Controller", 0) >= 1, "the controller never answered: {}".format(tx)
    sensor = v["get_sensor_data"]
    assert len(sensor) == 5 + 10 + 4 + 3 + 9  # altitude + motion + position + range + state lists

    plain = {name: r.event(name)["value"] for name in ("get_battery", "get_system_state", "get_flight_state",
                                                       "get_movement_state", "get_front_range",
                                                       "get_bottom_range", "get_height", "get_trim",
                                                       "get_move_values", "get_button_data")}
    assert plain["get_flight_state"] == "Ready" and plain["get_system_state"] == "Running"
    assert plain["get_movement_state"] == "Ready"
    assert plain["get_bottom_range"] == plain["get_height"]
    assert plain["get_trim"] == [0, 0] and plain["get_move_values"] == [0, 0, 0, 0]
    assert plain["get_button_data"] == [0, 0, 0]
    for name in ("get_accel_x", "get_accel_y", "get_accel_z", "get_angle_x", "get_angle_y", "get_angle_z",
                 "get_angular_speed_x", "get_angular_speed_y", "get_angular_speed_z"):
        assert isinstance(r.event(name)["value"], int)
    for old, new in (("get_x_accel", "get_accel_x"), ("get_z_gyro", "get_angular_speed_z"),
                     ("get_y_angle", "get_angle_y"), ("get_flow_x", "get_flow_velocity_x"),
                     ("get_temperature", "get_drone_temperature")):
        assert "deprecated" in r.stdout and abs(r.event(old)["value"] - r.event(new)["value"]) <= 2
    u = r.event("units")
    assert abs(u["kpa"] * 1000 - u["pa"]) < 50
    assert abs(u["ft"] - u["m"] * 3.28084) < 2
    assert abs(u["f"] - (u["c"] * 9 / 5 + 32)) < 1
    assert abs(u["front_mm"] / 1000 - u["front_m"]) < 0.02
    for count in ("get_flight_time", "get_takeoff_count", "get_landing_count", "get_accident_count"):
        assert r.event(count)["value"] >= 0


@pytest.mark.parametrize("realism", ["ideal", "realistic"])
@pytest.mark.covers("set_initial_pressure", "height_from_pressure", "get_height", "get_flight_time")
def test_sensors_in_flight(cde, realism):
    r = cde.run('''
drone.pair()
timed("init_pressure", drone.set_initial_pressure)
ground = dict(p=drone.get_pressure(), alt=fresh(drone.get_altitude_data), t=drone.get_flight_time())
drone.takeoff()
drone.hover(1)
air = dict(p=drone.get_pressure(), alt=fresh(drone.get_altitude_data), height=drone.get_height(),
           range=fresh(drone.get_range_data), pos=fresh(drone.get_position_data),
           motion=fresh(drone.get_motion_data), from_pressure=drone.height_from_pressure(),
           t=drone.get_flight_time())
report("ground", **ground)
report("air", **air)
drone.land()
drone.close()
''', timeout=40)
    ground, air = r.event("ground"), r.event("air")
    assert_duration(r.event("init_pressure"), 0.01, 0.1, "one good pressure reading")
    assert_between(air["height"], 60, 95, "bottom range in hover (cm)")
    assert_between(air["range"][2], 600, 950, "bottom range in hover (mm)")
    assert_between(air["pos"][3], 0.6, 0.95, "position z in hover (m)")
    assert_between(air["alt"][4], 0.6, 0.95, "Altitude.rangeHeight in hover (m)")
    # about 12 Pa per metre near sea level, so hovering at ~0.75 m reads ~9 Pa lower
    drop = ground["p"] - air["p"]
    if realism == "ideal":
        assert_between(drop, 4, 16, "pressure drop at hover height (Pa)")
        # height_from_pressure = (initial - now) * 9.34, the library's own slope (drone.py)
        assert_between(air["from_pressure"], 4 * 9.34 * 0.8, 16 * 9.34 * 1.2, "height_from_pressure")
    assert_between(air["motion"][3], 85, 110, "accel z while hovering")
    assert air["t"] >= ground["t"]


@pytest.mark.covers("reset_gyro", "reset_sensor", "sendClearBias")
def test_gyro_reset_finishes(cde):
    r = cde.run('''
drone.pair()
timed("reset_gyro", drone.reset_gyro)
timed("reset_sensor", drone.reset_sensor)
drone.sendClearBias()
time.sleep(0.05)
report("calibrating", flags=drone.get_error_data(0.05, False)[1])
end = time.time() + 10
while drone.get_error_data(0.2, False)[1] & 0x8 and time.time() < end:
    pass
report("calibrated", flags=drone.get_error_data(0.2, False)[1])
drone.close()
''', timeout=60)
    # reset_gyro: ClearBias, sleep(0.2), then get_error_data (0.2 s each) until
    # Motion_Calibrating clears. the library loops forever otherwise, so finishing at all matters
    for name in ("reset_gyro", "reset_sensor"):
        assert_duration(r.event(name), 0.4, 8.0, "ClearBias + calibration time (assumed)")
    assert "deprecated" in r.stdout
    assert r.event("calibrated")["flags"] & 0x8 == 0
