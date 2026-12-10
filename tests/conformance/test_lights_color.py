"""conformance: lights and colour group.

LED calls are checked against the simulator's LED state; colour readings are
checked against the floor colour set on the control port. the classifier part
uses the library's own colour data (codrone_edu/data) and a dataset recorded
here from the simulated sensors, the way the Robolink lessons do it.
"""

import pytest

from cde_harness import assert_duration

LED_CALLS = ["set_drone_LED", "set_drone_LED_mode", "drone_LED_off", "set_controller_LED",
             "set_controller_LED_mode", "controller_LED_off", "sendLightDefaultColor", "sendLightManual",
             "sendLightModeColor", "sendLightModeColors", "sendLightEventColor", "sendLightEventColors",
             "sendCommandLightEvent", "sendCommandLightEventColor", "sendCommandLightEventColors", "ping"]


def leds(sim):
    return sim.snapshot(1)["leds"]


def led_is(state, mode, color, interval):
    """state is a snapshot's leds.drone or leds.controller entry."""
    assert state is not None, "no LED state recorded"
    got = (state["mode"], list(state["color"]), state["interval"])
    assert got == (mode, list(color), interval), "LED is {}, expected {}".format(got, (mode, color, interval))


@pytest.mark.covers(*LED_CALLS)
def test_led_functions(cde):
    steps = ["drone_red", "drone_blink", "drone_off", "controller_blue", "controller_rainbow",
             "controller_off", "raw", "ping"]
    r = cde.run('''
drone.pair()
report("modes", d_hold=LightModeDrone.BodyHold.value, d_flicker=LightModeDrone.BodyFlicker.value,
       c_hold=LightModeController.BodyHold.value, c_rainbow=LightModeController.BodyRainbow.value)
timed("set_drone_LED", drone.set_drone_LED, 255, 0, 0, 100)
checkpoint("drone_red")
timed("set_drone_LED_mode", drone.set_drone_LED_mode, 0, 255, 0, "blink", 5)
checkpoint("drone_blink")
for mode in ("dimming", "fade_in", "fade_out", "double_blink", "rainbow", "nonsense"):
    drone.set_drone_LED_mode(10, 20, 30, mode, 12)
    time.sleep(0.02)  # the library only waits 5 ms, and close packets are lost on the radio
timed("drone_LED_off", drone.drone_LED_off)
checkpoint("drone_off")
timed("set_controller_LED", drone.set_controller_LED, 0, 0, 255, 200)
checkpoint("controller_blue")
timed("set_controller_LED_mode", drone.set_controller_LED_mode, 255, 255, 0, "rainbow", 1)
checkpoint("controller_rainbow")
timed("controller_LED_off", drone.controller_LED_off)
checkpoint("controller_off")
raw = [
    lambda: drone.sendLightDefaultColor(LightModeDrone.BodyHold, 50, 1, 2, 3),
    lambda: drone.sendLightManual(DeviceType.Drone, 0x02, 77),
    lambda: drone.sendLightModeColor(LightModeDrone.BodyHold, 60, 4, 5, 6),
    lambda: drone.sendLightModeColors(LightModeDrone.BodyHold, 60, Colors.Red),
    lambda: drone.sendLightEventColor(LightModeDrone.BodyFlicker, 100, 2, 7, 8, 9),
    lambda: drone.sendLightEventColors(LightModeDrone.BodyFlicker, 100, 2, Colors.Blue),
    lambda: drone.sendCommandLightEvent(CommandType.ControlSpeed, 1, LightModeDrone.BodyFlicker, 100, 1),
    lambda: drone.sendCommandLightEventColor(CommandType.ControlSpeed, 2, LightModeDrone.BodyFlicker, 100, 1,
                                             9, 9, 9),
    lambda: drone.sendCommandLightEventColors(CommandType.ControlSpeed, 3, LightModeDrone.BodyFlicker, 100, 1,
                                              Colors.Green),
]
for send in raw:
    send()
    time.sleep(0.03)
time.sleep(0.5)
checkpoint("raw")
report("speed", value=latest(drone.get_state_data)[8])
timed("ping", drone.ping, 12, 34, 56)
checkpoint("ping")
drone.close()
''', timeout=40, handlers={s: leds for s in steps})
    for name in ("set_drone_LED", "set_drone_LED_mode", "drone_LED_off", "set_controller_LED",
                 "set_controller_LED_mode", "controller_LED_off"):
        # one LightDefault packet, then sleep(0.005)
        assert_duration(r.event(name), 0.005, 0.04, "LightDefault + sleep(0.005)")
    # ping: double_blink mode, 3 x (two 200 ms drone notes + 0.3 s), then a solid colour
    assert_duration(r.event("ping"), 3 * (0.4 + 0.3), 3 * (0.4 + 0.3) + 0.25, "ping's buzzer pattern")
    assert "Invalid light mode" in r.stdout
    m = r.event("modes")
    # set_*_LED passes the brightness as the LightDefault interval (drone.py)
    led_is(r.checkpoint("drone_red")["drone"], m["d_hold"], [255, 0, 0], 100)
    # blink at speed 5: BodyFlicker with interval (11 - 5) * (1000 // 10) = 600 ms
    led_is(r.checkpoint("drone_blink")["drone"], m["d_flicker"], [0, 255, 0], 600)
    led_is(r.checkpoint("drone_off")["drone"], m["d_hold"], [0, 0, 0], 0)
    led_is(r.checkpoint("controller_blue")["controller"], m["c_hold"], [0, 0, 255], 200)
    # rainbow at speed 1: interval (11 - 1) * (75 // 10) = 70
    led_is(r.checkpoint("controller_rainbow")["controller"], m["c_rainbow"], [255, 255, 0], 70)
    led_is(r.checkpoint("controller_off")["controller"], m["c_hold"], [0, 0, 0], 0)
    raw = r.checkpoint("raw")
    assert len(raw["drone_events"]) >= 2, "LightEvent packets were not recorded: {}".format(raw)
    assert r.event("speed")["value"] == 3, "the command part of sendCommandLightEventColors did not run"
    led_is(r.checkpoint("ping")["drone"], m["d_hold"], [12, 34, 56], 255)


COLOUR_CALLS = ["get_color_data", "get_colors", "get_front_color", "get_back_color", "update_color_data",
                "new_color_data", "append_color_data", "print_num_data", "load_color_data",
                "load_color_data_without_print", "load_classifier", "predict_colors", "detect_colors",
                "reset_classifier"]

FLOORS = ["red", "blue", "green", "yellow"]


def set_floor(color):
    return lambda sim: sim.call("set_floor_color", drone=1, color=color)


@pytest.mark.covers(*COLOUR_CALLS)
def test_colour_sensors_and_classifier(cde):
    r = cde.run('''
drone.pair()
floors = %r
later = {}

def collect(count):
    # rows of [time, front H S V L, back H S V L], the layout of the library's own data files.
    # latest(): only replies that arrived after asking. a late reply leaves the library's
    # cache (the previous floor) in place, and in Ideal mode such a stale row is an exact
    # copy of the other colour's samples, a tie the kNN then breaks by file order
    rows = []
    while len(rows) < count:
        data = latest(drone.get_color_data)
        if data[0]:
            rows.append(list(data[0:9]))
    return rows

for colour in floors:
    checkpoint("floor_" + colour)
    time.sleep(0.2)
    samples = collect(50)
    later[colour] = samples[40:]
    timed("get_color_data_" + colour, drone.get_color_data)
    report("seen_" + colour, data=list(drone.get_color_data()), names=drone.get_colors(),
           front=drone.get_front_color(), back=drone.get_back_color(), hsv=drone.get_colors("hsv"),
           hsl=drone.get_colors("hsl"), rgb=drone.get_colors("rgb"))
    drone.new_color_data(colour, samples[:40], "sim_colours")
# load_color_data refuses files with different sample counts, so every colour gets 10 more
for colour in floors:
    drone.append_color_data(colour, later[colour], "sim_colours")
report("counts", values=[drone.print_num_data(c, "sim_colours") for c in floors])
drone.load_color_data("sim_colours")
predictions = {}
for colour in floors:
    checkpoint("again_" + colour)
    time.sleep(0.2)
    predictions[colour] = drone.predict_colors(latest(drone.get_color_data))
report("predictions", value=predictions)
drone.load_color_data_without_print()  # the library's own samples (codrone_edu/data)
checkpoint("again_red_default")
time.sleep(0.2)
report("default_red", value=drone.detect_colors(latest(drone.get_color_data)))
drone.load_classifier("sim_colours")
drone.reset_classifier()
try:
    drone.predict_colors(drone.get_color_data())
    report("after_reset", raised=False)
except Exception as e:
    report("after_reset", raised=type(e).__name__)
''' % FLOORS, timeout=90, handlers=dict(
        [("floor_" + c, set_floor(c)) for c in FLOORS] + [("again_" + c, set_floor(c)) for c in FLOORS] +
        [("again_red_default", set_floor("red"))]))
    for colour in FLOORS:
        seen = r.event("seen_" + colour)
        data = seen["data"]
        for h in (data[1], data[5]):
            assert 0 <= h <= 360
        for s_v_l in data[2:5] + data[6:9]:
            assert 0 <= s_v_l <= 100
        assert seen["front"] == colour and seen["back"] == colour, seen
        assert seen["names"] == [colour, colour]
        assert all(len(x) == 3 for x in seen["hsv"] + seen["hsl"] + seen["rgb"])
        assert all(0 <= c <= 255 for c in seen["rgb"][0] + seen["rgb"][1])
        assert_duration(r.event("get_color_data_" + colour), 0.01, 0.05, "CardColor request + 0.01 s")
    assert r.event("counts")["values"] == [50] * len(FLOORS)
    predictions = r.event("predictions")["value"]
    assert all(predictions[c] == [c, c] for c in FLOORS), predictions
    assert r.event("default_red")["value"] == ["red", "red"]
    assert 'Successfully loaded "sim_colours" dataset.' in r.stdout
    assert r.event("after_reset")["raised"], "predict_colors after reset_classifier should fail"


@pytest.mark.covers("get_color_data")
def test_colour_sensors_are_off_in_flight(cde):
    r = cde.run('''
drone.pair()
checkpoint("red")
time.sleep(0.2)
ground = drone.get_colors()
drone.takeoff()
air = drone.get_colors()
report("colours", ground=ground, air=air, air_data=list(drone.get_color_data()))
drone.land()
drone.close()
''', timeout=40, handlers={"red": set_floor("red")})
    ev = r.event("colours")
    assert ev["ground"] == ["red", "red"]
    # the colour sensors only read while landed (SPEC, Sensors); in flight they mustn't see red
    assert ev["air"] != ["red", "red"], ev
