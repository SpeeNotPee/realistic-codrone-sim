"""conformance: controller group (joystick, buttons, the screen, buzzer, vibration).

the screen check follows the library exactly: the controller_draw_* helpers
draw on a 127 x 63 PIL image (y scaled by 0.8), and controller_draw_canvas()
sends it with controller_draw_image(): clear to white, then one black
DisplayDrawPoint (sent twice) for every pixel that isn't white, walking the
image list with a stride of 127 over 128 columns and stopping at index 8001
(drone.py _controller_draw_image_desktop). expected_screen() in the script
applies that rule to the very image the library sent, and the test compares
it pixel for pixel with the simulator's 128 x 64 screen.
"""

import pytest

from cde_harness import assert_between, assert_duration

BUTTONS = [("l1", 0x0001), ("l2", 0x0002), ("r1", 0x0004), ("r2", 0x0008), ("h", 0x0010),
           ("power", 0x0020), ("up_arrow", 0x0040), ("left_arrow", 0x0080), ("right_arrow", 0x0100),
           ("down_arrow", 0x0200), ("s", 0x0400), ("p", 0x0800)]
BUTTON_HELPERS = ["l1_pressed", "l2_pressed", "r1_pressed", "r2_pressed", "h_pressed", "power_pressed",
                  "up_arrow_pressed", "left_arrow_pressed", "right_arrow_pressed", "down_arrow_pressed",
                  "s_pressed", "p_pressed"]
assert BUTTON_HELPERS == [name + "_pressed" for name, _ in BUTTONS]


def set_sticks(lx, ly, rx, ry):
    return lambda sim: sim.call("set_sticks", drone=1, lx=lx, ly=ly, rx=rx, ry=ry)


@pytest.mark.covers("get_joystick_data", "get_left_joystick_x", "get_left_joystick_y",
                    "get_right_joystick_x", "get_right_joystick_y", "update_joystick_data")
def test_joystick_getters_follow_the_sticks(cde):
    r = cde.run('''
drone.pair()
for step in ("a", "b", "centre"):
    checkpoint("sticks_" + step)
    time.sleep(0.05)
    data = fresh(drone.get_joystick_data)
    data = drone.get_joystick_data()
    report("sticks_" + step, data=data, lx=drone.get_left_joystick_x(), ly=drone.get_left_joystick_y(),
           rx=drone.get_right_joystick_x(), ry=drone.get_right_joystick_y())
drone.close()
''', handlers={"sticks_a": set_sticks(10, -20, 30, -40), "sticks_b": set_sticks(-100, 100, 100, -100),
               "sticks_centre": set_sticks(0, 0, 0, 0)})
    for step, want in (("a", (10, -20, 30, -40)), ("b", (-100, 100, 100, -100)), ("centre", (0, 0, 0, 0))):
        ev = r.event("sticks_" + step)
        assert (ev["lx"], ev["ly"], ev["rx"], ev["ry"]) == want, ev
        data = ev["data"]
        assert data[0] > 0
        assert all(isinstance(d, str) for d in (data[3], data[4], data[7], data[8]))
    centre = r.event("sticks_centre")["data"]
    assert centre[3] == "CN" and centre[7] == "CN"  # measured: 0x22 (centre) with sticks at rest


@pytest.mark.covers("get_button_data", "sendControlleLinkMode", *BUTTON_HELPERS)
def test_button_helpers_see_injected_presses(cde):
    r = cde.run('''
drone.pair()
drone.sendControlleLinkMode()  # buttons reach the PC in LINK mode (hardware-notes, check 4)
time.sleep(0.2)
helpers = %r
for name in helpers:
    checkpoint("hold_" + name)
    time.sleep(0.25)
    during = [getattr(drone, h + "_pressed")() for h in helpers]
    data = list(drone.get_button_data())
    time.sleep(0.6)
    after = getattr(drone, name + "_pressed")()
    report("button_" + name, during=during, data=data, after=after)
drone.close()
''' % [n for n, _ in BUTTONS], timeout=60, handlers={
        "hold_" + name: (lambda code: lambda sim: sim.call("button", drone=1, code=code, event="hold",
                                                           hold_s=0.5))(code)
        for name, code in BUTTONS})
    names = [n for n, _ in BUTTONS]
    for index, (name, code) in enumerate(BUTTONS):
        ev = r.event("button_" + name)
        assert ev["during"][index] is True, "{}_pressed() False while {} was held".format(name, name)
        assert sum(ev["during"]) == 1, "other helpers fired too: {}".format(
            [n for n, d in zip(names, ev["during"]) if d])
        assert ev["data"][1] == code and ev["data"][2] in ("Down", "Press")
        assert ev["after"] is False, "{}_pressed() still True after the release".format(name)


CANVAS_STEPS = '''
def expected_screen(image):
    """the library's controller_draw_image rule applied to `image` (see the module docstring)."""
    pixels = list(image.getdata())
    channels = len(pixels[0])
    dark = set()
    for k in range(64):
        for i in range(128):
            index = 127 * k + i
            if index == 8001:
                return sorted(dark)
            p = pixels[index]
            if channels == 4:
                white = p[0] > 200 and p[1] > 200 and p[2] > 200 and p[3] > 200
                clear = p[0] == 0 and p[1] == 0 and p[2] == 0 and p[3] == 0
                if not (white or clear):
                    dark.add((i, k))
            elif not (p[0] > 200 and p[1] > 200 and p[2] > 200):
                dark.add((i, k))
    return sorted(dark)

drone.pair()
drone.controller_clear_screen()
time.sleep(0.2)
checkpoint("screen_cleared")
shapes = [
    ("line", lambda img: drone.controller_draw_line(5, 5, 60, 40, img)),
    ("rectangle", lambda img: drone.controller_draw_rectangle(10, 10, 40, 20, img)),
    ("filled_square", lambda img: drone.controller_draw_square(70, 8, 18, img, "black", "black")),
    ("point", lambda img: drone.controller_draw_point(64, 30, img)),
    ("polygon", lambda img: drone.controller_draw_polygon([(10, 50), (40, 60), (30, 35)], img)),
    ("ellipse", lambda img: drone.controller_draw_ellipse([(80, 30), (120, 55)], img)),
    ("arc", lambda img: drone.controller_draw_arc([(20, 20), (60, 60)], 0, 180, img)),
    ("chord", lambda img: drone.controller_draw_chord([(70, 5), (110, 45)], 30, 250, img, "black", "black")),
    ("string", lambda img: drone.controller_draw_string(4, 4, "CODRONE", img)),
    ("string_align", lambda img: drone.controller_draw_string_align(0, 126, 40, "SIM", img, "black", "center")),
]
for name, draw in shapes:
    image = drone.controller_create_canvas()
    draw(image)
    report("expected_" + name, dark=expected_screen(image))
    timed("draw_" + name, drone.controller_draw_canvas, image)
    time.sleep(0.2)
    checkpoint("screen_" + name)

from PIL import Image, ImageDraw
picture = Image.new("RGB", (127, 63), "white")
ImageDraw.Draw(picture).rectangle([30, 10, 90, 50], outline="black", width=3)
picture.save("picture.png")
pixels = drone.get_image_data("picture.png")
report("expected_image", dark=expected_screen(picture))
# what time.sleep(0.001) really costs here: about 15 ms on windows before python 3.11
_t0 = time.perf_counter()
for _ in range(40):
    time.sleep(0.001)
report("sleep_1ms", value=(time.perf_counter() - _t0) / 40)
timed("draw_image", drone.controller_draw_image, pixels)
time.sleep(0.2)
checkpoint("screen_image")
drone.controller_create_canvas("black")  # only checks the colour is accepted; clearing is faster
report("expected_black", dark=[[x, y] for y in range(64) for x in range(128)])
drone.controller_clear_screen(DisplayPixel.Black)
time.sleep(0.2)
checkpoint("screen_black")
drone.controller_clear_screen()
drone.close()
'''

CANVAS_HELPERS = ["controller_create_canvas", "controller_draw_line", "controller_draw_rectangle",
                  "controller_draw_square", "controller_draw_point", "controller_draw_polygon",
                  "controller_draw_ellipse", "controller_draw_arc", "controller_draw_chord",
                  "controller_draw_string", "controller_draw_string_align", "controller_draw_canvas",
                  "controller_draw_image", "controller_clear_screen", "get_image_data", "sendDisplayDrawPoint",
                  "sendDisplayClearAll"]


def read_screen(sim):
    screen = sim.call("screen", drone=1)
    assert screen["width"] == 128 and screen["height"] == 64
    rows = screen["rows"]
    assert len(rows) == 64 and all(len(row) == 128 for row in rows)
    return rows


def dark_pixels(rows, white_char):
    return sorted((x, y) for y, row in enumerate(rows) for x, ch in enumerate(row) if ch != white_char)


@pytest.mark.covers(*CANVAS_HELPERS)
def test_controller_screen_matches_the_library_canvas(cde):
    steps = ["screen_cleared", "screen_line", "screen_rectangle", "screen_filled_square", "screen_point",
             "screen_polygon", "screen_ellipse", "screen_arc", "screen_chord", "screen_string",
             "screen_string_align", "screen_image", "screen_black"]
    r = cde.run(CANVAS_STEPS, timeout=120, handlers={s: read_screen for s in steps})
    screens = {e["step"]: e["outcome"] for e in r.all("@checkpoint")}
    cleared = screens["screen_cleared"]
    chars = set("".join(cleared))
    assert len(chars) == 1, "a cleared screen should be one colour, got {}".format(chars)
    white = chars.pop()
    for name in ("line", "rectangle", "filled_square", "point", "polygon", "ellipse", "arc", "chord",
                 "string", "string_align", "image", "black"):
        want = sorted(tuple(p) for p in r.event("expected_" + name)["dark"])
        got = dark_pixels(screens["screen_" + name], white)
        extra, lost = sorted(set(got) - set(want)), sorted(set(want) - set(got))
        assert not extra and not lost, "{}: {} pixels too many {}, {} missing {}".format(
            name, len(extra), extra[:10], len(lost), lost[:10])
    # one point per dark pixel, sent twice with a 1 ms sleep (drone.py); a 3-wide frame is ~700
    dark = len(r.event("expected_image")["dark"])
    # the library's sleep(0.001) per pixel costs whatever this os makes of it (measured
    # in the script), the same as it would with the real controller
    per_sleep = max(0.001, r.event("sleep_1ms")["value"])
    assert_duration(r.event("draw_image"), dark * 0.001, dark * max(0.004, 2.0 * per_sleep) + 0.5,
                    "1 ms sleep per dark pixel, measured sleep {:.1f} ms".format(per_sleep * 1000))


LOW_LEVEL_DISPLAY = ["sendDisplayClear", "sendDisplayInvert", "sendDisplayDrawLine", "sendDisplayDrawRect",
                     "sendDisplayDrawCircle", "sendDisplayDrawString", "sendDisplayDrawStringAlign"]


@pytest.mark.covers(*LOW_LEVEL_DISPLAY)
def test_display_packets_draw_on_the_screen(cde):
    steps = ["cleared", "point", "clear_region", "invert", "hline", "rect", "circle", "string", "align"]
    r = cde.run('''
drone.pair()
drone.sendDisplayClearAll(DisplayPixel.White)
time.sleep(0.1)
checkpoint("cleared")
drone.sendDisplayDrawPoint(3, 4, DisplayPixel.Black)
time.sleep(0.1)
checkpoint("point")
drone.sendDisplayClear(10, 10, 20, 10, DisplayPixel.Black)
time.sleep(0.1)
checkpoint("clear_region")
drone.sendDisplayInvert(10, 10, 20, 10)
time.sleep(0.1)
checkpoint("invert")
drone.sendDisplayClearAll(DisplayPixel.White)
drone.sendDisplayDrawLine(0, 32, 127, 32, DisplayPixel.Black, DisplayLine.Solid)
time.sleep(0.1)
checkpoint("hline")
drone.sendDisplayClearAll(DisplayPixel.White)
drone.sendDisplayDrawRect(40, 20, 30, 15, DisplayPixel.Black, True, DisplayLine.Solid)
time.sleep(0.1)
checkpoint("rect")
drone.sendDisplayClearAll(DisplayPixel.White)
drone.sendDisplayDrawCircle(64, 32, 10, DisplayPixel.Black, True)
time.sleep(0.1)
checkpoint("circle")
drone.sendDisplayClearAll(DisplayPixel.White)
drone.sendDisplayDrawString(5, 5, "HELLO", DisplayFont.LiberationMono5x8, DisplayPixel.Black)
time.sleep(0.1)
checkpoint("string")
drone.sendDisplayClearAll(DisplayPixel.White)
drone.sendDisplayDrawStringAlign(0, 127, 40, "MID", DisplayAlign.Center, DisplayFont.LiberationMono10x16,
                                 DisplayPixel.Black)
time.sleep(0.1)
checkpoint("align")
drone.sendDisplayClearAll(DisplayPixel.White)
drone.close()
''', handlers={s: read_screen for s in steps})
    screens = {e["step"]: e["outcome"] for e in r.all("@checkpoint")}
    white = set("".join(screens["cleared"])).pop()

    def dark(step):
        return set(dark_pixels(screens[step], white))

    assert dark("point") == {(3, 4)}
    region = {(x, y) for x in range(10, 30) for y in range(10, 20)}
    assert region <= dark("clear_region") and len(dark("clear_region") - region) <= 1  # the point at (3, 4)
    assert not (dark("invert") & region), "invert should turn the black block white again"
    line = dark("hline")
    assert all(y == 32 for _, y in line) and len(line) >= 120
    rect = dark("rect")
    assert {(x, y) for x in range(41, 69) for y in range(21, 34)} <= rect
    assert all(39 <= x <= 71 and 19 <= y <= 36 for x, y in rect)
    circle = dark("circle")
    assert (64, 32) in circle and all(abs(x - 64) <= 11 and abs(y - 32) <= 11 for x, y in circle)
    string = dark("string")
    assert string and all(4 <= x <= 40 and 4 <= y <= 14 for x, y in string)
    align = dark("align")
    xs = [x for x, _ in align]
    assert align and abs((min(xs) + max(xs)) / 2 - 63.5) <= 4, "centred text is off centre"


SOUNDS = ["drone_buzzer", "controller_buzzer", "start_drone_buzzer", "stop_drone_buzzer",
          "start_controller_buzzer", "stop_controller_buzzer", "drone_buzzer_sequence",
          "controller_buzzer_sequence", "sendBuzzer", "sendBuzzerMute", "sendBuzzerMuteReserve",
          "sendBuzzerScale", "sendBuzzerScaleReserve", "sendBuzzerHz", "sendBuzzerHzReserve",
          "sendVibrator", "sendVibratorReserve"]


@pytest.mark.covers(*SOUNDS)
def test_buzzer_and_vibration(cde):
    r = cde.run('''
drone.pair()
timed("drone_buzzer", drone.drone_buzzer, 440, 200)
timed("drone_buzzer_note", drone.drone_buzzer, Note.C5, 100)
timed("controller_buzzer", drone.controller_buzzer, 880, 150)
timed("start_drone_buzzer", drone.start_drone_buzzer, 500)
timed("stop_drone_buzzer", drone.stop_drone_buzzer)
timed("start_controller_buzzer", drone.start_controller_buzzer, Note.A4)
timed("stop_controller_buzzer", drone.stop_controller_buzzer)
timed("drone_sequence", drone.drone_buzzer_sequence, "success")
timed("controller_sequence", drone.controller_buzzer_sequence, "warning")
drone.drone_buzzer_sequence("nonsense")
drone.sendBuzzer(BuzzerMode.Hz, 600, 100)
drone.sendBuzzerHz(700, 100)
drone.sendBuzzerHzReserve(750, 100)
drone.sendBuzzerScale(BuzzerScale.C4, 100)
drone.sendBuzzerScaleReserve(BuzzerScale.D4, 100)
drone.sendBuzzerMute(50)
drone.sendBuzzerMuteReserve(50)
drone.sendVibrator(100, 100, 400)
drone.sendVibratorReserve(50, 50, 200)
time.sleep(0.5)
checkpoint("sounds")
drone.close()
''', timeout=40, handlers={"sounds": lambda sim: sim.call("sounds", drone=1)})
    # drone_buzzer/controller_buzzer: one Buzzer, sleep(ms / 1000); the closing sendBuzzerMute(0.01)
    # is never sent because 0.01 isn't an int (protocol.md, How the library sends)
    assert_duration(r.event("drone_buzzer"), 0.2, 0.25, "sleep(200 / 1000)")
    assert_duration(r.event("drone_buzzer_note"), 0.1, 0.15, "sleep(100 / 1000)")
    assert_duration(r.event("controller_buzzer"), 0.15, 0.2, "sleep(150 / 1000)")
    assert_duration(r.event("start_drone_buzzer"), 0.07, 0.11, "Buzzer + sleep(0.07)")
    assert_duration(r.event("stop_drone_buzzer"), 0.1, 0.14, "Buzzer + sleep(0.1)")
    assert_duration(r.event("start_controller_buzzer"), 0.07, 0.11, "Buzzer + sleep(0.07)")
    assert_duration(r.event("stop_controller_buzzer"), 0.1, 0.14, "Buzzer + sleep(0.1)")
    # success: sleep 0.2, 120 ms note, 0.05, 120 ms note; warning: 0.2 + 0.12 + 0.06 + 0.12 + 0.18 + 0.22
    assert_duration(r.event("drone_sequence"), 0.49, 0.56, "the success sequence's sleeps")
    assert_duration(r.event("controller_sequence"), 0.9, 0.98, "the warning sequence's sleeps")
    assert "Invalid buzzer sequence" in r.stdout
    sounds = next(e["outcome"] for e in r.all("@checkpoint") if e["step"] == "sounds")
    text = str(sounds)
    for hz in (440, 880, 500, 1600, 2200, 800, 600, 700, 750):
        assert str(hz) in text, "no {} Hz in the sound log: {}".format(hz, text[:600])
    assert "vib" in text.lower(), "vibration was not recorded: {}".format(text[:600])
