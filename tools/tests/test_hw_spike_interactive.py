"""hw_spike's interactive steps (sticks, buttons, L1 hold, Mode) against the fake controller,
both with console prompts and in the timed --remote mode that never reads stdin."""

import json
import re
import sys
from types import SimpleNamespace

import pytest

import hw_spike
from fake_controller import CONTROLLER, DRONE, INFORMATION, JOYSTICK, MODE_CONTROL, MODE_LINK, STATE, FakeController
from spike_helpers import ScriptedUI, quick_config, run_fake

BUTTON_CODES = {"L1": 0x0001, "L2": 0x0002, "R1": 0x0004, "R2": 0x0008, "H": 0x0010, "S": 0x0400, "P": 0x0800,
                "D-pad up": 0x0040, "D-pad down": 0x0200, "D-pad left": 0x0080, "D-pad right": 0x0100}


def triangle_sticks(state):
    """centre: tiny offsets. travel: a clipped triangle wave over -100..100 with a +-5 deadzone"""
    def sticks(t):
        if state["mode"] != "travel":
            return (0, 0, 1, -1)
        phase = (t % 2.0) / 2.0
        tri = 4 * phase - 1 if phase < 0.5 else 3 - 4 * phase       # -1..1..-1
        v = max(-100, min(100, int(round(120 * tri))))
        v = 0 if abs(v) <= 5 else v
        return (v, -v, v, -v)
    return sticks


class NoStdin:
    """sys.stdin stand-in that fails the test if anything reads it"""

    def readline(self, *a):
        raise AssertionError("stdin was read")

    read = readline

    def __iter__(self):
        raise AssertionError("stdin was read")


def interactive_config(steps, **windows):
    cfg = quick_config(steps=steps)
    cfg.windows = dict(hw_spike.CONSOLE_WINDOWS, **windows)
    cfg.mode_side_s = 1.0
    return cfg


# -- console prompts --------------------------------------------------------------

def test_sticks_centre_and_travel():
    fake = FakeController()
    state = {"mode": "centre"}
    fake.sticks = triangle_sticks(state)

    def on_prompt(text):
        if "Leave both sticks centred" in text:
            state["mode"] = "centre"
        elif "full travel" in text:
            state["mode"] = "travel"
    ui = ScriptedUI(on_prompt=on_prompt)
    code, report, _ = run_fake(fake, interactive_config(("centre", "travel")), ui)
    assert code == 0
    f = report["phases"]["f"]
    assert f["centre"]["answered"] > 300 and f["travel"]["answered"] > 1000
    lx = f["axes"]["left_x"]
    assert lx["centre"] == {"min": 0, "max": 0, "mean": 0, "most_common": 0}
    assert lx["travel"] == {"min": -100, "max": 100}
    assert lx["smallest_step"] == 1
    assert lx["deadzone_guess"] and "-6" in lx["deadzone_guess"] and "6" in lx["deadzone_guess"]
    assert f["axes"]["right_x"]["centre"]["mean"] == 1
    assert f["axes"]["right_y"]["travel"] == {"min": -100, "max": 100}
    assert f["directions_seen"]["left"] == ["0x22"]
    text = hw_spike.format_report(report)
    assert "left_x" in text and "-100..100" in text
    assert "PHASE centre START" in ui.text() and "PHASE travel END" in ui.text()


def test_buttons_each_prompt_and_l1_hold():
    fake = FakeController()

    def on_prompt(text):
        m = re.match(r"  -> Press (.+) once, then press Enter\.", text)
        if m:
            label = m.group(1)
            fake.press(0.3, BUTTON_CODES.get(label, 0x1000), hold_s=0.15)
        elif "hold L1 for about 3 seconds" in text:
            fake.press(0.5, 0x0001, hold_s=3.0, press_every=0.1)
    ui = ScriptedUI(on_prompt=on_prompt)
    code, report, _ = run_fake(fake, interactive_config(("buttons", "hold"), buttons=1.0), ui)
    assert code == 0
    b = report["phases"]["g"]["buttons"]
    by_label = {w["label"]: w["codes"] for w in b["windows"]}
    assert by_label["L1"] == ["0x0001 L1"]
    assert by_label["D-pad left"] == ["0x0080 Left"]
    assert by_label["P"] == ["0x0800 P"]
    assert by_label[hw_spike.BUTTON_EXTRA_PROMPTS[0]] == ["0x1000 0x1000"]
    assert all(h["held_s"] == pytest.approx(0.15, abs=0.01) for h in b["holds"])
    hold = report["phases"]["g"]["hold"]["longest_hold"]
    assert hold["names"] == "L1"
    assert hold["held_s"] == pytest.approx(3.0, abs=0.01)
    assert hold["press_events"] == 29
    assert hold["press_interval_ms"] == pytest.approx(100, abs=1)
    assert hold["first_press_after_ms"] == pytest.approx(100, abs=1)
    assert "L1 hold: L1 held 3.00 s" in hw_spike.format_report(report)
    assert "button L1 (0x0001) Down" in ui.text()   # live feedback while capturing


def test_buttons_alone_switch_to_link_first():
    # regression: `--phase buttons,hold` on its own never sent LINK, and the real controller
    # only pushes Button packets in LINK mode, so every window came back empty
    fake = FakeController(buttons_need_link=True)

    def on_prompt(text):
        m = re.match(r"  -> Press (.+) once, then press Enter\.", text)
        if m:
            fake.press(0.3, BUTTON_CODES.get(m.group(1), 0x1000), hold_s=0.15)
        elif "hold L1 for about 3 seconds" in text:
            fake.press(0.5, 0x0001, hold_s=3.0, press_every=0.1)
    code, report, _ = run_fake(fake, interactive_config(("buttons", "hold"), buttons=1.0),
                               ScriptedUI(on_prompt=on_prompt))
    assert code == 0
    assert fake.mode_log and fake.mode_log[0][1] == 0x80
    assert fake.buttons_swallowed == 0
    by_label = {w["label"]: w["codes"] for w in report["phases"]["g"]["buttons"]["windows"]}
    assert by_label["L1"] == ["0x0001 L1"]
    assert report["phases"]["g"]["hold"]["longest_hold"]["code"] == "0x0001"
    assert fake.mode_log[-1][1] == 0x10   # still restored at the end


def test_mode_button_change_seen_and_link_forced_back():
    fake = FakeController(need_link=True)

    def on_prompt(text):
        if "press the controller's Mode button ONCE" in text:
            fake.mode = MODE_CONTROL           # the human toggles it by hand
            fake.push_button(0.2, 0x1000, 1)
            fake.push_button(0.3, 0x1000, 3)
    ui = ScriptedUI(on_prompt=on_prompt, answers=["", "screen says CONTROL", "screen says LINK"])
    code, report, _ = run_fake(fake, interactive_config(("link", "mode"), mode=2.0), ui)
    assert code == 0
    h = report["phases"]["h"]
    before, press, after = h["segments"]
    assert before["answer_rate_pct"] == 100
    assert press["answer_rate_pct"] == 0
    assert after["answer_rate_pct"] == 100
    assert len(press["button_events"]) == 2
    assert h["verdict"]["pc_sees_change"] is True
    assert h["verdict"]["pc_can_force_link"].startswith("yes")
    assert h["note_after_press"] == "screen says CONTROL"
    assert h["note_after_pc_link"] == "screen says LINK"
    assert fake.mode == MODE_CONTROL   # restored at the end


def test_console_gate_waits_for_the_drone_to_be_switched_off():
    answers = {(JOYSTICK, CONTROLLER): CONTROLLER, (INFORMATION, DRONE): DRONE, (STATE, DRONE): DRONE}
    fake = FakeController(answers=answers)

    def on_prompt(text):
        if "Switch the drone OFF now" in text:
            fake.answers = {(JOYSTICK, CONTROLLER): CONTROLLER}
    ui = ScriptedUI(on_prompt=on_prompt)
    _, report, _ = run_fake(fake, interactive_config(("centre",), centre=0.5), ui)
    assert report["interactive_gate"]["run"] is True
    assert report["interactive_gate"]["recheck_evidence"] == []
    assert "centre" in report["phases"]["f"]


def test_console_gate_skips_if_the_drone_keeps_answering():
    answers = {(JOYSTICK, CONTROLLER): CONTROLLER, (INFORMATION, DRONE): DRONE, (STATE, DRONE): DRONE}
    fake = FakeController(answers=answers)
    _, report, ui = run_fake(fake, interactive_config(("centre",), centre=0.5), ScriptedUI())
    assert report["interactive_gate"]["run"] is False
    assert "f" not in report["phases"]
    assert "Skipping the interactive steps" in ui.text()


# -- timed --remote mode ----------------------------------------------------------

class HookedTimedUI(hw_spike.TimedUI):
    """the real TimedUI, plus a hook so the fake can act when a phase starts"""

    def __init__(self, hook):
        self.hook = hook

    def say(self, text=""):
        super().say(text)
        self.hook(text)


def test_timed_mode_runs_every_interactive_step_without_stdin(monkeypatch, capsys):
    monkeypatch.setattr(sys, "stdin", NoStdin())
    fake = FakeController(need_link=True, mode=MODE_LINK)
    state = {"mode": "centre"}
    fake.sticks = triangle_sticks(state)
    order = ["L1", "L2", "R1", "H", "D-pad up"]

    def hook(text):
        if text.startswith("PHASE travel START"):
            state["mode"] = "travel"
        elif text.startswith("PHASE buttons START"):
            for i, label in enumerate(order):
                fake.press(0.1 + 0.15 * i, BUTTON_CODES[label], hold_s=0.05)
        elif text.startswith("PHASE hold START"):
            fake.press(0.2, 0x0001, hold_s=3.0, press_every=0.1)
        elif text.startswith("  Now: press the Mode button once"):
            fake.mode = MODE_CONTROL
    cfg = quick_config(steps=("centre", "travel", "buttons", "hold", "mode"))
    cfg.windows = {"centre": 0.3, "travel": 2.0, "buttons": 1.0, "hold": 4.0, "mode": 0.5}
    cfg.mode_side_s = 0.3
    code, report, _ = run_fake(fake, cfg, HookedTimedUI(hook))
    out = capsys.readouterr().out
    assert code == 0 and report["result"] == "ok"
    for name in ("centre", "travel", "buttons", "hold", "mode"):
        start = re.search(r"^PHASE %s START (\S+) .*window ([\d.]+) s$" % name, out, re.M)
        assert start, name
        assert start.group(1)[:4].isdigit()            # iso timestamp
        assert re.search(r"^PHASE %s END \S+" % name, out, re.M), name
        assert "DO NOW: " + hw_spike.STEP_INSTRUCTIONS[name] in out
    phases = report["phases"]
    assert phases["f"]["centre"]["window_s"] == 0.3
    assert phases["f"]["axes"]["left_x"]["travel"] == {"min": -100, "max": 100}
    assert phases["g"]["buttons"]["codes_in_order"] == ["0x%04X %s" % (BUTTON_CODES[l], hw_spike.button_names(
        BUTTON_CODES[l])) for l in order]
    assert phases["g"]["hold"]["longest_hold"]["held_s"] == pytest.approx(3.0, abs=0.01)
    assert phases["h"]["segments"][0]["answer_rate_pct"] == 100
    assert phases["h"]["segments"][1]["answer_rate_pct"] == 0
    assert phases["h"]["verdict"]["pc_can_force_link"].startswith("yes")
    assert "left: " in out or "s left" in out    # progress lines while a window runs


def test_timed_mode_skips_interactive_steps_if_a_drone_answers(monkeypatch):
    monkeypatch.setattr(sys, "stdin", NoStdin())
    answers = {(INFORMATION, DRONE): DRONE, (STATE, DRONE): DRONE}
    fake = FakeController(answers=answers)
    code, report, _ = run_fake(fake, quick_config(steps=("buttons",)), HookedTimedUI(lambda t: None))
    assert code == 0
    assert report["interactive_gate"]["run"] is False
    assert "switch it off" in report["interactive_gate"]["reason"]
    assert "g" not in report["phases"]


def test_timed_ui_refuses_to_read_stdin():
    with pytest.raises(RuntimeError):
        hw_spike.TimedUI().ask("anything?")
    assert hw_spike.TimedUI().enter_pressed() is False


def port_info():
    return SimpleNamespace(device="/dev/ttyACM9", name="ttyACM9", description="STM32 Virtual ComPort in FS Mode",
                           hwid="USB VID:PID=0483:5740", vid=0x0483, pid=0x5740, serial_number="TEST123",
                           manufacturer="STMicroelectronics", product=None, location=None, interface=None)


@pytest.mark.parametrize("argv,letter,key", [
    (["--remote", "--phase", "buttons", "--phase-seconds", "0.5"], "g", "buttons"),
    (["--timed", "--phase", "sticks", "--centre-s", "0.2", "--travel-s", "0.3"], "f", "travel"),
    (["--remote", "--phase", "mode", "--mode-s", "0.4"], "h", "segments"),
])
def test_main_remote_single_phase(monkeypatch, tmp_path, capsys, argv, letter, key):
    monkeypatch.setattr(sys, "stdin", NoStdin())
    fake = FakeController()
    for i in range(40):   # someone pressing L1 now and then for the whole run
        fake.press(0.1 * i, 0x0001, hold_s=0.04)
    monkeypatch.setattr(hw_spike, "find_ports", lambda: [port_info()])
    monkeypatch.setattr(hw_spike, "open_serial", lambda device: fake)
    monkeypatch.setattr(hw_spike, "make_clock", lambda ser: (fake.now, fake.sleep))
    code = hw_spike.main(argv + ["--out-dir", str(tmp_path)])
    out = capsys.readouterr().out
    assert code == 0
    data = json.loads(next(tmp_path.glob("hw_spike_report_*.json")).read_text())
    assert data["result"] == "ok" and data["ui_mode"] == "remote"
    # hands-on steps switch to LINK first (phase b) since buttons only arrive in LINK mode
    assert set(data["phases"]) == {letter, "b"}
    assert key in data["phases"][letter]
    step = data["settings"]["steps"][-1]
    assert re.search(r"^PHASE %s START " % step, out, re.M)
    assert re.search(r"^PHASE %s END " % step, out, re.M)
    if letter == "g":
        assert data["settings"]["windows_s"]["buttons"] == 0.5
        assert data["phases"]["g"]["buttons"]["events"]
    assert data["restore"]["ok"] is True
    assert "Press Enter" not in out
