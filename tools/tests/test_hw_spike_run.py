"""end-to-end runs of hw_spike's automatic steps against the fake controller.

checks the report numbers (answer rates, round trips, the gap sweep), the drone
warning, that remote-control mode is restored on errors and ctrl+c, unplugging,
a controller that never answers, and main()'s error paths.
"""

import ast
import inspect
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import hw_spike
from fake_controller import (CONTROLLER, DRONE, INFORMATION, JOYSTICK, STATE, FakeController)
from spike_helpers import ScriptedUI, mode_commands, quick_config, run_fake


def test_full_automatic_run_numbers():
    fake = FakeController(latency_ms=6.5, min_gap_ms=3.0, lose_every=8)
    code, report, ui = run_fake(fake)
    assert code == 0 and report["result"] == "ok"
    phases = report["phases"]

    c = phases["c"]["stats"]
    # every 8th answerable request is lost and retried once: 40 samples need 45 attempts
    assert (c["samples"], c["samples_answered"]) == (40, 40)
    assert (c["attempts"], c["attempts_answered"], c["misses"]) == (45, 40, 5)
    assert c["attempt_rate_pct"] == pytest.approx(88.9, abs=0.05)
    rtt = c["rtt_ms"]
    assert rtt["n"] == 40
    for key in ("min", "median", "p95", "max"):
        assert rtt[key] == pytest.approx(6.5, abs=0.01)
    # 40 answered tries at 6.5 ms plus 5 misses that each wait out the 40 ms timeout
    assert c["elapsed_s"] == pytest.approx(0.46, abs=0.005)
    assert c["effective_hz"] == pytest.approx(40 / 0.46, rel=0.02)
    assert c["reply_from"] == {"Controller": 40}
    assert c["late_replies"] == 0

    d = phases["d"]["stats"]
    assert d["gave_up"] is True
    assert (d["attempts"], d["attempts_answered"], d["samples"]) == (20, 0, 10)
    assert d["rtt_ms"] == {"n": 0}

    series = {(s["request"], s["to"]): s for s in phases["e"]["series"]}
    info_c = series[("Information", "Controller")]
    assert info_c["stats"]["samples_answered"] == 5
    assert info_c["values"][0]["firmware"] == "25.2.1"
    assert info_c["values"][0]["device_kind"] == "Controller"
    assert series[("State", "Drone")]["stats"]["attempts_answered"] == 0
    assert phases["e"]["drone_evidence"] == []
    assert report["warnings"] == []
    assert report["versions"]["controller"]["firmware"] == "25.2.1"

    # every step is stamped
    for letter in "abcde":
        assert phases[letter]["t_end"] >= phases[letter]["t_start"]
        assert phases[letter]["started_at"]
    assert "PHASE joystick-controller START" in ui.text()
    assert "PHASE joystick-controller END" in ui.text()

    # the human report has the key numbers in it
    text = hw_spike.format_report(report)
    assert "40/45 (89%)" in text
    assert "6.5 / 6.5 / 6.5 / 6.5 ms" in text
    assert "gave up after 20 misses" in text


def test_gap_sweep_finds_the_drop_gap():
    fake = FakeController(min_gap_ms=3.0)
    _, report, _ = run_fake(fake, quick_config(steps=("joystick-controller",)))
    sweep = {round(g["gap_ms"]): g for g in report["phases"]["c"]["gap_sweep"]}
    assert set(sweep) == {2, 4, 6, 10, 20}
    # at 2 ms only the first request of the burst gets through, the rest are too close
    assert sweep[2]["replies"] == 1
    for gap in (4, 6, 10, 20):
        assert sweep[gap]["replies"] == 30
        assert sweep[gap]["send_interval_ms"]["median"] == pytest.approx(gap, abs=0.3)
    assert "gap sweep" in hw_spike.format_report(report)


def test_link_step_logs_what_comes_back():
    fake = FakeController(ack_commands=True)
    _, report, _ = run_fake(fake, quick_config(steps=("link",)))
    copies = report["phases"]["b"]["copies"]
    assert len(copies) == 2
    assert copies[0]["first_packet_ms"] == pytest.approx(6.5, abs=0.01)
    assert copies[0]["acks"][0]["acked_type"] == "Command"
    assert fake.mode == hw_spike.MODE_CONTROL    # restored at the end


def test_passive_listen_counts_pushed_packets():
    fake = FakeController()
    fake.push_button(1.0, 0x0001, 1)
    fake.push_button(1.2, 0x0001, 3)
    _, report, _ = run_fake(fake, quick_config(steps=("listen",)))
    a = report["phases"]["a"]
    assert a["packets"] == 2
    assert a["summary"][0]["type"] == "Button" and a["summary"][0]["count"] == 2


def test_no_replies_at_all_is_a_result_not_a_crash():
    fake = FakeController(answers={})
    code, report, ui = run_fake(fake)
    assert code == 0 and report["result"] == "ok"
    assert report["phases"]["c"]["stats"]["attempts_answered"] == 0
    assert report["phases"]["c"]["gap_sweep_skipped"]
    text = hw_spike.format_report(report)
    assert "no replies" in text
    assert report["restore"]["ok"]


def test_drone_answering_gives_a_loud_warning():
    answers = {(JOYSTICK, CONTROLLER): CONTROLLER, (INFORMATION, CONTROLLER): CONTROLLER,
               (INFORMATION, DRONE): DRONE, (STATE, DRONE): DRONE, (JOYSTICK, DRONE): DRONE}
    fake = FakeController(answers=answers)
    _, report, ui = run_fake(fake)
    ev = report["phases"]["e"]["drone_evidence"]
    assert any("from=Drone" in e for e in ev)
    assert any("describes a drone" in e for e in ev)
    assert any("State requests addressed to the drone" in e for e in ev)
    assert len(report["warnings"]) == 1 and "DRONE ANSWERED" in report["warnings"][0]
    assert "!! WARNING: A DRONE ANSWERED" in ui.text()
    assert report["versions"]["drone"]["model_number"] == "0x00081003"


def test_drone_warning_with_drone_on_reminds_about_propellers():
    answers = {(INFORMATION, DRONE): DRONE, (STATE, DRONE): DRONE}
    _, report, ui = run_fake(FakeController(answers=answers), quick_config(drone_on=True))
    assert "PROPELLERS ARE REMOVED" in ui.text()


def test_restore_runs_after_an_exception(monkeypatch):
    fake = FakeController()

    def boom(self):
        raise RuntimeError("something broke mid-phase")
    monkeypatch.setattr(hw_spike.Spike, "step_joystick_drone", boom)
    code, report, _ = run_fake(fake)
    assert code == 1 and report["result"] == "error"
    assert "something broke" in report["errors"][0]
    modes = mode_commands(fake)
    assert [m for _, m in modes[-3:]] == [0x10, 0x10, 0x10]
    assert fake.mode == hw_spike.MODE_CONTROL
    assert report["restore"]["sent"] == 3


def test_restore_runs_after_ctrl_c_and_spike_reraises():
    fake = FakeController(interrupt_at=1000.0 + 2.0)   # during the 3 s passive listen
    link = hw_spike.Link(fake, clock=fake.now, sleep=fake.sleep)
    spike = hw_spike.Spike(link, quick_config(), ScriptedUI(), {})
    with pytest.raises(KeyboardInterrupt):
        spike.run()
    assert fake.mode == hw_spike.MODE_CONTROL
    assert [m for _, m in mode_commands(fake)] == [0x10, 0x10, 0x10]


def test_ctrl_c_through_run_gives_exit_130_and_a_partial_report():
    fake = FakeController(interrupt_at=1000.0 + 3.5)   # just after the LINK command
    code, report, _ = run_fake(fake)
    assert code == 130 and report["result"] == "interrupted"
    assert [m for _, m in mode_commands(fake)][0] == 0x80
    assert [m for _, m in mode_commands(fake)][-3:] == [0x10, 0x10, 0x10]
    assert report["sent"] and report["received"] is not None
    assert "interrupted" in hw_spike.format_report(report)


def short_full_config():
    cfg = quick_config(steps=hw_spike.STEP_ORDER)
    cfg.windows = {name: 1.0 for name in cfg.windows}
    cfg.mode_side_s = 1.0
    return cfg


def test_ctrl_c_in_every_step_restores_and_still_formats():
    _, ref, _ = run_fake(FakeController(), short_full_config())
    p = ref["phases"]
    starts = {"listen": p["a"], "link": p["b"], "joystick-controller": p["c"], "joystick-drone": p["d"],
              "info": p["e"], "centre": p["f"]["centre"], "travel": p["f"]["travel"],
              "buttons": p["g"]["buttons"], "hold": p["g"]["hold"], "mode": p["h"]}
    for step, info in starts.items():
        fake = FakeController(interrupt_at=1000.0 + info["t_start"] + 0.2)
        code, report, _ = run_fake(fake, short_full_config())
        assert code == 130, step
        assert report["errors"][0] == "stopped with ctrl+c during step %s" % step
        assert [m for _, m in mode_commands(fake)][-3:] == [0x10, 0x10, 0x10], step
        assert "Result     interrupted" in hw_spike.format_report(report)


def test_unplug_mid_run_is_reported():
    fake = FakeController(unplug_at=1000.0 + 5.0)   # during the joystick requests
    code, report, ui = run_fake(fake)
    assert code == 4 and report["result"] == "link_lost"
    assert "a" in report["phases"] and "b" in report["phases"]
    assert report["restore"]["ok"] is False
    assert "during step joystick-controller" in report["errors"][0]
    assert "COULD NOT restore" in ui.text()
    assert "unplugged" in ui.text()


def test_step_selection():
    assert hw_spike.resolve_steps("abcde") == hw_spike.STEP_ORDER[:5]
    assert hw_spike.resolve_steps(None, "sticks") == ("centre", "travel")
    assert hw_spike.resolve_steps(None, "mode,buttons") == ("buttons", "mode")
    assert hw_spike.resolve_steps("a", "hold") == ("listen", "hold")
    assert hw_spike.resolve_steps("abcdefgh", interactive=False) == hw_spike.STEP_ORDER[:5]
    assert hw_spike.resolve_steps() == hw_spike.STEP_ORDER
    with pytest.raises(ValueError):
        hw_spike.resolve_steps(None, "takeoff")


# -- main(): ports, permissions, json --------------------------------------------------

def port_info(device="/dev/ttyACM9", vid=0x0483, pid=0x5740):
    return SimpleNamespace(device=device, name=device.split("/")[-1], description="STM32 Virtual ComPort in FS Mode",
                           hwid="USB VID:PID=0483:5740", vid=vid, pid=pid, serial_number="TEST123",
                           manufacturer="STMicroelectronics", product="STM32 Virtual ComPort", location="1-2:1.0",
                           interface=None)


def test_main_no_port(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(hw_spike, "find_ports", lambda: [port_info("/dev/ttyS0", vid=None, pid=None)])
    code = hw_spike.main(["--no-interactive", "--out-dir", str(tmp_path)])
    assert code == 2
    out = capsys.readouterr().out
    assert "No CoDrone EDU controller found" in out and "lsusb" in out
    data = json.loads(next(tmp_path.glob("hw_spike_report_*.json")).read_text())
    assert data["result"] == "no_port"
    assert data["ports_seen"][0]["device"] == "/dev/ttyS0"


def test_main_permission_denied_prints_the_fix(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(hw_spike, "find_ports", lambda: [port_info()])
    monkeypatch.setattr(hw_spike, "on_windows", lambda: False)

    def denied(device):
        raise hw_spike.serial.SerialException(13, "could not open port %s: [Errno 13] Permission denied: '%s'"
                                              % (device, device))
    monkeypatch.setattr(hw_spike, "open_serial", denied)
    code = hw_spike.main(["--no-interactive", "--out-dir", str(tmp_path)])
    assert code == 3
    out = capsys.readouterr().out
    assert "99-codrone-edu.rules" in out and "usermod -aG dialout" in out
    data = json.loads(next(tmp_path.glob("*.json")).read_text())
    assert data["result"] == "permission_denied"


def test_main_port_busy(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(hw_spike, "find_ports", lambda: [port_info()])

    def busy(device):
        raise hw_spike.serial.SerialException(11, "Could not exclusively lock port %s" % device)
    monkeypatch.setattr(hw_spike, "open_serial", busy)
    assert hw_spike.main(["--no-interactive", "--out-dir", str(tmp_path)]) == 3
    assert "in use by another program" in capsys.readouterr().out


def test_main_full_run_writes_json(monkeypatch, tmp_path, capsys):
    fake = FakeController(lose_every=8)
    monkeypatch.setattr(hw_spike, "find_ports", lambda: [port_info()])
    monkeypatch.setattr(hw_spike, "open_serial", lambda device: fake)
    monkeypatch.setattr(hw_spike, "make_clock", lambda ser: (fake.now, fake.sleep))
    code = hw_spike.main(["--no-interactive", "--count", "30", "--out-dir", str(tmp_path)])
    assert code == 0
    out = capsys.readouterr().out
    assert "SAFETY" in out and "Keep the drone switched OFF" in out
    assert "Which requests get answers" in out
    path = next(tmp_path.glob("hw_spike_report_*.json"))
    assert str(path.resolve()) in out
    data = json.loads(path.read_text())
    assert data["result"] == "ok"
    assert data["port"]["vid"] == "0483" and data["port"]["serial_number"] == "TEST123"
    assert data["environment"]["pyserial"] == hw_spike.serial.__version__
    assert data["environment"]["python"]
    assert set(data["phases"]) == set("abcde")
    assert data["skipped_steps"]["steps"] == ["centre", "travel", "buttons", "hold", "mode"]
    assert all(p["what"].startswith(("Request", "Command ModeController")) for p in data["sent"])
    assert any(r["type"] == "Joystick" and r["decoded"]["left_x"] == 0 for r in data["received"])
    assert fake.is_open is False


def test_drone_on_skips_the_interactive_steps(monkeypatch, tmp_path):
    fake = FakeController()
    monkeypatch.setattr(hw_spike, "find_ports", lambda: [port_info()])
    monkeypatch.setattr(hw_spike, "open_serial", lambda device: fake)
    monkeypatch.setattr(hw_spike, "make_clock", lambda ser: (fake.now, fake.sleep))
    assert hw_spike.main(["--drone-on", "--count", "10", "--out-dir", str(tmp_path)]) == 0
    data = json.loads(next(tmp_path.glob("*.json")).read_text())
    assert data["setup"]["drone_on"] is True
    assert "--drone-on" in data["skipped_steps"]["reason"]


def test_report_json_round_trips_and_stays_compact():
    fake = FakeController()
    _, report, _ = run_fake(fake)
    text = hw_spike.report_json(report)
    assert json.loads(text) == json.loads(json.dumps(report, default=str))
    assert text.count("\n") < len(report["received"]) + len(report["sent"]) + 40


def test_script_parses_as_python_39():
    src = Path(inspect.getsourcefile(hw_spike)).read_text()
    ast.parse(src, feature_version=(3, 9))
