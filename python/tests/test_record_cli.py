"""`codrone-sim record`: real-vs-sim refusals, the typed go, sessions written end to end.

nothing here opens a serial port. "real mode" tests give the recorder a fake drone in
place of the library's pair(); --sim tests run the real codrone-sim hook against
fake_recorder_drone behind a TCP port, found through a discovery file like the app's.
"""

import csv
import io
import json
import os
import signal
import socket
import struct
import threading
import types

import pytest

import fakesim
import support
from codrone_sim import autohook, cli as main_cli, discovery, hook, pthhook
from codrone_sim.record import cli, connect, flight, link as link_mod, session

pytestmark = support.needs_codrone_edu

F = pytest.importorskip("fake_recorder_drone")

ROUTINE = {
    "format": 1, "name": "cli-test", "area_m": [3.0, 3.0],
    "checklist": ["props on and clear", "a spotter stands by"],
    "phases": [
        {"id": "hover", "title": "Hover", "instructions": "Put the drone on the X.", "flight": True,
         "min_battery": 40, "segments": [{"id": "takeoff", "kind": "takeoff"},
                                         {"id": "hold", "kind": "hover", "duration_s": 0.5},
                                         {"id": "land", "kind": "land"}]},
        {"id": "steps", "title": "Steps", "flight": True, "min_battery": 40,
         "segments": [{"id": "takeoff", "kind": "takeoff"},
                      {"id": "pitch+50", "kind": "step", "axis": "pitch", "amount": 50, "duration_s": 0.2,
                       "rest_s": 0.2},
                      {"id": "pitch-50", "kind": "step", "axis": "pitch", "amount": -50, "duration_s": 0.2,
                       "rest_s": 0.2},
                      {"id": "land", "kind": "land"}]},
        {"id": "move", "title": "Move", "flight": True, "min_battery": 40,
         "segments": [{"id": "takeoff", "kind": "takeoff"},
                      {"id": "fwd", "kind": "move", "direction": "forward", "distance_cm": 30, "speed_m_s": 0.5,
                       "rest_s": 0.1},
                      {"id": "land", "kind": "land"},
                      {"id": "truth", "kind": "truth", "move_segment": "fwd"}]},
        {"id": "colors", "title": "Colours", "flight": False,
         "segments": [{"id": "red", "kind": "capture", "capture": "color", "label": "pad_red", "prompt": "red pad",
                       "duration_s": 0.3, "params": {"surface": "pad_red"}},
                      {"id": "front-50", "kind": "capture", "capture": "range", "label": "front_50",
                       "prompt": "50 cm from the wall", "duration_s": 0.3, "params": {"sensor": "front",
                                                                                      "distance_cm": 50}}]},
        {"id": "sticks", "title": "Controller", "flight": False,
         "segments": [{"id": "centre", "kind": "capture", "capture": "controller", "label": "centre",
                       "prompt": "hands off", "duration_s": 0.3, "params": {}}]},
    ],
}


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    for name, value in (("TAKEOFF_TIMEOUT_S", 0.6), ("TAKEOFF_SETTLE_S", 0.15), ("LAND_TIMEOUT_S", 0.6),
                        ("LAND_SETTLE_S", 0.15), ("LAND_READY_TIMEOUT_S", 0.8), ("MOVE_SETTLE_EXTRA_S", 0.1),
                        ("TURN_HOVER_AFTER_S", 0.1)):
        monkeypatch.setattr(flight, name, value)


@pytest.fixture
def routine_path(tmp_path):
    path = tmp_path / "routine.json"
    path.write_text(json.dumps(ROUTINE), encoding="utf-8")
    return str(path)


class Answers(object):
    def __init__(self, *answers):
        self.answers = list(answers)
        self.prompts = []

    def __call__(self, prompt):
        self.prompts.append(prompt)
        if not self.answers:
            raise EOFError
        return self.answers.pop(0)


class WatchedKeys(object):
    """a key source that records whether it is open; never presses anything."""

    def __init__(self, opens=True):
        self.opens = opens
        self.is_open = False
        self.opened = 0

    def open(self):
        self.opened += 1
        self.is_open = self.opens
        return self.opens

    def close(self):
        self.is_open = False

    def read_key(self, timeout):
        import time
        time.sleep(timeout)
        return None


def console(*answers, tty=True):
    out = io.StringIO()
    ask = Answers(*answers)
    return cli.Console(input_fn=ask, out=out, is_tty=lambda: tty, key_source=WatchedKeys()), ask, out


def no_drone():
    raise AssertionError("the recorder made a Drone although it should have refused first")


class Port(object):
    def __init__(self, device, vid=connect.STM_VID):
        self.device, self.vid = device, vid


def real_deps(tmp_path, fake=None, ports=("/dev/ttyACM0",), env=None):
    """deps for real mode: one USB controller, no enable, and a fake in place of pair()."""
    made = []

    def new_drone():
        from codrone_edu.drone import Drone

        if fake is None:
            no_drone()
        drone = Drone()

        def pair(port=None):
            # what the library's pair() ends with, minus the serial port
            made.append(port)
            drone._serialport = fake
            drone._flagThreadRun = True
            drone._thread = threading.Thread(target=drone._receiving, daemon=True)
            drone._thread.start()

        drone.pair = pair
        return drone

    deps = cli.Deps(new_drone=new_drone, comports=lambda: [Port(p) for p in ports], env=env or {},
                    site_dir=str(tmp_path / "site"))
    deps.paired = made
    return deps


def events(folder):
    with open(os.path.join(folder, "events.csv"), newline="", encoding="utf-8") as f:
        return [(r["kind"], r["detail"]) for r in csv.DictReader(f)]


def only_session(out_dir):
    names = [n for n in os.listdir(out_dir) if os.path.isdir(os.path.join(out_dir, n))]
    assert len(names) == 1, names
    return os.path.join(out_dir, names[0])


def flight_events(fake, kind):
    return [p for p in fake.sent(F.COMMAND) if p.payload == bytes([F.CMD_FLIGHT_EVENT, kind])]


# ---------------------------------------------------------------- real mode refusals

def test_yes_is_refused_in_real_mode(tmp_path, routine_path, capsys):
    ui, _, _ = console()
    code = cli.main(["fly", "--phase", "hover", "--yes", "--routine", routine_path, "--out", str(tmp_path)],
                    ui=ui, deps=real_deps(tmp_path))
    assert code == connect.EXIT_REFUSED
    assert "--yes is only for --sim" in capsys.readouterr().err


def test_real_mode_is_refused_while_the_sim_hook_is_active(tmp_path, routine_path, capsys):
    hook.install([(1, 1)])
    ui, _, _ = console()
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path], ui=ui, deps=real_deps(tmp_path))
    assert code == connect.EXIT_REFUSED
    assert "hook is active" in capsys.readouterr().err


def test_real_mode_is_refused_when_codrone_sim_enable_is_on(tmp_path, routine_path, capsys):
    site = tmp_path / "site"
    site.mkdir()
    pthhook.enable(str(site))
    ui, _, _ = console()
    code = cli.main(["check"], ui=ui, deps=real_deps(tmp_path))
    assert code == connect.EXIT_REFUSED
    err = capsys.readouterr().err
    assert "codrone-sim disable" in err and "real mode" in err


def test_real_mode_is_refused_when_the_enable_hook_is_armed(tmp_path, routine_path, monkeypatch, capsys):
    monkeypatch.setattr(autohook, "_armed", object())
    ui, _, _ = console()
    assert cli.main(["check"], ui=ui, deps=real_deps(tmp_path)) == connect.EXIT_REFUSED
    assert "armed" in capsys.readouterr().err


def test_real_mode_is_refused_in_a_child_of_codrone_sim_run(tmp_path, capsys):
    ui, _, _ = console()
    deps = real_deps(tmp_path, env={autohook.ENV_CHILD: "{}"})
    assert cli.main(["check"], ui=ui, deps=deps) == connect.EXIT_REFUSED
    assert "codrone-sim run" in capsys.readouterr().err


def test_real_flights_need_a_terminal(tmp_path, routine_path, capsys):
    ui, _, _ = console(tty=False)
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path], ui=ui, deps=real_deps(tmp_path))
    assert code == connect.EXIT_REFUSED
    assert "terminal" in capsys.readouterr().err


@pytest.mark.parametrize("ports,port,message", [
    ((), None, "no CoDrone EDU controller"),
    (("/dev/ttyACM0", "/dev/ttyACM1"), None, "several controllers"),
    (("/dev/ttyACM0",), "SIM-DRONE-1", "simulator port"),
    (("/dev/ttyACM0",), "/dev/ttyUSB7", "not a CoDrone EDU controller"),
])
def test_real_mode_needs_exactly_one_real_controller(tmp_path, ports, port, message, capsys):
    ui, _, _ = console()
    argv = ["check"] + (["--port", port] if port else [])
    assert cli.main(argv, ui=ui, deps=real_deps(tmp_path, ports=ports)) == connect.EXIT_REFUSED
    assert message in capsys.readouterr().err


def test_a_controller_list_with_simulator_ports_is_not_a_controller():
    ports = [Port("SIM-DRONE-1"), Port("/dev/ttyACM0", vid=0x1234)]
    with pytest.raises(connect.Refused, match="no CoDrone EDU controller"):
        connect.find_controller(comports=lambda: ports)


def test_after_pairing_a_real_session_refuses_the_simulator_port():
    with pytest.raises(connect.Refused, match="not the real controller"):
        connect.check_real_port(types.SimpleNamespace(_serialport=hook.SimSerial()))
    with pytest.raises(connect.Refused, match="not the simulator"):
        connect.check_sim_port(types.SimpleNamespace(_serialport=F.FakeDrone()))


# ---------------------------------------------------------------- real mode with a fake drone

def test_real_flight_needs_the_typed_phase_id(tmp_path, routine_path):
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    ui, ask, out = console("yes", "go")
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s"),
                     "--drone-name", "team-a"], ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_PHASE
    assert flight_events(fake, F.EVENT_TAKEOFF) == []
    assert not [p for p in fake.sent() if p.dtype == F.CONTROL]
    text = out.getvalue()
    assert "REAL DRONE" in text and "skipped" in text
    assert any("Type hover" in p for p in ask.prompts)
    folder = only_session(str(tmp_path / "s"))
    assert "go" not in [k for k, _ in events(folder)]


def test_real_flight_with_the_go_flies_and_logs_it(tmp_path, routine_path):
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    ui, ask, out = console("yes", "hover")
    deps = real_deps(tmp_path, fake)
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s"),
                     "--drone-name", "team-a", "--battery-id", "B2", "--floor", "gym_hardwood"], ui=ui, deps=deps)
    assert code == cli.EXIT_OK, out.getvalue()
    assert deps.paired == ["/dev/ttyACM0"]
    assert fake.takeoffs == 1 and fake.landings == 1
    folder = only_session(str(tmp_path / "s"))
    assert os.path.basename(folder).endswith("_team-a")
    meta = session.load_meta(folder)
    assert meta["source"] == "real" and meta["sim"] is None
    assert meta["drone"]["firmware"] == [25, 2, 1] and meta["drone"]["battery_id"] == "B2"
    assert meta["venue"]["floor"] == "gym_hardwood"
    assert meta["routine"]["name"] == "cli-test" and len(meta["routine"]["sha256"]) == 64
    ev = events(folder)
    assert ("go", "hover") in ev and ev.index(("go", "hover")) < ev.index(("phase_start", "hover"))


def test_real_checklist_must_be_confirmed(tmp_path, routine_path):
    fake = F.FakeDrone()
    ui, _, out = console("no")
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_PHASE
    assert "props on and clear" in out.getvalue() and "nothing flew" in out.getvalue()
    assert not [p for p in fake.sent() if p.dtype in (F.CONTROL, F.COMMAND)]


def test_low_battery_skips_the_phase_before_the_go(tmp_path, routine_path):
    fake = F.FakeDrone(battery=38)
    ui, ask, out = console("yes", "hover")
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_PHASE
    assert "below the 40 %" in out.getvalue()
    assert flight_events(fake, F.EVENT_TAKEOFF) == []
    assert not any("Type hover" in p for p in ask.prompts)


def test_space_in_a_real_flight_estops(tmp_path, routine_path):
    import time

    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)

    class Keys(object):
        def __init__(self):
            self.armed = time.perf_counter() + 1e9

        def open(self):
            self.armed = time.perf_counter() + 0.5
            return True

        def close(self):
            pass

        def read_key(self, timeout):
            time.sleep(timeout)
            if time.perf_counter() > self.armed:
                self.armed = time.perf_counter() + 1e9
                return " "
            return None

    ui, _, out = console("yes", "hover")
    ui.key_source = Keys()
    long_hover = json.loads(open(routine_path).read())
    long_hover["phases"][0]["segments"][1]["duration_s"] = 5.0
    path = tmp_path / "long.json"
    path.write_text(json.dumps(long_hover))
    code = cli.main(["fly", "--phase", "hover", "--routine", str(path), "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_PHASE
    assert fake.estops >= 1 and fake.landings == 0
    folder = only_session(str(tmp_path / "s"))
    assert ("estop", "Space") in events(folder)
    meta = session.load_meta(folder)
    assert meta["phases"][0]["ended"] == "estop"
    assert threading.active_count() < 50


# ---------------------------------------------------------------- --sim

@pytest.fixture
def sim(tmp_path, monkeypatch):
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    front = F.TcpFront(fake)
    control = fakesim.FakeControlServer()
    path = tmp_path / "running.json"
    fakesim.write_discovery(path, [front.port], control.port)
    monkeypatch.setenv(discovery.ENV_FILE, str(path))
    sim = types.SimpleNamespace(fake=fake, front=front, control=control, discovery=str(path))
    yield sim
    front.close()
    control.close()


def test_sim_mode_refuses_without_a_simulator(tmp_path, routine_path, capsys):
    ui, _, _ = console()
    deps = cli.Deps(new_drone=no_drone)
    code = cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--routine", routine_path], ui=ui, deps=deps)
    assert code == connect.EXIT_NO_SIMULATOR
    assert "no simulator is running" in capsys.readouterr().err
    assert not hook.is_installed()


def test_sim_mode_refuses_a_simulator_that_does_not_answer(tmp_path, routine_path, monkeypatch, capsys):
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    dead = s.getsockname()[1]
    s.close()
    path = tmp_path / "running.json"
    fakesim.write_discovery(path, [dead], dead)
    monkeypatch.setenv(discovery.ENV_FILE, str(path))
    ui, _, _ = console()
    code = cli.main(["check", "--sim"], ui=ui, deps=cli.Deps(new_drone=no_drone))
    assert code == connect.EXIT_NO_SIMULATOR
    assert "does not answer" in capsys.readouterr().err


def test_sim_fly_hover_and_steps_writes_a_session(tmp_path, routine_path, sim):
    ui, ask, out = console()
    out_dir = str(tmp_path / "sessions")
    code = cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--phase", "steps", "--routine", routine_path,
                     "--out", out_dir], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK, out.getvalue()
    assert ask.prompts == []                       # --yes: no questions in sim mode
    assert "SIMULATOR" in out.getvalue() and "REAL DRONE" not in out.getvalue()
    assert sim.front.connections == 1 and hook.is_installed()
    assert sim.fake.takeoffs == 2 and sim.fake.landings == 2
    folder = only_session(out_dir)
    assert os.path.basename(folder).endswith("_sim-drone-1")
    meta = session.load_meta(folder)
    assert meta["source"] == "sim" and meta["sim"]["realism"] == "ideal"
    assert [p["id"] for p in meta["phases"]] == ["hover", "steps"]
    assert all(p["ended"] == "done" for p in meta["phases"])
    assert [s["id"] for s in meta["segments"]] == [
        "hover.takeoff", "hover.hold", "hover.land", "steps.takeoff", "steps.pitch+50", "steps.pitch-50",
        "steps.land"]
    with open(os.path.join(folder, "commands.csv"), newline="") as f:
        rows = list(csv.DictReader(f))
    controls = [r for r in rows if r["data_type"] == "Control"]
    assert any(struct.unpack("<4b", bytes.fromhex(r["payload"])) == (0, 50, 0, 0) for r in controls)
    with open(os.path.join(folder, "state.csv"), newline="") as f:
        flights = [int(r["mode_flight"]) for r in csv.DictReader(f)]
    assert flight.FLIGHT in flights and flights[-1] == flight.READY
    assert "Saved to" in out.getvalue()


def test_sim_fly_without_yes_asks_like_real_mode(tmp_path, routine_path, sim):
    ui, ask, out = console("yes", "hovr")
    code = cli.main(["fly", "--sim", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_PHASE and sim.fake.takeoffs == 0


def test_sim_move_phase_records_truth(tmp_path, routine_path, sim):
    ui, _, out = console()
    code = cli.main(["fly", "--sim", "--yes", "--phase", "move", "--routine", routine_path, "--out",
                     str(tmp_path / "s")], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK, out.getvalue()
    meta = session.load_meta(only_session(str(tmp_path / "s")))
    (truth,) = meta["truth"]
    assert truth["segment"] == "move.fwd" and truth["commanded_cm"] == [30.0, 0.0, 0.0]
    assert truth["measured_cm"] is None          # the fake control port has no snapshot


def test_real_truth_prompt_takes_x_y_or_skip(tmp_path, routine_path):
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    ui, ask, out = console("yes", "move", "about a metre", "31, -2")
    code = cli.main(["fly", "--phase", "move", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_OK, out.getvalue()
    meta = session.load_meta(only_session(str(tmp_path / "s")))
    assert meta["truth"][0]["measured_cm"] == [31.0, -2.0]
    assert "two numbers" in out.getvalue()


def test_the_key_watcher_lets_go_of_the_terminal_before_the_truth_prompt(tmp_path, routine_path):
    # in cbreak mode the key thread would eat what the person types at the prompt
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    keys = WatchedKeys()
    seen = []
    answers = ["yes", "move"]
    ui, _, out = console()
    ui.key_source = keys

    def input_fn(prompt):
        if "landing point" in prompt:
            seen.append((keys.is_open, signal.getsignal(signal.SIGINT)))
            return "30 0"
        return answers.pop(0)

    ui.input_fn = input_fn
    before = signal.getsignal(signal.SIGINT)
    code = cli.main(["fly", "--phase", "move", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_OK, out.getvalue()
    assert keys.opened == 1
    assert seen and seen[0][0] is False                       # the watcher is closed
    assert seen[0][1] is before                               # and Ctrl+C is back to what it was


def test_ctrl_c_at_the_truth_prompt_skips_it(tmp_path, routine_path):
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    ui, ask, out = console("yes", "move")

    def interrupt(prompt):
        if "landing point" in prompt:
            raise KeyboardInterrupt
        return ask(prompt)

    ui.input_fn = interrupt
    code = cli.main(["fly", "--phase", "move", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_OK, out.getvalue()
    (truth,) = session.load_meta(only_session(str(tmp_path / "s")))["truth"]
    assert truth["measured_cm"] is None and "Ctrl+C" in truth["notes"]


def test_ctrl_c_at_the_go_prompt_quits_cleanly(tmp_path, routine_path, capsys):
    fake = F.FakeDrone()
    ui, ask, out = console("yes")

    def interrupt(prompt):
        if "take off" in prompt:
            raise KeyboardInterrupt
        return ask(prompt)

    ui.input_fn = interrupt
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_INTERRUPTED
    assert "nothing flew" in capsys.readouterr().err.lower()
    assert flight_events(fake, F.EVENT_TAKEOFF) == []
    assert not fake.is_open                                    # the link was closed


def test_real_flight_is_refused_when_space_cannot_be_watched(tmp_path, routine_path):
    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)
    ui, _, out = console("yes", "hover")
    ui.key_source = WatchedKeys(opens=False)
    code = cli.main(["fly", "--phase", "hover", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_PHASE
    assert "Space" in out.getvalue() and "not flying" in out.getvalue()
    assert flight_events(fake, F.EVENT_TAKEOFF) == []


def test_fly_refuses_a_capture_phase(tmp_path, routine_path, sim, capsys):
    ui, _, _ = console()
    code = cli.main(["fly", "--sim", "--yes", "--phase", "colors", "--routine", routine_path], ui=ui,
                    deps=cli.Deps())
    assert code == cli.EXIT_USAGE and "no-fly phase" in capsys.readouterr().err


def test_unknown_phase_lists_the_known_ones(tmp_path, routine_path, sim, capsys):
    ui, _, _ = console()
    code = cli.main(["fly", "--sim", "--yes", "--phase", "hoover", "--routine", routine_path], ui=ui,
                    deps=cli.Deps())
    assert code == cli.EXIT_USAGE and "hover, steps, move" in capsys.readouterr().err


def test_sim_capture_sends_nothing_that_moves(tmp_path, routine_path, sim):
    ui, _, out = console()
    out_dir = str(tmp_path / "s")
    code = cli.main(["capture", "--sim", "--yes", "--phase", "colors", "--phase", "sticks", "--routine",
                     routine_path, "--out", out_dir], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK, out.getvalue()
    assert all(link_mod.no_motion_allowed(p.dtype, p.dst, p.payload) for p in sim.fake.sent())
    assert not flight_events(sim.fake, F.EVENT_TAKEOFF)
    modes = [p.payload[1] for p in sim.fake.sent(F.COMMAND) if p.payload[0] == F.CMD_MODE_CONTROLLER]
    assert modes[:1] == [cli.MODE_LINK] and modes[-1] == cli.MODE_CONTROL
    folder = only_session(out_dir)
    meta = session.load_meta(folder)
    assert [c["label"] for c in meta["captures"]] == ["pad_red", "front_50", "centre"]
    assert meta["captures"][0]["params"] == {"surface": "pad_red"}
    for stem in ("card_color", "range", "joystick"):
        with open(os.path.join(folder, stem + ".csv")) as f:
            assert len(f.readlines()) > 3, stem


def test_controller_captures_work_with_the_drone_switched_off(tmp_path, routine_path):
    # capture-controller asks for the drone to be off, so only the controller answers
    fake = F.FakeDrone(drone_on=False)
    ui, _, out = console("")
    code = cli.main(["capture", "--phase", "sticks", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_OK, out.getvalue()
    folder = only_session(str(tmp_path / "s"))
    assert [c["label"] for c in session.load_meta(folder)["captures"]] == ["centre"]
    with open(os.path.join(folder, "joystick.csv")) as f:
        assert len(f.readlines()) > 3


def test_drone_captures_need_the_drone(tmp_path, routine_path, capsys):
    fake = F.FakeDrone(drone_on=False)
    ui, _, _ = console("")
    code = cli.main(["capture", "--phase", "colors", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_NO_DRONE and "does not answer" in capsys.readouterr().err


def test_capture_without_yes_can_skip_a_window(tmp_path, routine_path, sim):
    ui, _, out = console("s", "")
    code = cli.main(["capture", "--sim", "--phase", "colors", "--routine", routine_path, "--out",
                     str(tmp_path / "s")], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK
    meta = session.load_meta(only_session(str(tmp_path / "s")))
    assert [c["label"] for c in meta["captures"]] == ["front_50"]


def test_sim_check_reads_everything_and_moves_nothing(tmp_path, sim):
    ui, _, out = console()
    code = cli.main(["check", "--sim"], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK, out.getvalue()
    text = out.getvalue()
    assert "firmware 25.2.1" in text and "battery     90 %" in text
    assert "State (drone)" in text and "Joystick (controller)" in text
    # pair() itself sends its settings and one centred stick; nothing else but requests
    sent = sim.fake.sent()
    assert all(link_mod.no_motion_allowed(p.dtype, p.dst, p.payload) for p in sent)
    assert [p for p in sent if p.dtype not in (F.REQUEST, F.COMMAND, F.CONTROL)] == []
    assert not os.listdir(str(tmp_path)) or "sessions" not in os.listdir(str(tmp_path))


def test_sessions_can_be_continued_and_listed(tmp_path, routine_path, sim):
    out_dir = str(tmp_path / "s")
    ui, _, out = console()
    assert cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--routine", routine_path, "--out", out_dir],
                    ui=ui, deps=cli.Deps()) == 0
    folder = only_session(out_dir)
    ui, _, out = console()
    assert cli.main(["capture", "--sim", "--yes", "--phase", "colors", "--routine", routine_path,
                     "--session", folder], ui=ui, deps=cli.Deps()) == 0
    meta = session.load_meta(folder)
    assert [p["id"] for p in meta["phases"]] == ["hover", "colors"]
    ui, _, out = console()
    assert cli.main(["list", "--out", out_dir], ui=ui) == 0
    assert os.path.basename(folder) in out.getvalue() and "hover,colors" in out.getvalue()


def test_a_phase_already_in_the_session_is_refused(tmp_path, routine_path, sim, capsys):
    # the fit replays a phase by its id (the first record), so a second copy in one session would be
    # ignored; a repeat goes into a new session folder
    out_dir = str(tmp_path / "s")
    ui, _, _ = console()
    assert cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--routine", routine_path, "--out", out_dir],
                    ui=ui, deps=cli.Deps()) == 0
    folder = only_session(out_dir)
    ui, _, _ = console()
    code = cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--routine", routine_path, "--session", folder],
                    ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_USAGE
    err = capsys.readouterr().err
    assert "already in" in err and "new session" in err
    assert sim.fake.takeoffs == 1
    ui, _, _ = console()
    assert cli.main(["fly", "--sim", "--yes", "--phase", "steps", "--phase", "steps", "--routine", routine_path],
                    ui=ui, deps=cli.Deps()) == cli.EXIT_USAGE


def test_a_battery_swap_on_a_continued_session_is_logged(tmp_path, routine_path, sim):
    out_dir = str(tmp_path / "s")
    ui, _, _ = console()
    assert cli.main(["capture", "--sim", "--yes", "--phase", "colors", "--routine", routine_path, "--out", out_dir,
                     "--battery-id", "B1"], ui=ui, deps=cli.Deps()) == 0
    folder = only_session(out_dir)
    ui, _, _ = console()
    assert cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--routine", routine_path, "--session", folder,
                     "--battery-id", "B2"], ui=ui, deps=cli.Deps()) == 0
    assert ("note", "battery B2") in events(folder)
    assert session.load_meta(folder)["drone"]["battery_id"] == "B1"


def test_a_sim_recording_will_not_continue_a_real_session(tmp_path, routine_path, sim, capsys):
    folder = tmp_path / "real-session"
    meta = session.new_meta("real", session.drone_info("a"), session.venue(""), {})
    session.SessionWriter.create(str(folder), meta).close()
    ui, _, _ = console()
    code = cli.main(["fly", "--sim", "--yes", "--phase", "hover", "--routine", routine_path, "--session",
                     str(folder)], ui=ui, deps=cli.Deps())
    assert code == connect.EXIT_REFUSED and "is a real session" in capsys.readouterr().err
    assert sim.fake.takeoffs == 0


def test_sim_pilot_passes_the_sticks_through(tmp_path, routine_path, sim):
    sim.fake.joystick = (0, 0, 0, 30)
    ui, _, out = console()
    code = cli.main(["pilot", "--sim", "--yes", "--seconds", "0.6", "--routine", routine_path, "--out",
                     str(tmp_path / "s")], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK, out.getvalue()
    meta = session.load_meta(only_session(str(tmp_path / "s")))
    assert [s["id"] for s in meta["segments"]] == ["pilot.takeoff", "pilot.fly", "pilot.land"]
    assert struct.pack("<4b", 0, 30, 0, 0).hex() in {p.payload.hex() for p in sim.fake.sent(F.CONTROL)}
    # LINK by default, so the drone flies only what the pc sends; remote control again at the end
    modes = [p.payload[1] for p in sim.fake.sent(F.COMMAND) if p.payload[0] == F.CMD_MODE_CONTROLLER]
    assert modes[0] == cli.MODE_LINK and modes[-1] == cli.MODE_CONTROL
    assert sim.fake.mode_controller == cli.MODE_CONTROL


def test_pilot_no_link_leaves_the_controller_alone(tmp_path, routine_path, sim):
    ui, _, out = console()
    code = cli.main(["pilot", "--sim", "--yes", "--no-link", "--seconds", "0.3", "--routine", routine_path,
                     "--out", str(tmp_path / "s")], ui=ui, deps=cli.Deps())
    assert code == cli.EXIT_OK, out.getvalue()
    assert not [p for p in sim.fake.sent(F.COMMAND) if p.payload[0] == F.CMD_MODE_CONTROLLER]


def test_pilot_gives_the_controller_back_after_an_estop(tmp_path, routine_path):
    import time

    fake = F.FakeDrone(takeoff_s=0.1, land_s=0.1)

    class SpaceSoon(WatchedKeys):
        def read_key(self, timeout):
            time.sleep(timeout)
            if self.opened and time.perf_counter() - self.t_open > 0.6 and not getattr(self, "done", False):
                self.done = True
                return " "
            return None

        def open(self):
            self.t_open = time.perf_counter()
            return WatchedKeys.open(self)

    ui, _, out = console("yes", "pilot")
    ui.key_source = SpaceSoon()
    code = cli.main(["pilot", "--seconds", "5", "--routine", routine_path, "--out", str(tmp_path / "s")],
                    ui=ui, deps=real_deps(tmp_path, fake))
    assert code == cli.EXIT_PHASE
    assert fake.estops >= 1 and fake.mode_controller == cli.MODE_CONTROL


def test_list_with_no_sessions(tmp_path):
    ui, _, out = console()
    assert cli.main(["list", "--out", str(tmp_path / "none")], ui=ui) == 0
    assert "No sessions" in out.getvalue()


def test_the_main_cli_has_the_record_command(tmp_path, capsys):
    assert main_cli.main(["record", "list", "--out", str(tmp_path)]) == 0
    assert "No sessions" in capsys.readouterr().out
