"""tests for `codrone-sim run`: refusing without a simulator, and running scripts for real."""

import pytest

import fakesim
import support

MARKER_SCRIPT = """
import sys
open(sys.argv[1], "w").write("the script ran")
"""

PAIR_SCRIPT = """
import time
from codrone_edu.drone import Drone
drone = Drone()
drone.pair()
print("BATTERY", drone.get_battery())
drone.close()
print("DONE")
"""


def marker_run(tmp_path, extra_args=(), env=None):
    script = support.write(tmp_path / "marker.py", MARKER_SCRIPT)
    marker = tmp_path / "ran.txt"
    r = support.run_cli(["run"] + list(extra_args) + [script, str(marker)], env=env)
    return r, marker


# ---------------------------------------------------------------- refusing

def test_run_refuses_when_no_simulator_is_running(tmp_path):
    r, marker = marker_run(tmp_path)
    assert r.returncode == 3
    assert "no simulator is running" in r.stderr
    assert "never uses the real controller" in r.stderr
    assert not marker.exists(), "the script must not start without a simulator"


def test_run_refuses_a_stale_discovery_file(tmp_path):
    stale = tmp_path / "running.json"
    fakesim.write_discovery(stale, [support.free_port()], support.free_port())
    r, marker = marker_run(tmp_path, env={"CODRONE_SIM_DISCOVERY": str(stale)})
    assert r.returncode == 3
    assert "does not answer" in r.stderr
    assert not marker.exists()


def test_run_refuses_a_broken_discovery_file(tmp_path):
    broken = support.write(tmp_path / "running.json", "{not json")
    r, marker = marker_run(tmp_path, env={"CODRONE_SIM_DISCOVERY": broken})
    assert r.returncode == 3
    assert "broken" in r.stderr
    assert not marker.exists()


def test_run_refuses_a_drone_that_is_not_running(tmp_path, fake_sim):
    r, marker = marker_run(tmp_path, ["--drone", "2"], env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)})
    assert r.returncode == 3
    assert "drone 2 is not running" in r.stderr
    assert not marker.exists()


def test_run_reads_the_discovery_file_given_on_the_command_line(tmp_path, fake_sim):
    r, marker = marker_run(tmp_path, ["--discovery-file", str(fake_sim.discovery)],
                           env={"CODRONE_SIM_DISCOVERY": str(tmp_path / "elsewhere.json")})
    assert r.returncode == 0, r.stderr
    assert marker.exists()


# ---------------------------------------------------------------- running scripts

def test_run_passes_argv_name_and_script_folder(tmp_path, fake_sim):
    support.write(tmp_path / "helper_mod.py", "VALUE = 42\n")
    script = support.write(tmp_path / "args.py", (
        "import sys, helper_mod\n"
        "print('NAME', __name__)\n"
        "print('ARGV', sys.argv[1:])\n"
        "print('HELPER', helper_mod.VALUE)\n"
        "sys.exit(5)\n"))
    r = support.run_cli(["run", script, "-v", "--port", "COM9", "--", "--drone", "7"],
                        env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)})
    assert r.returncode == 5, r.stderr
    assert "NAME __main__" in r.stdout
    assert "ARGV ['-v', '--port', 'COM9', '--drone', '7']" in r.stdout
    assert "HELPER 42" in r.stdout


def test_run_reports_a_script_exception_from_the_script_down(tmp_path, fake_sim):
    script = support.write(tmp_path / "boom.py", "def f():\n    raise RuntimeError('boom')\nf()\n")
    r = support.run_cli(["run", script], env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)})
    assert r.returncode == 1
    assert "RuntimeError: boom" in r.stderr
    assert "runpy" not in r.stderr


@support.needs_codrone_edu
def test_the_real_library_pairs_through_the_hook(tmp_path, fake_sim):
    script = support.write(tmp_path / "pair.py", PAIR_SCRIPT)
    r = support.run_cli(["run", script], env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)})
    assert r.returncode == 0, r.stdout + r.stderr
    out = r.stdout
    assert "Detected CoDrone EDU controller at port SIM-DRONE-1" in out
    assert out.count("[codrone-sim] Flying the SIMULATOR (drone 1)") == 1
    assert "Connected to CoDrone EDU." in out
    assert "BATTERY 87" in out and "DONE" in out
    assert "Traceback" not in r.stderr
    # pair() selected speed 2, Position mode and headless Normal (protocol.md, Connecting)
    commands = fake_sim.drones[0].commands()
    assert (0x04, 2) in commands and (0x02, 0x11) in commands and (0x03, 0x02) in commands


@support.needs_codrone_edu
@pytest.mark.parametrize("where", ["before", "after", "env"])
def test_drone_2_gets_the_script_and_drone_1_stays_quiet(tmp_path, fake_sim2, where):
    script = support.write(tmp_path / "pair.py", PAIR_SCRIPT)
    env = {"CODRONE_SIM_DISCOVERY": str(fake_sim2.discovery)}
    if where == "before":
        args = ["run", "--drone", "2", script]
    elif where == "after":
        args = ["run", script, "--drone", "2"]
    else:
        args = ["run", script]
        env["CODRONE_SIM_DRONE"] = "2"
    r = support.run_cli(args, env=env)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[codrone-sim] Flying the SIMULATOR (drone 2)" in r.stdout
    assert "SIM-DRONE-2" in r.stdout
    assert fake_sim2.drones[1].received
    assert not fake_sim2.drones[0].received


@support.needs_codrone_edu
def test_an_explicit_real_port_is_refused_and_run_fails(tmp_path, fake_sim):
    script = support.write(tmp_path / "real.py", (
        "from codrone_edu.drone import Drone\n"
        "drone = Drone()\n"
        "drone.pair('COM9' if __import__('sys').platform == 'win32' else '/dev/ttyACM0')\n"
        "print('AFTER PAIR')\n"))
    r = support.run_cli(["run", script], env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)})
    assert r.returncode == 4
    assert "[codrone-sim] Refusing to open" in r.stderr
    assert "AFTER PAIR" not in r.stdout  # the library itself exits when the port won't open


def test_run_with_explicit_ports_skips_the_discovery_file(tmp_path, fake_sim):
    script = support.write(tmp_path / "ports.py", (
        "import serial.tools.list_ports as lp\n"
        "print(sorted(p.device for p in lp.comports()))\n"))
    port = fake_sim.drones[0].port
    r = support.run_cli(["run", "--port", str(port), "--port", str(port), script],
                        env={"CODRONE_SIM_DISCOVERY": str(tmp_path / "missing.json")})
    assert r.returncode == 0, r.stderr
    assert "['SIM-DRONE-1', 'SIM-DRONE-2']" in r.stdout


def test_run_without_a_script_is_a_usage_error():
    r = support.run_cli(["run"])
    assert r.returncode == 2


def test_split_run_argv_keeps_the_scripts_own_options():
    from codrone_sim import cli
    assert cli._split_run_argv(["--drone", "2", "s.py", "--drone", "1", "--", "-x"]) == \
        (["--drone", "2", "s.py"], ["--drone", "1", "--", "-x"])
    assert cli._split_trailing_drone(["a", "--drone=3", "--", "--drone", "4"]) == \
        (["a", "--drone", "4"], "3")


# ---------------------------------------------------------------- child processes

CHILD_PROBE = r"""
import json
import codrone_edu.drone  # importing the library is what arms the child hook
import serial
from serial.tools.list_ports import comports
ports = [p.device for p in comports()]
try:
    serial.Serial(port="/dev/ttyACM0", baudrate=57600)
    refused = False
except Exception:
    refused = True
print("CHILD " + json.dumps({"ports": ports, "refused_real": refused}))
"""

SUBPROCESS_SCRIPT = (
    "import subprocess, sys\n"
    "probe = {probe!r}\n"
    "r = subprocess.run([sys.executable, '-c', probe], capture_output=True, text=True, timeout=120)\n"
    "sys.stdout.write(r.stdout)\n"
    "sys.stderr.write(r.stderr)\n"
).format(probe=CHILD_PROBE)

SPAWN_SCRIPT = """
import multiprocessing as mp

def child(q):
    import codrone_edu.drone
    from serial.tools.list_ports import comports
    q.put([p.device for p in comports()])

if __name__ == "__main__":
    ctx = mp.get_context("spawn")
    q = ctx.Queue()
    proc = ctx.Process(target=child, args=(q,))
    proc.start()
    print("SPAWNED", q.get(timeout=120))
    proc.join(60)
"""


def _child_line(stdout, tag):
    for line in stdout.splitlines():
        if line.startswith(tag + " "):
            return line[len(tag) + 1:]
    raise AssertionError("no {} line in {!r}".format(tag, stdout))


@pytest.mark.skipif(not support.has_codrone_edu(), reason="codrone_edu not installed")
def test_a_child_python_started_by_the_script_only_sees_the_simulator(tmp_path, fake_sim):
    # a subprocess must not reach the real controller just because it's a new process
    import json
    script = support.write(tmp_path / "parent.py", SUBPROCESS_SCRIPT)
    r = support.run_cli(["run", script], env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)},
                        timeout=180)
    assert r.returncode == 0, r.stderr
    got = json.loads(_child_line(r.stdout, "CHILD"))
    assert got == {"ports": ["SIM-DRONE-1"], "refused_real": True}, (got, r.stderr)


@pytest.mark.skipif(not support.has_codrone_edu(), reason="codrone_edu not installed")
def test_a_multiprocessing_spawn_child_only_sees_the_simulator(tmp_path, fake_sim):
    # spawn is the default on windows and macos
    script = support.write(tmp_path / "spawner.py", SPAWN_SCRIPT)
    r = support.run_cli(["run", script], env={"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)},
                        timeout=180)
    assert r.returncode == 0, r.stderr
    assert _child_line(r.stdout, "SPAWNED") == "['SIM-DRONE-1']", r.stderr


def test_a_broken_child_setting_blocks_the_real_controller(monkeypatch):
    # if the child cant read what run handed it, it must block, never fall back
    from codrone_sim import autohook, hook
    monkeypatch.setenv(autohook.ENV_CHILD, "{not json")
    try:
        assert autohook.fire_child() == "blocked"
        from serial.tools.list_ports import comports
        assert list(comports()) == []
    finally:
        hook.uninstall()
