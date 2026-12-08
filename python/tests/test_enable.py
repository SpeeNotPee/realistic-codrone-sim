"""tests for `codrone-sim enable/disable` and the lazy .pth hook (autohook)."""

import os
import subprocess
import sys

import pytest

import fakesim
import support
from codrone_sim import autohook, cli, pthhook

FAKE_DRONE_MODULE = "from serial.tools.list_ports import comports\n"

STARTUP = r"""
import site, sys
site.addsitedir({site!r})
print("ARMED", any(type(f).__name__ == "_CodroneEduTrigger" for f in sys.meta_path))
print("SERIAL_LOADED", "serial" in sys.modules)
{body}
"""

IMPORT_LIBRARY = r"""
import codrone_edu.drone as d
import codrone_edu.drone
from codrone_sim import hook
print("INSTALLED", hook.is_installed())
print("PORTS", sorted(p.device for p in d.comports()))
"""


@pytest.fixture
def fake_library(tmp_path):
    """a stand-in codrone_edu package that binds comports at import, like the real one."""
    root = tmp_path / "fakelib"
    (root / "codrone_edu").mkdir(parents=True)
    support.write(root / "codrone_edu" / "__init__.py", "")
    support.write(root / "codrone_edu" / "drone.py", FAKE_DRONE_MODULE)
    return str(root)


@pytest.fixture
def site_dir(tmp_path):
    path = tmp_path / "site"
    path.mkdir()
    return str(path)


def start_python(site, body, env, fake_library):
    env = dict(env)
    env["PYTHONPATH"] = fake_library
    return support.run_python(STARTUP.format(site=site, body=body), env=env)


# ---------------------------------------------------------------- enable / disable

def test_enable_and_disable_write_and_remove_the_pth(site_dir):
    r = support.run_cli(["enable", "--site-dir", site_dir])
    assert r.returncode == 0, r.stderr
    path = os.path.join(site_dir, pthhook.PTH_NAME)
    assert path in r.stdout
    with open(path, encoding="utf-8") as f:
        text = f.read()
    assert text.startswith("import sys; exec(") and "codrone_sim.autohook" in text
    assert text.count("\n") == 1, "a .pth import line has to be one line"
    assert pthhook.read_state(site_dir) == {"path": path, "strict": False, "ours": True}

    r = support.run_cli(["disable", "--site-dir", site_dir])
    assert r.returncode == 0 and "Removed" in r.stdout
    assert not os.path.exists(path)
    r = support.run_cli(["disable", "--site-dir", site_dir])
    assert r.returncode == 0 and "Nothing to do" in r.stdout


def test_enable_strict_is_recorded(site_dir):
    assert support.run_cli(["enable", "--strict", "--site-dir", site_dir]).returncode == 0
    assert pthhook.read_state(site_dir)["strict"] is True


def test_enable_reports_an_unwritable_place(tmp_path):
    blocker = support.write(tmp_path / "a-file", "")
    r = support.run_cli(["enable", "--site-dir", os.path.join(blocker, "site")])
    assert r.returncode == 1
    assert "Could not write" in r.stderr


def test_doctor_shows_the_hook_state(site_dir, monkeypatch, capsys):
    monkeypatch.setattr(pthhook, "current_site_dir", lambda: site_dir)
    cli.doctor()
    assert "hook        not enabled" in capsys.readouterr().out
    pthhook.enable(site_dir, strict=True)
    cli.doctor()
    assert "hook        enabled (strict)" in capsys.readouterr().out


# ---------------------------------------------------------------- the lazy decision

def test_startup_with_the_pth_is_silent_and_cheap(site_dir, fake_library):
    pthhook.enable(site_dir)
    r = start_python(site_dir, "", {}, fake_library)
    assert r.returncode == 0, r.stderr
    assert r.stdout.split() == ["ARMED", "True", "SERIAL_LOADED", "False"]
    assert r.stderr == ""


def test_import_without_a_simulator_says_real_controller_once(site_dir, fake_library):
    pthhook.enable(site_dir)
    r = start_python(site_dir, IMPORT_LIBRARY, {}, fake_library)
    assert r.returncode == 0, r.stderr
    assert r.stdout.count(autohook.NOT_RUNNING) == 1
    assert "INSTALLED False" in r.stdout


def test_import_with_a_capturing_simulator_installs_the_hook(site_dir, fake_library, fake_sim):
    pthhook.enable(site_dir)
    r = start_python(site_dir, IMPORT_LIBRARY, {"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)},
                     fake_library)
    assert r.returncode == 0, r.stderr
    assert "INSTALLED True" in r.stdout
    assert "PORTS ['SIM-DRONE-1']" in r.stdout
    assert autohook.NOT_RUNNING not in r.stdout
    assert fake_sim.control.calls == [{"cmd": "stats"}]


def test_capture_off_leaves_the_real_controller(site_dir, fake_library, tmp_path):
    sim = support.FakeSim(tmp_path, capture=False)
    try:
        pthhook.enable(site_dir)
        r = start_python(site_dir, IMPORT_LIBRARY, {"CODRONE_SIM_DISCOVERY": str(sim.discovery)},
                         fake_library)
    finally:
        sim.close()
    assert r.stdout.count(autohook.CAPTURE_OFF) == 1
    assert "INSTALLED False" in r.stdout


def test_a_stale_discovery_file_counts_as_not_running(site_dir, fake_library, tmp_path):
    stale = tmp_path / "running.json"
    fakesim.write_discovery(stale, [support.free_port()], support.free_port())
    pthhook.enable(site_dir)
    r = start_python(site_dir, IMPORT_LIBRARY, {"CODRONE_SIM_DISCOVERY": str(stale)}, fake_library)
    assert autohook.NOT_RUNNING in r.stdout
    assert "INSTALLED False" in r.stdout


def test_strict_blocks_the_real_controller_without_a_simulator(site_dir, fake_library):
    pthhook.enable(site_dir, strict=True)
    body = IMPORT_LIBRARY + (
        "import serial\n"
        "try:\n"
        "    serial.Serial('COM3' if sys.platform == 'win32' else '/dev/ttyACM0')\n"
        "except serial.SerialException:\n"
        "    print('REFUSED')\n")
    r = start_python(site_dir, body, {}, fake_library)
    assert r.returncode == 0, r.stderr
    assert autohook.NOT_RUNNING_STRICT in r.stdout
    assert "PORTS []" in r.stdout and "REFUSED" in r.stdout


def test_a_broken_hook_costs_one_stderr_line_not_a_crash(site_dir):
    pthhook.enable(site_dir)
    code = ("import sys\n"
            "sys.modules['codrone_sim.autohook'] = None\n"
            "import site\n"
            "site.addsitedir({!r})\n"
            "print('STILL ALIVE')\n").format(site_dir)
    r = support.run_python(code)
    assert r.returncode == 0
    assert "STILL ALIVE" in r.stdout
    assert r.stderr.count("[codrone-sim] The simulator hook could not load") == 1


def test_decide_in_process(fake_sim, capsys):
    env = {"CODRONE_SIM_DISCOVERY": str(fake_sim.discovery)}
    assert autohook.decide(False, env=env) == "sim"
    assert autohook.decide(False, env=env) == "already"
    assert capsys.readouterr().out == ""  # the banner waits until the port opens


def test_fire_never_raises(monkeypatch, capsys):
    def boom(*a, **k):
        raise RuntimeError("disk on fire")

    monkeypatch.setattr(autohook, "decide", boom)
    assert autohook.fire(False) == "error"
    assert "nothing was changed: disk on fire" in capsys.readouterr().err


# ---------------------------------------------------------------- a real virtual environment

def venv_python(root):
    if sys.platform == "win32":
        return os.path.join(root, "Scripts", "python.exe")
    return os.path.join(root, "bin", "python")


@pytest.fixture
def venv(tmp_path):
    root = str(tmp_path / "venv")
    r = subprocess.run([sys.executable, "-m", "venv", "--without-pip", root], capture_output=True,
                       text=True)
    if r.returncode != 0 or not os.path.exists(venv_python(root)):
        pytest.skip("can't create a virtual environment here: " + r.stderr[-200:])
    return venv_python(root)


def test_enable_with_python_targets_another_venv(venv, tmp_path):
    r = support.run_cli(["enable", "--python", venv])
    assert r.returncode == 1
    assert "codrone-sim is not installed in" in r.stderr

    site = pthhook.query_python(venv)["site"]
    support.write(os.path.join(site, "dev_codrone_sim.pth"), support.PYTHON_DIR + "\n")
    r = support.run_cli(["enable", "--python", venv])
    assert r.returncode == 0, r.stderr
    assert os.path.exists(os.path.join(site, pthhook.PTH_NAME))

    lib = tmp_path / "lib"
    (lib / "codrone_edu").mkdir(parents=True)
    support.write(lib / "codrone_edu" / "__init__.py", "")
    r = support.run_python("import codrone_edu", python=venv, env={"PYTHONPATH": str(lib)})
    assert r.returncode == 0, r.stderr
    assert autohook.NOT_RUNNING in r.stdout

    r = support.run_cli(["disable", "--python", venv])
    assert r.returncode == 0 and "Removed" in r.stdout
    assert not os.path.exists(os.path.join(site, pthhook.PTH_NAME))
