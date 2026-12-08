"""smoke tests for the cli skeleton."""

import subprocess
import sys

import pytest

from codrone_sim import __version__, cli


def test_version_flag(capsys):
    with pytest.raises(SystemExit) as e:
        cli.main(["--version"])
    assert e.value.code == 0
    assert __version__ in capsys.readouterr().out


def test_doctor_reports_python_and_pyserial(capsys):
    assert cli.main(["doctor"]) == 0
    out = capsys.readouterr().out
    assert "python" in out
    assert "pyserial" in out
    assert "codrone-edu" in out


@pytest.mark.parametrize("command", sorted(cli.PLANNED))
def test_planned_commands_say_which_milestone(command, capsys):
    assert cli.main([command]) == 2
    err = capsys.readouterr().err
    assert "not implemented yet" in err
    assert cli.PLANNED[command][1] in err


def test_python_dash_m_works():
    r = subprocess.run([sys.executable, "-m", "codrone_sim", "--version"],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0
    assert __version__ in r.stdout
