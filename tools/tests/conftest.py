"""pytest setup for the tools tests: import hw_spike from tools/ and never touch a real port."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # tools/, for hw_spike
sys.path.insert(0, str(Path(__file__).resolve().parent))       # tools/tests, for the helpers

import hw_spike  # noqa: E402
from fake_controller import FakeController  # noqa: E402


@pytest.fixture(autouse=True)
def no_real_ports(monkeypatch):
    """any attempt to open or list a real serial port fails the test"""
    def refuse(*args, **kwargs):
        raise AssertionError("a test tried to use a real serial port")
    if hw_spike.serial is not None:
        monkeypatch.setattr(hw_spike.serial, "Serial", refuse)
        monkeypatch.setattr(hw_spike.serial.tools.list_ports, "comports", refuse)


@pytest.fixture
def fake():
    return FakeController()
