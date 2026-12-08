"""shared fixtures for the codrone-sim unit tests.

every test runs with the discovery file pointed at an empty temp path, so a
simulator running on the developer's machine can never leak into a test,
and the pyserial hook is removed again afterwards.
"""

import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # fakesim, support

import support  # noqa: E402
from codrone_sim import autohook, discovery, hook  # noqa: E402


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
    monkeypatch.setenv(discovery.ENV_FILE, str(tmp_path / "no-simulator" / "running.json"))
    monkeypatch.delenv(discovery.ENV_DRONE, raising=False)
    yield
    hook.uninstall()
    autohook.disarm()


@pytest.fixture
def fake_sim(tmp_path, monkeypatch):
    sim = support.FakeSim(tmp_path)
    monkeypatch.setenv(discovery.ENV_FILE, str(sim.discovery))
    yield sim
    sim.close()


@pytest.fixture
def fake_sim2(tmp_path, monkeypatch):
    sim = support.FakeSim(tmp_path, drones=2)
    monkeypatch.setenv(discovery.ENV_FILE, str(sim.discovery))
    yield sim
    sim.close()


@pytest.fixture
def raw_peer():
    peer = support.RawPeer()
    yield peer
    peer.close()
