"""tests for the discovery file helpers and the control client."""

import pytest

import fakesim
import support
from codrone_sim import discovery
from codrone_sim.control import ControlClient, ControlError


def test_data_dir_per_platform():
    home = "/home/pilot"
    assert discovery.data_dir("linux", env={}, home=home) == "/home/pilot/.local/share/codrone-sim"
    assert discovery.data_dir("linux", env={"XDG_DATA_HOME": "/x"}, home=home) == "/x/codrone-sim"
    assert discovery.data_dir("win32", env={"APPDATA": r"C:\Users\p\AppData\Roaming"}, home=home) == \
        r"C:\Users\p\AppData\Roaming\CoDroneSim"
    assert discovery.data_dir("darwin", env={}, home=home) == \
        "/home/pilot/Library/Application Support/codrone-sim"


def test_discovery_path_precedence():
    env = {discovery.ENV_FILE: "/from/env.json"}
    assert discovery.discovery_path("/explicit.json", env=env) == "/explicit.json"
    assert discovery.discovery_path(None, env=env) == "/from/env.json"
    assert discovery.discovery_path(None, env={}, platform="linux", home="/h") == \
        "/h/.local/share/codrone-sim/running.json"
    assert discovery.discovery_path(None, env={"APPDATA": r"C:\A"}, platform="win32") == \
        r"C:\A\CoDroneSim\running.json"


def test_read_info(tmp_path):
    assert discovery.read_info(str(tmp_path / "missing.json")) is None
    path = tmp_path / "running.json"
    fakesim.write_discovery(path, [5001, 5002], 5000, capture=False)
    info = discovery.read_info(str(path))
    assert info.drones == [(1, 5001), (2, 5002)]
    assert info.control_port == 5000
    assert info.capture is False
    assert "drone 2 on port 5002" in info.describe()


@pytest.mark.parametrize("text", ["{not json", "[1, 2]", '{"drones": []}', '{"control_port": 1}',
                                  '{"drones": [{"id": 1}], "control_port": 1}'])
def test_read_info_rejects_broken_files(tmp_path, text):
    path = support.write(tmp_path / "running.json", text)
    with pytest.raises(discovery.DiscoveryError):
        discovery.read_info(path)


def test_drone_from_env():
    assert discovery.drone_from_env({}) is None
    assert discovery.drone_from_env({discovery.ENV_DRONE: " 2 "}) == 2
    with pytest.raises(discovery.DiscoveryError):
        discovery.drone_from_env({discovery.ENV_DRONE: "two"})


def test_probe_and_control_client(fake_sim):
    info = discovery.read_info(str(fake_sim.discovery))
    assert discovery.probe(info)["tick"] == 1234
    with ControlClient(fake_sim.control.port) as client:
        with pytest.raises(ControlError, match="unknown command"):
            client.call("fly_away")
    assert fake_sim.control.calls[-1] == {"cmd": "fly_away"}


def test_probe_fails_fast_when_nothing_listens(tmp_path):
    path = tmp_path / "running.json"
    fakesim.write_discovery(path, [support.free_port()], support.free_port())
    with pytest.raises(OSError):
        discovery.probe(discovery.read_info(str(path)))
