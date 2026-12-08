"""finding a running simulator: the discovery file and a quick liveness probe.

the simulator writes one json object to the discovery file when it is ready
and deletes the file when it exits:

    {"event": "ready", "version": "...", "pid": 1234,
     "drones": [{"id": 1, "port": 50001}], "control_port": 50000,
     "realism": "ideal", "capture": true}

default location (the user data folder from the spec):

    linux    ~/.local/share/codrone-sim/running.json   ($XDG_DATA_HOME if set)
    windows  %APPDATA%\\CoDroneSim\\running.json
    macos    ~/Library/Application Support/codrone-sim/running.json

CODRONE_SIM_DISCOVERY overrides the path. a file left behind by a crashed
simulator is caught by probe(), which asks the control port for stats.
"""

import json
import ntpath
import os
import posixpath
import sys

FILE_NAME = "running.json"
ENV_FILE = "CODRONE_SIM_DISCOVERY"
ENV_DRONE = "CODRONE_SIM_DRONE"
PROBE_TIMEOUT_S = 0.5


class DiscoveryError(Exception):
    """the discovery file exists but can't be used."""


def is_windows(platform=None):
    return (sys.platform if platform is None else platform).startswith("win")


def data_dir(platform=None, env=None, home=None):
    """the simulator's user data folder for a platform."""
    platform = sys.platform if platform is None else platform
    env = os.environ if env is None else env
    home = os.path.expanduser("~") if home is None else home
    if is_windows(platform):
        base = env.get("APPDATA") or ntpath.join(home, "AppData", "Roaming")
        return ntpath.join(base, "CoDroneSim")
    if platform == "darwin":
        return posixpath.join(home, "Library", "Application Support", "codrone-sim")
    base = env.get("XDG_DATA_HOME") or posixpath.join(home, ".local", "share")
    return posixpath.join(base, "codrone-sim")


def discovery_path(explicit=None, env=None, platform=None, home=None):
    """explicit path > $CODRONE_SIM_DISCOVERY > the default for this platform."""
    if explicit:
        return explicit
    env = os.environ if env is None else env
    if env.get(ENV_FILE):
        return env[ENV_FILE]
    folder = data_dir(platform=platform, env=env, home=home)
    join = ntpath.join if is_windows(platform) else posixpath.join
    return join(folder, FILE_NAME)


class SimInfo(object):
    """what the discovery file (or the ready line) says about a simulator."""

    def __init__(self, data):
        try:
            self.drones = [(int(d["id"]), int(d["port"])) for d in data["drones"]]
            self.control_port = int(data["control_port"])
        except (KeyError, TypeError, ValueError) as e:
            raise DiscoveryError("missing or bad field: {}".format(e))
        if not self.drones:
            raise DiscoveryError("the simulator lists no drones")
        self.version = str(data.get("version", "?"))
        self.pid = data.get("pid")
        self.realism = data.get("realism", "?")
        self.capture = bool(data.get("capture", True))
        self.raw = data

    def describe(self):
        drones = ", ".join("drone {} on port {}".format(d, p) for d, p in self.drones)
        return "version {}, pid {}, {}, realism {}, capture {}".format(
            self.version, self.pid, drones, self.realism, "on" if self.capture else "off")


def read_info(path):
    """the SimInfo in a discovery file, or None when there is no file."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            text = f.read()
    except FileNotFoundError:
        return None
    except OSError as e:
        raise DiscoveryError("can't read {}: {}".format(path, e))
    try:
        data = json.loads(text)
    except ValueError:
        raise DiscoveryError("{} is not valid json".format(path))
    if not isinstance(data, dict):
        raise DiscoveryError("{} does not hold a json object".format(path))
    return SimInfo(data)


def probe(info, timeout=PROBE_TIMEOUT_S):
    """ask the control port for stats. returns the reply, raises if nobody answers."""
    from codrone_sim.control import ControlClient

    with ControlClient(info.control_port, timeout=timeout) as client:
        return client.call("stats")


def drone_from_env(env=None):
    """$CODRONE_SIM_DRONE as an int, or None."""
    env = os.environ if env is None else env
    value = env.get(ENV_DRONE, "").strip()
    if not value:
        return None
    if not value.isdigit():
        raise DiscoveryError("{} must be a drone number, not {!r}".format(ENV_DRONE, value))
    return int(value)
