"""connecting the recorder: the real controller, or the simulator, and never one for the other.

    real mode  the controller on USB (VID 0x0483) through plain pyserial. refused when the
               codrone-sim hook is active in this process, armed by `codrone-sim enable`
               (the .pth would redirect codrone_edu to a running simulator), or when this
               process is a child of `codrone-sim run`.
    sim mode   the simulator from the discovery file (or --port), through the same hook
               `codrone-sim run` uses. refused when no simulator answers.

after pair() the opened port is checked again: a real session must not be talking to
the simulator's SimSerial, and a sim session must be. there is no fallback in either
direction (SPEC anti-goal: nothing may fly the real drone while someone believes
they are in the simulator).
"""

import os
import sys

from codrone_sim import autohook, discovery, pthhook

STM_VID = 0x0483            # the CoDrone EDU controller's USB vendor id (1155)
EXIT_REFUSED = 5            # a safety refusal before anything was sent
EXIT_NO_SIMULATOR = 3       # same code as `codrone-sim run`


class Refused(Exception):
    """the recorder won't connect; the message says why and what to do."""

    def __init__(self, message, code=EXIT_REFUSED):
        Exception.__init__(self, message)
        self.code = code


def current_site_dir():
    return pthhook.current_site_dir()


def real_mode_problems(env=None, site_dir=None):
    """why this process must not talk to the real controller (empty list = fine)."""
    env = os.environ if env is None else env
    problems = []
    loaded_hook = sys.modules.get("codrone_sim.hook")
    if loaded_hook is not None and loaded_hook.is_installed():
        problems.append("the codrone-sim simulator hook is active in this process, so codrone_edu would "
                        "talk to the simulator (or to nothing), not to the real drone")
    if autohook._armed is not None:
        problems.append("`codrone-sim enable` armed the simulator hook in this Python, so codrone_edu "
                        "would fly a running simulator instead of the real drone")
    state = pthhook.read_state(site_dir or current_site_dir())
    if state is not None:
        problems.append("`codrone-sim enable` is on in this Python environment ({}). Run "
                        "`codrone-sim disable` first, or use a separate environment for recording".format(
                            state["path"]))
    if env.get(autohook.ENV_CHILD):
        problems.append("this process was started by `codrone-sim run`, which means simulator only")
    return problems


def _default_comports():
    from serial.tools.list_ports import comports
    return comports()


def find_controller(port=None, comports=None):
    """the real controller's port name. refuses simulator ports and ambiguity."""
    from codrone_sim import hook

    ports = [p for p in (comports or _default_comports)() if getattr(p, "vid", None) == STM_VID]
    real = [p for p in ports if hook.parse_port_name(p.device) is None]
    if port is not None:
        if hook.parse_port_name(port) is not None:
            raise Refused("{} is a simulator port; real mode needs the controller on USB".format(port))
        if port not in [p.device for p in real]:
            raise Refused("{} is not a CoDrone EDU controller (USB vendor 0483). Controllers found: {}".format(
                port, ", ".join(p.device for p in real) or "none"))
        return port
    if not real:
        raise Refused("no CoDrone EDU controller found (USB vendor 0483). Plug it in, check `codrone-sim "
                      "doctor`, or add --sim to record on the simulator")
    if len(real) > 1:
        raise Refused("several controllers are plugged in ({}); pick one with --port".format(
            ", ".join(p.device for p in real)))
    return real[0].device


def check_real_port(drone):
    """after pair(): the port must be pyserial's, not the simulator's."""
    from codrone_sim import hook

    port = getattr(drone, "_serialport", None)
    if port is None or isinstance(port, hook.SimSerial) or type(port).__module__.startswith("codrone_sim"):
        raise Refused("the drone link is not the real controller ({}); refusing to record a real session".format(
            type(port).__name__))


def check_sim_port(drone):
    from codrone_sim import hook

    if not isinstance(getattr(drone, "_serialport", None), hook.SimSerial):
        raise Refused("the drone link is not the simulator ({}); refusing to record a sim session".format(
            type(getattr(drone, "_serialport", None)).__name__))


def sim_drones(discovery_file=None, port=None):
    """(drone list, SimInfo or None) from --port or the discovery file, or Refused."""
    if port:
        return [(1, int(port))], None
    path = discovery.discovery_path(discovery_file)
    try:
        info = discovery.read_info(path)
    except discovery.DiscoveryError as e:
        raise Refused("the simulator's discovery file is broken ({}). Restart the simulator.".format(e),
                      EXIT_NO_SIMULATOR)
    if info is None:
        raise Refused("no simulator is running (nothing at {}). Start it first; `record --sim` never uses "
                      "the real controller.".format(path), EXIT_NO_SIMULATOR)
    try:
        discovery.probe(info)
    except Exception as e:  # noqa: BLE001 - any failure means it isn't there
        raise Refused("the simulator in {} does not answer on control port {} ({}). Start it again; "
                      "`record --sim` never uses the real controller.".format(path, info.control_port, e),
                      EXIT_NO_SIMULATOR)
    return info.drones, info


def install_sim_hook(drones, only=None):
    from codrone_sim import hook

    autohook.disarm()  # an enabled .pth must not decide on top of us
    try:
        return hook.install(drones, only=only)
    except ValueError as e:
        raise Refused(str(e), EXIT_NO_SIMULATOR)


def new_drone():
    from codrone_edu.drone import Drone
    return Drone()


def pair(drone, port=None):
    """the library's pair(). its port errors end in exit(); turn that into a refusal."""
    try:
        drone.pair(port)
    except SystemExit:
        raise Refused("could not open {} (the library gave up)".format(port or "the controller port"))


# ---------------------------------------------------------------- sim ground truth

class SimTruth(object):
    """the simulator's true landing point in the takeoff frame (cm), from the control port."""

    def __init__(self, control_port, drone=1):
        self.control_port = control_port
        self.drone = drone
        self.origin = None

    def _snapshot(self):
        from codrone_sim.control import ControlClient
        with ControlClient(self.control_port, timeout=2.0) as c:
            return c.call("snapshot", drone=self.drone)

    @staticmethod
    def _pose(snap):
        truth = snap["truth"]
        pos = truth["pos"]
        if isinstance(pos, dict):
            pos = [pos["x"], pos["y"], pos["z"]]
        return [float(v) for v in pos], float(truth["attitude"][2])

    def mark_takeoff(self):
        try:
            self.origin = self._pose(self._snapshot())
        except Exception:  # noqa: BLE001 - no truth then, the session says so
            self.origin = None

    def landing_point_cm(self):
        import math
        if self.origin is None:
            return None
        try:
            pos, _yaw = self._pose(self._snapshot())
        except Exception:  # noqa: BLE001
            return None
        (x0, y0, _z0), yaw0 = self.origin
        dx, dy = pos[0] - x0, pos[1] - y0
        c, s = math.cos(math.radians(yaw0)), math.sin(math.radians(yaw0))
        return [round((dx * c + dy * s) * 100.0, 1), round((-dx * s + dy * c) * 100.0, 1)]
