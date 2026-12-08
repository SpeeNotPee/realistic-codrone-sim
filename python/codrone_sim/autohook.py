"""the lazy sim-mode switch that `codrone-sim enable` arms in every python start.

the .pth file runs `codrone_sim.autohook.arm()` while python starts up. that
only puts a tiny finder at the front of sys.meta_path, which costs one string
comparison per import and touches no files or sockets. the real decision
waits until a script imports codrone_edu:

    python starts ---> .pth ---> arm(): finder in sys.meta_path, nothing printed
    import numpy  ---> finder: not codrone_edu, ignore
    import codrone_edu.drone
                  ---> finder fires once, removes itself, then:
                       simulator running + capture on -> hook.install()
                       otherwise -> "[codrone-sim] Simulator not running: ..."
                  ---> the normal import carries on (the finder returns None)

so pip, pytest or any other python program in the environment never prints a
banner, and the hook is in place before codrone_edu.drone binds comports.
any exception leaves pyserial untouched and prints one line on stderr (in
strict mode it still blocks real ports if it can).
"""

import json
import os
import sys

# set by `codrone-sim run` for child pythons: the drones to use, no fallback ever
ENV_CHILD = "CODRONE_SIM_CHILD"
CHILD_BLOCKED = "the child process couldn't read the simulator setting codrone-sim run gave it."

NOT_RUNNING = "[codrone-sim] Simulator not running: using the real controller"
NOT_RUNNING_STRICT = ("[codrone-sim] Simulator not running: the real controller is blocked "
                      "(codrone-sim enable --strict)")
CAPTURE_OFF = "[codrone-sim] Simulator running with Capture scripts off: using the real controller"
STRICT_REASON = "the simulator isn't running and codrone-sim enable --strict blocks the real controller."

_armed = None


class _CodroneEduTrigger(object):
    """meta path finder that fires the decision on the first codrone_edu import."""

    def __init__(self, strict):
        self.strict = strict

    def find_spec(self, fullname, path=None, target=None):
        if fullname == "codrone_edu" or fullname.startswith("codrone_edu."):
            disarm()
            fire(self.strict)
        return None


class _ChildTrigger(object):
    """like _CodroneEduTrigger, but for a child of `codrone-sim run`: simulator or nothing."""

    def find_spec(self, fullname, path=None, target=None):
        if fullname == "codrone_edu" or fullname.startswith("codrone_edu."):
            disarm()
            if fire_child() == "failed":
                raise ImportError("[codrone-sim] refusing to import codrone_edu: this process was "
                                  "started by a simulator run but the simulator hook failed")
        return None


def arm_child(env=None):
    """called at startup of a child python (codrone_sim/_child/sitecustomize.py).
    returns True if this is a child of `codrone-sim run`."""
    global _armed
    env = os.environ if env is None else env
    if not env.get(ENV_CHILD):
        return False
    disarm()  # an enabled .pth may have armed the normal finder first; this one wins
    if "codrone_edu" in sys.modules:
        if fire_child(env) == "failed":
            sys.stderr.write("[codrone-sim] codrone_edu was imported before the hook could load\n")
        return True
    _armed = _ChildTrigger()
    sys.meta_path.insert(0, _armed)
    return True


def fire_child(env=None):
    """install the hook from the parent's setting. on any problem block the real
    controller instead. returns "sim", "blocked" or "failed" (couldnt even block)."""
    env = os.environ if env is None else env
    try:
        setting = json.loads(env[ENV_CHILD])
        drones = [(int(d), int(p)) for d, p in setting["drones"]]
        only = setting.get("only")
        from codrone_sim import hook

        hook.install(drones, only=None if only is None else int(only))
        return "sim"
    except Exception as e:  # noqa: BLE001 - block below, never fall back
        sys.stderr.write("[codrone-sim] Child process hook problem ({}), blocking the real "
                         "controller.\n".format(e))
    try:
        from codrone_sim import hook

        hook.install_blocker(CHILD_BLOCKED)
        return "blocked"
    except Exception:  # noqa: BLE001
        return "failed"


def child_env(drones, only=None, env=None):
    """the environment additions for child pythons of a simulator run."""
    env = os.environ if env is None else env
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_child")
    old = env.get("PYTHONPATH")
    return {
        ENV_CHILD: json.dumps({"drones": [[int(d), int(p)] for d, p in drones], "only": only}),
        "PYTHONPATH": here if not old else here + os.pathsep + old,
    }


def arm(strict=False):
    """called from the .pth file. cheap and never raises."""
    global _armed
    if _armed is not None or os.environ.get(ENV_CHILD):
        return  # a child of `codrone-sim run` is handled by arm_child, strictly
    if "codrone_edu" in sys.modules:  # imported by some earlier .pth, decide now
        fire(strict)
        return
    _armed = _CodroneEduTrigger(strict)
    sys.meta_path.insert(0, _armed)


def disarm():
    """remove the finder. `codrone-sim run` calls this before installing its own hook."""
    global _armed
    finder, _armed = _armed, None
    if finder is not None:
        try:
            sys.meta_path.remove(finder)
        except ValueError:
            pass


def fire(strict, env=None):
    """make the decision, never letting an error escape into the user's import."""
    try:
        return decide(strict, env=env)
    except Exception as e:  # noqa: BLE001 - crash-proof on purpose
        sys.stderr.write("[codrone-sim] The simulator hook failed, nothing was changed: {}\n".format(e))
        if strict:
            _block_quietly()
        return "error"


def decide(strict, env=None):
    """install the hook if a capturing simulator answers. returns what happened."""
    from codrone_sim import discovery

    loaded_hook = sys.modules.get("codrone_sim.hook")  # pyserial only loads when needed
    if loaded_hook is not None and loaded_hook.is_installed():
        return "already"
    info = discovery.read_info(discovery.discovery_path(env=env))
    if info is None:
        return _not_running(strict)
    if not info.capture:
        if strict:
            return _not_running(strict)
        _print(CAPTURE_OFF)
        return "capture-off"
    try:
        discovery.probe(info)
    except Exception:  # noqa: BLE001 - a stale file from a crashed simulator
        return _not_running(strict)
    from codrone_sim import hook

    hook.install(info.drones, only=discovery.drone_from_env(env))
    return "sim"


def _not_running(strict):
    if strict:
        from codrone_sim import hook

        hook.install_blocker(STRICT_REASON)
        _print(NOT_RUNNING_STRICT)
        return "blocked"
    _print(NOT_RUNNING)
    return "real"


def _block_quietly():
    try:
        from codrone_sim import hook

        hook.install_blocker(STRICT_REASON)
    except Exception:  # noqa: BLE001
        pass


def _print(message):
    try:
        sys.stdout.write(message + "\n")
        sys.stdout.flush()
    except (OSError, ValueError, AttributeError):
        pass
