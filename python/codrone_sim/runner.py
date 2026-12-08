"""`codrone-sim run`: run a user's script in this process with the hook installed.

the script runs exactly like `python script.py` would run it: as __main__,
with sys.argv set and its own folder first on sys.path, through runpy. the
only difference is that pyserial already points at the simulator.
"""

import os
import runpy
import sys
import traceback

from codrone_sim import autohook, hook

EXIT_SIM_UNREACHABLE = 4


def run_script(path, args, drones, only=None):
    """run a script against the simulator. returns the exit code."""
    autohook.disarm()  # an enabled .pth must not make its own decision on top
    state = hook.install(drones, only=only)
    # child pythons the script starts get the same simulator, never the real controller
    os.environ.update(autohook.child_env(drones, only=only))
    script = os.path.abspath(path)
    sys.argv = [path] + list(args)
    sys.path.insert(0, os.path.dirname(script))
    code = _run(script)
    if code == 0 and state.open_errors and not state.opened:
        return EXIT_SIM_UNREACHABLE
    return code


def _run(script):
    try:
        runpy.run_path(script, run_name="__main__")
    except SystemExit as e:
        return _exit_code(e.code)
    except KeyboardInterrupt:
        sys.stderr.write("[codrone-sim] Stopped with Ctrl+C.\n")
        return 130
    except BaseException:  # noqa: BLE001 - report it like python would
        _print_script_traceback(script)
        return 1
    return 0


def _exit_code(code):
    if code is None:
        return 0
    if isinstance(code, int):
        return code
    sys.stderr.write("{}\n".format(code))
    return 1


def _print_script_traceback(script):
    """print the traceback starting at the user's script, not at runpy."""
    kind, value, tb = sys.exc_info()
    first = tb
    while first is not None and os.path.abspath(first.tb_frame.f_code.co_filename) != script:
        first = first.tb_next
    traceback.print_exception(kind, value, first or tb)
