"""startup file for child pythons of `codrone-sim run`.

`codrone-sim run` puts this folder first on PYTHONPATH, so any python the
script starts (subprocess, multiprocessing spawn/forkserver) runs it at
startup. it arms codrone_sim.autohook in child mode: simulator ports only, and
if that cant work the real controller is blocked. then it hands over to any
other sitecustomize further down sys.path (debian ships one) so nothing else
changes.

pythons started with -I or -E ignore PYTHONPATH and dont get this.
"""

import os
import sys


def _arm():
    try:
        import codrone_sim.autohook

        codrone_sim.autohook.arm_child()
    except Exception as e:  # noqa: BLE001 - never break the childs startup
        sys.stderr.write("[codrone-sim] Child process hook could not load: %s\n" % e)
        _refuse_codrone_edu()


def _refuse_codrone_edu():
    # codrone_sim itself is missing in this python: refuse the library outright
    class _Refuse(object):
        def find_spec(self, fullname, path=None, target=None):
            if fullname == "codrone_edu" or fullname.startswith("codrone_edu."):
                raise ImportError("[codrone-sim] refusing to import codrone_edu: started by a "
                                  "simulator run, but codrone-sim isn't installed in this python")
            return None

    sys.meta_path.insert(0, _Refuse())


def _chain():
    """run the next sitecustomize on sys.path, if there is one."""
    import importlib.machinery
    import importlib.util

    here = os.path.dirname(os.path.abspath(__file__))
    for entry in sys.path:
        if os.path.abspath(entry or os.curdir) == here:
            continue
        spec = importlib.machinery.PathFinder.find_spec("sitecustomize", [entry])
        if spec is None or spec.origin is None or spec.loader is None:
            continue
        if os.path.abspath(spec.origin) == os.path.abspath(__file__):
            continue
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return


_arm()
try:
    _chain()
except Exception as e:  # noqa: BLE001
    sys.stderr.write("[codrone-sim] The original sitecustomize failed: %s\n" % e)
