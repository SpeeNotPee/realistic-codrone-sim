"""the codrone-sim command line.

only `doctor` does real work so far, everything else says which milestone
brings it so nobody thinks its broken.
"""

import argparse
import platform
import sys

from codrone_sim import __version__

# command -> (help text, milestone that implements it)
PLANNED = {
    "run": ("run a codrone_edu script against the simulator", "M2"),
    "enable": ("install the .pth hook into this python environment", "M2"),
    "disable": ("remove the .pth hook again", "M2"),
    "record": ("record a calibration session on the real drone", "M6"),
    "batch": ("run a script many times headless, faster than real time", "M7"),
}


def _version_of(module_name):
    try:
        mod = __import__(module_name)
    except ImportError:
        return None
    return getattr(mod, "__version__", None) or getattr(mod, "VERSION", None) or "installed"


def _codrone_edu_version():
    # codrone_edu doesnt expose __version__, so ask the installed metadata
    try:
        from importlib.metadata import PackageNotFoundError, version
    except ImportError:  # pragma: no cover - py<3.8 isnt supported anyway
        return None
    try:
        return version("codrone-edu")
    except PackageNotFoundError:
        return None


def doctor():
    """print what this environment has. returns an exit code."""
    problems = 0
    print(f"codrone-sim {__version__}")
    py = platform.python_version()
    ok_py = sys.version_info >= (3, 9)
    print(f"python      {py} ({sys.executable}){'' if ok_py else '  <-- need 3.9 or newer'}")
    problems += not ok_py

    serial_v = _version_of("serial")
    print(f"pyserial    {serial_v or 'MISSING  <-- pip install pyserial'}")
    problems += serial_v is None

    cde_v = _codrone_edu_version()
    print(f"codrone-edu {cde_v or 'not installed (pip install codrone-edu)'}")

    print("simulator   not built yet (milestone M3), nothing to reach")
    print("hook        not available yet (milestone M2)")
    return 1 if problems else 0


def build_parser():
    p = argparse.ArgumentParser(prog="codrone-sim", description="CoDrone EDU simulator helper")
    p.add_argument("--version", action="version", version=f"codrone-sim {__version__}")
    sub = p.add_subparsers(dest="command")
    sub.add_parser("doctor", help="check python, pyserial, codrone_edu and the simulator")
    for name, (text, _milestone) in PLANNED.items():
        sp = sub.add_parser(name, help=text)
        sp.add_argument("args", nargs=argparse.REMAINDER)
    return p


def main(argv=None):
    parser = build_parser()
    ns = parser.parse_args(argv)
    if ns.command is None:
        parser.print_help()
        return 0
    if ns.command == "doctor":
        return doctor()
    text, milestone = PLANNED[ns.command]
    print(f"codrone-sim {ns.command}: not implemented yet, it arrives in milestone {milestone}",
          file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
