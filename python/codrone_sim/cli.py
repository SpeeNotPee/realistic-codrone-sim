"""the codrone-sim command line.

    codrone-sim run [--drone N] script.py [args...]   fly a script on the simulator
    codrone-sim enable [--python PATH] [--strict]     make normal runs use the simulator
    codrone-sim disable [--python PATH]               undo enable
    codrone-sim doctor                                check this environment
    codrone-sim record / batch                        later milestones (M6, M7)

`run` never falls back to the real controller: with no simulator it stops
with an error before the script starts.
"""

import argparse
import platform
import sys
import time

from codrone_sim import __version__, discovery, pthhook

# command -> (help text, milestone that implements it)
PLANNED = {
    "batch": ("run a script many times headless, faster than real time", "M7"),
}

EXIT_NO_SIMULATOR = 3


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


def _err(message):
    sys.stderr.write(message + "\n")


# ---------------------------------------------------------------- run

def _split_run_argv(argv):
    """split `run`'s argv into (codrone-sim options + script, the script's own args).

    argparse would eat a `--` meant for the script, so the split happens here:
    the first token that isn't an option (or an option's value) is the script.
    """
    takes_value = ("--drone", "--port", "--discovery-file")
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg in takes_value:
            i += 2
            continue
        if arg.startswith("-"):
            i += 1
            continue
        return argv[:i + 1], argv[i + 1:]
    return argv, []


def _split_trailing_drone(script_args):
    """pull `--drone N` / `--drone=N` out of the script's arguments.

    everything after a `--` belongs to the script untouched.
    """
    out, drone, i = [], None, 0
    while i < len(script_args):
        arg = script_args[i]
        if arg == "--":
            out.extend(script_args[i + 1:])
            break
        if arg == "--drone" and i + 1 < len(script_args):
            drone = script_args[i + 1]
            i += 2
            continue
        if arg.startswith("--drone="):
            drone = arg.split("=", 1)[1]
            i += 1
            continue
        out.append(arg)
        i += 1
    return out, drone


def _drones_for_run(ns):
    """the (id, port) list from --port or the discovery file. None means refuse."""
    if ns.port:
        return [(i + 1, p) for i, p in enumerate(ns.port)]
    path = discovery.discovery_path(ns.discovery_file)
    try:
        info = discovery.read_info(path)
    except discovery.DiscoveryError as e:
        _err("codrone-sim run: the simulator's discovery file is broken ({}). "
             "Restart the simulator.".format(e))
        return None
    if info is None:
        _err("codrone-sim run: no simulator is running (nothing at {}).\n"
             "Start the simulator first. `run` never uses the real controller.".format(path))
        return None
    try:
        discovery.probe(info)
    except Exception as e:  # noqa: BLE001 - any failure means not reachable
        _err("codrone-sim run: the simulator listed in {} does not answer on control port {} ({}).\n"
             "It probably closed or crashed. Start it again. `run` never uses the real "
             "controller.".format(path, info.control_port, e))
        return None
    return info.drones


def cmd_run(ns):
    from codrone_sim import runner

    script_args, trailing = _split_trailing_drone(ns.args)
    drone = ns.drone if trailing is None else trailing
    try:
        only = None if drone is None else int(drone)
        if only is None:
            only = discovery.drone_from_env()
    except (ValueError, discovery.DiscoveryError):
        _err("codrone-sim run: --drone needs a drone number, not {!r}".format(drone))
        return 2
    drones = _drones_for_run(ns)
    if drones is None:
        return EXIT_NO_SIMULATOR
    if only is not None and only not in dict(drones):
        _err("codrone-sim run: drone {} is not running in the simulator (running: {}).".format(
            only, ", ".join(str(d) for d, _ in drones)))
        return EXIT_NO_SIMULATOR
    return runner.run_script(ns.script, script_args, drones, only=only)


# ---------------------------------------------------------------- enable / disable

def cmd_enable(ns):
    try:
        site_dir = pthhook.resolve_site_dir(ns.python, ns.site_dir)
        path = pthhook.enable(site_dir, strict=ns.strict)
    except pthhook.EnableError as e:
        _err("codrone-sim enable: {}".format(e))
        return 1
    print("Installed the simulator hook: {}".format(path))
    print("Scripts run with this Python fly the simulator while it runs with Capture scripts on.")
    if ns.strict:
        print("Strict mode: when the simulator isn't running, the real controller is blocked.")
    else:
        print("When the simulator isn't running they use the real controller, and say so.")
    print("Undo it with: codrone-sim disable")
    return 0


def cmd_disable(ns):
    try:
        site_dir = pthhook.resolve_site_dir(ns.python, ns.site_dir)
        path = pthhook.disable(site_dir)
    except pthhook.EnableError as e:
        _err("codrone-sim disable: {}".format(e))
        return 1
    if path is None:
        print("The simulator hook was not installed in {}. Nothing to do.".format(site_dir))
    else:
        print("Removed the simulator hook: {}".format(path))
    return 0


# ---------------------------------------------------------------- doctor

def _doctor_simulator(discovery_file):
    path = discovery.discovery_path(discovery_file)
    try:
        info = discovery.read_info(path)
    except discovery.DiscoveryError as e:
        print("simulator   discovery file is broken: {}".format(e))
        return
    if info is None:
        print("simulator   not running (no discovery file at {})".format(path))
        return
    print("simulator   discovery file {}".format(path))
    print("            {}".format(info.describe()))
    started = time.perf_counter()
    try:
        stats = discovery.probe(info, timeout=2.0)
    except Exception as e:  # noqa: BLE001
        print("            control port {} does NOT answer ({}); the file is probably stale".format(
            info.control_port, e))
        return
    ms = (time.perf_counter() - started) * 1000
    shown = {k: v for k, v in stats.items() if k != "ok"}
    print("            control port {} answered stats in {:.1f} ms: {}".format(
        info.control_port, ms, _short(shown)))


def _short(data, limit=160):
    text = ", ".join("{}={}".format(k, v) for k, v in sorted(data.items()))
    return text if len(text) <= limit else text[:limit - 3] + "..."


def _doctor_hook():
    state = pthhook.read_state(pthhook.current_site_dir())
    if state is None:
        print("hook        not enabled in this environment (codrone-sim enable turns it on)")
    else:
        print("hook        enabled{}: {}".format(" (strict)" if state["strict"] else "", state["path"]))


def _doctor_real_controller():
    try:
        from serial.tools.list_ports import comports
        ports = [p for p in comports() if p.vid == 1155]
    except Exception as e:  # noqa: BLE001
        print("controller  could not list serial ports: {}".format(e))
        return
    if not ports:
        print("controller  no real CoDrone EDU controller plugged in")
    for p in ports:
        print("controller  real controller at {} ({}). `codrone-sim run` will not use it.".format(
            p.device, p.description))


def doctor(discovery_file=None):
    """print what this environment has. returns an exit code."""
    problems = 0
    print("codrone-sim {}".format(__version__))
    py = platform.python_version()
    ok_py = sys.version_info >= (3, 9)
    print("python      {} ({}){}".format(py, sys.executable, "" if ok_py else "  <-- need 3.9 or newer"))
    problems += not ok_py

    serial_v = _version_of("serial")
    print("pyserial    {}".format(serial_v or "MISSING  <-- pip install pyserial"))
    problems += serial_v is None

    cde_v = _codrone_edu_version()
    print("codrone-edu {}".format(cde_v or "not installed (pip install codrone-edu)"))

    _doctor_simulator(discovery_file)
    _doctor_hook()
    if serial_v is not None:
        _doctor_real_controller()
    return 1 if problems else 0


# ---------------------------------------------------------------- parser

def _add_python_options(sp):
    sp.add_argument("--python", metavar="PATH",
                    help="the Python interpreter of the environment to change (default: this one)")
    sp.add_argument("--site-dir", metavar="DIR", help=argparse.SUPPRESS)


def build_parser():
    p = argparse.ArgumentParser(prog="codrone-sim", description="CoDrone EDU simulator helper")
    p.add_argument("--version", action="version", version="codrone-sim {}".format(__version__))
    sub = p.add_subparsers(dest="command")

    run = sub.add_parser("run", help="run a codrone_edu script against the simulator",
                         description="Run a codrone_edu script against the simulator, unchanged. "
                                     "It never falls back to the real controller.")
    run.add_argument("--drone", metavar="N",
                     help="expose only this simulated drone, so pair() picks it (alliance practice)")
    run.add_argument("--port", metavar="TCP_PORT", type=int, action="append",
                     help="connect to these drone ports directly instead of reading the discovery "
                          "file (repeat for drone 2); mostly for tests")
    run.add_argument("--discovery-file", metavar="PATH", help="where the simulator wrote running.json")
    run.add_argument("script", help="the .py file to run")
    run.add_argument("args", nargs="*", help="arguments for the script (after the script name)")

    enable = sub.add_parser("enable", help="make normal Python runs use the simulator while it runs")
    _add_python_options(enable)
    enable.add_argument("--strict", action="store_true",
                        help="also block the real controller whenever the simulator isn't running")

    disable = sub.add_parser("disable", help="remove the hook that enable installed")
    _add_python_options(disable)

    doc = sub.add_parser("doctor", help="check python, pyserial, codrone_edu, the simulator and the hook")
    doc.add_argument("--discovery-file", metavar="PATH", help=argparse.SUPPRESS)

    rec = sub.add_parser("record", help="record a calibration session (real drone, or --sim)", add_help=False)
    rec.add_argument("args", nargs=argparse.REMAINDER)

    for name, (text, _milestone) in PLANNED.items():
        sp = sub.add_parser(name, help=text)
        sp.add_argument("args", nargs=argparse.REMAINDER)
    return p


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    parser = build_parser()
    script_args = None
    if argv and argv[0] == "run":
        head, script_args = _split_run_argv(argv[1:])
        argv = ["run"] + head
    if argv and argv[0] == "record":
        from codrone_sim.record import cli as record_cli  # its own parser: subcommands and --help
        return record_cli.main(argv[1:])
    ns = parser.parse_args(argv)
    if ns.command is None:
        parser.print_help()
        return 0
    if ns.command == "run":
        ns.args = script_args or []
        return cmd_run(ns)
    if ns.command == "enable":
        return cmd_enable(ns)
    if ns.command == "disable":
        return cmd_disable(ns)
    if ns.command == "doctor":
        return doctor(ns.discovery_file)
    text, milestone = PLANNED[ns.command]
    _err("codrone-sim {}: not implemented yet, it arrives in milestone {}".format(ns.command, milestone))
    return 2


if __name__ == "__main__":
    sys.exit(main())
