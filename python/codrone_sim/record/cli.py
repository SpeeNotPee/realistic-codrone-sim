"""`codrone-sim record`: the calibration recorder's command line.

    record check   [--sim]                 read-only: firmware, battery, which telemetry is live
    record fly     --phase ID [--phase ID] fly routine phases, one typed go per flight
    record capture --phase ID              no-fly captures: colour, range, controller
    record pilot   --seconds N             fly with the controller's sticks, passed through the pc
    record list                            sessions in <data>/sessions

real mode (no --sim) uses the controller on USB and needs a terminal: the person types
the phase id as the go for every flight, Space is the emergency stop and Ctrl+C lands.
--sim flies the simulator through the codrone-sim hook; --yes is only allowed there.
"""

import argparse
import contextlib
import datetime
import os
import sys
import time

from codrone_sim.record import connect, flight, link as link_mod, routine as routine_mod, safety, session

EXIT_OK = 0
EXIT_PHASE = 1          # a phase ended early (e-stop, limit, low battery, Ctrl+C, error) or was skipped
EXIT_USAGE = 2
EXIT_NO_DRONE = 4       # paired, but the drone doesn't answer
EXIT_INTERRUPTED = 130  # Ctrl+C at a prompt, nothing flying (the shell's code for SIGINT)

CHECK_READS = 3         # check: replies asked per kind
CHECK_KINDS = (("State", "Drone"), ("Position", "Drone"), ("Attitude", "Drone"), ("Motion", "Drone"),
               ("Range", "Drone"), ("Altitude", "Drone"), ("RawFlow", "Drone"), ("RawMotion", "Drone"),
               ("Trim", "Drone"), ("Count", "Drone"), ("CardColor", "Drone"),
               # the controller answers its own Joystick requests; drone-addressed ones it doesn't
               # (hardware notes, 2026-12-08), so they are not asked here
               ("Joystick", "Controller"))
CAPTURE_KINDS = {"color": (("CardColor",), "Drone"), "range": (("Range",), "Drone"),
                 "controller": (("Joystick",), "Controller")}
MODE_LINK, MODE_CONTROL = 0x80, 0x10
MODE_COPIES = 2         # each controller mode switch is sent twice (hw_spike.py: both copies were acked)

REAL_BANNER = """\
================================================================
  REAL DRONE. This flies the CoDrone EDU in front of you.
  A person stands next to the flying area, ready to catch it.
  Space = EMERGENCY STOP (motors off)     Ctrl+C = land now
================================================================"""
SIM_BANNER = """\
----------------------------------------------------------------
  SIMULATOR (drone {drone}). Nothing real flies.
  Space = emergency stop     Ctrl+C = land now
----------------------------------------------------------------"""
REAL_QUIET_BANNER = """\
----------------------------------------------------------------
  REAL CONTROLLER on {port}. No flight: only requests and
  settings are sent, everything else is refused.
----------------------------------------------------------------"""


class Console(object):
    """prompts and messages. tests pass their own input function and output stream."""

    def __init__(self, input_fn=None, out=None, is_tty=None, key_source=None):
        self.input_fn = input_fn or input
        self.out = out or sys.stdout
        self._is_tty = is_tty
        self.key_source = key_source

    def say(self, text=""):
        try:
            self.out.write(text + "\n")
            self.out.flush()
        except (OSError, ValueError):
            pass

    def ask(self, prompt):
        try:
            return self.input_fn(prompt)
        except EOFError:
            return None

    def is_tty(self):
        if self._is_tty is not None:
            return self._is_tty()
        try:
            return sys.stdin.isatty() and sys.stdout.isatty()
        except (AttributeError, ValueError):
            return False

    def keys(self, on_space, on_ctrl_c=None):
        return safety.KeyWatcher(on_space, on_ctrl_c, source=self.key_source)


class Deps(object):
    """what the recorder reaches outside itself; tests replace parts."""

    def __init__(self, new_drone=None, comports=None, env=None, site_dir=None):
        self.new_drone = new_drone or connect.new_drone
        self.comports = comports
        self.env = env
        self.site_dir = site_dir


# ---------------------------------------------------------------- parser

def _add_mode(sp):
    sp.add_argument("--sim", action="store_true", help="record on the simulator instead of the real drone")
    sp.add_argument("--port", metavar="PORT",
                    help="real mode: the controller's serial port (default: the one USB controller). "
                         "--sim: a drone TCP port instead of the discovery file (tests)")
    sp.add_argument("--discovery-file", metavar="PATH", help=argparse.SUPPRESS)
    sp.add_argument("--drone", type=int, metavar="N", help="--sim: which simulated drone (default 1)")


def _add_session(sp):
    sp.add_argument("--routine", metavar="PATH", help="the routine file (default: assets/calibration/routine.json)")
    sp.add_argument("--drone-name", metavar="NAME", help="the team's name for this drone, e.g. team-drone-a")
    sp.add_argument("--battery-id", metavar="ID", default="", help="which battery, e.g. B2")
    sp.add_argument("--floor", metavar="KEY", default="", help="a profiles/floors.toml key, e.g. gym_hardwood")
    sp.add_argument("--lighting", metavar="L", default="", help="bright, normal or dim")
    sp.add_argument("--lux", type=float, metavar="LX", help="measured light, lux")
    sp.add_argument("--temperature", type=float, metavar="C", help="room temperature, deg C")
    sp.add_argument("--elevation", type=float, metavar="M", help="venue elevation above sea level, m")
    sp.add_argument("--humidity", type=float, metavar="PCT", help="relative humidity, %%")
    sp.add_argument("--notes", default="", help="free text for session.json")
    sp.add_argument("--out", metavar="DIR", help="sessions folder (default: <data>/sessions)")
    sp.add_argument("--session", metavar="DIR", help="add to this existing session folder instead of a new one")
    sp.add_argument("--yes", action="store_true", help="--sim only: skip the confirmations")


def build_parser():
    p = argparse.ArgumentParser(prog="codrone-sim record",
                                description="Record a calibration session (docs/recording.md).")
    sub = p.add_subparsers(dest="command")
    sp = sub.add_parser("check", help="read-only: firmware, battery, which telemetry is live")
    _add_mode(sp)
    sp = sub.add_parser("fly", help="fly routine phases (one go per flight)")
    _add_mode(sp)
    _add_session(sp)
    sp.add_argument("--phase", action="append", required=True, metavar="ID", help="a flight phase (repeatable)")
    sp = sub.add_parser("capture", help="no-fly captures: colour, range, controller")
    _add_mode(sp)
    _add_session(sp)
    sp.add_argument("--phase", action="append", required=True, metavar="ID", help="a capture phase (repeatable)")
    sp = sub.add_parser("pilot", help="fly with the controller's sticks passed through the pc")
    _add_mode(sp)
    _add_session(sp)
    sp.add_argument("--seconds", type=float, required=True, help="how long the pass-through runs")
    sp.add_argument("--no-link", action="store_true",
                    help="leave the controller in remote-control mode. By default it is switched to LINK, so "
                         "the drone flies only the pc's Control packets (in LINK the drone ignores the "
                         "controller's own sticks and buttons, manual p.22-23)")
    sp = sub.add_parser("list", help="sessions in the sessions folder")
    sp.add_argument("--out", metavar="DIR", help="sessions folder (default: <data>/sessions)")
    return p


# ---------------------------------------------------------------- the connected recorder

class Recorder(object):
    """banner, refusals, connection, session folder, link and poller, and the cleanup."""

    def __init__(self, ns, ui, deps, purpose, routine=None, phase_ids=(), needs_drone=None):
        self.ns = ns
        self.ui = ui
        self.deps = deps
        self.purpose = purpose
        self.routine = routine
        self.phase_ids = list(phase_ids)
        # controller captures run with the drone switched off; everything that flies needs it
        self.needs_drone = purpose in ("fly", "pilot") if needs_drone is None else needs_drone
        self.real = not ns.sim
        self.drone = None
        self.link = None
        self.writer = None
        self.sim_info = None
        self.sim_truth = None
        self.port = None
        self.controller_mode_changed = False

    def preflight(self):
        """every refusal that doesn't need a connection. raises connect.Refused."""
        ns = self.ns
        if self.real:
            if getattr(ns, "yes", False):
                raise connect.Refused("--yes is only for --sim: every real flight needs the typed go")
            problems = connect.real_mode_problems(env=self.deps.env, site_dir=self.deps.site_dir)
            if problems:
                raise connect.Refused("refusing real mode:\n  - " + "\n  - ".join(problems))
            if self.purpose in ("fly", "pilot") and not self.ui.is_tty():
                raise connect.Refused("real flights need a terminal: the go is typed and Space is the emergency "
                                      "stop. Run it in a terminal, not through a pipe or an IDE output pane")
            self.port = connect.find_controller(ns.port, comports=self.deps.comports)
        else:
            drones, self.sim_info = connect.sim_drones(ns.discovery_file, ns.port)
            only = ns.drone if ns.drone is not None else (None if ns.port else discovery_drone())
            connect.install_sim_hook(drones, only=only)
            if self.sim_info is not None:
                self.sim_truth = connect.SimTruth(self.sim_info.control_port, ns.drone or 1)

    def banner(self):
        if self.real and self.purpose in ("fly", "pilot"):
            self.ui.say(REAL_BANNER)
            self.ui.say("controller port {}".format(self.port))
        elif self.real:
            self.ui.say(REAL_QUIET_BANNER.format(port=self.port))
        else:
            self.ui.say(SIM_BANNER.format(drone=self.ns.drone or 1))

    def open_session(self):
        ns = self.ns
        if self.purpose == "check":
            self.writer = session.NullWriter()
            return
        source = "real" if self.real else "sim"
        if ns.session:
            self.writer = session.SessionWriter.resume(ns.session)
            if self.writer.meta.get("source") != source:
                self.writer.close()
                raise connect.Refused("{} is a {} session; this is a {} recording. Start a new session".format(
                    ns.session, self.writer.meta.get("source"), source))
            done = {p.get("id") for p in self.writer.meta.get("phases") or []}
            again = [p for p in self.phase_ids if p in done]
            if again:
                self.writer.close()
                # the fit replays a phase by its id, so a second copy in one folder would be ignored
                raise connect.Refused("{} already in {}. Record a repeat into a new session: run the same "
                                      "command without --session".format(", ".join(again), ns.session),
                                      EXIT_USAGE)
            if ns.battery_id:
                self.writer.event(self.writer.now(), "note", "battery {}".format(ns.battery_id))
            return
        name = ns.drone_name or ("sim-drone-{}".format(ns.drone or 1) if not self.real else "drone")
        drone = session.drone_info(name, battery_id=ns.battery_id)
        ven = session.venue(ns.floor, lighting=ns.lighting, temperature_c=ns.temperature,
                            elevation_m=ns.elevation, lux=ns.lux, humidity_pct=ns.humidity)
        sim = None
        notes = ns.notes
        if not self.real:
            realism = self.sim_info.realism if self.sim_info is not None else "unknown"
            sim = {"profile": "codrone-sim app (profile not reported)", "realism": realism, "seed": 0}
            version = self.sim_info.version if self.sim_info is not None else "?"
            notes = (notes + " " if notes else "") + "recorded with codrone-sim record --sim against " \
                "simulator version {}; seed unknown".format(version)
        meta = session.new_meta(source, drone, ven, session.software_versions(), sim=sim,
                                routine=self.routine.ref() if self.routine else None, notes=notes)
        folder = os.path.join(ns.out or session.sessions_dir(),
                              session.session_name(datetime.datetime.now(), name))
        self.writer = session.SessionWriter.create(folder, meta)

    def connect(self):
        self.drone = self.deps.new_drone()
        self.link = link_mod.RecorderLink(self.drone, self.writer).install()
        if self.purpose in ("check", "capture"):
            self.link.allowlist = link_mod.no_motion_allowed
        connect.pair(self.drone, self.port if self.real else None)
        if self.real:
            connect.check_real_port(self.drone)
        else:
            connect.check_sim_port(self.drone)
        state = None
        for _ in range(flight.STATE_TRIES):
            state = self.link.ask("State")
            if state is not None:
                break
        if state is None and self.needs_drone:
            raise connect.Refused("the drone does not answer (no State reply). Is it on and paired with the "
                                  "controller?", EXIT_NO_DRONE)
        if state is None and self.purpose == "capture":
            self.ui.say("(no reply from the drone: fine for controller captures, the drone is meant to be off)")
        info = self.link.read_information()
        self._fill_meta(info)
        return state

    def _fill_meta(self, info):
        meta = self.writer.meta
        if meta is None:
            return
        d = info.get("Drone")
        c = info.get("Controller")
        drone = meta["drone"]
        if d is not None:
            if drone.get("firmware") not in (None, d["firmware"]) and self.ns.session:
                self.writer.event(self.writer.now(), "warning", "drone firmware {} differs from the session's {}".format(
                    d["firmware"], drone.get("firmware")))
            drone["firmware"] = d["firmware"]
            drone["model_number"] = d["model_number"]
            drone["edition"] = session.edition(d["model_number"])
        if c is not None:
            drone["controller_firmware"] = c["firmware"]
        self.writer.save_meta()

    def __enter__(self):
        self.preflight()
        self.banner()
        self.open_session()
        try:
            self.connect()
        except BaseException:
            self.close()
            raise
        return self

    def close(self):
        if self.link is not None:
            self.link.stop_poller()
            if self.controller_mode_changed:
                try:
                    self.controller_link(False)
                except Exception:  # noqa: BLE001
                    pass
            self.link.wait_estop_done()
        if self.drone is not None:
            try:
                self.drone.close()
            except Exception:  # noqa: BLE001
                pass
        if self.writer is not None:
            self.writer.close()

    def __exit__(self, *exc):
        self.close()
        return False

    def controller_link(self, on):
        """LINK mode on the controller (sticks and buttons to the pc), or back to remote control.
        two copies, like tools/hw_spike.py, in case the first one is dropped."""
        for _ in range(MODE_COPIES):
            self.link.controller_mode(MODE_LINK if on else MODE_CONTROL)
        self.controller_mode_changed = on


def discovery_drone():
    from codrone_sim import discovery
    try:
        return discovery.drone_from_env()
    except discovery.DiscoveryError:
        return None


# ---------------------------------------------------------------- prompts

def _checklist(rec, routine):
    ui = rec.ui
    ui.say("")
    ui.say("Pre-flight checklist ({}):".format(routine.name))
    for item in routine.checklist:
        ui.say("  [ ] " + item)
    if not rec.real and rec.ns.yes:
        return True
    answer = ui.ask("Type yes when every item is done: ")
    return answer is not None and answer.strip().lower() == "yes"


def _go(rec, phase, battery):
    ui = rec.ui
    ui.say("")
    ui.say("Phase {}: {}".format(phase["id"], phase.get("title", "")))
    if phase.get("instructions"):
        ui.say("  " + phase["instructions"])
    ui.say("  battery {} % (this phase needs {} %)".format(battery, phase.get("min_battery", 0)))
    ui.say("  " + rec.limits.describe())
    if rec.real:
        ui.say("  REAL DRONE. Space = EMERGENCY STOP, Ctrl+C = land.")
    if not rec.real and rec.ns.yes:
        return True
    answer = ui.ask("Type {} and Enter to take off (anything else skips): ".format(phase["id"]))
    return answer is not None and answer.strip() == phase["id"]


def _parse_truth(text):
    parts = text.replace(",", " ").split()
    if len(parts) != 2:
        return None
    try:
        values = [float(p) for p in parts]
    except ValueError:
        return None
    if not all(abs(v) < 1000 for v in values):
        return None
    return values


def _truth_source(rec):
    ui = rec.ui

    def ask(seg_id, commanded, estimated):
        if not rec.real and rec.ns.yes:
            measured = rec.sim_truth.landing_point_cm() if rec.sim_truth is not None else None
            return (measured, "from the simulator's true position") if measured else (None, "skipped (sim)")
        ui.say("")
        ui.say("Ground truth for {}: commanded {} cm, the drone thinks {} cm (x forward, y left).".format(
            seg_id, _cm(commanded[:2]), "?" if estimated is None else _cm(estimated[:2])))
        try:
            for _ in range(3):
                answer = ui.ask("Measured landing point from the takeoff mark, x and y in cm (e.g. 98 -3), "
                                "or skip: ")
                if answer is None or answer.strip().lower() in ("skip", "s", ""):
                    return None, "skipped"
                value = _parse_truth(answer)
                if value is not None:
                    return value, "measured with a tape"
                ui.say("  two numbers please, x forward then y left, in cm")
        except KeyboardInterrupt:
            ui.say("")
            return None, "skipped (Ctrl+C)"
        return None, "skipped (no readable answer)"

    return ask


def _cm(values):
    return "[{}]".format(", ".join("{:.0f}".format(v) for v in values))


# ---------------------------------------------------------------- commands

def _routine(ns):
    return routine_mod.load(routine_mod.find(ns.routine))


def _phases(ns, routine, flight_phases):
    """the routine phases named with --phase, each once and of the right kind."""
    seen = set()
    for pid in ns.phase:
        if pid in seen:
            raise connect.Refused("--phase {} given twice; a repeat goes into a new session".format(pid), EXIT_USAGE)
        seen.add(pid)
    phases = [routine.phase(pid) for pid in ns.phase]
    for p in phases:
        if p["flight"] and not flight_phases:
            raise connect.Refused("{} is a flight phase; use `codrone-sim record fly --phase {}`".format(
                p["id"], p["id"]), EXIT_USAGE)
        if not p["flight"] and flight_phases:
            raise connect.Refused("{} is a no-fly phase; use `codrone-sim record capture --phase {}`".format(
                p["id"], p["id"]), EXIT_USAGE)
    return phases


def _fresh_battery(rec):
    s = None
    for _ in range(flight.STATE_TRIES):
        s = rec.link.ask("State")
        if s is not None:
            break
    return s


def _fly_phase(rec, phase, ui):
    state = _fresh_battery(rec)
    if state is None:
        ui.say("No State reply from the drone; not flying {}.".format(phase["id"]))
        return "skipped"
    battery = state.get("battery")
    if state.get("mode_flight") != flight.READY:
        ui.say("The drone is not Ready on the ground (flight state {}); not flying {}.".format(
            flight.flight_name(state.get("mode_flight")), phase["id"]))
        return "skipped"
    if battery < phase.get("min_battery", 0):
        ui.say("Battery {} % is below the {} % this phase needs. Charge or swap the battery.".format(
            battery, phase.get("min_battery", 0)))
        return "skipped"
    if not _go(rec, phase, battery):
        ui.say("No go: {} skipped.".format(phase["id"]))
        return "skipped"
    rec.writer.event(rec.writer.now(), "go", phase["id"])
    if rec.sim_truth is not None:
        rec.sim_truth.mark_takeoff()
    runner = flight.FlightRunner(rec.drone, rec.link, rec.writer, phase, rec.limits, truth=_truth_source(rec),
                                 say=ui.say)
    with contextlib.ExitStack() as guard:
        watcher = guard.enter_context(ui.keys(on_space=lambda: rec.link.estop("Space"),
                                              on_ctrl_c=lambda: runner.request_abort("abort", "Ctrl+C")))
        if not watcher.active:
            if rec.real:
                ui.say("The Space key (emergency stop) can't be watched in this terminal: not flying {}. "
                       "Run in a normal terminal window.".format(phase["id"]))
                rec.writer.event(rec.writer.now(), "warning", "no Space key watcher, {} not flown".format(phase["id"]))
                runner.close()
                return "skipped"
            ui.say("  (no terminal: the Space key is not watched)")
        guard.enter_context(safety.CtrlC(lambda: runner.request_abort("abort", "Ctrl+C")))
        # landed by then: give the terminal and Ctrl+C back for the truth prompt
        runner.before_truth = guard.close
        result = runner.run()
    ui.say("Phase {} ended: {}{}".format(phase["id"], result.ended, " ({})".format(result.notes) if result.notes else ""))
    return result.ended


def cmd_fly(ns, ui, deps, pilot_seconds=None):
    routine = _routine(ns)
    if pilot_seconds is not None:
        phases = [pilot_phase(pilot_seconds)]
    else:
        phases = _phases(ns, routine, flight_phases=True)
    purpose = "pilot" if pilot_seconds is not None else "fly"
    with Recorder(ns, ui, deps, purpose, routine, phase_ids=[p["id"] for p in phases]) as rec:
        rec.limits = safety.Limits.for_area(routine.area_m)
        ui.say("Session folder: {}".format(rec.writer.folder))
        rec.link.start_poller()
        if not _checklist(rec, routine):
            ui.say("Checklist not confirmed; nothing flew.")
            return EXIT_PHASE
        code = EXIT_OK
        try:
            if pilot_seconds is not None and not ns.no_link:
                rec.controller_link(True)
            for phase in phases:
                ended = _fly_phase(rec, phase, ui)
                if ended != "done":
                    code = EXIT_PHASE
                    if len(phases) > 1:
                        ui.say("Stopping here: the remaining phases need a new go after you have looked.")
                    break
        finally:
            if rec.controller_mode_changed:
                rec.controller_link(False)  # allowed after an e-stop too: it gives the controller back
        _summary(rec, ui)
        return code


def pilot_phase(seconds):
    return {"id": "pilot", "title": "Pilot pass-through ({:g} s)".format(seconds), "flight": True,
            "min_battery": routine_mod.MIN_FLIGHT_BATTERY,
            "instructions": "Takes off by itself, then flies with your controller's sticks for {:g} s "
                            "(read by the pc and sent back as Control), then lands.".format(seconds),
            "segments": [{"id": "takeoff", "kind": "takeoff"},
                         {"id": "fly", "kind": "pilot", "duration_s": float(seconds)},
                         {"id": "land", "kind": "land"}]}


def cmd_capture(ns, ui, deps):
    routine = _routine(ns)
    phases = _phases(ns, routine, flight_phases=False)
    needs_drone = any(s.get("capture") != "controller" for p in phases for s in p["segments"])
    with Recorder(ns, ui, deps, "capture", routine, phase_ids=[p["id"] for p in phases],
                  needs_drone=needs_drone) as rec:
        ui.say("Session folder: {}".format(rec.writer.folder))
        code = EXIT_OK
        for phase in phases:
            if _capture_phase(rec, phase, ui) != "done":
                code = EXIT_PHASE
                break
        _summary(rec, ui)
        return code


def _capture_phase(rec, phase, ui):
    w = rec.writer
    pid = phase["id"]
    ui.say("")
    ui.say("Captures {}: {}".format(pid, phase.get("title", "")))
    if phase.get("instructions"):
        ui.say("  " + phase["instructions"])
    t_start = w.now()
    w.event(t_start, "phase_start", pid)
    ended, notes = "done", ""
    needs_link = any(s.get("capture") == "controller" for s in phase["segments"])
    try:
        if needs_link:
            rec.controller_link(True)
        for seg in phase["segments"]:
            ui.say("")
            ui.say("[{}] {}".format(seg["label"], seg["prompt"]))
            if not (not rec.real and rec.ns.yes):
                answer = ui.ask("Enter when ready (s skips this one, q stops): ")
                if answer is None or answer.strip().lower() == "q":
                    ended, notes = "aborted", "stopped at {}".format(seg["id"])
                    break
                if answer.strip().lower() == "s":
                    w.event(w.now(), "note", "skipped {}.{}".format(pid, seg["id"]))
                    continue
            kinds, to = CAPTURE_KINDS[seg["capture"]]
            sid = "{}.{}".format(pid, seg["id"])
            t0 = w.now()
            w.event(t0, "segment_start", sid)
            rec.link.start_poller(kinds, to)
            try:
                time.sleep(float(seg["duration_s"]))
            finally:
                rec.link.stop_poller()
            t1 = w.now()
            w.event(t1, "segment_end", sid)
            w.meta["segments"].append(session.segment_record(sid, pid, "capture", routine_mod.segment_params(seg),
                                                             t0, t1, True))
            w.meta["captures"].append(session.capture_record(seg["capture"], seg["label"], t0, t1,
                                                             seg.get("params", {})))
            w.save_meta()
            ui.say("  recorded {:g} s".format(seg["duration_s"]))
    except KeyboardInterrupt:
        ended, notes = "aborted", "Ctrl+C"
        w.event(w.now(), "abort", "Ctrl+C")
    finally:
        if needs_link and rec.controller_mode_changed:
            rec.controller_link(False)
    t_end = w.now()
    w.event(t_end, "phase_end", pid)
    w.meta["phases"].append(session.phase_record(pid, t_start, t_end, ended, notes=notes))
    w.save_meta()
    return ended


def cmd_check(ns, ui, deps):
    with Recorder(ns, ui, deps, "check") as rec:
        info = rec.link.info
        ui.say("")
        for dev in ("Drone", "Controller"):
            i = info.get(dev)
            ui.say("{:<11} {}".format(dev.lower(), "no Information reply" if i is None else
                                      "firmware {}, model 0x{:08X} ({})".format(
                                          ".".join(str(v) for v in i["firmware"]), i["model_number"],
                                          session.edition(i["model_number"]) if dev == "Drone" else "controller")))
        state = rec.link.latest("State")
        if state is not None:
            ui.say("battery     {} %, flight state {}".format(state.get("battery"),
                                                             flight.flight_name(state.get("mode_flight"))))
        ui.say("")
        ui.say("{:<22} {:>7} {:>9}  {}".format("telemetry", "replies", "rtt ms", "live"))
        live_state = False
        for kind, to in CHECK_KINDS:
            got = []
            for _ in range(CHECK_READS):
                s = rec.link.ask(kind, to=to)
                if s is not None:
                    got.append(s)
            times = [s.t for s in got]
            live = len(got) == CHECK_READS and all(b > a for a, b in zip(times, times[1:]))
            rtts = [(s.t - s.t_ask) * 1000.0 for s in got if s.t_ask is not None]
            if kind == "State" and live:
                live_state = True
            ui.say("{:<22} {:>3} / {} {:>9}  {}".format(
                "{} ({})".format(kind, to.lower()), len(got), CHECK_READS,
                "{:.1f}".format(sum(rtts) / len(rtts)) if rtts else "-", "yes" if live else "NO"))
        ui.say("")
        ui.say("sent {} packets, all of them requests or settings (no motion)".format(rec.link.sent_count))
        return EXIT_OK if live_state else EXIT_NO_DRONE


def cmd_list(ns, ui):
    folder = ns.out or session.sessions_dir()
    found = session.list_sessions(folder)
    if not found:
        ui.say("No sessions in {}".format(folder))
        return EXIT_OK
    ui.say("Sessions in {}:".format(folder))
    for s in found:
        if "error" in s:
            ui.say("  {}  (can't read: {})".format(s["name"], s["error"]))
            continue
        fw = ".".join(str(v) for v in s["firmware"]) if s.get("firmware") else "?"
        ui.say("  {}  {:<4} drone {} fw {}  phases {}  segments {}  truth {}  captures {}".format(
            s["name"], s["source"], s["drone"], fw, ",".join(s["phases"]) or "-", s["segments"], s["truth"],
            s["captures"]))
    return EXIT_OK


def _summary(rec, ui):
    rows = ", ".join("{} {}".format(k, n) for k, n in sorted(rec.writer.rows.items()))
    ui.say("")
    ui.say("Saved to {} ({})".format(rec.writer.folder, rows))


def main(argv=None, ui=None, deps=None):
    ui = ui or Console()
    deps = deps or Deps()
    parser = build_parser()
    try:
        ns = parser.parse_args(argv)
    except SystemExit as e:
        return e.code if isinstance(e.code, int) else EXIT_USAGE
    if ns.command is None:
        parser.print_help(ui.out)
        return EXIT_OK
    try:
        if ns.command == "list":
            return cmd_list(ns, ui)
        if ns.command == "check":
            return cmd_check(ns, ui, deps)
        if ns.command == "fly":
            return cmd_fly(ns, ui, deps)
        if ns.command == "pilot":
            if ns.seconds <= 0:
                ui.say("codrone-sim record pilot: --seconds must be positive")
                return EXIT_USAGE
            return cmd_fly(ns, ui, deps, pilot_seconds=ns.seconds)
        if ns.command == "capture":
            return cmd_capture(ns, ui, deps)
    except connect.Refused as e:
        sys.stderr.write("codrone-sim record: {}\n".format(e))
        return e.code
    except (routine_mod.RoutineError, session.SessionError) as e:
        sys.stderr.write("codrone-sim record: {}\n".format(e))
        return EXIT_USAGE
    except KeyboardInterrupt:
        # only reachable at a prompt: during a flight Ctrl+C is handled (it lands)
        sys.stderr.write("\ncodrone-sim record: interrupted at a prompt, nothing flew after it.\n")
        return EXIT_INTERRUPTED
    return EXIT_USAGE


__all__ = ["main", "build_parser", "Console", "Deps"]
