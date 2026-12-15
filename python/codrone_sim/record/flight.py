"""flying one routine phase: segments as codrone_edu calls, with the safety layer around them.

what each segment sends (contract section 5, the same on the real drone and in the sim):

    takeoff  the library's takeoff(): 3 centred sticks, TakeOff, resent until the State
             says TakeOff (4 s at most), then 4 s of settling
    land     the library's land(): 3 centred sticks, centred stick + Landing, resent until
             the State says Landing (4 s at most), then 4 s; then we wait for Ready
    hover    Control(0,0,0,0) every 50 ms for duration_s, or until State.battery <= until_battery
    speed    drone.speed_change(level)
    step     Control with one axis at `amount` every 50 ms for duration_s, Control(0,0,0,0)
             three times right away, then hover for rest_s
    move     the library's move_forward() and friends: ControlPosition, 0.1 s, look for
             Moving, then distance / speed + 1 s; then hover for rest_s
    turn     the library's turn_left() / turn_right() (turn_direction): the yaw loop on
             Motion.angle_yaw, hover(0.8); then hover for rest_s
    truth    after the landing: the measured landing point is asked for (truth callback)

the library's own takeoff/land/move/turn block for seconds in time.sleep and loops that
ignore everything else (the move loop has no timeout at all). they are rebuilt here from
the library's primitives with the same packets and the same waits, but every wait can be
cut short: Ctrl+C and the limits end it within one 50 ms slice and the phase lands; an
e-stop (Space) has already sent Stop from the key thread and nothing else flies after it.

the phase lands in `finally` only if a takeoff was sent; if both landing attempts end
without Ready, it e-stops.
"""

import threading
import time

from codrone_sim.record import link as link_mod
from codrone_sim.record import routine as routine_mod
from codrone_sim.record import safety, session, wire

TICK_S = 0.05                 # contract 5: sticks every 50 ms (20 Hz) in hover and step segments
CENTRE_COPIES = 3             # contract 5: Control(0,0,0,0) three times after a pulse
PAUSE_SLICE_S = 0.05          # longest a wait goes without looking at the abort flag
LIB_LOOP_S = 0.01             # library: time.sleep(0.01) in the takeoff and land loops
TAKEOFF_TIMEOUT_S = 4.0       # library _takeoff_desktop: resend TakeOff for up to 4 s
TAKEOFF_SETTLE_S = 4.0        # library _takeoff_desktop: sleep(4)
LAND_TIMEOUT_S = 4.0          # library _land_desktop: resend Landing for up to 4 s
LAND_SETTLE_S = 4.0           # library _land_desktop: sleep(4)
LAND_READY_TIMEOUT_S = 3.0    # ours: land command -> Ready measured 1.2-1.8 s, Landing -> Ready up to 1.9 s
                              # (docs/hardware-notes.md); after the 4 s settle Ready is overdue by then
LAND_ATTEMPTS = 2             # ours: a second land before the e-stop (hardware-control rules)
MOVE_FIRST_LOOK_S = 0.1       # library _move_*_desktop: sleep(0.1) before looking for Moving
MOVE_LOOK_S = 0.1             # library: sleep(0.1) between looks
MOVE_SETTLE_EXTRA_S = 1.0     # library: sleep(distance / speed + 1.0)
MOVE_START_TIMEOUT_S = 3.0    # ours: the library looks forever
MOVE_UNMOVED_LOOKS = 2        # ours: resend only after two answered looks that show no Moving
MOVE_MAX_COPIES = 3           # ours: every copy of a relative move that arrives is flown
TURN_TIMEOUT_S = 3.0          # library turn_direction(timeout=3), doubled above 180 degrees
TURN_P = 10                   # library turn_direction(p_value=10)
TURN_MIN_PCT, TURN_MAX_PCT = 5, 100  # library: yaw stick clamped to 5..100 %
TURN_LOOP_S = 0.005           # library: time.sleep(0.005) after each yaw stick
TURN_HOVER_BEFORE_S = 0.1     # library: hover(0.1) before the loop
TURN_HOVER_DONE_S = 0.1       # library: hover(0.1) when the angle is reached
TURN_HOVER_AFTER_S = 0.8      # library: hover(0.8) at the end
TURN_BLIND_S = 0.5            # ours: no Motion reply for this long mid-turn -> centre and land
STATE_TRIES = 5               # asks for a fresh State before a decision that needs one
PILOT_YAW_SIGN = -1           # Control yaw = this * left stick x: profiles/cde-default.toml pilot.yaw_sign
                              # (assumed there, hardware check 5 row A11)
PILOT_BLIND_S = 0.5           # ours: no stick reading for this long in the pass-through -> centre and land
PILOT_STATS_S = 1.0           # one "pilot delay" note event per second of pass-through

READY, TAKEOFF, FLIGHT, LANDING = 0x10, 0x12, 0x13, 0x14
ENDED = {"estop": "estop", "limit": "limit", "low_battery": "low_battery", "abort": "aborted"}


class Aborted(Exception):
    def __init__(self, reason, detail):
        Exception.__init__(self, "{}: {}".format(reason, detail))
        self.reason = reason
        self.detail = detail


class FlightError(Exception):
    """the drone didn't do what a segment needs (no takeoff, no move, no telemetry)."""


class PhaseResult(object):
    def __init__(self, phase_id, ended, notes, battery_start, battery_end):
        self.phase_id = phase_id
        self.ended = ended
        self.notes = notes
        self.battery_start = battery_start
        self.battery_end = battery_end

    def __repr__(self):
        return "PhaseResult({}, {}, {!r})".format(self.phase_id, self.ended, self.notes)


def flight_name(value):
    return wire.FLIGHT_NAMES.get(value, "0x{:02X}".format(value)) if value is not None else "unknown"


class FlightRunner(object):

    def __init__(self, drone, link, writer, phase, limits, truth=None, say=None):
        self.drone = drone
        self.link = link
        self.writer = writer
        self.phase = phase
        self.watch = safety.LimitWatch(limits)
        self.truth = truth
        self.before_truth = None  # called once after the landing, before the first truth prompt
        self.say = say or (lambda text: None)
        self.airborne = False
        self.takeoff_sent = False
        self.landed = False
        self.landing = False
        self.abort_reason = None
        self.abort_detail = ""
        self._abort = threading.Event()
        self._lock = threading.Lock()
        self._seg_notes = ""
        self._seg_t0 = 0.0
        self._ok_segments = set()
        link.add_listener(self._on_sample)
        link.add_estop_listener(self._on_estop)

    def close(self):
        self.link.remove_listener(self._on_sample)
        self.link.remove_estop_listener(self._on_estop)

    # ---------------------------------------------------------------- aborts

    def request_abort(self, reason, detail):
        """stop the phase and land (reason abort, limit, low_battery) or stop at once (estop)."""
        with self._lock:
            if self.abort_reason is not None and not (reason == "estop" and self.abort_reason != "estop"):
                return False
            if self.landing and reason != "estop":
                return False
            self.abort_reason, self.abort_detail = reason, detail
            self._abort.set()
        if reason in ("limit", "low_battery", "abort"):
            self.writer.event(self.writer.now(), reason, detail)
        self.say("[record] {}: {}{}".format(reason.replace("_", " "), detail,
                                            "" if reason == "estop" else ", landing"))
        return True

    def _on_estop(self, why):
        self.request_abort("estop", why)

    def _on_sample(self, sample):
        if not self.airborne or self.landing:
            return
        trip = self.watch.feed(sample)
        if trip is not None:
            self.request_abort(trip[0], trip[1])

    def _check_abort(self):
        if self._abort.is_set():
            raise Aborted(self.abort_reason, self.abort_detail)
        if self.link.estopped:
            raise Aborted("estop", self.link.estop_reason or "emergency stop")

    def pause(self, seconds):
        """sleep that ends with Aborted as soon as something asks for a stop."""
        deadline = time.perf_counter() + max(0.0, seconds)
        while True:
            self._check_abort()
            left = deadline - time.perf_counter()
            if left <= 0:
                return
            self._abort.wait(min(left, PAUSE_SLICE_S))

    def _land_pause(self, seconds):
        """sleep during a landing: only an e-stop ends it."""
        deadline = time.perf_counter() + max(0.0, seconds)
        while True:
            if self.link.estopped:
                raise link_mod.EStopped("emergency stop during the landing")
            left = deadline - time.perf_counter()
            if left <= 0:
                return
            time.sleep(min(left, PAUSE_SLICE_S))

    # ---------------------------------------------------------------- telemetry

    def _fresh(self, kind):
        for _ in range(STATE_TRIES):
            s = self.link.ask(kind)
            if s is not None:
                return s
        return None

    def _battery(self):
        s = self.link.latest("State") or self._fresh("State")
        return None if s is None else s.get("battery")

    # ---------------------------------------------------------------- the phase

    def _sid(self, seg_id):
        return "{}.{}".format(self.phase["id"], seg_id)

    def _begin(self, seg):
        t = self.writer.now()
        self._seg_notes = ""
        self._seg_t0 = t
        self.writer.event(t, "segment_start", self._sid(seg["id"]))
        return {"seg": seg, "t_start": t}

    def _end(self, rec, ok, notes=""):
        seg = rec["seg"]
        t = self.writer.now()
        self.writer.event(t, "segment_end", self._sid(seg["id"]))
        self.writer.meta["segments"].append(session.segment_record(
            self._sid(seg["id"]), self.phase["id"], seg["kind"], routine_mod.segment_params(seg),
            rec["t_start"], t, ok, notes or self._seg_notes))
        self.writer.save_meta()
        if ok:
            self._ok_segments.add(seg["id"])

    def run(self):
        pid = self.phase["id"]
        t_start = self.writer.now()
        self.writer.event(t_start, "phase_start", pid)
        battery_start = self._battery()
        ended, notes, current = "done", "", None
        try:
            self._check_abort()
            for seg in self.phase["segments"]:
                if seg["kind"] == "truth":
                    continue
                current = self._begin(seg)
                self.say("[record] {} ({})".format(self._sid(seg["id"]), seg["kind"]))
                self._segment(seg)
                self._end(current, True)
                current = None
        except Aborted as a:
            if a.reason == "estop":
                self.link.wait_estop_done()  # the key thread may still be sending the Stops
                notes = self.link.estop_reason or a.detail
            else:
                notes = self.abort_detail or a.detail
            ended = ENDED.get(a.reason, "aborted")
        except link_mod.EStopped as e:
            self.link.wait_estop_done()
            ended, notes = "estop", self.link.estop_reason or str(e)
        except KeyboardInterrupt:
            ended, notes = "aborted", "Ctrl+C"
            self.writer.event(self.writer.now(), "abort", notes)
        except Exception as e:  # noqa: BLE001 - any failure ends the phase, and it still lands
            ended, notes = "error", str(e) or type(e).__name__
            self.writer.event(self.writer.now(), "warning", notes)
            self.say("[record] error: {}".format(notes))
        finally:
            if current is not None:
                self._end(current, False, notes)
            if self.link.estopped:
                self.link.wait_estop_done()  # the key thread may still be sending the Stops
            if self.takeoff_sent and not self.landed and not self.link.estopped:
                self.writer.event(self.writer.now(), "note", "landing: {}".format(notes or ended))
                self._land_safely()
            self.airborne = False
        if self.landed and not self.link.estopped:
            for seg in self.phase["segments"]:
                if seg["kind"] == "truth" and seg["move_segment"] in self._ok_segments:
                    if self.before_truth is not None:
                        self.before_truth()  # the cli lets go of the terminal and Ctrl+C here
                        self.before_truth = None
                    self._truth(seg)
        battery_end = self._battery()
        t_end = self.writer.now()
        self.writer.event(t_end, "phase_end", pid)
        self.writer.meta["phases"].append(session.phase_record(
            pid, t_start, t_end, ended, battery_start=battery_start, battery_end=battery_end, notes=notes))
        self.writer.save_meta()
        self.close()
        return PhaseResult(pid, ended, notes, battery_start, battery_end)

    def _segment(self, seg):
        kind = seg["kind"]
        if kind == "takeoff":
            self._takeoff()
        elif kind == "land":
            if not self._land_safely():
                raise FlightError("the drone did not land (flight state {})".format(self._state_name()))
        elif kind == "hover":
            self._hover(seg["duration_s"], seg.get("until_battery"))
        elif kind == "speed":
            self._check_abort()
            self.drone.speed_change(speed_level=int(seg["level"]))
        elif kind == "step":
            self._step(seg["axis"], int(seg["amount"]), seg["duration_s"], seg["rest_s"])
        elif kind == "move":
            self._move(seg["direction"], seg["distance_cm"], seg["speed_m_s"], seg.get("rest_s", 0.0))
        elif kind == "turn":
            self._turn(seg["degrees"], seg.get("rest_s", 0.0))
        elif kind == "pilot":
            self._pilot(seg["duration_s"])
        else:
            raise FlightError("segment kind {} can't be flown".format(kind))

    # ---------------------------------------------------------------- segments

    def _send_sticks(self, roll, pitch, yaw, throttle):
        self._check_abort()
        self.drone.sendControl(int(roll), int(pitch), int(yaw), int(throttle))

    def _centre(self):
        # under the transmit lock, so the poller's requests can't come between the copies
        with self.link.tx_lock:
            for _ in range(CENTRE_COPIES):
                self.drone.sendControl(0, 0, 0, 0)

    def _hover_once(self, seconds):
        """the library's hover(duration): one centred stick, then a wait."""
        self._send_sticks(0, 0, 0, 0)
        self.pause(seconds)

    def _hold(self, sticks, seconds, until_battery=None):
        """send the sticks every TICK_S for `seconds`."""
        start = time.perf_counter()
        end = start + seconds
        nxt = start
        t_session = self.writer.now()
        while True:
            self._check_abort()
            if time.perf_counter() >= end:
                return
            if until_battery is not None:
                s = self.link.latest("State")
                if s is not None and s.t > t_session and s.get("battery") <= until_battery:
                    self._seg_notes = "battery {} % reached {} %".format(s.get("battery"), until_battery)
                    return
            self._send_sticks(*sticks)
            nxt += TICK_S
            self.pause(min(nxt, end) - time.perf_counter())

    def _hover(self, seconds, until_battery=None):
        self._hold((0, 0, 0, 0), seconds, until_battery)

    def _state_name(self):
        s = self._fresh("State")
        return flight_name(None if s is None else s.get("mode_flight"))

    def _takeoff(self):
        s = self._fresh("State")
        if s is None:
            raise FlightError("no State reply from the drone, not taking off")
        if s.get("mode_flight") != READY:
            raise FlightError("the drone is not Ready on the ground (flight state {}), not taking off".format(
                flight_name(s.get("mode_flight"))))
        self._check_abort()
        self.drone.reset_move_values()
        self._check_abort()
        self.takeoff_sent = True
        self.airborne = True
        self.drone.sendTakeOff()
        deadline = time.perf_counter() + TAKEOFF_TIMEOUT_S
        state = s.get("mode_flight")
        while True:
            s = self.link.ask("State")
            if s is not None:
                state = s.get("mode_flight")
                if state in (TAKEOFF, FLIGHT):
                    break
            if time.perf_counter() >= deadline:
                raise FlightError("no TakeOff state within {:.1f} s of the takeoff command (flight state {})".format(
                    TAKEOFF_TIMEOUT_S, flight_name(state)))
            self._check_abort()
            self.drone.sendTakeOff()
            self.pause(LIB_LOOP_S)
        self.pause(TAKEOFF_SETTLE_S)

    def _land_once(self):
        self.drone.reset_move_values()
        self.drone.sendLanding()
        deadline = time.perf_counter() + LAND_TIMEOUT_S
        while time.perf_counter() < deadline:
            s = self.link.ask("State")
            if s is not None and s.get("mode_flight") == LANDING:
                break
            self.drone.sendLanding()
            self._land_pause(LIB_LOOP_S)
        self._land_pause(LAND_SETTLE_S)
        deadline = time.perf_counter() + LAND_READY_TIMEOUT_S
        while time.perf_counter() < deadline:
            s = self.link.ask("State")
            if s is not None and s.get("mode_flight") == READY:
                return True
            self._land_pause(PAUSE_SLICE_S)
        return False

    def _land_safely(self):
        """land; try again once; e-stop if it still isn't Ready. True when landed."""
        self.landing = True
        for attempt in range(1, LAND_ATTEMPTS + 1):
            try:
                if self._land_once():
                    self.landed = True
                    self.airborne = False
                    return True
                self.writer.event(self.writer.now(), "warning", "landing attempt {}: no Ready (flight state {})".format(
                    attempt, self._state_name()))
            except link_mod.EStopped:
                return False
            except Exception as e:  # noqa: BLE001 - keep trying, then e-stop
                self.writer.event(self.writer.now(), "warning", "landing attempt {} failed: {}".format(attempt, e))
        if not self.link.estopped:
            name = self._state_name()
            self.say("[record] the drone did not land (flight state {}): EMERGENCY STOP".format(name))
            try:
                self.link.estop("landing failed, flight state {}".format(name))
            except Exception as e:  # noqa: BLE001
                self.writer.event(self.writer.now(), "warning", "e-stop after the failed landing failed: {}".format(e))
        return False

    def _step(self, axis, amount, duration, rest):
        sticks = [0, 0, 0, 0]
        sticks[routine_mod.AXES.index(axis)] = amount
        try:
            self._hold(sticks, duration)
        finally:
            if not self.link.estopped:
                self._centre()
        self._hover(rest)

    def _move(self, direction, distance_cm, speed, rest):
        d = float(distance_cm) / 100.0
        v = min(max(float(speed), 0.0), routine_mod.MAX_MOVE_SPEED)
        x, y, z = (float(c * d) for c in routine_mod.DIRECTIONS[direction])
        unit = routine_mod.DIRECTIONS[direction]
        p0 = self.link.latest("Position")

        def send():
            self._check_abort()
            self.drone.sendControlPosition(x, y, z, v, 0, 0)

        send()
        copies = 1
        deadline = time.perf_counter() + MOVE_START_TIMEOUT_S
        self.pause(MOVE_FIRST_LOOK_S)
        unmoved, movement = 0, None
        while True:
            s = self.link.ask("State")
            if s is not None:
                movement = s.get("mode_movement")
                if movement == wire.MOVEMENT_MOVING:
                    break
                unmoved += 1
            p = self.link.latest("Position")
            if p0 is not None and p is not None and _along(p.values, p0.values, unit) >= d / 2.0:
                break
            if time.perf_counter() >= deadline:
                raise FlightError("the drone did not start the {} {:g} cm move within {:.1f} s (movement "
                                  "state {}, {} copies sent)".format(direction, distance_cm, MOVE_START_TIMEOUT_S,
                                                                     movement, copies))
            if unmoved >= MOVE_UNMOVED_LOOKS and copies < MOVE_MAX_COPIES:
                send()
                copies += 1
                unmoved = 0
            self.pause(MOVE_LOOK_S)
        if copies > 1:
            self._seg_notes = "{} copies of the move sent".format(copies)
        self.pause(d / v + MOVE_SETTLE_EXTRA_S if v > 0 else MOVE_SETTLE_EXTRA_S)
        self._hover(rest)

    def _angle(self, since):
        s = self.link.ask("Motion")
        if s is None:
            s = self.link.latest("Motion")
            if s is None or s.t < since:
                return None
        return s

    def _turn(self, degrees, rest):
        sign = 1 if degrees > 0 else -1
        remaining = min(abs(float(degrees)), float(routine_mod.MAX_TURN_DEG))
        timeout = TURN_TIMEOUT_S * (2 if remaining > 180 else 1)
        done = False
        try:
            self._hover_once(TURN_HOVER_BEFORE_S)
            first = self._angle(self.writer.now() - TURN_BLIND_S)
            if first is None:
                raise FlightError("no Motion reply from the drone, not turning")
            prev = first.get("angle_yaw")
            last_seen = time.perf_counter()
            start = time.perf_counter()
            while time.perf_counter() - start < timeout:
                self._check_abort()
                s = self.link.ask("Motion")
                if s is None:
                    if time.perf_counter() - last_seen > TURN_BLIND_S:
                        raise FlightError("no Motion reply for {:.1f} s during the turn".format(TURN_BLIND_S))
                    cur = prev
                else:
                    last_seen = time.perf_counter()
                    cur = s.get("angle_yaw")
                remaining -= abs(((cur - prev + 180) % 360) - 180)
                if remaining <= 0:
                    self._hover_once(TURN_HOVER_DONE_S)
                    break
                pct = max(TURN_MIN_PCT, min(int(int(remaining / 360.0 * 100) * TURN_P), TURN_MAX_PCT))
                self._send_sticks(0, 0, sign * pct, 0)
                self.pause(TURN_LOOP_S)
                prev = cur
            done = True
        finally:
            if not done and not self.link.estopped:
                self._centre()
        if remaining > 0:
            self._seg_notes = "timed out {:.0f} degrees short".format(remaining)
        self._hover_once(TURN_HOVER_AFTER_S)
        self._hover(rest)

    # ---------------------------------------------------------------- pilot pass-through

    def _pilot(self, seconds):
        """the sticks, asked from the controller, sent back as Control every tick; log arrival -> send.
        the library's get_joystick_data() asks the drone, which the hardware notes say the
        controller doesn't answer itself (2026-12-08); the controller answers in under 1 ms."""
        start = time.perf_counter()
        end = start + seconds
        nxt = start
        last_ok = start
        window_start = start
        window, delays, missed = [], [], 0
        done = False
        try:
            while time.perf_counter() < end:
                self._check_abort()
                s = self.link.ask("Joystick", to="Controller")
                now = time.perf_counter()
                if s is None:
                    missed += 1
                    if now - last_ok > PILOT_BLIND_S:
                        raise FlightError("no stick reading from the controller for {:.1f} s".format(PILOT_BLIND_S))
                else:
                    last_ok = now
                    lx, ly, rx, ry = s.get("left_x"), s.get("left_y"), s.get("right_x"), s.get("right_y")
                    with self.link.tx_lock:  # so the send time read below is this Control's
                        self._send_sticks(rx, ry, PILOT_YAW_SIGN * lx, ly)
                        t_sent = self.link.last_sent_t
                    delay_ms = (t_sent - s.t) * 1000.0
                    window.append(delay_ms)
                    delays.append(delay_ms)
                if now - window_start >= PILOT_STATS_S and window:
                    self.writer.event(self.writer.now(), "note", "pilot delay ms " + _stats(window))
                    window, window_start = [], now
                nxt += TICK_S
                self.pause(nxt - time.perf_counter())
            done = True
        finally:
            if not self.link.estopped:
                self._centre()
            if window:
                self.writer.event(self.writer.now(), "note", "pilot delay ms " + _stats(window))
            if delays or missed:
                self._seg_notes = "joystick arrival to Control send, delay ms {}; {} stick readings missed".format(
                    _stats(delays) if delays else "-", missed)
        return done

    # ---------------------------------------------------------------- ground truth

    def _truth(self, seg):
        rec = self._begin(seg)
        move_id = seg["move_segment"]
        full = self._sid(move_id)
        commanded = routine_mod.commanded_cm(self.phase, move_id)
        p = self._fresh("Position") or self.link.latest("Position")
        estimated = None if p is None else [round(v * 100.0, 2) for v in p.values]
        measured, notes = (None, "no ground truth source") if self.truth is None else \
            self.truth(full, commanded, estimated)
        t = self.writer.now()
        self.writer.event(t, "truth", full)
        self.writer.meta["truth"].append(session.truth_record(full, t, commanded, estimated, measured, notes))
        self._end(rec, measured is not None, notes)


def _along(p, p0, unit):
    """how far p is from p0 in the direction of the move (m)."""
    return sum((a - b) * u for a, b, u in zip(p, p0, unit))


def _stats(values):
    v = sorted(values)
    return "median {:.1f} max {:.1f} n {}".format(v[len(v) // 2], v[-1], len(v))
