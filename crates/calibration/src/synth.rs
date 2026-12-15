//! sim-made sessions: flies the routine in sim-core with a given profile
//! and writes a session exactly like the recorder would (commands as the
//! library's packets, telemetry as the drone's replies at the link's real
//! rate, timing and loss, truth.csv with the true pose). the fit's recovery
//! tests and the fidelity ci use these until real logs exist.
//!
//! how a phase is flown (docs/log-format.md, "sim sessions"):
//! - every flight phase in a fresh `Sim` on the takeoff mark, one session
//!   clock across phases with `phase_gap_s` between them. the battery's
//!   charge carries over; a phase starts on a fresh battery when the carried
//!   one is below its min_battery, and the battery phase (a hover with
//!   until_battery) always does
//! - the pc side is codrone_edu 2.11's desktop code (takeoff, land, the move
//!   and turn loops, hover) on one transmit line with the recorder's 6 ms
//!   gap, plus the recorder's poller: one request at a time, cycling the
//!   flight kinds, waiting up to 30 ms for each reply
//! - the radio is device_emulator's `RadioLink` (round trip, jitter, 1 in 8
//!   lost in Realistic mode, command delay), commands reach the firmware
//!   through `flight_command`, replies are built by `device_emulator::replies`
//!   half way through the round trip, like the emulator does
//! - truth.csv at 100 Hz, the measured landing point = the true one plus
//!   gaussian tape noise
//! - captures: colour on a floor colour card, front range from a narrow
//!   stand facing a wall, bottom range landed (the emulator reports 0 while
//!   Ready), controller sticks and buttons as pushed packets
//!
//! owner: log format (M6 agent L).

use crate::routine::{CaptureKind, Direction, Limits, Phase, Routine, SegmentKind, segment_id};
use crate::session::{
    self, CaptureRecord, CommandRow, DroneInfo, EventRow, PhaseRecord, RoutineRef, SegmentRecord,
    Session, SessionMeta, SimInfo, Source, Table, TruthRecord, Venue,
};
use cde_protocol::enums::{CommandType, FlightEvent, ModeFlight, ModeMovement, button};
use cde_protocol::packets::{
    self as pkt, ControlPosition, ControlQuad8, Joystick, JoystickBlock, Motion, Position, Request,
    State,
};
use cde_protocol::{DataType, Packet};
use device_emulator::colors::{card_color, floor_color_of};
use device_emulator::device::flight_command;
use device_emulator::link::RadioLink;
use device_emulator::replies;
use sim_core::clock::DT;
use sim_core::rng::Rng;
use sim_core::world::{Solid, SolidKind, SolidShape, World};
use sim_core::{Command, Environment, Profile, Quat, Realism, Sim, Snapshot, Vec3};
use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

// ---------------------------------------------------------------- the recorder (contract section 5)

/// s, the recorder keeps at least this between any two packets it sends
/// (measured: closer packets get lost, hardware-notes.md)
const TX_GAP_S: f64 = 0.006;
/// s, the poller waits this long for a reply before the next request
/// (measured link pacing, hardware-notes.md)
const POLL_TIMEOUT_S: f64 = 0.030;
/// what the recorder polls in flight, in this order
const FLIGHT_POLL: [DataType; 7] = [
    DataType::State,
    DataType::Position,
    DataType::Attitude,
    DataType::Motion,
    DataType::Range,
    DataType::Altitude,
    DataType::RawFlow,
];
/// s, hover and step segments send a Control this often
const CONTROL_PERIOD_S: f64 = 0.05;
/// zero Controls sent right after a step pulse
const CENTRE_REPEATS: usize = 3;
/// truth.csv rate
const TRUTH_HZ: f64 = 100.0;

// ---------------------------------------------------------------- codrone_edu 2.11 (drone.py, desktop paths)

/// get_*_data(delay=0.01): request, then sleep
const LIB_GETTER_DELAY_S: f64 = 0.01;
/// reset_move_values(attempts=3): hover() three times
const LIB_RESET_ATTEMPTS: usize = 3;
/// hover(duration=0.01)
const LIB_HOVER_DEFAULT_S: f64 = 0.01;
/// takeoff/land: resend until the state shows up, for at most this long
const LIB_STATE_WAIT_S: f64 = 4.0;
/// takeoff/land: sleep after the loop
const LIB_SETTLE_S: f64 = 4.0;
/// takeoff/land: sleep after each resend
const LIB_RESEND_SLEEP_S: f64 = 0.01;
/// sendLanding: move() sleeps this after its zero Control
const LIB_LANDING_CONTROL_SLEEP_S: f64 = 0.003;
/// move_*: sleep after the first send and after each resend
const LIB_MOVE_SLEEP_S: f64 = 0.1;
/// move_*: sleep(distance / speed + this) once Moving is seen
const LIB_MOVE_TAIL_S: f64 = 1.0;
/// turn_left/right (turn_direction): timeout, doubled above 180 deg
const LIB_TURN_TIMEOUT_S: f64 = 3.0;
const LIB_TURN_LONG_DEG: i64 = 180;
const LIB_TURN_MAX_DEG: i64 = 360;
/// turn_direction: hover(0.1) before, sleep(0.005) per loop, hover(0.1)
/// when done, hover(0.8) at the end
const LIB_TURN_PRE_HOVER_S: f64 = 0.1;
const LIB_TURN_LOOP_SLEEP_S: f64 = 0.005;
const LIB_TURN_DONE_HOVER_S: f64 = 0.1;
const LIB_TURN_END_HOVER_S: f64 = 0.8;
/// turn_direction: p_value=10, yaw % clamped to 5..100
const LIB_TURN_GAIN: i64 = 10;
const LIB_TURN_MIN_PERCENT: i64 = 5;
const LIB_TURN_MAX_PERCENT: i64 = 100;

// ---------------------------------------------------------------- synth only (assumed, see docs/log-format.md)

/// s, the recorder polls this long before the first segment (assumed)
const PRE_ROLL_S: f64 = 1.0;
/// s, the library waits for Moving without a timeout; synth gives up after
/// this and marks the move not ok (assumed)
const MOVE_START_LIMIT_S: f64 = 5.0;
/// m, front range captures: the drone sits on a stand this high, so the
/// beam clears the floor (assumed, the person holds it up)
const STAND_HEIGHT_M: f64 = 0.5;
/// m, half the stand's top: the feet (0.045 m arm offset) stand on it and
/// the front sensor (0.07 m ahead) is past its edge, so the beam clears it
const STAND_HALF_WIDTH_M: f64 = 0.065;
/// controller centre direction byte, measured (hardware-notes.md)
const JOYSTICK_CENTRE_DIRECTION: u8 = 0x22;
/// full travel: the sweep goes a little past 100 and is clamped, so the
/// stick rests at the end stop for a moment
const TRAVEL_OVERSHOOT: f64 = 1.1;
/// taps per button window and travel sweeps per axis window, as the
/// routine's prompts ask
const CAPTURE_REPEATS: usize = 3;
/// streams of the seeded rng, kept apart
const PHASE_STREAM: u64 = 0x5359_4e54_485f_5048;
const LINK_STREAM: u64 = 0x5359_4e54_485f_4c4b;
const TAPE_STREAM: u64 = 0x5359_4e54_485f_5450;
/// float slack when comparing times
const EPS: f64 = 1e-9;
const CM: f64 = 100.0;
const STICK_MAX: f64 = 100.0;
/// truth values are kept to the micro unit (m, m/s, deg, V)
const TRUTH_DECIMALS: f64 = 1e6;
/// tape readings to the mm
const TAPE_DECIMALS: f64 = 10.0;

/// how a sim session is made
#[derive(Clone, Debug)]
pub struct SynthOptions {
    pub realism: Realism,
    pub seed: u64,
    /// where it flies (floors.toml key, light, air): `env::environment`
    pub venue: Venue,
    /// phase ids in the order to fly them; empty = every flight phase
    pub phases: Vec<String>,
    /// firmware None = the profile's identity
    pub drone: DroneInfo,
    /// state of charge (0..1) of every fresh battery
    pub start_battery: f64,
    /// cm, standard deviation of the tape measurement of a landing point
    pub truth_noise_cm: f64,
    /// SimInfo.profile: the profile's name or path
    pub profile_name: String,
    /// SessionMeta.created
    pub created: String,
    /// s between one phase's end and the next one's go
    pub phase_gap_s: f64,
}

impl Default for SynthOptions {
    fn default() -> SynthOptions {
        SynthOptions {
            realism: Realism::Realistic,
            seed: 1,
            venue: Venue::default(),
            phases: Vec::new(),
            drone: DroneInfo {
                name: "sim-drone".into(),
                edition: "standard".into(),
                ..DroneInfo::default()
            },
            start_battery: 1.0,
            // assumed: a tape read to the mm on a taped grid, placed by eye
            truth_noise_cm: 1.0,
            profile_name: "cde-default".into(),
            created: "2026-01-01T00:00:00+00:00".into(),
            // assumed: the person carries the drone back to the mark
            phase_gap_s: 30.0,
        }
    }
}

/// flies the chosen phases of `routine` with `profile` and returns the
/// session a recorder would have written
pub fn synthesize(
    profile: &Profile,
    routine: &Routine,
    opts: &SynthOptions,
) -> Result<Session, String> {
    let phases: Vec<&Phase> = if opts.phases.is_empty() {
        routine.phases.iter().filter(|p| p.flight).collect()
    } else {
        opts.phases
            .iter()
            .map(|id| {
                routine
                    .phase(id)
                    .ok_or_else(|| format!("the routine has no phase '{id}'"))
            })
            .collect::<Result<_, _>>()?
    };
    if !(0.0..=1.0).contains(&opts.start_battery) {
        return Err(format!(
            "start_battery {} is a state of charge, 0..1",
            opts.start_battery
        ));
    }
    let env = crate::env::environment(&opts.venue, opts.realism)?;
    let limits = Limits::from_profile(profile)?;
    let mut drone = opts.drone.clone();
    drone
        .firmware
        .get_or_insert(profile.identity.firmware_version);
    let mut s = Session {
        meta: SessionMeta {
            format: session::FORMAT,
            source: Source::Sim,
            created: opts.created.clone(),
            drone,
            venue: opts.venue.clone(),
            software: [
                (
                    "codrone_sim".to_string(),
                    env!("CARGO_PKG_VERSION").to_string(),
                ),
                ("generator".to_string(), "calibration::synth".to_string()),
            ]
            .into(),
            sim: Some(SimInfo {
                profile: opts.profile_name.clone(),
                realism: match opts.realism {
                    Realism::Ideal => "ideal",
                    Realism::Realistic => "realistic",
                }
                .into(),
                seed: opts.seed,
            }),
            routine: Some(RoutineRef {
                name: routine.name.clone(),
                format: routine.format,
                sha256: String::new(),
            }),
            phases: Vec::new(),
            segments: Vec::new(),
            truth: Vec::new(),
            captures: Vec::new(),
            notes: "made by calibration::synth (sim session, not a real flight)".into(),
        },
        commands: Vec::new(),
        telemetry: BTreeMap::new(),
        events: Vec::new(),
        truth: Some(Table {
            columns: session::TRUTH_COLUMNS
                .iter()
                .map(|c| c.to_string())
                .collect(),
            rows: Vec::new(),
        }),
    };
    let mut tape = Rng::new(opts.seed ^ TAPE_STREAM);
    let mut t0 = 0.0;
    let mut charge = opts.start_battery;
    for (i, phase) in phases.iter().enumerate() {
        let seed = opts.seed ^ PHASE_STREAM.wrapping_mul(i as u64 + 1);
        let ctx = Ctx {
            profile,
            env,
            opts,
            limits: &limits,
            seed,
            t0,
        };
        let end = if phase.flight {
            let (end, left) = fly(&ctx, phase, charge, &mut s, &mut tape);
            charge = left;
            end
        } else {
            capture(&ctx, phase, &mut s)
        };
        t0 = session::round_t(end + opts.phase_gap_s);
    }
    // truth.csv only when something flew
    if !phases.iter().any(|p| p.flight) {
        s.truth = None;
    }
    Ok(s)
}

/// what every phase needs
struct Ctx<'a> {
    profile: &'a Profile,
    env: Environment,
    opts: &'a SynthOptions,
    limits: &'a Limits,
    seed: u64,
    /// session time of the phase start
    t0: f64,
}

/// a reply on its way back
struct Pending {
    build_at: f64,
    send_at: f64,
    t_ask: f64,
    kind: DataType,
    poll: bool,
    packet: Option<Packet>,
}

/// one phase in flight: the sim, the radio, the pc's transmit line, the
/// poller and the library's cached replies. times are phase local, s
struct Run<'a> {
    profile: &'a Profile,
    sim: Sim,
    link: RadioLink,
    t0: f64,
    last_tx: f64,
    fw: VecDeque<(f64, Command)>,
    pending: Vec<Pending>,
    poll: &'static [DataType],
    poll_next: usize,
    poll_until: Option<f64>,
    script_waiting: bool,
    truth_every: Option<u64>,
    state: Option<State>,
    motion: Option<Motion>,
    position: Option<Position>,
    battery: (Option<f64>, Option<f64>),
    s: &'a mut Session,
}

fn secs(d: Duration) -> f64 {
    d.as_secs_f64()
}

fn dur(t: f64) -> Duration {
    Duration::from_secs_f64(t.max(0.0))
}

fn q(v: f64, decimals: f64) -> f64 {
    let r = (v * decimals).round() / decimals;
    if r == 0.0 { 0.0 } else { r }
}

fn control(roll: i8, pitch: i8, yaw: i8, throttle: i8) -> Packet {
    Packet::ControlQuad8(ControlQuad8 {
        roll,
        pitch,
        yaw,
        throttle,
    })
}

fn command(command_type: CommandType, option: u8) -> Packet {
    Packet::Command(pkt::Command {
        command_type: command_type.raw(),
        option,
    })
}

fn request(kind: DataType) -> Packet {
    Packet::Request(Request {
        data_type: kind.raw(),
    })
}

/// commands.csv summary
fn summary(p: &Packet) -> String {
    match p {
        Packet::Request(r) => format!(
            "Request {}",
            DataType::from_raw(r.data_type).map_or("?", |d| d.name())
        ),
        Packet::ControlQuad8(c) => format!(
            "Control roll {}, pitch {}, yaw {}, throttle {}",
            c.roll, c.pitch, c.yaw, c.throttle
        ),
        Packet::ControlPosition(c) => format!(
            "ControlPosition x {}, y {}, z {} m at {} m/s",
            c.position_x, c.position_y, c.position_z, c.velocity
        ),
        Packet::Command(c) => {
            let ty = CommandType::from_raw(c.command_type);
            match ty {
                Some(CommandType::FlightEvent) => format!(
                    "FlightEvent {}",
                    FlightEvent::from_raw(c.option).map_or("?", |e| e.name())
                ),
                Some(t) => format!("{} {}", t.name(), c.option),
                None => format!("Command 0x{:02x} {}", c.command_type, c.option),
            }
        }
        other => other.name().to_string(),
    }
}

impl<'a> Run<'a> {
    fn new(
        ctx: &Ctx<'a>,
        sim: Sim,
        poll: &'static [DataType],
        truth: bool,
        s: &'a mut Session,
    ) -> Run<'a> {
        Run {
            profile: ctx.profile,
            sim,
            link: RadioLink::new(&ctx.profile.link, ctx.opts.realism, ctx.seed ^ LINK_STREAM),
            t0: ctx.t0,
            last_tx: f64::NEG_INFINITY,
            fw: VecDeque::new(),
            pending: Vec::new(),
            poll,
            poll_next: 0,
            poll_until: None,
            script_waiting: false,
            truth_every: truth.then(|| ((1.0 / TRUTH_HZ) / DT).round() as u64),
            state: None,
            motion: None,
            position: None,
            battery: (None, None),
            s,
        }
    }

    fn now(&self) -> f64 {
        self.sim.tick() as f64 * DT
    }

    /// session time of a phase local time, kept to the microsecond
    fn at(&self, t: f64) -> f64 {
        session::round_t(self.t0 + t)
    }

    fn event(&mut self, kind: &str, detail: &str) {
        let t = self.at(self.now());
        self.s.events.push(EventRow {
            t,
            kind: kind.into(),
            detail: detail.into(),
        });
    }

    fn advance_to(&mut self, t: f64) {
        while self.now() < t - EPS {
            self.tick();
        }
    }

    fn sleep(&mut self, s: f64) {
        let t = self.now() + s;
        self.advance_to(t);
    }

    /// one sim tick with everything around it
    fn tick(&mut self) {
        let now = self.now();
        while self.fw.front().is_some_and(|(at, _)| *at <= now + EPS) {
            if let Some((_, c)) = self.fw.pop_front() {
                self.sim.apply(c);
            }
        }
        let mut snap: Option<Snapshot> = None;
        for i in 0..self.pending.len() {
            if self.pending[i].packet.is_none() && self.pending[i].build_at <= now + EPS {
                let s = *snap.get_or_insert_with(|| self.sim.snapshot());
                self.pending[i].packet = self.reply(self.pending[i].kind, &s, now);
            }
        }
        if self.pending.iter().any(|p| p.send_at <= now + EPS) {
            let (due, rest): (Vec<Pending>, Vec<Pending>) = std::mem::take(&mut self.pending)
                .into_iter()
                .partition(|p| p.send_at <= now + EPS);
            self.pending = rest;
            for p in due {
                self.deliver(p);
            }
        }
        if !self.poll.is_empty()
            && !self.script_waiting
            && self.poll_until.is_none_or(|d| now >= d - EPS)
            && now >= self.last_tx + TX_GAP_S - EPS
        {
            let kind = self.poll[self.poll_next % self.poll.len()];
            self.poll_next += 1;
            self.transmit(request(kind), true);
        }
        if let Some(n) = self.truth_every
            && self.sim.tick().is_multiple_of(n)
        {
            let s = *snap.get_or_insert_with(|| self.sim.snapshot());
            self.record_truth(&s);
        }
        self.sim.step();
    }

    /// the drone's reply, as the emulator builds it
    fn reply(&self, kind: DataType, s: &Snapshot, now: f64) -> Option<Packet> {
        let p = &self.profile.sensors;
        Some(match kind {
            DataType::State => Packet::State(replies::state(s)),
            DataType::Attitude => Packet::Attitude(replies::attitude(s)),
            DataType::Position => Packet::Position(replies::position(s)),
            DataType::Altitude => Packet::Altitude(replies::altitude(s, p)),
            DataType::Motion => Packet::Motion(replies::motion(s)),
            DataType::RawMotion => Packet::RawMotion(replies::raw_motion(s, p)),
            DataType::RawFlow => Packet::RawFlow(replies::raw_flow(s)),
            DataType::Range => Packet::Range(replies::range(s, p)),
            DataType::Trim => Packet::Trim(replies::trim(s)),
            DataType::Count => Packet::Count(replies::count(s, dur(self.t0 + now))),
            DataType::CardColor => Packet::CardColor(card_color(s.sensors.colors)),
            _ => return None,
        })
    }

    fn deliver(&mut self, p: Pending) {
        if p.poll {
            self.poll_until = None;
        }
        let Some(packet) = p.packet else { return };
        match &packet {
            Packet::State(st) => {
                self.state = Some(*st);
                let b = f64::from(st.battery);
                self.battery.0.get_or_insert(b);
                self.battery.1 = Some(b);
            }
            Packet::Motion(m) => self.motion = Some(*m),
            Packet::Position(pos) => self.position = Some(*pos),
            _ => {}
        }
        let (t, t_ask) = (self.at(p.send_at), self.at(p.t_ask));
        push_row(self.s, &packet, t, t_ask);
    }

    fn record_truth(&mut self, s: &Snapshot) {
        let b = &s.truth;
        let (roll, pitch, yaw) = sim_core::frames::euler(b.attitude);
        let t = self.at(s.time);
        let v = [
            b.position.x,
            b.position.y,
            s.height,
            b.velocity.x,
            b.velocity.y,
            b.velocity.z,
            roll.to_degrees(),
            pitch.to_degrees(),
            yaw.to_degrees(),
            s.battery.voltage,
            s.battery.charge,
        ];
        let mut row = vec![t];
        row.extend(v.iter().map(|x| q(*x, TRUTH_DECIMALS)));
        if let Some(truth) = self.s.truth.as_mut() {
            truth.rows.push(row);
        }
    }

    /// puts a packet on the line now (the caller made sure it's free)
    fn transmit(&mut self, p: Packet, poll: bool) {
        let now = self.now();
        self.last_tx = now;
        let data_type = DataType::from_raw(p.data_type()).map_or("None", |d| d.name());
        self.s.commands.push(CommandRow {
            t: self.at(now),
            data_type: data_type.into(),
            to: "Drone".into(),
            payload: p.encode(),
            summary: summary(&p),
        });
        if poll {
            self.poll_until = Some(now + POLL_TIMEOUT_S);
        }
        if !self.link.offer(dur(now)) {
            return;
        }
        if let Packet::Request(r) = &p {
            let Some(kind) = DataType::from_raw(r.data_type) else {
                return;
            };
            if let Some(rt) = self.link.request_round_trip(dur(now)) {
                let rt = secs(rt);
                self.pending.push(Pending {
                    build_at: now + rt / 2.0,
                    send_at: now + rt,
                    t_ask: now,
                    kind,
                    poll,
                    packet: None,
                });
            }
        } else if let Some(Ok(cmd)) = flight_command(&p) {
            let at = secs(self.link.command_arrival(dur(now)));
            self.fw.push_back((at, cmd));
        }
    }

    /// the library sends: waits for the line, then sends
    fn send(&mut self, p: Packet) {
        self.script_waiting = true;
        let free = (self.last_tx + TX_GAP_S).max(self.now());
        self.advance_to(free);
        self.script_waiting = false;
        self.transmit(p, false);
    }

    // ---------------------------------------------------------------- library calls

    fn hover_call(&mut self, s: f64) {
        self.send(control(0, 0, 0, 0));
        self.sleep(s);
    }

    fn reset_move_values(&mut self) {
        for _ in 0..LIB_RESET_ATTEMPTS {
            self.hover_call(LIB_HOVER_DEFAULT_S);
        }
    }

    fn get(&mut self, kind: DataType) {
        self.send(request(kind));
        self.sleep(LIB_GETTER_DELAY_S);
    }

    fn mode_flight(&self) -> Option<u8> {
        self.state.map(|s| s.mode_flight)
    }

    fn takeoff(&mut self) {
        let event = FlightEvent::TakeOff.raw();
        self.reset_move_values();
        self.send(command(CommandType::FlightEvent, event));
        let start = self.now();
        while self.now() - start < LIB_STATE_WAIT_S {
            self.get(DataType::State);
            if self.mode_flight() == Some(ModeFlight::TakeOff.raw()) {
                break;
            }
            self.send(command(CommandType::FlightEvent, event));
            self.sleep(LIB_RESEND_SLEEP_S);
        }
        self.sleep(LIB_SETTLE_S);
    }

    fn send_landing(&mut self) {
        self.send(control(0, 0, 0, 0));
        self.sleep(LIB_LANDING_CONTROL_SLEEP_S);
        self.send(command(
            CommandType::FlightEvent,
            FlightEvent::Landing.raw(),
        ));
    }

    fn land(&mut self) {
        self.reset_move_values();
        // the landing offset bookkeeping: position twice, angle_z once
        self.get(DataType::Position);
        self.get(DataType::Position);
        self.get(DataType::Motion);
        self.send_landing();
        let start = self.now();
        while self.now() - start < LIB_STATE_WAIT_S {
            self.get(DataType::State);
            if self.mode_flight() == Some(ModeFlight::Landing.raw()) {
                break;
            }
            self.send_landing();
            self.sleep(LIB_RESEND_SLEEP_S);
        }
        self.sleep(LIB_SETTLE_S);
    }

    /// Control(0,0,0,0) every 50 ms for `s`, or until State.battery is at
    /// or under `until` %
    fn hold(&mut self, s: f64, until: Option<f64>) {
        let start = self.now();
        let mut k = 0u32;
        while self.now() - start < s - EPS {
            if let (Some(u), Some(b)) = (until, self.state.map(|st| f64::from(st.battery)))
                && b <= u
            {
                break;
            }
            self.send(control(0, 0, 0, 0));
            k += 1;
            self.advance_to((start + f64::from(k) * CONTROL_PERIOD_S).min(start + s));
        }
    }

    fn step(&mut self, sticks: [i8; 4], duration: f64, rest: f64) {
        let start = self.now();
        let mut k = 0u32;
        while self.now() - start < duration - EPS {
            self.send(control(sticks[0], sticks[1], sticks[2], sticks[3]));
            k += 1;
            self.advance_to((start + f64::from(k) * CONTROL_PERIOD_S).min(start + duration));
        }
        for _ in 0..CENTRE_REPEATS {
            self.send(control(0, 0, 0, 0));
        }
        let left = start + duration + rest - self.now();
        self.sleep_holding(left);
    }

    /// the rest after a pulse, move or turn: zero Controls every 50 ms
    fn sleep_holding(&mut self, s: f64) {
        if s > EPS {
            let start = self.now();
            self.advance_to((start + CONTROL_PERIOD_S).min(start + s));
            let left = start + s - self.now();
            self.hold(left, None);
        }
    }

    /// move_forward and friends; false = it never reported Moving
    fn move_by(&mut self, direction: Direction, distance_cm: f64, speed: f64) -> bool {
        let d = distance_cm / CM;
        let (x, y, z) = match direction {
            Direction::Forward => (d, 0.0, 0.0),
            Direction::Backward => (-d, 0.0, 0.0),
            Direction::Left => (0.0, d, 0.0),
            Direction::Right => (0.0, -d, 0.0),
            Direction::Up => (0.0, 0.0, d),
            Direction::Down => (0.0, 0.0, -d),
        };
        let p = Packet::ControlPosition(ControlPosition {
            position_x: x as f32,
            position_y: y as f32,
            position_z: z as f32,
            velocity: speed as f32,
            heading: 0,
            rotational_velocity: 0,
        });
        self.send(p.clone());
        self.sleep(LIB_MOVE_SLEEP_S);
        let start = self.now();
        loop {
            self.get(DataType::State);
            if self.state.map(|s| s.mode_movement) == Some(ModeMovement::Moving.raw()) {
                break;
            }
            if self.now() - start > MOVE_START_LIMIT_S {
                return false;
            }
            self.send(p.clone());
            self.sleep(LIB_MOVE_SLEEP_S);
        }
        self.sleep(d / speed + LIB_MOVE_TAIL_S);
        true
    }

    fn angle_z(&mut self) -> i64 {
        self.get(DataType::Motion);
        self.motion.map_or(0, |m| i64::from(m.angle_yaw))
    }

    /// turn_left(deg) for positive degrees, turn_right(-deg) for negative:
    /// the library's turn_direction loop
    fn turn(&mut self, degrees: f64) {
        self.hover_call(LIB_TURN_PRE_HOVER_S);
        // turn_left/right: int(abs(degree)), at most 360
        let mut dist = (degrees.abs() as i64).min(LIB_TURN_MAX_DEG);
        if dist == 0 {
            return;
        }
        let sign: i64 = if degrees > 0.0 { 1 } else { -1 };
        let timeout = if dist > LIB_TURN_LONG_DEG {
            2.0 * LIB_TURN_TIMEOUT_S
        } else {
            LIB_TURN_TIMEOUT_S
        };
        let mut prev = self.angle_z();
        let start = self.now();
        while self.now() - start < timeout {
            let cur = self.angle_z();
            dist -= ((cur - prev + 180).rem_euclid(360) - 180).abs();
            if dist <= 0 {
                self.hover_call(LIB_TURN_DONE_HOVER_S);
                break;
            }
            // int(int(dist / 360 * 100) * 10), clamped to 5..100
            let pct = (((dist as f64) / 360.0 * 100.0) as i64 * LIB_TURN_GAIN)
                .clamp(LIB_TURN_MIN_PERCENT, LIB_TURN_MAX_PERCENT);
            let yaw = (sign * pct) as i8;
            self.send(control(0, 0, yaw, 0));
            self.sleep(LIB_TURN_LOOP_SLEEP_S);
            prev = cur;
        }
        self.hover_call(LIB_TURN_END_HOVER_S);
    }
}

/// one telemetry row into its table
fn push_row(s: &mut Session, packet: &Packet, t: f64, t_ask: f64) {
    let Some((kind, values)) = session::row(packet) else {
        return;
    };
    let table = s.telemetry.entry(kind.clone()).or_insert_with(|| Table {
        columns: session::telemetry_columns(&kind).unwrap_or_default(),
        rows: Vec::new(),
    });
    let mut row = vec![t, t_ask];
    row.extend(values);
    table.rows.push(row);
}

/// a segment's parameters for its record: the routine fields minus id and kind
fn params_of(kind: &SegmentKind) -> BTreeMap<String, serde_json::Value> {
    match serde_json::to_value(kind) {
        Ok(serde_json::Value::Object(m)) => m.into_iter().filter(|(k, _)| k != "kind").collect(),
        _ => BTreeMap::new(),
    }
}

fn kind_name(kind: &SegmentKind) -> String {
    match serde_json::to_value(kind) {
        Ok(v) => v
            .get("kind")
            .and_then(|k| k.as_str())
            .unwrap_or("")
            .to_string(),
        Err(_) => String::new(),
    }
}

/// a standard normal draw (Box-Muller)
fn gauss(rng: &mut Rng) -> f64 {
    let u1 = rng.next_f64().max(f64::MIN_POSITIVE);
    let u2 = rng.next_f64();
    (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
}

fn new_sim(ctx: &Ctx<'_>, charge: f64) -> Sim {
    let mut env = ctx.env;
    env.battery_start_charge = charge;
    Sim::new(ctx.profile, env, ctx.seed)
}

/// one flight phase. returns the session time it ended and the charge left
fn fly(ctx: &Ctx<'_>, phase: &Phase, charge: f64, s: &mut Session, tape: &mut Rng) -> (f64, f64) {
    let battery_phase = phase.segments.iter().any(|g| {
        matches!(
            g.kind,
            SegmentKind::Hover {
                until_battery: Some(_),
                ..
            }
        )
    });
    let mut charge = if battery_phase {
        ctx.opts.start_battery
    } else {
        charge
    };
    let mut sim = new_sim(ctx, charge);
    let mut swapped = false;
    if sim.snapshot().battery.percent < phase.min_battery && charge < ctx.opts.start_battery {
        charge = ctx.opts.start_battery;
        sim = new_sim(ctx, charge);
        swapped = true;
    }
    let predicted = phase.predict(ctx.limits);
    let mut run = Run::new(ctx, sim, &FLIGHT_POLL, true, s);
    if swapped {
        run.event("note", "battery swapped for a fresh one before this phase");
    }
    run.event("go", &phase.id);
    run.event("phase_start", &phase.id);
    let t_start = run.at(run.now());
    run.sleep(PRE_ROLL_S);
    for seg in &phase.segments {
        let id = segment_id(&phase.id, &seg.id);
        run.event("segment_start", &id);
        let start = run.now();
        let mut ok = true;
        let mut notes = String::new();
        match &seg.kind {
            SegmentKind::Takeoff => run.takeoff(),
            SegmentKind::Land => run.land(),
            SegmentKind::Speed { level } => run.send(command(CommandType::ControlSpeed, *level)),
            SegmentKind::Hover {
                duration_s,
                until_battery,
            } => run.hold(*duration_s, *until_battery),
            SegmentKind::Step {
                axis,
                amount,
                duration_s,
                rest_s,
            } => {
                let mut sticks = [0i8; 4];
                let i = match axis {
                    crate::routine::Axis::Roll => 0,
                    crate::routine::Axis::Pitch => 1,
                    crate::routine::Axis::Yaw => 2,
                    crate::routine::Axis::Throttle => 3,
                };
                sticks[i] = *amount;
                run.step(sticks, *duration_s, *rest_s);
            }
            SegmentKind::Move {
                direction,
                distance_cm,
                speed_m_s,
                rest_s,
            } => {
                if run.move_by(*direction, *distance_cm, *speed_m_s) {
                    run.sleep_holding(*rest_s);
                } else {
                    ok = false;
                    notes = "the drone never reported Moving".into();
                    run.event("warning", &format!("{id}: never reported Moving"));
                }
            }
            SegmentKind::Turn { degrees, rest_s } => {
                run.turn(*degrees);
                run.sleep_holding(*rest_s);
            }
            SegmentKind::Truth { move_segment } => {
                let snap = run.sim.snapshot();
                let p = snap.truth.position;
                let sigma = ctx.opts.truth_noise_cm;
                let measured = [
                    q(p.x * CM + sigma * gauss(tape), TAPE_DECIMALS),
                    q(p.y * CM + sigma * gauss(tape), TAPE_DECIMALS),
                ];
                let commanded = phase
                    .segments
                    .iter()
                    .position(|g| &g.id == move_segment)
                    .and_then(|j| predicted.get(j))
                    .map_or([0.0; 3], |pt| {
                        let z = if pt.airborne {
                            pt.z - ctx.limits.takeoff_height
                        } else {
                            0.0
                        };
                        [
                            q(pt.x * CM, TAPE_DECIMALS),
                            q(pt.y * CM, TAPE_DECIMALS),
                            q(z * CM, TAPE_DECIMALS),
                        ]
                    });
                let estimated = run.position.map(|e| {
                    [e.x, e.y, e.z].map(|v| q(session::f32_value(v) * CM, TRUTH_DECIMALS))
                });
                let move_id = segment_id(&phase.id, move_segment);
                run.event("truth", &move_id);
                let t = run.at(run.now());
                run.s.meta.truth.push(TruthRecord {
                    segment: move_id,
                    t,
                    commanded_cm: commanded,
                    estimated_cm: estimated,
                    measured_cm: Some(measured),
                    notes: format!("synth: true landing point plus {sigma} cm tape noise"),
                });
            }
            SegmentKind::Capture { .. } => {
                ok = false;
                notes = "a capture in a flight phase is not flown".into();
            }
        }
        let (t_seg0, t_seg1) = (run.at(start), run.at(run.now()));
        run.event("segment_end", &id);
        run.s.meta.segments.push(SegmentRecord {
            id,
            phase: phase.id.clone(),
            kind: kind_name(&seg.kind),
            params: params_of(&seg.kind),
            t_start: t_seg0,
            t_end: t_seg1,
            ok,
            notes,
        });
    }
    // the last replies still on their way
    run.sleep(POLL_TIMEOUT_S);
    run.event("phase_end", &phase.id);
    let t_end = run.at(run.now());
    let left = run.sim.snapshot().battery.charge;
    let (battery_start, battery_end) = run.battery;
    run.s.meta.phases.push(PhaseRecord {
        id: phase.id.clone(),
        t_start,
        t_end,
        battery_start,
        battery_end,
        ended: "done".into(),
        notes: String::new(),
    });
    (t_end, left)
}

/// a no-fly capture phase. returns the session time it ended
fn capture(ctx: &Ctx<'_>, phase: &Phase, s: &mut Session) -> f64 {
    let mut t = ctx.t0;
    s.events.push(EventRow {
        t,
        kind: "phase_start".into(),
        detail: phase.id.clone(),
    });
    let t_start = t;
    for (i, seg) in phase.segments.iter().enumerate() {
        let id = segment_id(&phase.id, &seg.id);
        let SegmentKind::Capture {
            capture,
            label,
            duration_s,
            params,
            ..
        } = &seg.kind
        else {
            continue;
        };
        s.events.push(EventRow {
            t,
            kind: "segment_start".into(),
            detail: id.clone(),
        });
        let window = Ctx {
            seed: ctx.seed ^ PHASE_STREAM.wrapping_mul(i as u64 + 1),
            t0: t,
            ..*ctx
        };
        let end = match capture {
            CaptureKind::Color | CaptureKind::Range => {
                sensor_window(&window, *capture, params, *duration_s, s)
            }
            CaptureKind::Controller => controller_window(&window, params, *duration_s, s),
        };
        s.meta.captures.push(CaptureRecord {
            kind: match capture {
                CaptureKind::Color => "color",
                CaptureKind::Range => "range",
                CaptureKind::Controller => "controller",
            }
            .into(),
            label: label.clone(),
            t_start: t,
            t_end: end,
            params: params.clone(),
        });
        s.events.push(EventRow {
            t: end,
            kind: "segment_end".into(),
            detail: id.clone(),
        });
        s.meta.segments.push(SegmentRecord {
            id,
            phase: phase.id.clone(),
            kind: "capture".into(),
            params: params_of(&seg.kind),
            t_start: t,
            t_end: end,
            ok: true,
            notes: String::new(),
        });
        t = end;
    }
    s.events.push(EventRow {
        t,
        kind: "phase_end".into(),
        detail: phase.id.clone(),
    });
    s.meta.phases.push(PhaseRecord {
        id: phase.id.clone(),
        t_start,
        t_end: t,
        battery_start: None,
        battery_end: None,
        ended: "done".into(),
        notes: String::new(),
    });
    t
}

static CARD_COLOR_POLL: [DataType; 1] = [DataType::CardColor];
static RANGE_POLL: [DataType; 1] = [DataType::Range];

/// colour and range windows: the landed drone (front range: on a stand,
/// facing a wall) polled for one kind
fn sensor_window(
    ctx: &Ctx<'_>,
    kind: CaptureKind,
    params: &BTreeMap<String, serde_json::Value>,
    duration: f64,
    s: &mut Session,
) -> f64 {
    let mut sim = new_sim(ctx, ctx.opts.start_battery);
    let text = |k: &str| params.get(k).and_then(|v| v.as_str()).unwrap_or("");
    let poll: &'static [DataType] = if kind == CaptureKind::Color {
        let class = text("class");
        sim.set_floor_color(floor_color_of(class));
        &CARD_COLOR_POLL
    } else {
        if text("sensor") == "front" {
            let mut world = World::default();
            let half = Vec3::new(STAND_HALF_WIDTH_M, STAND_HALF_WIDTH_M, STAND_HEIGHT_M / 2.0);
            world.add_solid(Solid::new(
                SolidShape::Cuboid { half },
                Vec3::new(0.0, 0.0, half.z),
                Quat::IDENTITY,
                SolidKind::Rigid,
            ));
            sim.set_world(world);
            sim.place(0.0, 0.0, 0.0);
            let d = params
                .get("distance_cm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0)
                / CM;
            if d > 0.0 {
                sim.add_wall_ahead(d);
            }
        }
        &RANGE_POLL
    };
    let mut run = Run::new(ctx, sim, poll, false, s);
    run.sleep(duration);
    run.poll = &[];
    run.sleep(POLL_TIMEOUT_S);
    run.at(run.now())
}

/// a button name from the routine (L1, Up, ...) as its Button bit
fn button_code(name: &str) -> u16 {
    match name.to_ascii_lowercase().as_str() {
        "l1" => button::FRONT_LEFT_TOP,
        "l2" => button::FRONT_LEFT_BOTTOM,
        "r1" => button::FRONT_RIGHT_TOP,
        "r2" => button::FRONT_RIGHT_BOTTOM,
        "h" => button::TOP_LEFT,
        "power" => button::TOP_RIGHT,
        "up" => button::MID_UP,
        "left" => button::MID_LEFT,
        "right" => button::MID_RIGHT,
        "down" => button::MID_DOWN,
        "s" => button::BOTTOM_LEFT,
        "p" => button::BOTTOM_RIGHT,
        _ => 0,
    }
}

/// a triangle wave over `repeats` cycles: 0, -1, 0, +1, 0
fn triangle(x: f64, repeats: usize) -> f64 {
    let p = (x * repeats as f64).fract();
    if p < 0.25 {
        -4.0 * p
    } else if p < 0.75 {
        -1.0 + 4.0 * (p - 0.25)
    } else {
        1.0 - 4.0 * (p - 0.75)
    }
}

/// controller windows: the joystick pushed at its interval (LINK mode,
/// no t_ask), button taps as Down, Press, Up
fn controller_window(
    ctx: &Ctx<'_>,
    params: &BTreeMap<String, serde_json::Value>,
    duration: f64,
    s: &mut Session,
) -> f64 {
    let c = &ctx.profile.controller;
    let text = |k: &str| params.get(k).and_then(|v| v.as_str()).unwrap_or("");
    let axis = text("axis").to_string();
    let travel = text("step") == "travel";
    let mut rows: Vec<(f64, Packet)> = Vec::new();
    let n = (duration / c.joystick_push_interval).floor() as usize;
    for k in 0..=n {
        let dt = k as f64 * c.joystick_push_interval;
        let v = if travel {
            (TRAVEL_OVERSHOOT * STICK_MAX * triangle(dt / duration, CAPTURE_REPEATS))
                .round()
                .clamp(-STICK_MAX, STICK_MAX) as i8
        } else {
            0
        };
        let centre = JoystickBlock {
            x: 0,
            y: 0,
            direction: JOYSTICK_CENTRE_DIRECTION,
            event: 0,
        };
        let mut j = Joystick {
            left: centre,
            right: centre,
        };
        match axis.as_str() {
            "left_x" => j.left.x = v,
            "left_y" => j.left.y = v,
            "right_x" => j.right.x = v,
            "right_y" => j.right.y = v,
            _ => {}
        }
        rows.push((dt, Packet::Joystick(j)));
    }
    if text("step") == "buttons" {
        let code = button_code(text("button"));
        let every = duration / CAPTURE_REPEATS as f64;
        for k in 0..CAPTURE_REPEATS {
            let at = (k as f64 + 0.5) * every;
            for (dt, ev) in [
                (0.0, cde_protocol::enums::ButtonEvent::Down),
                (
                    c.button_first_press,
                    cde_protocol::enums::ButtonEvent::Press,
                ),
                (c.button_tap, cde_protocol::enums::ButtonEvent::Up),
            ] {
                rows.push((
                    at + dt,
                    Packet::Button(pkt::Button {
                        button: code,
                        event: ev.raw(),
                    }),
                ));
            }
        }
    }
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (dt, p) in rows {
        push_row(s, &p, session::round_t(ctx.t0 + dt), f64::NAN);
    }
    session::round_t(ctx.t0 + duration)
}
