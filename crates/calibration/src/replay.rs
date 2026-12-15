//! replaying a recorded session's commands through sim-core, with the
//! session's venue as the environment, and sampling what the drone would
//! have reported at the logged times.
//!
//! owner: fitting engine (M6 agent F).
//!
//! a replay flies one flight phase in a fresh `Sim`, landed at the origin
//! with the battery at the phase's first State %:
//!
//! ```text
//!   commands.csv ──flight_command──► Command at t + round trip x delay share
//!   (settings sent in earlier phases: speed level, control mode, headless,
//!    trim, applied before the first tick, since the real drone kept them)
//!   <kind>.csv rows ──► snapshot at t_ask + (t - t_ask) / 2 (when the drone
//!    built the reply) ──device_emulator::replies──► the same columns
//! ```
//!
//! the sim trace has one row per real row (same t, t_ask), so real and sim
//! line up sample for sample.

use crate::env::environment;
use crate::session::{self, Session, Table};
use cde_protocol::Packet;
use device_emulator::device::flight_command;
use device_emulator::replies;
use sim_core::clock::DT;
use sim_core::{Command, Environment, Profile, Realism, Sim, Snapshot};
use std::collections::BTreeMap;
use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};

/// the telemetry kinds the recorder polls (contract section 5) and a replay
/// can reproduce
pub const POLLED: [&str; 7] = [
    "State", "Position", "Attitude", "Motion", "Range", "Altitude", "RawFlow",
];

/// how often a replay looks at the cancel flag, ticks
pub const CANCEL_CHECK_TICKS: u64 = 500;

const PERCENT: f64 = 100.0;

/// the csv columns of a polled kind, `t, t_ask` first (contract section 4,
/// session::telemetry_columns)
pub fn telemetry_columns(kind: &str) -> Option<Vec<String>> {
    if !POLLED.contains(&kind) {
        return None;
    }
    session::telemetry_columns(kind)
}

/// what the drone would reply for `kind` in this snapshot, as the session
/// csv holds it (session::row: wire order, f32 as their shortest decimal;
/// no t, t_ask). None for kinds a replay can't produce
pub fn reply_row(kind: &str, snap: &Snapshot, profile: &Profile) -> Option<Vec<f64>> {
    let sensors = &profile.sensors;
    let p = match kind {
        "State" => Packet::State(replies::state(snap)),
        "Position" => Packet::Position(replies::position(snap)),
        "Attitude" => Packet::Attitude(replies::attitude(snap)),
        "Motion" => Packet::Motion(replies::motion(snap)),
        "Range" => Packet::Range(replies::range(snap, sensors)),
        "Altitude" => Packet::Altitude(replies::altitude(snap, sensors)),
        "RawFlow" => Packet::RawFlow(replies::raw_flow(snap)),
        _ => return None,
    };
    session::row(&p).map(|(_, values)| values)
}

/// why a replay failed
#[derive(Clone, Debug, PartialEq)]
pub enum ReplayError {
    /// the session can't be replayed (no such phase, unknown floor, ...)
    Bad(String),
    Cancelled,
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ReplayError::Bad(m) => write!(f, "{m}"),
            ReplayError::Cancelled => write!(f, "cancelled"),
        }
    }
}

/// one telemetry sample to take: the real row it mirrors
#[derive(Clone, Debug, PartialEq)]
pub struct Sample {
    /// s after the phase start when the drone built the reply
    pub at: f64,
    pub kind: usize,
    /// row index in `PhasePlan::real[kind]`
    pub row: usize,
}

/// everything about one phase that doesn't depend on the profile being
/// fitted: built once per fit
#[derive(Clone, Debug)]
pub struct PhasePlan {
    pub session: String,
    pub phase: String,
    /// session time of the phase start (sim time 0) and end
    pub t0: f64,
    pub t_end: f64,
    /// the venue, realism set per replay
    pub env: Environment,
    /// state of charge at the start, from the first State %
    pub start_soc: f64,
    /// settings the drone kept from earlier phases, applied before tick 0
    pub sticky: Vec<Command>,
    /// (s after t0 when the firmware gets it, command)
    pub commands: Vec<(f64, Command)>,
    /// telemetry kinds in `real`
    pub kinds: Vec<String>,
    /// the real telemetry rows inside the phase, per kind
    pub real: Vec<Table>,
    /// samples in time order
    pub samples: Vec<Sample>,
    /// packets lost to the close packet rule, commands the firmware model
    /// doesn't take, ...
    pub warnings: Vec<String>,
}

impl PhasePlan {
    /// the plan of `phase` in `session`; `profile` gives the link timing
    pub fn new(session: &Session, phase: &str, profile: &Profile) -> Result<PhasePlan, String> {
        let rec = session
            .phase(phase)
            .ok_or_else(|| format!("no phase '{phase}' in session {}", session.name()))?;
        let (t0, t_end) = (rec.t_start, rec.t_end);
        let env = environment(&session.meta.venue, Realism::Ideal)?;
        let link = &profile.link;
        let delay = link.drone_round_trip * link.command_delay_share;
        let mut warnings = Vec::new();
        let (sticky, commands, lost) = schedule(
            session,
            t0,
            t_end,
            delay,
            link.min_packet_gap,
            &mut warnings,
        );
        if lost > 0 {
            warnings.push(format!(
                "{phase}: {lost} packet(s) sent closer than {} ms after the last were lost (close packet rule)",
                link.min_packet_gap * 1000.0
            ));
        }
        let mut kinds = Vec::new();
        let mut real = Vec::new();
        for kind in POLLED {
            let Some(table) = session.table(kind) else {
                continue;
            };
            let cols = telemetry_columns(kind).unwrap_or_default();
            if table.columns != cols {
                warnings.push(format!(
                    "{kind}: columns {:?} are not the recorder's {cols:?}, not replayed",
                    table.columns
                ));
                continue;
            }
            let rows: Vec<Vec<f64>> = table
                .rows
                .iter()
                .filter(|r| r[0] >= t0 && r[0] <= t_end)
                .cloned()
                .collect();
            kinds.push(kind.to_string());
            real.push(Table {
                columns: table.columns.clone(),
                rows,
            });
        }
        let half_trip = link.drone_round_trip / 2.0;
        let mut samples = Vec::new();
        for (k, table) in real.iter().enumerate() {
            for (row, r) in table.rows.iter().enumerate() {
                let (t, t_ask) = (r[0], r[1]);
                let built = if t_ask.is_finite() && t_ask <= t {
                    t_ask + (t - t_ask) / 2.0
                } else {
                    t - half_trip
                };
                samples.push(Sample {
                    at: built - t0,
                    kind: k,
                    row,
                });
            }
        }
        samples.sort_by(|a, b| a.at.total_cmp(&b.at));
        let first_state = kinds
            .iter()
            .position(|k| k == "State")
            .and_then(|k| {
                let b = real[k].columns.iter().position(|c| c == "battery")?;
                real[k].rows.first().map(|r| r[b])
            })
            .filter(|b| b.is_finite());
        let start_soc = match first_state.or(rec.battery_start) {
            Some(b) => (b / PERCENT).clamp(0.0, 1.0),
            None => {
                warnings.push(format!(
                    "{phase}: no State battery reading, the replay starts on a full battery"
                ));
                1.0
            }
        };
        Ok(PhasePlan {
            session: session.name(),
            phase: phase.to_string(),
            t0,
            t_end,
            env,
            start_soc,
            sticky,
            commands,
            kinds,
            real,
            samples,
            warnings,
        })
    }

    /// the real tables by kind name, like Session::telemetry
    pub fn real_by_kind(&self) -> BTreeMap<String, Table> {
        self.kinds
            .iter()
            .cloned()
            .zip(self.real.iter().cloned())
            .collect()
    }
}

/// how to replay
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayOptions {
    pub realism: Realism,
    pub seed: u64,
    /// session time to stop at (None = the phase end)
    pub until: Option<f64>,
}

/// what a replay produced
#[derive(Clone, Debug)]
pub struct Trace {
    /// one table per plan kind, rows only for samples before the end
    pub tables: Vec<Table>,
    /// the drone at the end of the replay
    pub end: Snapshot,
}

impl Trace {
    /// the tables by kind name, like Session::telemetry
    pub fn by_kind(&self, plan: &PhasePlan) -> BTreeMap<String, Table> {
        plan.kinds
            .iter()
            .cloned()
            .zip(self.tables.iter().cloned())
            .collect()
    }
}

/// replays one phase with `profile`
pub fn replay(
    profile: &Profile,
    plan: &PhasePlan,
    opts: &ReplayOptions,
    cancel: &AtomicBool,
) -> Result<Trace, ReplayError> {
    let mut env = plan.env;
    env.realism = opts.realism;
    env.battery_start_charge = plan.start_soc;
    let mut sim = Sim::new(profile, env, opts.seed);
    for c in &plan.sticky {
        sim.apply(*c);
    }
    let end = opts.until.map_or(plan.t_end, |u| u.min(plan.t_end));
    let end_tick = ticks_of(end - plan.t0);
    let mut tables: Vec<Table> = plan
        .real
        .iter()
        .map(|t| Table {
            columns: t.columns.clone(),
            rows: Vec::new(),
        })
        .collect();
    let (mut ci, mut si) = (0, 0);
    for tick in 0..end_tick {
        if tick % CANCEL_CHECK_TICKS == 0 && cancel.load(Ordering::Relaxed) {
            return Err(ReplayError::Cancelled);
        }
        while let Some((at, cmd)) = plan.commands.get(ci) {
            if ticks_of(*at) > tick {
                break;
            }
            sim.apply(*cmd);
            ci += 1;
        }
        let mut snap: Option<Snapshot> = None;
        while let Some(s) = plan.samples.get(si) {
            if ticks_of(s.at) > tick {
                break;
            }
            let snap = snap.get_or_insert_with(|| sim.snapshot());
            let real = &plan.real[s.kind].rows[s.row];
            let mut row = Vec::with_capacity(real.len());
            row.push(real[0]);
            row.push(real[1]);
            match reply_row(&plan.kinds[s.kind], snap, profile) {
                Some(values) => row.extend(values),
                None => row.resize(real.len(), f64::NAN),
            }
            tables[s.kind].rows.push(row);
            si += 1;
        }
        sim.step();
    }
    if cancel.load(Ordering::Relaxed) {
        return Err(ReplayError::Cancelled);
    }
    for t in &mut tables {
        t.rows.sort_by(|a, b| a[0].total_cmp(&b[0]));
    }
    Ok(Trace {
        tables,
        end: sim.snapshot(),
    })
}

/// the first whole tick at or after a time after the phase start: a command
/// takes effect, and a reply is built, on the first physics tick after it
/// arrives (as in the device emulator and synth). times before the start
/// land on tick 0. the small slack keeps a time that is a whole tick
/// (up to float error) on that tick
fn ticks_of(seconds: f64) -> u64 {
    const SLACK: f64 = 1e-6;
    (seconds / DT - SLACK).ceil().max(0.0) as u64
}

/// which setting a sticky command keeps (the latest of each wins)
fn sticky_slot(c: &Command) -> Option<usize> {
    match c {
        Command::SetControlMode(_) => Some(0),
        Command::SetHeadless(_) => Some(1),
        Command::SetSpeedLevel(_) => Some(2),
        Command::SetTrim(_) | Command::ClearTrim => Some(3),
        _ => None,
    }
}

/// the firmware commands of the phase (s after t0 when they arrive), the
/// settings kept from before it, and how many drone packets the close
/// packet rule lost inside the phase
fn schedule(
    session: &Session,
    t0: f64,
    t_end: f64,
    delay: f64,
    min_gap: f64,
    warnings: &mut Vec<String>,
) -> (Vec<Command>, Vec<(f64, Command)>, usize) {
    let mut sticky: [Option<Command>; 4] = [None; 4];
    let mut commands = Vec::new();
    let mut lost = 0;
    let mut last: Option<f64> = None;
    for row in &session.commands {
        if row.t > t_end {
            break;
        }
        if row.to != "Drone" {
            continue;
        }
        let inside = row.t >= t0;
        if last.is_some_and(|l| row.t - l < min_gap) {
            lost += usize::from(inside);
            continue;
        }
        last = Some(row.t);
        if row.data_type == "Request" {
            continue;
        }
        let packet = match row.packet() {
            Ok(p) => p,
            Err(e) => {
                if inside {
                    warnings.push(format!("{} at {:.3} s skipped: {e}", row.data_type, row.t));
                }
                continue;
            }
        };
        let cmd = match flight_command(&packet) {
            None => continue,
            Some(Err(e)) => {
                if inside {
                    warnings.push(format!("{} at {:.3} s skipped: {e}", row.data_type, row.t));
                }
                continue;
            }
            Some(Ok(c)) => c,
        };
        if inside {
            commands.push((row.t + delay - t0, cmd));
        } else if let Some(slot) = sticky_slot(&cmd) {
            sticky[slot] = Some(cmd);
        }
    }
    (sticky.into_iter().flatten().collect(), commands, lost)
}
