//! a minimal session generator for the fit tests: flies a few hand-written
//! phases in sim-core and writes them as a recorder would (commands as the
//! library's packets, telemetry polled one kind at a time with the measured
//! link timing). it is deliberately small; L's synth.rs is the real one and
//! the recovery test switches to it once it lands.

#![allow(dead_code)]

use calibration::replay::{POLLED, reply_row, telemetry_columns};
use calibration::session::{
    CommandRow, DroneInfo, EventRow, PhaseRecord, SegmentRecord, Session, SessionMeta, SimInfo,
    Source, Table, TruthRecord, Venue,
};
use cde_protocol::Packet;
use cde_protocol::packets::{Command as CmdPacket, ControlPosition, ControlQuad8, Request};
use sim_core::clock::DT;
use sim_core::rng::Rng;
use sim_core::{Environment, Profile, Realism, Sim};
use std::collections::BTreeMap;

const COMMAND_FLIGHT_EVENT: u8 = 0x07;
const COMMAND_SPEED: u8 = 0x04;
const EVENT_TAKEOFF: u8 = 0x11;
const EVENT_LANDING: u8 = 0x12;
/// the recorder's pacing (contract section 5)
const GAP: f64 = 0.006;
const CONTROL_PERIOD: f64 = 0.05;
const REPLY_TIMEOUT: f64 = 0.03;

#[derive(Clone, Copy, Debug)]
pub enum Axis {
    Roll,
    Pitch,
    Yaw,
    Throttle,
}

#[derive(Clone, Copy, Debug)]
pub enum Seg {
    Takeoff,
    Land,
    Hover(f64),
    Speed(u8),
    /// axis, amount, duration s, rest s
    Step(Axis, i8, f64, f64),
    /// x cm, y cm, speed m/s, rest s
    Move(f64, f64, f64, f64),
    /// yaw stick amount and duration, then rest (a stick turn, like turn_left)
    Turn(f64, i8, f64, f64),
}

pub struct Options {
    pub realism: Realism,
    pub seed: u64,
    pub venue: Venue,
    pub start_soc: f64,
    /// tape noise on measured landing points, m (1 sigma)
    pub truth_noise: f64,
}

impl Default for Options {
    fn default() -> Options {
        Options {
            realism: Realism::Ideal,
            seed: 7,
            venue: Venue::default(),
            start_soc: 0.95,
            truth_noise: 0.0,
        }
    }
}

struct Out {
    commands: Vec<CommandRow>,
    events: Vec<EventRow>,
}

fn cmd_row(t: f64, p: Packet) -> CommandRow {
    let dt = cde_protocol::ids::DataType::from_raw(p.data_type()).unwrap();
    CommandRow {
        t,
        data_type: dt.name().into(),
        to: "Drone".into(),
        payload: p.encode(),
        summary: p.name().into(),
    }
}

fn control(roll: i8, pitch: i8, yaw: i8, throttle: i8) -> Packet {
    Packet::ControlQuad8(ControlQuad8 {
        roll,
        pitch,
        yaw,
        throttle,
    })
}

fn command(command_type: u8, option: u8) -> Packet {
    Packet::Command(CmdPacket {
        command_type,
        option,
    })
}

/// the pc packets of one segment from t; returns the segment's end
fn segment_packets(seg: Seg, t0: f64, out: &mut Vec<(f64, Packet)>) -> f64 {
    let hold = |t: f64, dur: f64, p: &Packet, out: &mut Vec<(f64, Packet)>| {
        let n = (dur / CONTROL_PERIOD).round() as usize;
        for i in 0..n {
            out.push((t + i as f64 * CONTROL_PERIOD, p.clone()));
        }
        t + n as f64 * CONTROL_PERIOD
    };
    match seg {
        Seg::Takeoff => {
            out.push((t0, command(COMMAND_FLIGHT_EVENT, EVENT_TAKEOFF)));
            t0 + 5.0
        }
        Seg::Land => {
            out.push((t0, control(0, 0, 0, 0)));
            out.push((t0 + GAP, command(COMMAND_FLIGHT_EVENT, EVENT_LANDING)));
            t0 + 4.0
        }
        Seg::Hover(d) => hold(t0, d, &control(0, 0, 0, 0), out),
        Seg::Speed(level) => {
            out.push((t0, command(COMMAND_SPEED, level)));
            t0 + 0.1
        }
        Seg::Step(axis, amount, dur, rest) => {
            let p = match axis {
                Axis::Roll => control(amount, 0, 0, 0),
                Axis::Pitch => control(0, amount, 0, 0),
                Axis::Yaw => control(0, 0, amount, 0),
                Axis::Throttle => control(0, 0, 0, amount),
            };
            let t = hold(t0, dur, &p, out);
            for i in 0..3 {
                out.push((t + i as f64 * GAP, control(0, 0, 0, 0)));
            }
            hold(
                t + CONTROL_PERIOD,
                rest - CONTROL_PERIOD,
                &control(0, 0, 0, 0),
                out,
            )
        }
        Seg::Move(x, y, speed, rest) => {
            out.push((
                t0,
                Packet::ControlPosition(ControlPosition {
                    position_x: (x / 100.0) as f32,
                    position_y: (y / 100.0) as f32,
                    position_z: 0.0,
                    velocity: speed as f32,
                    heading: 0,
                    rotational_velocity: 0,
                }),
            ));
            let dist = (x * x + y * y).sqrt() / 100.0;
            hold(t0 + dist / speed + 1.0, rest, &control(0, 0, 0, 0), out)
        }
        Seg::Turn(_, yaw, dur, rest) => {
            let t = hold(t0, dur, &control(0, 0, yaw, 0), out);
            hold(t, rest, &control(0, 0, 0, 0), out)
        }
    }
}

fn kind_and_params(seg: Seg) -> (String, BTreeMap<String, serde_json::Value>) {
    use serde_json::json;
    let mut p = BTreeMap::new();
    let kind = match seg {
        Seg::Takeoff => "takeoff",
        Seg::Land => "land",
        Seg::Hover(d) => {
            p.insert("duration_s".into(), json!(d));
            "hover"
        }
        Seg::Speed(l) => {
            p.insert("level".into(), json!(l));
            "speed"
        }
        Seg::Step(axis, amount, dur, rest) => {
            let a = match axis {
                Axis::Roll => "roll",
                Axis::Pitch => "pitch",
                Axis::Yaw => "yaw",
                Axis::Throttle => "throttle",
            };
            p.insert("axis".into(), json!(a));
            p.insert("amount".into(), json!(amount));
            p.insert("duration_s".into(), json!(dur));
            p.insert("rest_s".into(), json!(rest));
            "step"
        }
        Seg::Move(x, y, speed, rest) => {
            let (dir, dist) = if x.abs() >= y.abs() {
                (if x >= 0.0 { "forward" } else { "backward" }, x.abs())
            } else {
                (if y >= 0.0 { "left" } else { "right" }, y.abs())
            };
            p.insert("direction".into(), json!(dir));
            p.insert("distance_cm".into(), json!(dist));
            p.insert("speed_m_s".into(), json!(speed));
            p.insert("rest_s".into(), json!(rest));
            "move"
        }
        Seg::Turn(deg, _, _, rest) => {
            p.insert("degrees".into(), json!(deg));
            p.insert("rest_s".into(), json!(rest));
            "turn"
        }
    };
    (kind.into(), p)
}

/// the first physics tick at or after a time (what the emulator does with a
/// packet that arrives between ticks)
fn tick_after(seconds: f64) -> u64 {
    (seconds / DT - 1e-6).ceil().max(0.0) as u64
}

/// the session a recorder would have written for these phases
pub fn generate(profile: &Profile, phases: &[(&str, Vec<(&str, Seg)>)], o: &Options) -> Session {
    let mut env = calibration::env::environment(&o.venue, o.realism).expect("venue");
    let mut rng = Rng::new(o.seed ^ 0x6e6f_6973_6521);
    let mut out = Out {
        commands: Vec::new(),
        events: Vec::new(),
    };
    let mut tables: BTreeMap<String, Table> = BTreeMap::new();
    for k in POLLED {
        tables.insert(
            k.to_string(),
            Table {
                columns: telemetry_columns(k).unwrap(),
                rows: Vec::new(),
            },
        );
    }
    let mut truth = Table {
        columns: [
            "t",
            "x",
            "y",
            "z",
            "vx",
            "vy",
            "vz",
            "roll",
            "pitch",
            "yaw",
            "battery_v",
            "soc",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect(),
        rows: Vec::new(),
    };
    let mut meta_phases = Vec::new();
    let mut meta_segments = Vec::new();
    let mut truths = Vec::new();
    let mut soc = o.start_soc;
    let mut speed_level: Option<u8> = None;
    let mut t_phase = 1.0;
    for (pi, (phase, segs)) in phases.iter().enumerate() {
        out.events.push(EventRow {
            t: t_phase,
            kind: "phase_start".into(),
            detail: phase.to_string(),
        });
        // pc packets of the phase
        let carried_level = speed_level;
        let mut packets: Vec<(f64, Packet)> = Vec::new();
        let mut t = t_phase + 0.5;
        let mut move_seg = None;
        for (id, seg) in segs {
            let sid = format!("{phase}.{id}");
            let start = t;
            out.events.push(EventRow {
                t: start,
                kind: "segment_start".into(),
                detail: sid.clone(),
            });
            t = segment_packets(*seg, t, &mut packets);
            out.events.push(EventRow {
                t,
                kind: "segment_end".into(),
                detail: sid.clone(),
            });
            if let Seg::Speed(l) = seg {
                speed_level = Some(*l);
            }
            if let Seg::Move(x, y, ..) = seg {
                move_seg = Some((sid.clone(), *x, *y));
            }
            let (kind, params) = kind_and_params(*seg);
            meta_segments.push(SegmentRecord {
                id: sid,
                phase: phase.to_string(),
                kind,
                params,
                t_start: start,
                t_end: t,
                ok: true,
                notes: String::new(),
            });
            t += 0.05;
        }
        let t_end = t + 0.5;
        packets.sort_by(|a, b| a.0.total_cmp(&b.0));
        // requests interleaved between the packets, one kind at a time
        let mut requests: Vec<(f64, &str, Option<f64>)> = Vec::new();
        let mut cursor = t_phase + 0.01;
        let mut k = 0usize;
        let mut pi_next = 0usize;
        let rt = profile.link.drone_round_trip;
        while cursor < t_end {
            // keep GAP from every pc packet
            while pi_next < packets.len() && packets[pi_next].0 < cursor - GAP {
                pi_next += 1;
            }
            if let Some((tp, _)) = packets.get(pi_next)
                && (*tp - cursor).abs() < GAP
            {
                cursor = tp + GAP;
                continue;
            }
            let kind = POLLED[k % POLLED.len()];
            k += 1;
            let reply = match o.realism {
                Realism::Ideal => Some(rt),
                Realism::Realistic => {
                    let jitter =
                        (rng.next_f64() * 2.0 - 1.0) * profile.link.drone_round_trip_jitter;
                    (rng.next_f64() >= profile.link.request_loss).then_some(rt + jitter)
                }
            };
            requests.push((cursor, kind, reply));
            cursor += match reply {
                Some(r) => r.max(GAP) + 0.0005,
                None => REPLY_TIMEOUT,
            };
        }
        for (tq, kind, _) in &requests {
            let dt = cde_protocol::ids::DataType::ALL
                .iter()
                .find(|d| d.name() == *kind)
                .unwrap();
            packets.push((
                *tq,
                Packet::Request(Request {
                    data_type: dt.raw(),
                }),
            ));
        }
        packets.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (tp, p) in &packets {
            out.commands.push(cmd_row(*tp, p.clone()));
        }
        // fly it. the charge is rounded to a whole % so the first State
        // reading says exactly where it starts (the replay starts there)
        env.battery_start_charge = (soc * 100.0).round() / 100.0;
        let mut sim = Sim::new(profile, env, o.seed.wrapping_add(pi as u64));
        if let Some(l) = carried_level {
            sim.apply(sim_core::Command::SetSpeedLevel(l));
        }
        let delay = rt * profile.link.command_delay_share;
        let mut cmds: Vec<(u64, sim_core::Command)> = packets
            .iter()
            .filter_map(|(tp, p)| {
                let c = device_emulator::device::flight_command(p)?.ok()?;
                Some((tick_after(tp + delay - t_phase), c))
            })
            .collect();
        cmds.sort_by_key(|c| c.0);
        let mut samples: Vec<(u64, f64, f64, &str)> = requests
            .iter()
            .filter_map(|(tq, kind, r)| {
                let r = (*r)?;
                Some((tick_after(tq + r / 2.0 - t_phase), *tq, tq + r, *kind))
            })
            .collect();
        samples.sort_by_key(|s| s.0);
        let end_tick = ((t_end - t_phase) / DT).round() as u64;
        let (mut ci, mut si) = (0, 0);
        let mut first_state = None;
        let mut last_state = None;
        for tick in 0..end_tick {
            while ci < cmds.len() && cmds[ci].0 <= tick {
                sim.apply(cmds[ci].1);
                ci += 1;
            }
            while si < samples.len() && samples[si].0 <= tick {
                let (_, tq, ta, kind) = samples[si];
                let snap = sim.snapshot();
                let mut row = vec![ta, tq];
                row.extend(reply_row(kind, &snap, profile).unwrap());
                if kind == "State" {
                    let b = *row.last().unwrap();
                    first_state.get_or_insert(b);
                    last_state = Some(b);
                }
                tables.get_mut(kind).unwrap().rows.push(row);
                si += 1;
            }
            if tick % 10 == 0 {
                let s = sim.snapshot();
                let b = s.truth;
                let (roll, pitch, yaw) = sim_core::frames::euler(b.attitude);
                truth.rows.push(vec![
                    t_phase + tick as f64 * DT,
                    b.position.x,
                    b.position.y,
                    b.position.z,
                    b.velocity.x,
                    b.velocity.y,
                    b.velocity.z,
                    roll.to_degrees(),
                    pitch.to_degrees(),
                    yaw.to_degrees(),
                    s.battery.voltage,
                    s.battery.charge,
                ]);
            }
            sim.step();
        }
        let end = sim.snapshot();
        soc = end.battery.charge;
        if let Some((sid, x, y)) = move_seg {
            let n = |rng: &mut Rng| {
                // box muller from the shared rng
                let u1 = rng.next_f64().max(1e-12);
                let u2 = rng.next_f64();
                (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
            };
            let p = end.truth.position;
            let est = end.telemetry_position();
            let mx = p.x + o.truth_noise * n(&mut rng);
            let my = p.y + o.truth_noise * n(&mut rng);
            truths.push(TruthRecord {
                segment: sid,
                t: t_end,
                commanded_cm: [x, y, 0.0],
                estimated_cm: Some([est.x * 100.0, est.y * 100.0, est.z * 100.0]),
                measured_cm: Some([mx * 100.0, my * 100.0]),
                notes: String::new(),
            });
        }
        out.events.push(EventRow {
            t: t_end,
            kind: "phase_end".into(),
            detail: phase.to_string(),
        });
        meta_phases.push(PhaseRecord {
            id: phase.to_string(),
            t_start: t_phase,
            t_end,
            battery_start: first_state,
            battery_end: last_state,
            ended: "done".into(),
            notes: String::new(),
        });
        t_phase = t_end + 2.0;
    }
    for t in tables.values_mut() {
        t.rows.sort_by(|a, b| a[0].total_cmp(&b[0]));
    }
    out.commands.sort_by(|a, b| a.t.total_cmp(&b.t));
    Session {
        meta: SessionMeta {
            format: 1,
            source: Source::Sim,
            created: "2026-12-15T12:00:00-06:00".into(),
            drone: DroneInfo {
                name: "gen".into(),
                ..DroneInfo::default()
            },
            venue: o.venue.clone(),
            software: BTreeMap::new(),
            sim: Some(SimInfo {
                profile: profile.meta.name.clone(),
                realism: match o.realism {
                    Realism::Ideal => "ideal".into(),
                    Realism::Realistic => "realistic".into(),
                },
                seed: o.seed,
            }),
            routine: None,
            phases: meta_phases,
            segments: meta_segments,
            truth: truths,
            captures: Vec::new(),
            notes: "tests/common generator".into(),
        },
        commands: out.commands,
        telemetry: tables,
        events: out.events,
        truth: Some(truth),
    }
}

/// the environment a generated session was flown in (for direct checks)
pub fn env_of(o: &Options) -> Environment {
    calibration::env::environment(&o.venue, o.realism).unwrap()
}

/// a short hover phase
pub fn hover_phase(name: &str, seconds: f64) -> (&str, Vec<(&'static str, Seg)>) {
    (
        name,
        vec![
            ("takeoff", Seg::Takeoff),
            ("hover", Seg::Hover(seconds)),
            ("land", Seg::Land),
        ],
    )
}
