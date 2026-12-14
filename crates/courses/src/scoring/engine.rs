//! the scoring engine: fed one `Snapshot` per drone per physics tick plus
//! the game piece counts, it detects what the rules name and keeps the
//! tally, the event log and the score timeline.
//!
//! ```text
//! snapshot -> gate planes (swept centre crossing, then the bounding radius
//!             past the plane = "no part of the drone remains")
//!          -> volumes (in by a side with all of the drone, out by another)
//!          -> rest / touchdown (Ready, a foot down, still)
//!          => occurrences (each with the events it matches)
//!          -> tasks: event counts, sequences (strict ones void on deviation),
//!             the solo flight path (phases, missed steps, repeat)
//!          -> holds, turns, distance scores, takeoff, notices
//! end of match -> the final landing of each drone
//! ```
//!
//! deterministic (no maps iterated in hash order, no rng) and cheap per tick:
//! everything is indexed at setup, per tick work is a few dot products per
//! trigger and nothing allocates unless something happened

use super::geometry::{
    GatePlane, TurnedBox, area_center, area_contains, classify, horizontal_distance, is_side,
};
use super::rules::{
    Detector, Direction, LandingContact, ManualEffect, Measure, MeasureAt, PieceCount, Region,
    Rules, Strictness, TaskKind,
};
use super::{ScoreBreakdown, Tally};
use crate::course::LoadedCourse;
use crate::triggers::{Aperture, Area, Trigger, TriggerKind};
use serde::{Deserialize, Serialize};
use sim_core::math::wrap_angle;
use sim_core::{FlightState, PieceCounts, Snapshot, Support, Vec3, frames};

/// how far back a touch of a gate counts as touching it while passing, s
/// (assumed: the front of the drone meets a ring before its centre crosses)
const TOUCH_LOOKBACK: f64 = 0.25;
/// a centre jump longer than this in one tick is a teleport (reset, place)
const TELEPORT: f64 = 0.5;
/// two crash notices at least this far apart, s
const CRASH_GAP: f64 = 1.0;
/// manual 1.5.1: flight zones have an approximately 10' height limit
const FLIGHT_ZONE_TOP_FT: f64 = 10.0;

/// what the match is doing, for the scorer
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// setup and the start countdown: nothing scores, lifting off is a foul
    Pre,
    Running,
    /// the timer reached 0: detections are logged but never count
    After,
}

/// the flight zone: a box turned about z plus a height limit, world, m
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub center: [f64; 2],
    pub half: [f64; 2],
    pub yaw: f64,
    pub top: f64,
}

impl Bounds {
    pub fn contains(&self, p: Vec3) -> bool {
        let (dx, dy) = (p.x - self.center[0], p.y - self.center[1]);
        let (c, s) = (self.yaw.cos(), self.yaw.sin());
        let (lx, ly) = (dx * c + dy * s, -dx * s + dy * c);
        lx.abs() <= self.half[0] && ly.abs() <= self.half[1] && p.z <= self.top
    }
}

/// what the scorer needs to know about the course and the drones
#[derive(Clone, Debug, PartialEq)]
pub struct ScorerSetup {
    pub drones: usize,
    pub triggers: Vec<Trigger>,
    /// course element ids in course order (index = sim_core::ElementId)
    pub elements: Vec<String>,
    /// their types ("arch_gate", "goal", ...), same order
    pub element_types: Vec<String>,
    /// None = no out of bounds notices
    pub bounds: Option<Bounds>,
    /// the drone's bounding radius, m (`bounding_radius`)
    pub radius: f64,
}

/// half the diagonal of the profile's body box, m: a drone whose centre is
/// this far past a plane has no part left in it
pub fn bounding_radius(profile: &sim_core::Profile) -> f64 {
    profile.airframe.size.norm() / 2.0
}

impl ScorerSetup {
    /// from a loaded course: element ids and types, the flight zone (the
    /// perimeter, or the elements' extent plus `margin` m, up to the flight
    /// zone height or 10 ft)
    pub fn from_course(
        course: &LoadedCourse,
        triggers: Vec<Trigger>,
        drones: usize,
        radius: f64,
        margin: f64,
    ) -> ScorerSetup {
        let c = &course.course;
        let u = c.meta.units;
        let top = c
            .field
            .flight_zone_height
            .map_or(FLIGHT_ZONE_TOP_FT * 0.3048, |h| u.length_si(h));
        let bounds = if let Some(p) = &c.field.perimeter {
            Some(Bounds {
                center: [u.length_si(p.center[0]), u.length_si(p.center[1])],
                half: [u.length_si(p.size[0]) / 2.0, u.length_si(p.size[1]) / 2.0],
                yaw: u.angle_si(p.yaw),
                top,
            })
        } else if c.elements.is_empty() && c.start.is_empty() {
            None
        } else {
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            // the elements and the start spots
            let spots = c.elements.iter().map(|e| (e.pose.x, e.pose.y));
            for (x, y) in spots.chain(c.start.iter().map(|s| (s.pose.x, s.pose.y))) {
                let (x, y) = (u.length_si(x), u.length_si(y));
                lo = [lo[0].min(x), lo[1].min(y)];
                hi = [hi[0].max(x), hi[1].max(y)];
            }
            Some(Bounds {
                center: [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0],
                half: [
                    (hi[0] - lo[0]) / 2.0 + margin,
                    (hi[1] - lo[1]) / 2.0 + margin,
                ],
                yaw: 0.0,
                top,
            })
        };
        ScorerSetup {
            drones,
            triggers,
            elements: c.elements.iter().map(|e| e.id.clone()).collect(),
            element_types: c.elements.iter().map(|e| e.kind.clone()).collect(),
            bounds,
            radius,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKind {
    /// a task was done (points may be 0 when a cap was reached)
    Score,
    /// a step of a sequence or phase
    Step,
    /// a phase spoiled by a missed or skipped step (3.3.3)
    Missed,
    /// an attempt at a strict sequence ended by a deviation
    Voided,
    /// the final landing
    Landing,
    /// a game piece count changed
    Pieces,
    /// net contact, out of bounds, crash, reset
    Notice,
    /// against the rules (lifting off before the start, flying on after 0)
    Foul,
    /// a referee's manual entry
    Manual,
    /// match start and end
    Match,
    /// detected after the timer reached 0: never counts (3.1.1.2)
    After,
}

/// one line of the event log
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScoreEvent {
    /// match time, s since the timer started (negative in the countdown)
    pub t: f64,
    /// 1-based drone, 0 = the whole match
    pub drone: u32,
    pub kind: EventKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub task: Option<String>,
    /// the element where it happened (for a highlight)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub element: Option<String>,
    pub label: String,
    pub points: i64,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub note: String,
}

/// the total after each change
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TimelinePoint {
    pub t: f64,
    pub total: i64,
}

/// a referee's call: one of the rules' `manual` buttons
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ManualEntry {
    /// a `manual` rule id
    pub id: String,
    /// 1-based; required for grounded and set_outcome
    pub drone: Option<u32>,
    /// adjust_task: the task; set_outcome: the landing task (default: the
    /// first landing task)
    pub task: Option<String>,
    /// adjust_task: added to the count (may be negative)
    pub value: Option<i64>,
    /// set_outcome: the outcome id
    pub outcome: Option<String>,
    pub note: Option<String>,
}

/// how far a task is, for the HUD checklist
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Progress {
    /// 1-based, 0 = match wide
    pub drone: u32,
    pub task: String,
    pub label: String,
    /// steps of a sequence or phase (labels), empty for other tasks
    pub steps: Vec<String>,
    /// steps done in the current attempt
    pub done: usize,
    /// the phase the drone is on (flight path), or an attempt in progress
    pub active: bool,
    /// a step was missed: this attempt scores nothing (3.3.3)
    pub spoiled: bool,
    /// times done so far (all drones for match wide rows)
    pub count: u32,
    pub max: Option<u32>,
    pub points: i64,
}

// ------------------------------------------------------------ compiled rules

#[derive(Clone, Debug)]
struct Gate {
    plane: GatePlane,
    element: Option<usize>,
    element_id: String,
}

#[derive(Clone, Debug)]
struct Vol {
    b: TurnedBox,
    element_id: String,
}

#[derive(Clone, Debug)]
struct AreaT {
    area: Area,
    z: f64,
    element: Option<usize>,
    element_id: String,
}

#[derive(Clone, Debug)]
struct Zone {
    b: TurnedBox,
    element_id: String,
}

#[derive(Clone, Debug)]
enum Det {
    Gate {
        g: usize,
        dir: Direction,
        region: Region,
    },
    Volume {
        v: usize,
    },
    Through {
        t: usize,
    },
    Touchdown {
        a: usize,
    },
    /// a trigger the course doesn't offer: never fires
    Missing,
}

#[derive(Clone, Debug)]
struct Ev {
    label: String,
    det: Det,
    element: Option<String>,
    /// some Event task counts it (a "scoring task" for 4.2.2)
    scoring: bool,
}

#[derive(Clone, Debug)]
struct Through {
    enter: usize,
    exit: usize,
}

#[derive(Clone, Debug)]
struct LOpt {
    id: String,
    points: i64,
    areas: Vec<usize>,
    contact: LandingContact,
    alone: bool,
    max_per_area: Option<u32>,
}

#[derive(Clone, Debug)]
enum Target {
    Area(usize),
    Zone(usize),
    Missing,
}

#[derive(Clone, Debug)]
enum Tk {
    Takeoff,
    Event(usize),
    Sequence {
        steps: Vec<usize>,
        strict: Strictness,
        final_seconds: Option<f64>,
        speed_level: Option<u8>,
        gates: Vec<usize>,
        elements: Vec<usize>,
    },
    Phase {
        steps: Vec<usize>,
    },
    Landing {
        options: Vec<LOpt>,
        none: String,
    },
    Pieces(Pk),
    MinOf,
    Hold {
        zone: Option<usize>,
        seconds: f64,
        heading: Option<(f64, f64)>,
        per_second: bool,
    },
    Turn {
        zone: Option<usize>,
        angle: f64,
    },
    Distance {
        targets: Vec<Target>,
        measure: Measure,
        at: MeasureAt,
        max_points: f64,
        zero_at: f64,
        avoid: Vec<usize>,
    },
    Manual,
}

#[derive(Clone, Copy, Debug)]
enum Pk {
    Goal(Option<usize>),
    Zone,
    BeanBags,
}

#[derive(Clone, Debug)]
struct Tsk {
    id: String,
    label: String,
    points: i64,
    max: Option<u32>,
    max_per_drone: Option<u32>,
    after: Option<usize>,
    kind: Tk,
}

// ------------------------------------------------------------ per drone

#[derive(Clone, Copy, Debug)]
struct Pending {
    sign: f64,
    region: Region,
    t0: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct VolTrack {
    inside: bool,
    entry: u8,
    full: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct PathTrack {
    phase: usize,
    step: usize,
    spoiled: bool,
    /// waiting for the repeat steps; index into them
    restart: Option<usize>,
    /// done with the path for good (no repeat)
    finished: bool,
}

/// something detected this tick
#[derive(Clone, Debug, Default)]
struct Occ {
    /// event indices it matches
    events: Vec<usize>,
    gate: Option<usize>,
    touched: bool,
    element: Option<String>,
}

#[derive(Clone, Debug)]
struct DroneState {
    have_prev: bool,
    prev: Vec3,
    pending: Vec<Option<Pending>>,
    /// per gate: the side the drone was last wholly on (+1 / -1, 0 unknown)
    armed: Vec<i8>,
    vols: Vec<VolTrack>,
    through_in: Vec<bool>,
    seq: Vec<usize>,
    path: PathTrack,
    hold_cur: Vec<f64>,
    hold_best: Vec<f64>,
    hold_done: Vec<bool>,
    turn_acc: Vec<f64>,
    last_yaw: f64,
    dist_done: Vec<Vec<bool>>,
    counts: Vec<u32>,
    grounded_by_ref: bool,
    on_ground: bool,
    took_off: bool,
    slow_for: f64,
    rested: bool,
    landed: bool,
    landed_at: f64,
    last_touch: Vec<f64>,
    out: bool,
    net: bool,
    upside: bool,
    last_crash: f64,
    prestart_foul: bool,
    after_foul: bool,
    outcome_override: Vec<Option<String>>,
    occ: Vec<Occ>,
}

/// the scoring engine for one match
#[derive(Clone, Debug)]
pub struct Scorer {
    rules: Rules,
    radius: f64,
    length: f64,
    elements: Vec<String>,
    gates: Vec<Gate>,
    gate_events: Vec<Vec<usize>>,
    vols: Vec<Vol>,
    vol_events: Vec<Vec<usize>>,
    areas: Vec<AreaT>,
    zones: Vec<Zone>,
    throughs: Vec<Through>,
    through_events: Vec<usize>,
    touchdown_events: Vec<usize>,
    events_c: Vec<Ev>,
    tasks: Vec<Tsk>,
    /// tasks counting each event
    event_tasks: Vec<Vec<usize>>,
    sequences: Vec<usize>,
    path_phases: Vec<usize>,
    path_repeat: Vec<usize>,
    bounds: Option<Bounds>,
    crash_speed: f64,
    rest_speed: f64,
    rest_time: f64,
    tol: f64,
    drones: Vec<DroneState>,
    tally: Tally,
    breakdown: ScoreBreakdown,
    log: Vec<ScoreEvent>,
    timeline: Vec<TimelinePoint>,
    dirty: bool,
    finished: bool,
    revision: u64,
    missing: Vec<String>,
    pieces: PieceCounts,
}

/// the course's triggers sorted by kind, each with its id
type TriggerLists = (
    Vec<(String, Gate)>,
    Vec<(String, Vol)>,
    Vec<(String, AreaT)>,
    Vec<(String, Zone)>,
);

fn compile_trigger_lists(setup: &ScorerSetup) -> TriggerLists {
    let elem = |id: &str| setup.elements.iter().position(|e| e == id);
    let (mut g, mut v, mut a, mut z) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for t in &setup.triggers {
        match &t.kind {
            TriggerKind::Gate {
                center,
                normal,
                up,
                aperture,
            } => g.push((
                t.id.clone(),
                Gate {
                    plane: GatePlane::new(*center, *normal, *up, *aperture),
                    element: elem(&t.element),
                    element_id: t.element.clone(),
                },
            )),
            TriggerKind::Volume { center, half, yaw } => v.push((
                t.id.clone(),
                Vol {
                    b: TurnedBox::new(*center, *half, *yaw),
                    element_id: t.element.clone(),
                },
            )),
            TriggerKind::Landing { area, z: h, .. } => a.push((
                t.id.clone(),
                AreaT {
                    area: *area,
                    z: *h,
                    element: elem(&t.element),
                    element_id: t.element.clone(),
                },
            )),
            TriggerKind::Zone { center, half, yaw } => z.push((
                t.id.clone(),
                Zone {
                    b: TurnedBox::new(*center, *half, *yaw),
                    element_id: t.element.clone(),
                },
            )),
        }
    }
    (g, v, a, z)
}

impl Scorer {
    /// compile the rules against the course's triggers. triggers the rules
    /// name but the course doesn't offer make their detections inert; they
    /// are listed by `missing_triggers`
    pub fn new(rules: &Rules, setup: ScorerSetup) -> Scorer {
        let (glist, vlist, alist, zlist) = compile_trigger_lists(&setup);
        let mut missing = Vec::new();
        let mut gates: Vec<Gate> = Vec::new();
        let mut gate_ids: Vec<String> = Vec::new();
        let mut gate_slot = |id: &str, missing: &mut Vec<String>| -> Option<usize> {
            if let Some(i) = gate_ids.iter().position(|g| g == id) {
                return Some(i);
            }
            match glist.iter().find(|(gid, _)| gid == id) {
                Some((gid, g)) => {
                    gate_ids.push(gid.clone());
                    gates.push(g.clone());
                    Some(gates.len() - 1)
                }
                None => {
                    missing.push(id.to_string());
                    None
                }
            }
        };
        let mut vols: Vec<Vol> = Vec::new();
        let mut vol_ids: Vec<String> = Vec::new();
        let mut throughs: Vec<Through> = Vec::new();
        let mut events_c = Vec::with_capacity(rules.events.len());
        for e in &rules.events {
            let (det, element) = match &e.detect {
                Detector::Gate {
                    trigger,
                    direction,
                    region,
                } => match gate_slot(trigger, &mut missing) {
                    Some(g) => (
                        Det::Gate {
                            g,
                            dir: *direction,
                            region: *region,
                        },
                        None,
                    ),
                    None => (Det::Missing, None),
                },
                Detector::Volume { trigger } => {
                    let slot = vol_ids.iter().position(|v| v == trigger).or_else(|| {
                        vlist.iter().find(|(id, _)| id == trigger).map(|(id, v)| {
                            vol_ids.push(id.clone());
                            vols.push(v.clone());
                            vols.len() - 1
                        })
                    });
                    match slot {
                        Some(v) => (Det::Volume { v }, Some(vols[v].element_id.clone())),
                        None => {
                            missing.push(trigger.clone());
                            (Det::Missing, None)
                        }
                    }
                }
                Detector::Through { enter, exit } => {
                    let en = gate_slot(enter, &mut missing);
                    let ex = gate_slot(exit, &mut missing);
                    match (en, ex) {
                        (Some(enter), Some(exit)) => {
                            throughs.push(Through { enter, exit });
                            (
                                Det::Through {
                                    t: throughs.len() - 1,
                                },
                                None,
                            )
                        }
                        _ => (Det::Missing, None),
                    }
                }
                Detector::Touchdown { trigger } => {
                    match alist.iter().position(|(id, _)| id == trigger) {
                        Some(a) => (Det::Touchdown { a }, Some(alist[a].1.element_id.clone())),
                        None => {
                            missing.push(trigger.clone());
                            (Det::Missing, None)
                        }
                    }
                }
            };
            events_c.push(Ev {
                label: e.label.clone(),
                det,
                element,
                scoring: false,
            });
        }
        // gate events know their element only once the slots exist
        for ev in &mut events_c {
            if let Det::Gate { g, .. } = ev.det {
                ev.element = Some(gates[g].element_id.clone());
            }
            if let Det::Through { t } = ev.det {
                ev.element = Some(gates[throughs[t].exit].element_id.clone());
            }
        }
        let areas: Vec<AreaT> = alist.iter().map(|(_, a)| a.clone()).collect();
        let zones: Vec<Zone> = zlist.iter().map(|(_, z)| z.clone()).collect();
        let area_slot = |id: &str, missing: &mut Vec<String>| {
            let s = alist.iter().position(|(a, _)| a == id);
            if s.is_none() {
                missing.push(id.to_string());
            }
            s
        };
        let zone_slot = |id: &str, missing: &mut Vec<String>| {
            let s = zlist.iter().position(|(a, _)| a == id);
            if s.is_none() {
                missing.push(id.to_string());
            }
            s
        };
        let ev_idx = |id: &str| rules.events.iter().position(|e| e.id == id);
        let elem_idx = |id: &str| setup.elements.iter().position(|e| e == id);
        let goal_index = |id: &str| {
            let mut n = 0;
            for (i, e) in setup.elements.iter().enumerate() {
                let is_goal = setup.element_types.get(i).is_some_and(|t| t == "goal");
                if e == id {
                    return is_goal.then_some(n);
                }
                if is_goal {
                    n += 1;
                }
            }
            None
        };
        let mut tasks = Vec::with_capacity(rules.tasks.len());
        for t in &rules.tasks {
            let kind = match &t.kind {
                TaskKind::Takeoff => Tk::Takeoff,
                TaskKind::Event(e) => ev_idx(e).map_or(Tk::Manual, Tk::Event),
                TaskKind::Sequence(s) => {
                    let steps: Vec<usize> = s.steps.iter().filter_map(|e| ev_idx(e)).collect();
                    let mut gs = Vec::new();
                    let mut elements = Vec::new();
                    for &st in &steps {
                        let gl: Vec<usize> = match &events_c[st].det {
                            Det::Gate { g, .. } => vec![*g],
                            Det::Through { t } => vec![throughs[*t].enter, throughs[*t].exit],
                            _ => vec![],
                        };
                        for g in gl {
                            if !gs.contains(&g) {
                                gs.push(g);
                            }
                            if let Some(e) = gates[g].element
                                && !elements.contains(&e)
                            {
                                elements.push(e);
                            }
                        }
                    }
                    Tk::Sequence {
                        steps,
                        strict: s.strict.clone(),
                        final_seconds: s.final_seconds,
                        speed_level: s.speed_level,
                        gates: gs,
                        elements,
                    }
                }
                TaskKind::Phase(p) => Tk::Phase {
                    steps: p.steps.iter().filter_map(|e| ev_idx(e)).collect(),
                },
                TaskKind::Landing(l) => Tk::Landing {
                    options: l
                        .options
                        .iter()
                        .map(|o| LOpt {
                            id: o.id.clone(),
                            points: o.points,
                            areas: o
                                .areas
                                .iter()
                                .filter_map(|a| area_slot(a, &mut missing))
                                .collect(),
                            contact: o.contact,
                            alone: o.alone,
                            max_per_area: o.max_per_area,
                        })
                        .collect(),
                    none: l.none.clone(),
                },
                TaskKind::Pieces(pc) => Tk::Pieces(match pc {
                    PieceCount::Goal(g) => Pk::Goal(goal_index(g)),
                    PieceCount::ScoringZone => Pk::Zone,
                    PieceCount::BeanBagsCleared => Pk::BeanBags,
                }),
                TaskKind::MinOf(_) => Tk::MinOf,
                TaskKind::Hold(h) => Tk::Hold {
                    zone: zone_slot(&h.zone, &mut missing),
                    seconds: h.seconds,
                    heading: h
                        .heading
                        .as_ref()
                        .map(|hd| (hd.yaw.to_radians(), hd.tolerance.to_radians())),
                    per_second: h.per_second,
                },
                TaskKind::Turn(tu) => Tk::Turn {
                    zone: zone_slot(&tu.zone, &mut missing),
                    angle: tu.degrees.to_radians(),
                },
                TaskKind::Distance(d) => Tk::Distance {
                    targets: d
                        .targets
                        .iter()
                        .map(|id| {
                            if let Some(a) = alist.iter().position(|(x, _)| x == id) {
                                Target::Area(a)
                            } else if let Some(z) = zlist.iter().position(|(x, _)| x == id) {
                                Target::Zone(z)
                            } else {
                                missing.push(id.clone());
                                Target::Missing
                            }
                        })
                        .collect(),
                    measure: d.measure,
                    at: d.at,
                    max_points: d.max_points,
                    zero_at: d.zero_at,
                    avoid: d.avoid.iter().filter_map(|e| elem_idx(e)).collect(),
                },
                TaskKind::Manual => Tk::Manual,
            };
            tasks.push(Tsk {
                id: t.id.clone(),
                label: t.label.clone(),
                points: t.points,
                max: t.max,
                max_per_drone: t.max_per_drone,
                after: t
                    .after
                    .as_ref()
                    .and_then(|a| rules.tasks.iter().position(|x| &x.id == a)),
                kind,
            });
        }
        let mut event_tasks = vec![Vec::new(); events_c.len()];
        let mut sequences = Vec::new();
        for (i, t) in tasks.iter().enumerate() {
            match t.kind {
                Tk::Event(e) => {
                    event_tasks[e].push(i);
                    events_c[e].scoring = true;
                }
                Tk::Sequence { .. } => sequences.push(i),
                _ => {}
            }
        }
        let mut gate_events = vec![Vec::new(); gates.len()];
        let mut vol_events = vec![Vec::new(); vols.len()];
        let mut through_events = Vec::new();
        let mut touchdown_events = Vec::new();
        for (i, e) in events_c.iter().enumerate() {
            match e.det {
                Det::Gate { g, .. } => gate_events[g].push(i),
                Det::Volume { v } => vol_events[v].push(i),
                Det::Through { .. } => through_events.push(i),
                Det::Touchdown { .. } => touchdown_events.push(i),
                Det::Missing => {}
            }
        }
        let (path_phases, path_repeat) = match &rules.path {
            Some(p) => (
                p.phases
                    .iter()
                    .filter_map(|ph| rules.tasks.iter().position(|t| &t.id == ph))
                    .collect(),
                p.repeat.iter().filter_map(|e| ev_idx(e)).collect(),
            ),
            None => (Vec::new(), Vec::new()),
        };
        missing.sort();
        missing.dedup();
        let n_tasks = tasks.len();
        let drone = DroneState {
            have_prev: false,
            prev: Vec3::ZERO,
            pending: vec![None; gates.len()],
            armed: vec![0; gates.len()],
            vols: vec![VolTrack::default(); vols.len()],
            through_in: vec![false; throughs.len()],
            seq: vec![0; n_tasks],
            path: PathTrack::default(),
            hold_cur: vec![0.0; n_tasks],
            hold_best: vec![0.0; n_tasks],
            hold_done: vec![false; n_tasks],
            turn_acc: vec![0.0; n_tasks],
            last_yaw: 0.0,
            dist_done: tasks
                .iter()
                .map(|t| match &t.kind {
                    Tk::Distance { targets, .. } => vec![false; targets.len()],
                    _ => Vec::new(),
                })
                .collect(),
            counts: vec![0; n_tasks],
            grounded_by_ref: false,
            on_ground: false,
            took_off: false,
            slow_for: 0.0,
            rested: false,
            landed: false,
            landed_at: 0.0,
            last_touch: vec![f64::NEG_INFINITY; setup.elements.len()],
            out: false,
            net: false,
            upside: false,
            last_crash: f64::NEG_INFINITY,
            prestart_foul: false,
            after_foul: false,
            outcome_override: vec![None; n_tasks],
            occ: Vec::new(),
        };
        let mut s = Scorer {
            rules: rules.clone(),
            radius: setup.radius,
            length: rules.timing.length.value,
            elements: setup.elements.clone(),
            gates,
            gate_events,
            vols,
            vol_events,
            areas,
            zones,
            throughs,
            through_events,
            touchdown_events,
            events_c,
            tasks,
            event_tasks,
            sequences,
            path_phases,
            path_repeat,
            bounds: setup.bounds,
            crash_speed: rules.engine.crash_impact_speed.value,
            rest_speed: rules.engine.rest_speed.value,
            rest_time: rules.engine.rest_time.value,
            tol: rules.engine.surface_tolerance.value,
            drones: vec![drone; setup.drones.max(1)],
            tally: Tally::default(),
            breakdown: ScoreBreakdown::default(),
            log: Vec::new(),
            timeline: Vec::new(),
            dirty: true,
            finished: false,
            revision: 0,
            missing,
            pieces: PieceCounts::default(),
        };
        s.refresh(0.0);
        s
    }

    pub fn rules(&self) -> &Rules {
        &self.rules
    }

    /// trigger ids the rules name that the course doesn't offer
    pub fn missing_triggers(&self) -> &[String] {
        &self.missing
    }

    pub fn tally(&self) -> &Tally {
        &self.tally
    }

    /// the live score (`Rules::score` of the tally)
    pub fn breakdown(&self) -> &ScoreBreakdown {
        &self.breakdown
    }

    pub fn events(&self) -> &[ScoreEvent] {
        &self.log
    }

    pub fn timeline(&self) -> &[TimelinePoint] {
        &self.timeline
    }

    /// goes up whenever the log, tally or score changed
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// a task is through: counted up to its max (once without a max), a
    /// per second hold held for its seconds, a distance task with every
    /// target measured (by some drone)
    pub fn task_done(&self, id: &str) -> bool {
        let Some(k) = self.tasks.iter().position(|t| t.id == id) else {
            return false;
        };
        let t = &self.tasks[k];
        let count = self.tally.count(&t.id);
        match &t.kind {
            Tk::Distance { .. } => self
                .drones
                .iter()
                .any(|d| !d.dist_done[k].is_empty() && d.dist_done[k].iter().all(|x| *x)),
            Tk::Hold {
                per_second: true,
                seconds,
                ..
            } => f64::from(count) + 1e-9 >= seconds.floor(),
            _ => count >= t.max.unwrap_or(1).max(1),
        }
    }

    /// the final landing was judged
    pub fn is_finished(&self) -> bool {
        self.finished
    }

    pub fn drone_count(&self) -> usize {
        self.drones.len()
    }

    /// a match wide line in the log (start, end, ...)
    pub fn note(&mut self, t: f64, kind: EventKind, label: &str, note: &str) {
        self.push(
            t,
            0,
            kind,
            None,
            None,
            label.to_string(),
            0,
            note.to_string(),
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn push(
        &mut self,
        t: f64,
        drone: u32,
        kind: EventKind,
        task: Option<String>,
        element: Option<String>,
        label: String,
        points: i64,
        note: String,
    ) {
        self.log.push(ScoreEvent {
            t,
            drone,
            kind,
            task,
            element,
            label,
            points,
            note,
        });
        self.revision += 1;
    }

    fn refresh(&mut self, t: f64) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        self.breakdown = self.rules.score(&self.tally);
        let total = self.breakdown.total;
        if self.timeline.last().is_none_or(|p| p.total != total) {
            self.timeline.push(TimelinePoint { t, total });
        }
        self.revision += 1;
    }

    /// points a task earns now when counted once more for `drone` (0 when a
    /// cap is reached), and whether it is counted at all
    fn admit(&self, task: usize, drone: usize) -> (bool, i64, &'static str) {
        let t = &self.tasks[task];
        if t.max_per_drone
            .is_some_and(|m| self.drones[drone].counts[task] >= m)
        {
            return (false, 0, "the most per drone already counted");
        }
        let total = self.tally.count(&t.id);
        if t.max.is_some_and(|m| total >= m) {
            return (true, 0, "the most per match already counted");
        }
        (true, t.points, "")
    }

    /// count a task once for a drone and log it
    fn count_task(
        &mut self,
        t: f64,
        drone: usize,
        task: usize,
        element: Option<String>,
        note: &str,
    ) {
        let (admit, points, why) = self.admit(task, drone);
        let id = self.tasks[task].id.clone();
        let label = self.tasks[task].label.clone();
        if admit {
            *self.tally.counts.entry(id.clone()).or_default() += 1;
            self.drones[drone].counts[task] += 1;
            self.dirty = true;
        }
        let note = match (why.is_empty(), note.is_empty()) {
            (true, _) => note.to_string(),
            (false, true) => why.to_string(),
            (false, false) => format!("{note}; {why}"),
        };
        self.push(
            t,
            drone as u32 + 1,
            EventKind::Score,
            Some(id),
            element,
            label,
            points,
            note,
        );
    }

    fn active(&self, drone: usize, task: usize) -> bool {
        self.tasks[task]
            .after
            .is_none_or(|a| self.drones[drone].counts[a] > 0)
    }

    /// one physics tick. `t` = match time, `dt` = the tick, `snaps` one per
    /// drone (in drone order), `pieces` the game piece counts
    pub fn step(
        &mut self,
        stage: Stage,
        t: f64,
        dt: f64,
        snaps: &[Snapshot],
        pieces: &PieceCounts,
    ) {
        for (i, snap) in snaps.iter().enumerate().take(self.drones.len()) {
            self.step_drone(i, stage, t, dt, snap);
        }
        if stage == Stage::Running && !self.finished {
            self.update_pieces(t, pieces);
        }
        self.refresh(t);
    }

    fn update_pieces(&mut self, t: f64, pieces: &PieceCounts) {
        if *pieces == self.pieces && t > 0.0 {
            return;
        }
        self.pieces = *pieces;
        for i in 0..self.tasks.len() {
            let Tk::Pieces(pk) = self.tasks[i].kind else {
                continue;
            };
            let n = match pk {
                Pk::Goal(Some(g)) if g < usize::from(pieces.goal_count) => pieces.goals[g],
                Pk::Goal(_) => 0,
                Pk::Zone => pieces.scoring_zone,
                Pk::BeanBags => pieces.bean_bags_cleared,
            };
            let id = self.tasks[i].id.clone();
            let old = self.tally.count(&id);
            if n == old {
                continue;
            }
            let cap = |x: u32| self.tasks[i].max.map_or(x, |m| x.min(m));
            let delta = (i64::from(cap(n)) - i64::from(cap(old))) * self.tasks[i].points;
            self.tally.counts.insert(id.clone(), n);
            self.dirty = true;
            let label = self.tasks[i].label.clone();
            self.push(
                t,
                0,
                EventKind::Pieces,
                Some(id.clone()),
                None,
                label,
                delta,
                format!("now {n}"),
            );
        }
    }

    fn step_drone(&mut self, i: usize, stage: Stage, t: f64, dt: f64, snap: &Snapshot) {
        let p = snap.truth.position;
        let c = &snap.contact;
        for e in c.touched() {
            if let Some(slot) = self.drones[i].last_touch.get_mut(e as usize) {
                *slot = t;
            }
        }
        let grounded = c.feet_down.iter().any(|d| *d) || c.support.is_some();
        let speed = snap.truth.velocity.norm();
        let first = !self.drones[i].have_prev;
        let teleport = !first && (p - self.drones[i].prev).norm() > TELEPORT;

        // rest and landing
        let d = &mut self.drones[i];
        if speed < self.rest_speed {
            d.slow_for += dt;
        } else {
            d.slow_for = 0.0;
            d.rested = false;
        }
        let rest_now = d.slow_for >= self.rest_time && !d.rested;
        if rest_now {
            d.rested = true;
        }
        let landed_now =
            grounded && snap.flight_state == FlightState::Ready && speed < self.rest_speed;
        let touchdown = landed_now && !d.landed && !first;
        if landed_now && !d.landed {
            d.landed_at = t;
        }
        d.landed = landed_now;
        let was_ground = d.on_ground;
        d.on_ground = grounded;
        let lifted = !first && was_ground && !grounded;
        let up = snap.truth.attitude.rotate(Vec3::Z).z;

        if first || teleport {
            let r = self.radius;
            let d = &mut self.drones[i];
            d.have_prev = true;
            d.prev = p;
            d.last_yaw = frames::heading(snap.truth.attitude);
            d.pending.iter_mut().for_each(|x| *x = None);
            for (g, gate) in self.gates.iter().enumerate() {
                d.armed[g] = arm(gate.plane.side(p), r, 0);
            }
            for (v, vol) in self.vols.iter().enumerate() {
                d.vols[v] = VolTrack {
                    inside: vol.b.contains(p),
                    entry: 4,
                    full: false,
                };
            }
            return;
        }

        match stage {
            Stage::Pre => {
                if lifted && !self.drones[i].prestart_foul {
                    self.drones[i].prestart_foul = true;
                    self.push(
                        t,
                        i as u32 + 1,
                        EventKind::Foul,
                        None,
                        None,
                        "lifted off before the match started".into(),
                        0,
                        "the drone must remain on the ground until the match begins (3.2.2, 5.2.2)"
                            .into(),
                    );
                }
            }
            Stage::After => {
                if lifted && !self.drones[i].after_foul {
                    self.drones[i].after_foul = true;
                    self.push(
                        t,
                        i as u32 + 1,
                        EventKind::Foul,
                        None,
                        None,
                        "took off after the timer reached 0".into(),
                        0,
                        "drones have to stop when the timer hits 0 (5.3.1)".into(),
                    );
                }
            }
            Stage::Running => {}
        }

        self.detect(i, t, p, snap, touchdown);

        if stage == Stage::Running && !self.drones[i].grounded_by_ref {
            if lifted && !self.drones[i].took_off {
                self.drones[i].took_off = true;
                for k in 0..self.tasks.len() {
                    if matches!(self.tasks[k].kind, Tk::Takeoff) {
                        self.count_task(t, i, k, None, "lifted entirely off the ground (3.1.2)");
                    }
                }
            }
            self.strict_touch(i, t, snap);
            let occs = std::mem::take(&mut self.drones[i].occ);
            for o in &occs {
                self.occurrence(i, t, snap, o);
            }
            self.drones[i].occ = occs;
            self.holds_and_turns(i, t, dt, snap);
            self.distances(i, t, snap, touchdown, rest_now);
            self.notices(i, t, snap, up);
        } else if stage == Stage::After {
            let occs = std::mem::take(&mut self.drones[i].occ);
            for o in &occs {
                for &e in &o.events {
                    for k in self.event_tasks[e].clone() {
                        let label = self.tasks[k].label.clone();
                        let id = self.tasks[k].id.clone();
                        self.push(
                            t,
                            i as u32 + 1,
                            EventKind::After,
                            Some(id),
                            o.element.clone(),
                            label,
                            0,
                            "after the timer reached 0: does not count (3.1.1.2)".into(),
                        );
                    }
                }
            }
            self.drones[i].occ = occs;
        }
        let d = &mut self.drones[i];
        d.prev = p;
        d.last_yaw = frames::heading(snap.truth.attitude);
    }

    /// gate crossings, volumes, throughs and touchdowns into occurrences
    fn detect(&mut self, i: usize, t: f64, p: Vec3, snap: &Snapshot, touchdown: bool) {
        let r = self.radius;
        let d = &mut self.drones[i];
        d.occ.clear();
        let prev = d.prev;
        for (g, gate) in self.gates.iter().enumerate() {
            let pl = &gate.plane;
            let d0 = pl.side(prev);
            let d1 = pl.side(p);
            let mut done: Option<Pending> = None;
            if let Some(pd) = d.pending[g] {
                if pd.sign * d1 >= r {
                    done = Some(pd);
                    d.pending[g] = None;
                } else if pd.sign * d1 < 0.0 {
                    d.pending[g] = None;
                }
            }
            if (d0 < 0.0) != (d1 < 0.0) {
                let f = d0 / (d0 - d1);
                let q = prev + (p - prev) * f;
                let (a, h) = pl.local(q);
                let sign: f64 = if d1 >= 0.0 { 1.0 } else { -1.0 };
                // a pass starts with all of the drone on the other side
                let region = if d.armed[g] == -(sign as i8) {
                    classify(&pl.aperture, a, h)
                } else {
                    None
                };
                match region {
                    Some(region) => {
                        let pd = Pending {
                            sign,
                            region,
                            t0: t,
                        };
                        if pd.sign * d1 >= r {
                            done = Some(pd);
                        } else {
                            d.pending[g] = Some(pd);
                        }
                    }
                    None => d.pending[g] = None,
                }
            }
            d.armed[g] = arm(d1, r, d.armed[g]);
            if let Some(pd) = done {
                let touched = gate
                    .element
                    .is_some_and(|e| d.last_touch[e] >= pd.t0 - TOUCH_LOOKBACK);
                let mut events = Vec::new();
                for &e in &self.gate_events[g] {
                    if let Det::Gate { dir, region, .. } = self.events_c[e].det {
                        let dir_ok = match dir {
                            Direction::Forward => pd.sign > 0.0,
                            Direction::Reverse => pd.sign < 0.0,
                            Direction::Any => true,
                        };
                        if dir_ok && region == pd.region {
                            events.push(e);
                        }
                    }
                }
                // throughs: in by the enter gate, out by the exit gate
                for (k, th) in self.throughs.iter().enumerate() {
                    if th.enter == g && pd.region == Region::Aperture {
                        d.through_in[k] = pd.sign > 0.0;
                    } else if th.exit == g
                        && pd.region == Region::Aperture
                        && pd.sign > 0.0
                        && d.through_in[k]
                    {
                        d.through_in[k] = false;
                        for &e in &self.through_events {
                            if matches!(self.events_c[e].det, Det::Through { t } if t == k) {
                                events.push(e);
                            }
                        }
                    }
                }
                d.occ.push(Occ {
                    events,
                    gate: Some(g),
                    touched,
                    element: Some(gate.element_id.clone()),
                });
            }
        }
        for (v, vol) in self.vols.iter().enumerate() {
            let inside = vol.b.contains(p);
            let tr = &mut d.vols[v];
            if inside && !tr.inside {
                *tr = VolTrack {
                    inside: true,
                    entry: vol.b.face_of(prev),
                    full: false,
                };
            }
            if inside {
                // all of the drone inside (horizontally)
                let l = vol.b.local(p);
                if l.x.abs() <= (vol.b.half.x - r).max(0.0)
                    && l.y.abs() <= (vol.b.half.y - r).max(0.0)
                {
                    tr.full = true;
                }
            } else if tr.inside {
                let exit = vol.b.face_of(p);
                let ok = tr.full && is_side(tr.entry) && is_side(exit) && exit != tr.entry;
                *tr = VolTrack::default();
                if ok {
                    d.occ.push(Occ {
                        events: self.vol_events[v].clone(),
                        gate: None,
                        touched: false,
                        element: Some(vol.element_id.clone()),
                    });
                }
            }
        }
        if touchdown {
            for &e in &self.touchdown_events {
                if let Det::Touchdown { a } = self.events_c[e].det
                    && feet_on(&self.areas[a], snap, self.tol) > 0
                {
                    d.occ.push(Occ {
                        events: vec![e],
                        gate: None,
                        touched: false,
                        element: Some(self.areas[a].element_id.clone()),
                    });
                }
            }
        }
    }

    /// strict sequences with `touch`: touching one of their gates between
    /// steps voids the attempt
    fn strict_touch(&mut self, i: usize, t: f64, snap: &Snapshot) {
        for s in 0..self.sequences.len() {
            let k = self.sequences[s];
            let Tk::Sequence {
                strict, elements, ..
            } = &self.tasks[k].kind
            else {
                continue;
            };
            if !strict.touch || self.drones[i].seq[k] == 0 {
                continue;
            }
            let hit = snap
                .contact
                .touched()
                .find(|e| elements.contains(&(*e as usize)));
            if let Some(e) = hit {
                let name = self.elements[e as usize].clone();
                self.drones[i].seq[k] = 0;
                let (id, label) = (self.tasks[k].id.clone(), self.tasks[k].label.clone());
                self.push(
                    t,
                    i as u32 + 1,
                    EventKind::Voided,
                    Some(id),
                    Some(name.clone()),
                    label,
                    0,
                    format!("touched {name}"),
                );
            }
        }
    }

    fn occurrence(&mut self, i: usize, t: f64, snap: &Snapshot, o: &Occ) {
        // tasks that count the events
        let mut scored = false;
        for &e in &o.events {
            for n in 0..self.event_tasks[e].len() {
                let k = self.event_tasks[e][n];
                if self.active(i, k) {
                    self.count_task(t, i, k, o.element.clone(), "");
                    scored = true;
                }
            }
        }
        // sequences
        for s in 0..self.sequences.len() {
            let k = self.sequences[s];
            self.sequence_step(i, t, snap, k, o, scored);
        }
        if !self.path_phases.is_empty() {
            self.path_step(i, t, o);
        }
    }

    fn sequence_step(
        &mut self,
        i: usize,
        t: f64,
        snap: &Snapshot,
        k: usize,
        o: &Occ,
        scored: bool,
    ) {
        let Tk::Sequence {
            steps,
            strict,
            final_seconds,
            speed_level,
            gates,
            ..
        } = &self.tasks[k].kind
        else {
            return;
        };
        if steps.is_empty() || !self.active(i, k) {
            return;
        }
        if final_seconds.is_some_and(|f| t < self.length - f) {
            self.drones[i].seq[k] = 0;
            return;
        }
        if speed_level.is_some_and(|l| snap.speed_level != l) {
            return;
        }
        let progress = self.drones[i].seq[k];
        let expected = steps[progress];
        let clean = !(strict.touch && o.touched);
        let id = self.tasks[k].id.clone();
        let label = self.tasks[k].label.clone();
        if o.events.contains(&expected) && clean {
            let n = steps.len();
            let step_label = self.events_c[expected].label.clone();
            if progress + 1 == n {
                self.drones[i].seq[k] = 0;
                self.count_task(t, i, k, o.element.clone(), &format!("{n} of {n} in order"));
            } else {
                self.drones[i].seq[k] = progress + 1;
                self.push(
                    t,
                    i as u32 + 1,
                    EventKind::Step,
                    Some(id),
                    o.element.clone(),
                    label,
                    0,
                    format!("step {} of {n}: {step_label}", progress + 1),
                );
            }
            return;
        }
        let own_gate = o.gate.is_some_and(|g| gates.contains(&g));
        let own_step = o.events.iter().any(|e| steps.contains(e));
        let deviation = (strict.own_gates && (own_gate || own_step))
            || (strict.other_tasks && scored)
            || (strict.touch && o.touched && own_gate);
        if !deviation {
            return;
        }
        let restart = o.events.contains(&steps[0]) && clean;
        self.drones[i].seq[k] = usize::from(restart);
        if progress > 0 {
            let why = if strict.touch && o.touched {
                "touched a gate".to_string()
            } else if own_gate || own_step {
                "a gate out of order or in the wrong direction".to_string()
            } else {
                "another scoring task in between".to_string()
            };
            self.push(
                t,
                i as u32 + 1,
                EventKind::Voided,
                Some(id),
                o.element.clone(),
                label,
                0,
                why,
            );
        }
    }

    /// the solo flight path (3.3.2-3.3.4)
    fn path_step(&mut self, i: usize, t: f64, o: &Occ) {
        let mut tr = self.drones[i].path;
        if tr.finished {
            return;
        }
        if let Some(r) = tr.restart {
            if o.events.contains(&self.path_repeat[r]) {
                if r + 1 == self.path_repeat.len() {
                    tr.restart = None;
                    tr.phase = 0;
                    tr.step = 0;
                    tr.spoiled = false;
                    self.push(
                        t,
                        i as u32 + 1,
                        EventKind::Step,
                        None,
                        o.element.clone(),
                        "flight path repeat".into(),
                        0,
                        "flew over to start the path again (3.3.4)".into(),
                    );
                } else {
                    tr.restart = Some(r + 1);
                }
            }
            self.drones[i].path = tr;
            return;
        }
        let k = self.path_phases[tr.phase];
        let Tk::Phase { steps } = &self.tasks[k].kind else {
            return;
        };
        if steps.is_empty() {
            return;
        }
        let expected = steps[tr.step];
        let (id, label) = (self.tasks[k].id.clone(), self.tasks[k].label.clone());
        if o.events.contains(&expected) {
            let n = steps.len();
            let step_label = self.events_c[expected].label.clone();
            tr.step += 1;
            if tr.step < n {
                self.push(
                    t,
                    i as u32 + 1,
                    EventKind::Step,
                    Some(id),
                    o.element.clone(),
                    label,
                    0,
                    format!("step {} of {n}: {step_label}", tr.step),
                );
            } else {
                if tr.spoiled {
                    self.push(
                        t,
                        i as u32 + 1,
                        EventKind::Missed,
                        Some(id),
                        o.element.clone(),
                        label,
                        0,
                        "all steps done, but one was missed or skipped: no points (3.3.3)".into(),
                    );
                } else {
                    self.count_task(t, i, k, o.element.clone(), &format!("{n} of {n} in order"));
                }
                tr.step = 0;
                tr.spoiled = false;
                tr.phase += 1;
                if tr.phase == self.path_phases.len() {
                    tr.phase = 0;
                    if self.path_repeat.is_empty() {
                        tr.finished = true;
                    } else {
                        tr.restart = Some(0);
                    }
                }
            }
            self.drones[i].path = tr;
            return;
        }
        // a later step of this phase without the expected one: skipped
        let earlier = steps[..=tr.step].iter().any(|s| o.events.contains(s));
        let later = steps[tr.step + 1..].iter().any(|s| o.events.contains(s));
        if later && !earlier && !tr.spoiled {
            tr.spoiled = true;
            let missed = self.events_c[expected].label.clone();
            self.push(
                t,
                i as u32 + 1,
                EventKind::Missed,
                Some(id),
                o.element.clone(),
                label,
                0,
                format!(
                    "skipped step {} ({missed}): no points for this phase; return to it (3.3.3)",
                    tr.step + 1
                ),
            );
        }
        self.drones[i].path = tr;
    }

    fn holds_and_turns(&mut self, i: usize, t: f64, dt: f64, snap: &Snapshot) {
        let p = snap.truth.position;
        let yaw = frames::heading(snap.truth.attitude);
        for k in 0..self.tasks.len() {
            match self.tasks[k].kind {
                Tk::Hold {
                    zone,
                    seconds,
                    heading,
                    per_second,
                } => {
                    if !self.active(i, k) {
                        continue;
                    }
                    let inside = zone.is_some_and(|z| self.zones[z].b.contains(p))
                        && heading.is_none_or(|(want, tol)| wrap_angle(yaw - want).abs() <= tol);
                    let d = &mut self.drones[i];
                    if inside {
                        d.hold_cur[k] += dt;
                    } else {
                        d.hold_cur[k] = 0.0;
                        d.hold_done[k] = false;
                    }
                    if d.hold_cur[k] > d.hold_best[k] {
                        d.hold_best[k] = d.hold_cur[k];
                    }
                    if per_second {
                        let n = (d.hold_best[k].min(seconds) + 1e-9).floor() as u32;
                        let id = self.tasks[k].id.clone();
                        if n > self.tally.count(&id) {
                            self.tally.counts.insert(id.clone(), n);
                            self.drones[i].counts[k] = n;
                            self.dirty = true;
                            if f64::from(n) >= seconds {
                                let label = self.tasks[k].label.clone();
                                let pts = i64::from(n) * self.tasks[k].points;
                                self.push(
                                    t,
                                    i as u32 + 1,
                                    EventKind::Score,
                                    Some(id),
                                    None,
                                    label,
                                    pts,
                                    format!("held {seconds} s"),
                                );
                            }
                        }
                    } else if self.drones[i].hold_cur[k] >= seconds && !self.drones[i].hold_done[k]
                    {
                        self.drones[i].hold_done[k] = true;
                        self.count_task(t, i, k, None, &format!("held {seconds} s"));
                    }
                }
                Tk::Turn { zone, angle } => {
                    if !self.active(i, k) {
                        continue;
                    }
                    let inside = zone.is_some_and(|z| self.zones[z].b.contains(p));
                    let d = &mut self.drones[i];
                    if inside {
                        d.turn_acc[k] += wrap_angle(yaw - d.last_yaw);
                    } else {
                        d.turn_acc[k] = 0.0;
                    }
                    if d.turn_acc[k].abs() >= angle {
                        d.turn_acc[k] = 0.0;
                        self.count_task(
                            t,
                            i,
                            k,
                            None,
                            &format!("turned {:.0} deg in place", angle.to_degrees()),
                        );
                    }
                }
                _ => {}
            }
        }
    }

    fn distances(&mut self, i: usize, t: f64, snap: &Snapshot, touchdown: bool, rest: bool) {
        let p = snap.truth.position;
        for k in 0..self.tasks.len() {
            let Tk::Distance {
                targets,
                measure,
                at,
                max_points,
                zero_at,
                avoid,
            } = &self.tasks[k].kind
            else {
                continue;
            };
            if !self.active(i, k) || self.drones[i].dist_done[k].iter().all(|x| *x) {
                continue;
            }
            // touching an element to avoid spends what is left
            let hit = snap
                .contact
                .touched()
                .find(|e| avoid.contains(&(*e as usize)));
            if let Some(e) = hit {
                let name = self.elements[e as usize].clone();
                self.drones[i].dist_done[k]
                    .iter_mut()
                    .for_each(|x| *x = true);
                let (id, label) = (self.tasks[k].id.clone(), self.tasks[k].label.clone());
                self.push(
                    t,
                    i as u32 + 1,
                    EventKind::Score,
                    Some(id),
                    Some(name.clone()),
                    label,
                    0,
                    format!("touched {name}: 0 points"),
                );
                continue;
            }
            let when = match at {
                MeasureAt::Touchdown => touchdown,
                MeasureAt::Rest => rest,
            };
            if !when {
                continue;
            }
            // the nearest target not scored yet that the drone is at
            let mut best: Option<(usize, f64, String)> = None;
            for (n, tg) in targets.iter().enumerate() {
                if self.drones[i].dist_done[k][n] {
                    continue;
                }
                let (dist, at_target, element) = match (tg, measure) {
                    (Target::Area(a), Measure::Center) => {
                        let ar = &self.areas[*a];
                        let dd = horizontal_distance(p, area_center(&ar.area));
                        (dd, dd < *zero_at, ar.element_id.clone())
                    }
                    (Target::Zone(z), Measure::Center) => {
                        let zn = &self.zones[*z];
                        let dd = horizontal_distance(p, zn.b.center);
                        (dd, zn.b.contains(p), zn.element_id.clone())
                    }
                    (Target::Zone(z), Measure::FrontToFace) => {
                        let zn = &self.zones[*z];
                        let l = zn.b.local(p);
                        let dd = (zn.b.half.x - l.x - self.radius).max(0.0);
                        (dd, zn.b.contains(p), zn.element_id.clone())
                    }
                    (Target::Area(a), Measure::FrontToFace) => {
                        let ar = &self.areas[*a];
                        let dd = horizontal_distance(p, area_center(&ar.area));
                        (dd, dd < *zero_at, ar.element_id.clone())
                    }
                    (Target::Missing, _) => continue,
                };
                if at_target && best.as_ref().is_none_or(|b| dist < b.1) {
                    best = Some((n, dist, element));
                }
            }
            let Some((n, dist, element)) = best else {
                continue;
            };
            let pts = (max_points * (1.0 - dist / zero_at).clamp(0.0, 1.0)).round() as u32;
            self.drones[i].dist_done[k][n] = true;
            let id = self.tasks[k].id.clone();
            let label = self.tasks[k].label.clone();
            let per = self.tasks[k].points;
            *self.tally.counts.entry(id.clone()).or_default() += pts;
            self.drones[i].counts[k] += pts;
            self.dirty = true;
            self.push(
                t,
                i as u32 + 1,
                EventKind::Score,
                Some(id),
                Some(element),
                label,
                i64::from(pts) * per,
                format!("{:.1} cm", dist * 100.0),
            );
        }
    }

    fn notices(&mut self, i: usize, t: f64, snap: &Snapshot, up: f64) {
        let drone = i as u32 + 1;
        let p = snap.truth.position;
        if let Some(b) = self.bounds {
            let out = !b.contains(p);
            if out && !self.drones[i].out {
                self.push(
                    t,
                    drone,
                    EventKind::Notice,
                    None,
                    None,
                    "out of bounds".into(),
                    0,
                    "left the flight zone (manual 1.5.1, 2.4.2)".into(),
                );
            }
            self.drones[i].out = out;
        }
        let net = snap.contact.net;
        if net && !self.drones[i].net {
            self.push(
                t,
                drone,
                EventKind::Notice,
                None,
                None,
                "net contact".into(),
                0,
                String::new(),
            );
        }
        self.drones[i].net = net;
        if snap.contact.impact_speed >= self.crash_speed
            && t - self.drones[i].last_crash >= CRASH_GAP
        {
            self.drones[i].last_crash = t;
            self.push(
                t,
                drone,
                EventKind::Notice,
                None,
                None,
                "crash".into(),
                0,
                format!("impact at {:.1} m/s", snap.contact.impact_speed),
            );
        }
        let upside = up < 0.0;
        if upside && !self.drones[i].upside {
            self.push(
                t,
                drone,
                EventKind::Notice,
                None,
                None,
                "upside down".into(),
                0,
                String::new(),
            );
        }
        self.drones[i].upside = upside;
    }

    /// the final landing of every drone (3.1.12-3.1.15, 5.1.6), judged on
    /// the snapshots when the timer reaches 0. once; nothing scores after
    pub fn finish(&mut self, t: f64, snaps: &[Snapshot]) {
        if self.finished {
            return;
        }
        self.finished = true;
        for k in 0..self.tasks.len() {
            let Tk::Landing { options, none } = &self.tasks[k].kind else {
                continue;
            };
            let (options, none) = (options.clone(), none.clone());
            let n = self.drones.len();
            // drones that landed first claim a limited area first
            let mut order: Vec<usize> = (0..n).collect();
            order.sort_by(|a, b| {
                self.drones[*a]
                    .landed_at
                    .total_cmp(&self.drones[*b].landed_at)
                    .then(a.cmp(b))
            });
            let mut outcomes = vec![none.clone(); n];
            let mut notes = vec![String::new(); n];
            let mut claimed: Vec<(usize, u32)> = Vec::new();
            for &i in &order {
                if let Some(o) = &self.drones[i].outcome_override[k] {
                    outcomes[i] = o.clone();
                    notes[i] = "referee ruling".into();
                    continue;
                }
                let Some(snap) = snaps.get(i) else {
                    continue;
                };
                match self.judge_landing(i, snap, &options) {
                    Err(why) => notes[i] = why,
                    Ok(list) => {
                        let mut got = false;
                        for (o, area) in list {
                            let opt = &options[o];
                            let held = claimed.iter().find(|c| c.0 == area).map_or(0, |c| c.1);
                            if opt.max_per_area.is_some_and(|m| held >= m) {
                                notes[i] = format!(
                                    "{} is taken by another drone (5.1.6)",
                                    self.areas[area].element_id
                                );
                                continue;
                            }
                            match claimed.iter_mut().find(|c| c.0 == area) {
                                Some(c) => c.1 += 1,
                                None => claimed.push((area, 1)),
                            }
                            outcomes[i] = opt.id.clone();
                            got = true;
                            break;
                        }
                        if !got && notes[i].is_empty() {
                            notes[i] = "not on a scoring surface".into();
                        }
                    }
                }
            }
            let id = self.tasks[k].id.clone();
            let label = self.tasks[k].label.clone();
            self.tally.outcomes.insert(id.clone(), outcomes.clone());
            self.dirty = true;
            for i in 0..n {
                let pts = options
                    .iter()
                    .find(|o| o.id == outcomes[i])
                    .map_or(0, |o| o.points);
                self.push(
                    t,
                    i as u32 + 1,
                    EventKind::Landing,
                    Some(id.clone()),
                    None,
                    format!("{label}: {}", outcomes[i]),
                    pts,
                    notes[i].clone(),
                );
            }
        }
        self.refresh(t);
    }

    /// options a drone's resting state fits, best first, each with the area
    /// it is on; Err = not landed (why)
    fn judge_landing(
        &self,
        i: usize,
        snap: &Snapshot,
        options: &[LOpt],
    ) -> Result<Vec<(usize, usize)>, String> {
        let d = &self.drones[i];
        if d.grounded_by_ref {
            return Err("grounded by the referee (2.4.5)".into());
        }
        let c = &snap.contact;
        let grounded = c.feet_down.iter().any(|x| *x) || c.support.is_some();
        if !grounded || snap.flight_state != FlightState::Ready {
            return Err("not landed when the timer reached 0 (3.1.12)".into());
        }
        if snap.truth.velocity.norm() >= self.rest_speed {
            return Err("still moving when the timer reached 0 (3.3.5)".into());
        }
        if snap.truth.attitude.rotate(Vec3::Z).z <= 0.0 {
            return Err("upside down (3.1.12)".into());
        }
        // a foot down off every landing area at floor height touches the floor
        let floor = (0..4).any(|f| {
            c.feet_down[f]
                && c.feet[f].z <= self.tol
                && !self.areas.iter().any(|a| on_area(a, c.feet[f], self.tol))
        });
        if floor {
            return Err("touching the floor (3.1.12)".into());
        }
        let mut fits = Vec::new();
        for (o, opt) in options.iter().enumerate() {
            for &a in &opt.areas {
                let area = &self.areas[a];
                let ok = match opt.contact {
                    LandingContact::AllFeet => {
                        let down = c.feet_down.iter().filter(|x| **x).count();
                        down > 0 && feet_on(area, snap, self.tol) == down
                    }
                    LandingContact::AnyPart => {
                        feet_on(area, snap, self.tol) > 0
                            || area
                                .element
                                .is_some_and(|e| c.support == Some(Support::Element(e as u32)))
                    }
                };
                let alone = !opt.alone
                    || c.touched().all(|e| {
                        opt.areas
                            .iter()
                            .any(|&x| self.areas[x].element == Some(e as usize))
                    });
                if ok && alone {
                    fits.push((o, a));
                }
            }
        }
        Ok(fits)
    }

    /// a referee's manual entry at match time `t`
    pub fn manual(&mut self, t: f64, entry: &ManualEntry) -> Result<(), String> {
        let rule = self
            .rules
            .manual_rule(&entry.id)
            .cloned()
            .ok_or_else(|| format!("no manual entry '{}' in these rules", entry.id))?;
        let drone = match entry.drone {
            Some(n) if n >= 1 && (n as usize) <= self.drones.len() => Some(n as usize - 1),
            Some(n) => return Err(format!("no drone {n}")),
            None => None,
        };
        let note = entry.note.clone().unwrap_or_default();
        let dnum = drone.map_or(0, |d| d as u32 + 1);
        match rule.effect {
            ManualEffect::ZeroScore | ManualEffect::Notice => {
                if rule.effect == ManualEffect::ZeroScore {
                    *self.tally.counts.entry(rule.id.clone()).or_default() += 1;
                    self.dirty = true;
                }
            }
            ManualEffect::Grounded => {
                let d = drone.ok_or("grounded needs a drone")?;
                self.drones[d].grounded_by_ref = true;
                *self.tally.counts.entry(rule.id.clone()).or_default() += 1;
            }
            ManualEffect::AdjustTask => {
                let task = entry.task.clone().ok_or("adjust_task needs a task")?;
                let k = self
                    .tasks
                    .iter()
                    .position(|x| x.id == task)
                    .ok_or_else(|| format!("no task '{task}'"))?;
                if matches!(self.tasks[k].kind, Tk::Landing { .. } | Tk::MinOf) {
                    return Err(format!(
                        "'{task}' is not counted (use set_outcome for landings)"
                    ));
                }
                let v = entry.value.ok_or("adjust_task needs a value")?;
                let old = i64::from(self.tally.count(&task));
                let new = (old + v).clamp(0, i64::from(u32::MAX)) as u32;
                self.tally.counts.insert(task.clone(), new);
                if let Some(d) = drone {
                    let c = &mut self.drones[d].counts[k];
                    *c = (i64::from(*c) + v).clamp(0, i64::from(u32::MAX)) as u32;
                }
                self.dirty = true;
            }
            ManualEffect::SetOutcome => {
                let d = drone.ok_or("set_outcome needs a drone")?;
                let k = match &entry.task {
                    Some(task) => self.tasks.iter().position(|x| &x.id == task),
                    None => self
                        .tasks
                        .iter()
                        .position(|x| matches!(x.kind, Tk::Landing { .. })),
                }
                .ok_or("no landing task")?;
                let Tk::Landing { options, none } = &self.tasks[k].kind else {
                    return Err(format!("'{}' is not a landing", self.tasks[k].id));
                };
                let out = entry
                    .outcome
                    .clone()
                    .ok_or("set_outcome needs an outcome")?;
                if out != *none && !options.iter().any(|o| o.id == out) {
                    return Err(format!("no landing outcome '{out}'"));
                }
                self.drones[d].outcome_override[k] = Some(out.clone());
                if self.finished {
                    let id = self.tasks[k].id.clone();
                    let n = self.drones.len();
                    let list = self
                        .tally
                        .outcomes
                        .entry(id)
                        .or_insert_with(|| vec![none.clone(); n]);
                    if let Some(slot) = list.get_mut(d) {
                        *slot = out;
                    }
                    self.dirty = true;
                }
            }
        }
        let what = match (&entry.task, entry.value, &entry.outcome) {
            (Some(task), Some(v), _) => format!("{task} {v:+}"),
            (_, _, Some(o)) => o.clone(),
            _ => String::new(),
        };
        let note = [what, note]
            .into_iter()
            .filter(|s| !s.is_empty())
            .collect::<Vec<_>>()
            .join("; ");
        self.push(
            t,
            dnum,
            EventKind::Manual,
            Some(rule.id.clone()),
            None,
            rule.label.clone(),
            0,
            note,
        );
        self.refresh(t);
        Ok(())
    }

    /// the drone was put back at a legal start (solo autonomous 4.1.3):
    /// attempts in progress end, the timer and the points stay
    pub fn reset_drone(&mut self, t: f64, drone: usize) {
        let Some(d) = self.drones.get_mut(drone) else {
            return;
        };
        d.have_prev = false;
        d.pending.iter_mut().for_each(|x| *x = None);
        d.armed.iter_mut().for_each(|x| *x = 0);
        d.vols.iter_mut().for_each(|v| *v = VolTrack::default());
        d.through_in.iter_mut().for_each(|x| *x = false);
        d.seq.iter_mut().for_each(|x| *x = 0);
        d.hold_cur.iter_mut().for_each(|x| *x = 0.0);
        d.turn_acc.iter_mut().for_each(|x| *x = 0.0);
        self.push(
            t,
            drone as u32 + 1,
            EventKind::Notice,
            None,
            None,
            "reset to the start".into(),
            0,
            "the timer keeps running and the points stay (4.1.3)".into(),
        );
    }

    /// what each drone's landing would score if the match ended now
    pub fn landing_preview(&self, snaps: &[Snapshot]) -> Vec<String> {
        let Some(Tk::Landing { options, none }) = self
            .tasks
            .iter()
            .map(|t| &t.kind)
            .find(|k| matches!(k, Tk::Landing { .. }))
        else {
            return Vec::new();
        };
        (0..self.drones.len())
            .map(|i| {
                snaps
                    .get(i)
                    .and_then(|s| self.judge_landing(i, s, options).ok())
                    .and_then(|f| f.first().map(|(o, _)| options[*o].id.clone()))
                    .unwrap_or_else(|| none.clone())
            })
            .collect()
    }

    /// checklist rows: per drone for sequences and phases, match wide for
    /// the rest
    pub fn progress(&self) -> Vec<Progress> {
        let mut out = Vec::new();
        for (k, t) in self.tasks.iter().enumerate() {
            let count = self.tally.count(&t.id);
            let steps_of = |steps: &[usize]| -> Vec<String> {
                steps
                    .iter()
                    .map(|&e| self.events_c[e].label.clone())
                    .collect()
            };
            match &t.kind {
                Tk::Sequence { steps, .. } => {
                    for (i, d) in self.drones.iter().enumerate() {
                        out.push(Progress {
                            drone: i as u32 + 1,
                            task: t.id.clone(),
                            label: t.label.clone(),
                            steps: steps_of(steps),
                            done: d.seq[k],
                            active: d.seq[k] > 0,
                            spoiled: false,
                            count: d.counts[k],
                            max: t.max_per_drone.or(t.max),
                            points: t.points,
                        });
                    }
                }
                Tk::Phase { steps } => {
                    let pos = self.path_phases.iter().position(|&p| p == k);
                    for (i, d) in self.drones.iter().enumerate() {
                        let current = d.path.restart.is_none()
                            && !d.path.finished
                            && pos == Some(d.path.phase);
                        out.push(Progress {
                            drone: i as u32 + 1,
                            task: t.id.clone(),
                            label: t.label.clone(),
                            steps: steps_of(steps),
                            done: if current { d.path.step } else { 0 },
                            active: current,
                            spoiled: current && d.path.spoiled,
                            count: d.counts[k],
                            max: t.max,
                            points: t.points,
                        });
                    }
                }
                _ => out.push(Progress {
                    drone: 0,
                    task: t.id.clone(),
                    label: t.label.clone(),
                    steps: Vec::new(),
                    done: 0,
                    active: false,
                    spoiled: false,
                    count,
                    max: t.max,
                    points: t.points,
                }),
            }
        }
        if !self.path_repeat.is_empty() {
            for (i, d) in self.drones.iter().enumerate() {
                if let Some(r) = d.path.restart {
                    out.push(Progress {
                        drone: i as u32 + 1,
                        task: "path_repeat".into(),
                        label: "Repeat the flight path".into(),
                        steps: self
                            .path_repeat
                            .iter()
                            .map(|&e| self.events_c[e].label.clone())
                            .collect(),
                        done: r,
                        active: true,
                        spoiled: false,
                        count: 0,
                        max: None,
                        points: 0,
                    });
                }
            }
        }
        out
    }
}

/// the side a drone is wholly on: +1 / -1 once its centre is `r` past the
/// plane, else what it was
fn arm(side: f64, r: f64, was: i8) -> i8 {
    if side >= r {
        1
    } else if side <= -r {
        -1
    } else {
        was
    }
}

/// a foot at `p` is on the area (inside it, at its height)
fn on_area(a: &AreaT, p: Vec3, tol: f64) -> bool {
    (p.z - a.z).abs() <= tol && area_contains(&a.area, p)
}

/// how many feet that touch something are on the area
fn feet_on(a: &AreaT, snap: &Snapshot, tol: f64) -> usize {
    let c = &snap.contact;
    (0..4)
        .filter(|&f| c.feet_down[f] && on_area(a, c.feet[f], tol))
        .count()
}

#[allow(dead_code)]
fn aperture_top(a: &Aperture) -> f64 {
    match *a {
        Aperture::Circle { radius } => radius,
        Aperture::Rect { half_height, .. } => half_height,
        Aperture::Arch { height, .. } => height,
        Aperture::Sector { outer, .. } => outer,
    }
}
