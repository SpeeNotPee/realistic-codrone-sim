//! the rules file format (assets/courses/rules/*.json, `format: 1`): what a
//! mission scores, how the engine detects each task, the match timing and the
//! referee's manual entries. every task cites the manual. units: seconds,
//! metres, degrees (rules files hold no field geometry, only thresholds).
//!
//! ```text
//! events  - named detections built on the course's triggers:
//!           gate (through an aperture or over it, a direction), volume
//!           (through a large cube), through (enter one gate, leave by
//!           another: the tunnel), touchdown (come to rest on a landing area)
//! tasks   - what scores: takeoff, an event, a sequence of events, a phase of
//!           the solo flight path, the final landing, piece counts, a bonus
//!           computed from other tasks, holds, turns, distance scores, manual
//! path    - the solo piloting flight path: phases in order, repeat start
//! manual  - buttons for what a referee judges (red card, grounded, rulings)
//! engine  - thresholds of the detection (all assumed, with notes)
//! ```

use crate::course::{Cite, Source, SourceDoc};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// a number with where it came from
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Quantity {
    pub value: f64,
    /// "s", "m", "m/s", "deg", ...
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl Quantity {
    pub fn assumed(value: f64, unit: &str, note: &str) -> Quantity {
        Quantity {
            value,
            unit: Some(unit.into()),
            source: Some(Source::Assumed),
            cite: Vec::new(),
            note: Some(note.into()),
        }
    }
}

/// match length, start countdown, resets
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Timing {
    /// the match timer, s
    pub length: Quantity,
    /// the start countdown before the timer runs, s
    pub countdown: Quantity,
    /// the team may put the drone back at a legal start during the match
    /// (solo autonomous 4.1.3); the timer keeps running
    #[serde(default)]
    pub resets: bool,
    /// drills: the match ends early once each of these tasks is through
    /// (counted up to its max, or once without one; a distance task with
    /// every target measured)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub end_when_done: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// which way through a gate, relative to its trigger's normal
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    /// along the normal (the element's pass direction)
    #[default]
    Forward,
    /// against it
    Reverse,
    Any,
}

impl Direction {
    pub fn is_forward(&self) -> bool {
        *self == Direction::Forward
    }
}

/// where in a gate's plane the drone crossed
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Region {
    /// inside the aperture
    #[default]
    Aperture,
    /// above the aperture's top, within its width (over an arch)
    Over,
}

impl Region {
    pub fn is_aperture(&self) -> bool {
        *self == Region::Aperture
    }
}

/// how an event is detected
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Detector {
    /// the drone's centre crossed a Gate trigger's plane in `region` going
    /// `direction`, and then no part of the drone remains in the plane
    Gate {
        trigger: String,
        #[serde(default, skip_serializing_if = "Direction::is_forward")]
        direction: Direction,
        #[serde(default, skip_serializing_if = "Region::is_aperture")]
        region: Region,
    },
    /// all of the drone went in through one side of a Volume trigger and it
    /// left through one of the other sides
    Volume { trigger: String },
    /// in through the `enter` gate, out through the `exit` gate (both
    /// forward), without going back out through `enter` in between
    Through { enter: String, exit: String },
    /// the drone came to rest touching a Landing trigger's area
    Touchdown { trigger: String },
}

impl Detector {
    /// trigger ids this detector names
    pub fn triggers(&self) -> Vec<&str> {
        match self {
            Detector::Gate { trigger, .. }
            | Detector::Volume { trigger }
            | Detector::Touchdown { trigger } => vec![trigger.as_str()],
            Detector::Through { enter, exit } => vec![enter.as_str(), exit.as_str()],
        }
    }
}

/// a named detection the tasks refer to
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EventSpec {
    pub id: String,
    pub label: String,
    pub detect: Detector,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// what ends an attempt at a sequence early
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Strictness {
    /// any other scoring task done in between (spiral bonus 4.2.2)
    #[serde(default)]
    pub other_tasks: bool,
    /// crossing one of the sequence's own gates other than as the next step
    /// (out of order or the wrong direction; flight path 5.1.5)
    #[serde(default)]
    pub own_gates: bool,
    /// the drone touches one of the sequence's gates (flight path 5.1.5)
    #[serde(default)]
    pub touch: bool,
}

impl Strictness {
    pub fn is_lax(&self) -> bool {
        !(self.other_tasks || self.own_gates || self.touch)
    }
}

/// events in order
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Sequence {
    /// event ids, in order
    pub steps: Vec<String>,
    #[serde(default, skip_serializing_if = "Strictness::is_lax")]
    pub strict: Strictness,
    /// only counts in the last this many seconds of the match (5.1.5)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_seconds: Option<f64>,
    /// every step at this speed level (drills; Snapshot.speed_level)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_level: Option<u8>,
}

/// one phase of the flight path (see `FlightPath`)
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Phase {
    /// event ids, in order
    pub steps: Vec<String>,
}

/// what part of the drone has to touch a landing option's areas
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LandingContact {
    /// every foot that touches something is on the area (bullseye 3.1.14,
    /// pad 3.1.13)
    AllFeet,
    /// any part touches the area (cube top 3.1.15)
    AnyPart,
}

/// one way a final landing can score
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LandingOption {
    /// the outcome string ("pad", "cube", "bullseye", "large_cube", ...)
    pub id: String,
    pub label: String,
    pub points: i64,
    /// Landing triggers where it counts
    pub areas: Vec<String>,
    pub contact: LandingContact,
    /// the drone touches no other element (3.1.13)
    #[serde(default, skip_serializing_if = "is_false")]
    pub alone: bool,
    /// at most this many drones on each of the areas (5.1.6: 1 per cube)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_per_area: Option<u32>,
    /// at most this many drones with this outcome per match
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_drones: Option<u32>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

fn is_false(b: &bool) -> bool {
    !*b
}

/// the final landing, judged when the timer reaches 0 (3.1.12): landed
/// before 0, not touching the floor, no take off again, not upside down.
/// options are tried in order; list the highest points first (3.1.1.3)
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Landing {
    pub options: Vec<LandingOption>,
    /// the outcome when no option fits
    #[serde(default = "none_outcome")]
    pub none: String,
}

fn none_outcome() -> String {
    "none".into()
}

/// a count the game pieces keep (sim_core::PieceCounts)
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PieceCount {
    /// balls in the goal element with this id
    Goal(String),
    /// balls on or beyond a yellow segment and not in a goal (5.1.3)
    ScoringZone,
    /// bean bags no longer touching their high switch platform (5.1.4)
    BeanBagsCleared,
}

/// facing a world direction
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Heading {
    /// course yaw the nose points to, deg (180 = toward the pilot station)
    pub yaw: f64,
    /// deg either side
    pub tolerance: f64,
}

/// stay inside a Zone trigger
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Hold {
    pub zone: String,
    /// s, continuously
    pub seconds: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub heading: Option<Heading>,
    /// count whole seconds of the longest hold (up to `seconds`) instead of
    /// completed holds
    #[serde(default, skip_serializing_if = "is_false")]
    pub per_second: bool,
}

/// turn in place inside a Zone trigger
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Turn {
    pub zone: String,
    /// deg, one way
    pub degrees: f64,
}

/// where a distance is measured to
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Measure {
    /// horizontal distance from the drone's centre to the area's centre
    Center,
    /// from the drone's front (centre + bounding radius) to the zone's +x face
    FrontToFace,
}

/// when the distance is taken
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MeasureAt {
    /// the drone comes to rest on the ground
    Touchdown,
    /// the drone holds still (on the ground or in the air)
    Rest,
}

/// points by distance: `max_points` at 0, falling linearly to 0 at `zero_at`
/// (rounded). the task's count is the points; each target scores once
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DistanceScore {
    /// Landing or Zone triggers
    pub targets: Vec<String>,
    pub measure: Measure,
    pub at: MeasureAt,
    pub max_points: f64,
    /// m
    pub zero_at: f64,
    /// element ids: touching one first spends every target unscored (0)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub avoid: Vec<String>,
}

/// how a task is detected and counted
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TaskKind {
    /// lifted entirely off the ground after the timer started (3.1.2)
    Takeoff,
    /// each time the event happens
    Event(String),
    Sequence(Sequence),
    /// a phase of `Rules::path`
    Phase(Phase),
    /// the final landing (once per drone)
    Landing(Landing),
    /// a count the game pieces keep, read live and frozen when the timer
    /// reaches 0
    Pieces(PieceCount),
    /// the smallest count of these tasks (goal bonus 5.1.2); computed by
    /// `Rules::score`, never tallied
    MinOf(Vec<String>),
    Hold(Hold),
    Turn(Turn),
    Distance(DistanceScore),
    /// only manual entries count it
    Manual,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Task {
    pub id: String,
    pub label: String,
    /// points per count (unused by landings, whose options carry points)
    #[serde(default)]
    pub points: i64,
    /// most counts per match (None = unlimited)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<u32>,
    /// most counts per drone (5.1.5: one flight path per drone)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_per_drone: Option<u32>,
    /// only detected after this task was done once (drills)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after: Option<String>,
    pub kind: TaskKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// the solo flight path (3.3.2-3.3.4): phases in order; a missed or skipped
/// step spoils its phase (no points) and the team has to return to it;
/// after the last phase the path repeats once the `repeat` steps are done
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FlightPath {
    /// ids of `phase` tasks, in order
    pub phases: Vec<String>,
    /// event ids that start a repeated path after the last phase (fly over
    /// the red arch, 3.3.4). empty = the path is flown once
    #[serde(default)]
    pub repeat: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// what a manual entry does
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ManualEffect {
    /// the match scores 0 (red card 1.6.3)
    ZeroScore,
    /// the drone may not fly for the rest of the match: nothing more counts
    /// for it, no landing points (2.4.5)
    Grounded,
    /// add `value` (may be negative) to a task's count (a ruling)
    AdjustTask,
    /// set a drone's landing outcome (a ruling)
    SetOutcome,
    /// a foul or remark for the log, no score effect
    Notice,
}

/// a button for something a referee judges that the sim can't measure
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ManualRule {
    pub id: String,
    pub label: String,
    pub effect: ManualEffect,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// detection thresholds. none of them is in the manual
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EngineSettings {
    /// an impact faster than this is a crash, m/s
    pub crash_impact_speed: Quantity,
    /// slower than this the drone is at rest, m/s
    pub rest_speed: Quantity,
    /// how long it has to stay that slow to count as at rest, s
    pub rest_time: Quantity,
    /// a foot this close to a surface's height touches it, m
    pub surface_tolerance: Quantity,
    /// fields without a perimeter: the flight zone is the elements' extent
    /// plus this, m
    pub flight_zone_margin: Quantity,
}

impl Default for EngineSettings {
    fn default() -> EngineSettings {
        EngineSettings {
            crash_impact_speed: Quantity::assumed(
                1.5,
                "m/s",
                "faster than a firm landing (about 0.5 m/s) and slower than an emergency stop from 1 m (4.4 m/s)",
            ),
            rest_speed: Quantity::assumed(0.05, "m/s", "well under any commanded motion"),
            rest_time: Quantity::assumed(0.5, "s", "long enough to tell a touch from a stop"),
            surface_tolerance: Quantity::assumed(
                0.02,
                "m",
                "foot contact height slop: thin pads, mats and the contact solver's penetration",
            ),
            flight_zone_margin: Quantity::assumed(
                0.5,
                "m",
                "solo field flight zone = outer edges of the elements (manual 1.5.1); the element poses are their centres, so a margin covers their size",
            ),
        }
    }
}

/// a drill's main result, for personal bests
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ResultKind {
    /// the match score
    Score,
    /// match time when every `Timing::end_when_done` task was done
    Time,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Better {
    Higher,
    Lower,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DrillResult {
    pub kind: ResultKind,
    pub better: Better,
    pub label: String,
}

/// a rules file
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Rules {
    /// 1
    pub format: u32,
    /// solo_piloting, solo_autonomous, alliance, or the drill's id
    pub mission: String,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub season: Option<String>,
    /// version of this file
    pub version: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub description: String,
    /// the documents `cite` entries name
    #[serde(default)]
    pub sources: BTreeMap<String, SourceDoc>,
    /// drones in a match
    #[serde(default = "one")]
    pub drones: u32,
    pub timing: Timing,
    #[serde(default)]
    pub events: Vec<EventSpec>,
    pub tasks: Vec<Task>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path: Option<FlightPath>,
    #[serde(default)]
    pub manual: Vec<ManualRule>,
    #[serde(default)]
    pub engine: EngineSettings,
    /// drills: the main result for personal bests
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub result: Option<DrillResult>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

fn one() -> u32 {
    1
}

impl Rules {
    pub fn task(&self, id: &str) -> Option<&Task> {
        self.tasks.iter().find(|t| t.id == id)
    }

    pub fn event(&self, id: &str) -> Option<&EventSpec> {
        self.events.iter().find(|e| e.id == id)
    }

    pub fn manual_rule(&self, id: &str) -> Option<&ManualRule> {
        self.manual.iter().find(|m| m.id == id)
    }
}
