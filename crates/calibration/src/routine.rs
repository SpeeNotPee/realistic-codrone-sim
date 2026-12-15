//! the calibration routine as data (assets/calibration/routine.json): the
//! phases and segments the recorder flies (codrone_sim.record, python) and
//! the synthesizer replays in the sim (synth.rs). both read the same file,
//! so a sim-made session has the same segments as a real one.
//!
//! owner: log format (M6 agent L). types are pinned by the groundwork; new
//! fields need `#[serde(default)]` so older routine files still load.

use serde::{Deserialize, Serialize};

/// routine.json "format"
pub const FORMAT: u32 = 1;

/// the bundled routine file
pub const BUNDLED: &str = include_str!("../../../assets/calibration/routine.json");

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Routine {
    pub format: u32,
    pub name: String,
    /// m, the open floor the routine needs (x along the takeoff heading, y)
    pub area_m: [f64; 2],
    /// what the team needs before starting (shown by the recorder)
    #[serde(default)]
    pub checklist: Vec<String>,
    pub phases: Vec<Phase>,
}

/// one phase: a flight from takeoff to landing (flight = true), or a no-fly
/// capture block. the recorder runs phases one at a time, each with its own go
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Phase {
    /// unique, used on the command line: `codrone-sim record fly --phase <id>`
    pub id: String,
    pub title: String,
    /// shown before the go: where to put the drone, what to watch
    #[serde(default)]
    pub instructions: String,
    pub flight: bool,
    /// % from State; the recorder refuses to start below this
    #[serde(default)]
    pub min_battery: f64,
    pub segments: Vec<Segment>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Segment {
    /// unique within the phase; the session's segment id is "<phase>.<id>"
    pub id: String,
    #[serde(flatten)]
    pub kind: SegmentKind,
}

/// stick axis of a step input
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    Roll,
    Pitch,
    Yaw,
    Throttle,
}

/// position move direction in the takeoff frame
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    Forward,
    Backward,
    Left,
    Right,
    Up,
    Down,
}

/// what a capture block records
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CaptureKind {
    Color,
    Range,
    Controller,
}

/// what a segment does. the recorder maps each to codrone_edu calls; the
/// synthesizer to the packets those calls send. (no deny_unknown_fields:
/// serde doesn't support it through the flatten in Segment)
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SegmentKind {
    /// drone.takeoff()
    Takeoff,
    /// drone.land()
    Land,
    /// sticks centred for this long (hover in place), or until the battery
    /// falls to `until_battery` %
    Hover {
        duration_s: f64,
        #[serde(default)]
        until_battery: Option<f64>,
    },
    /// speed level 1..3 (drone.speed_change)
    Speed { level: u8 },
    /// one stick held at `amount` (-100..100) for `duration_s`, then centred
    /// and left alone for `rest_s` (the coast and settle are part of the segment)
    Step {
        axis: Axis,
        amount: i8,
        duration_s: f64,
        rest_s: f64,
    },
    /// a position move (move_forward and friends), then `rest_s` of hover
    Move {
        direction: Direction,
        distance_cm: f64,
        speed_m_s: f64,
        #[serde(default)]
        rest_s: f64,
    },
    /// turn by `degrees` (positive left), then `rest_s` of hover
    Turn {
        degrees: f64,
        #[serde(default)]
        rest_s: f64,
    },
    /// after a landing: the person measures the landing point from the
    /// takeoff mark and types it in (session TruthRecord for `move_segment`)
    Truth { move_segment: String },
    /// a no-fly capture: prompt with `prompt`, then record for `duration_s`.
    /// params end up in the session's CaptureRecord (surface, distance_cm, ...)
    Capture {
        capture: CaptureKind,
        label: String,
        prompt: String,
        duration_s: f64,
        #[serde(default)]
        params: std::collections::BTreeMap<String, serde_json::Value>,
    },
}

impl Routine {
    /// the bundled routine
    pub fn bundled() -> Routine {
        Routine::parse(BUNDLED).expect("bundled routine is valid")
    }

    /// parses and checks a routine file (unique ids, sane values)
    pub fn parse(text: &str) -> Result<Routine, String> {
        let r: Routine = serde_json::from_str(text).map_err(|e| e.to_string())?;
        r.check()?;
        Ok(r)
    }

    /// format, unique ids, sane values and the hard limits (see
    /// `check_with`), judged against the bundled default profile's
    /// published speeds
    pub fn check(&self) -> Result<(), String> {
        self.check_with(&Limits::cde_default())
    }

    /// the checks with explicit limits:
    /// - ids unique, non-empty, without '.' or ',' (session ids are
    ///   "<phase>.<segment>" and land in csv cells)
    /// - a flight phase is one flight: takeoff first, one land, only truth
    ///   segments after it, no captures; min_battery at least 40 %
    /// - no hover runs below the owner's 35 % floor
    /// - the predicted path (`Phase::predict`) stays within 1.0 m of the
    ///   start point in x and in y and between 0.4 and 2.0 m high
    /// - the first throttle pulse of a phase stays in that height window
    ///   with either throttle stick sign (unverified on hardware)
    /// - a no-fly phase holds captures only
    pub fn check_with(&self, lim: &Limits) -> Result<(), String> {
        if self.format > FORMAT {
            return Err(format!(
                "routine format {} is newer than {FORMAT}",
                self.format
            ));
        }
        if !self.area_m.iter().all(|a| a.is_finite() && *a > 0.0) {
            return Err(format!("area_m {:?} must be positive", self.area_m));
        }
        let mut seen = std::collections::BTreeSet::new();
        for p in &self.phases {
            if !seen.insert(p.id.clone()) {
                return Err(format!("phase id {} used twice", p.id));
            }
            check_id(&p.id).map_err(|e| format!("phase id '{}': {e}", p.id))?;
            let mut segs = std::collections::BTreeSet::new();
            for s in &p.segments {
                if !segs.insert(s.id.clone()) {
                    return Err(format!("segment id {}.{} used twice", p.id, s.id));
                }
                check_id(&s.id).map_err(|e| format!("segment id '{}.{}': {e}", p.id, s.id))?;
            }
        }
        for p in &self.phases {
            for s in &p.segments {
                check_values(s, lim).map_err(|e| format!("{}: {e}", segment_id(&p.id, &s.id)))?;
            }
            if p.flight {
                check_flight(p, lim)?;
            } else if let Some(s) = p
                .segments
                .iter()
                .find(|s| !matches!(s.kind, SegmentKind::Capture { .. }))
            {
                return Err(format!(
                    "{}: only capture segments in a no-fly phase",
                    segment_id(&p.id, &s.id)
                ));
            }
        }
        Ok(())
    }

    pub fn phase(&self, id: &str) -> Option<&Phase> {
        self.phases.iter().find(|p| p.id == id)
    }
}

/// the session segment id of a routine segment
pub fn segment_id(phase: &str, segment: &str) -> String {
    format!("{phase}.{segment}")
}

// the routine's hard limits (contract section 5). they are rules for the
// routine, not properties of a drone, so they live here and not in a profile

/// m, predicted peak distance from the phase's start point, in x and in y.
/// leaves 0.5 m of a 3 x 3 m area around the drone (0.2 m inside the
/// recorder's boundary stop at half-width minus 0.3 m)
pub const MAX_EXCURSION_M: f64 = 1.0;
/// m, lowest predicted height in flight (above the 0.25 m auto-land height)
pub const MIN_HEIGHT_M: f64 = 0.4;
/// m, highest predicted height (the recorder's height stop)
pub const MAX_HEIGHT_M: f64 = 2.0;
/// s, assumed coast after a pulse ends, added to its length in the prediction
/// (the drone keeps going while the velocity setpoint brakes)
pub const COAST_S: f64 = 0.5;
/// %, a flight phase may not start below this
pub const MIN_START_BATTERY: f64 = 40.0;
/// %, the owner's floor: no hover runs below this
pub const BATTERY_FLOOR: f64 = 35.0;
/// s, rest after each pulse so the coast and settle are recorded (drag data)
pub const MIN_REST_S: f64 = 2.5;
/// m, slack for float sums when comparing against the limits
const LIMIT_EPS: f64 = 1e-9;

/// what the hard limits are checked against: the drone's speeds (from a
/// profile, file units) plus the routine rules above
#[derive(Clone, Debug, PartialEq)]
pub struct Limits {
    /// m/s, horizontal speed at full stick at S3
    pub top_speed: f64,
    /// share of the top speeds at S1, S2, S3
    pub speed_levels: [f64; 3],
    /// m/s, climb rate at full throttle at S3
    pub top_climb_speed: f64,
    /// deg/s, yaw rate at full yaw stick at S3
    pub top_yaw_rate: f64,
    /// +1: positive yaw stick turns left
    pub yaw_stick_sign: f64,
    /// +1: positive throttle climbs
    pub throttle_stick_sign: f64,
    /// m, where takeoff settles
    pub takeoff_height: f64,
    /// m/s, position move speeds the firmware accepts
    pub move_speed_range: [f64; 2],
    pub coast_s: f64,
    pub max_excursion_m: f64,
    pub min_height_m: f64,
    pub max_height_m: f64,
    pub min_start_battery: f64,
    pub battery_floor: f64,
    pub min_rest_s: f64,
}

impl Limits {
    /// the speeds of a profile plus the routine rules
    pub fn from_profile(profile: &sim_core::Profile) -> Result<Limits, String> {
        let get = |key: &str, n: usize| -> Result<Vec<f64>, String> {
            let p = profile
                .params
                .get(key)
                .ok_or_else(|| format!("profile has no {key}"))?;
            if p.value.len() != n {
                return Err(format!("{key}: {} values, wanted {n}", p.value.len()));
            }
            Ok(p.value.clone())
        };
        let one = |key: &str| get(key, 1).map(|v| v[0]);
        let levels = get("firmware.speed_levels", 3)?;
        let moves = get("firmware.move_speed_range", 2)?;
        Ok(Limits {
            top_speed: one("firmware.top_speed")?,
            speed_levels: [levels[0], levels[1], levels[2]],
            top_climb_speed: one("firmware.top_climb_speed")?,
            top_yaw_rate: one("firmware.top_yaw_rate")?,
            yaw_stick_sign: one("firmware.yaw_stick_sign")?,
            throttle_stick_sign: one("firmware.throttle_stick_sign")?,
            takeoff_height: one("firmware.takeoff_height")?,
            move_speed_range: [moves[0], moves[1]],
            coast_s: COAST_S,
            max_excursion_m: MAX_EXCURSION_M,
            min_height_m: MIN_HEIGHT_M,
            max_height_m: MAX_HEIGHT_M,
            min_start_battery: MIN_START_BATTERY,
            battery_floor: BATTERY_FLOOR,
            min_rest_s: MIN_REST_S,
        })
    }

    /// against the bundled profiles/cde-default.toml (published top speed
    /// and speed levels)
    pub fn cde_default() -> Limits {
        Limits::from_profile(&sim_core::Profile::cde_default())
            .expect("the default profile has the firmware speeds")
    }

    /// share of the top speeds at a level; unknown (no speed segment yet)
    /// counts as the fastest level
    fn share(&self, level: Option<u8>) -> f64 {
        let l = level.unwrap_or(3).clamp(1, 3);
        self.speed_levels[usize::from(l) - 1]
    }
}

/// predicted pose at the end of a segment, takeoff frame: x along the
/// takeoff heading, y left, z up, m; heading in deg, positive left
#[derive(Clone, Debug, PartialEq)]
pub struct PredictedPoint {
    pub segment: String,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub heading_deg: f64,
    pub airborne: bool,
}

impl Phase {
    /// dead reckoning of the phase with the crude model the hard limits use:
    /// a pulse moves at its full speed (top speed x level share x amount)
    /// for its length plus `coast_s`, a move goes exactly its distance, a
    /// turn exactly its angle. steps before any speed segment count at S3.
    /// one point per segment, at its end (the peak of a monotonic segment)
    pub fn predict(&self, lim: &Limits) -> Vec<PredictedPoint> {
        let (mut x, mut y, mut z, mut heading) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
        let mut level: Option<u8> = None;
        let mut airborne = false;
        let mut out = Vec::with_capacity(self.segments.len());
        for s in &self.segments {
            // body frame displacement (forward, left)
            let mut local = (0.0, 0.0);
            match &s.kind {
                SegmentKind::Takeoff => {
                    airborne = true;
                    z = lim.takeoff_height;
                }
                SegmentKind::Land => {
                    airborne = false;
                    z = 0.0;
                }
                SegmentKind::Speed { level: l } => level = Some(*l),
                SegmentKind::Step {
                    axis,
                    amount,
                    duration_s,
                    ..
                } => {
                    let frac = f64::from(*amount) / 100.0 * lim.share(level);
                    let reach = duration_s + lim.coast_s;
                    match axis {
                        Axis::Pitch => local.0 = lim.top_speed * frac * reach,
                        // positive roll is right, -y
                        Axis::Roll => local.1 = -lim.top_speed * frac * reach,
                        Axis::Yaw => {
                            heading += lim.yaw_stick_sign * lim.top_yaw_rate * frac * duration_s
                        }
                        Axis::Throttle => {
                            z += lim.throttle_stick_sign * lim.top_climb_speed * frac * reach
                        }
                    }
                }
                SegmentKind::Move {
                    direction,
                    distance_cm,
                    ..
                } => {
                    let d = distance_cm / 100.0;
                    match direction {
                        Direction::Forward => local.0 = d,
                        Direction::Backward => local.0 = -d,
                        Direction::Left => local.1 = d,
                        Direction::Right => local.1 = -d,
                        Direction::Up => z += d,
                        Direction::Down => z -= d,
                    }
                }
                SegmentKind::Turn { degrees, .. } => heading += degrees,
                SegmentKind::Hover { .. }
                | SegmentKind::Truth { .. }
                | SegmentKind::Capture { .. } => {}
            }
            if local != (0.0, 0.0) {
                let (sin, cos) = heading.to_radians().sin_cos();
                x += local.0 * cos - local.1 * sin;
                y += local.0 * sin + local.1 * cos;
            }
            out.push(PredictedPoint {
                segment: s.id.clone(),
                x,
                y,
                z,
                heading_deg: heading,
                airborne,
            });
        }
        out
    }
}

fn check_id(id: &str) -> Result<(), String> {
    if id.is_empty() {
        return Err("empty".into());
    }
    if id.contains(['.', ',', '"']) || id.chars().any(char::is_whitespace) {
        return Err("no '.', ',', quotes or spaces".into());
    }
    Ok(())
}

fn finite_positive(what: &str, v: f64) -> Result<(), String> {
    if v.is_finite() && v > 0.0 {
        Ok(())
    } else {
        Err(format!("{what} {v} must be a positive number"))
    }
}

fn finite_non_negative(what: &str, v: f64) -> Result<(), String> {
    if v.is_finite() && v >= 0.0 {
        Ok(())
    } else {
        Err(format!("{what} {v} must be 0 or more"))
    }
}

/// value ranges of one segment, whatever phase it is in
fn check_values(s: &Segment, lim: &Limits) -> Result<(), String> {
    match &s.kind {
        SegmentKind::Takeoff | SegmentKind::Land | SegmentKind::Truth { .. } => Ok(()),
        SegmentKind::Hover {
            duration_s,
            until_battery,
        } => {
            finite_positive("duration_s", *duration_s)?;
            match until_battery {
                Some(b) if !(b.is_finite() && *b >= lim.battery_floor && *b <= 100.0) => Err(
                    format!("until_battery {b} %: the floor is {} %", lim.battery_floor),
                ),
                _ => Ok(()),
            }
        }
        SegmentKind::Speed { level } => {
            if (1..=3).contains(level) {
                Ok(())
            } else {
                Err(format!("speed level {level}, must be 1 to 3"))
            }
        }
        SegmentKind::Step {
            amount,
            duration_s,
            rest_s,
            ..
        } => {
            if *amount == 0 || !(-100..=100).contains(amount) {
                return Err(format!("step amount {amount}, must be -100..100 and not 0"));
            }
            finite_positive("duration_s", *duration_s)?;
            if !(rest_s.is_finite() && *rest_s >= lim.min_rest_s) {
                return Err(format!(
                    "rest_s {rest_s} after a pulse, at least {} s",
                    lim.min_rest_s
                ));
            }
            Ok(())
        }
        SegmentKind::Move {
            distance_cm,
            speed_m_s,
            rest_s,
            ..
        } => {
            finite_positive("distance_cm", *distance_cm)?;
            let [lo, hi] = lim.move_speed_range;
            if !(speed_m_s.is_finite() && *speed_m_s >= lo && *speed_m_s <= hi) {
                return Err(format!("move speed {speed_m_s} m/s, must be {lo} to {hi}"));
            }
            finite_non_negative("rest_s", *rest_s)
        }
        SegmentKind::Turn { degrees, rest_s } => {
            if !(degrees.is_finite() && *degrees != 0.0 && degrees.abs() <= 360.0) {
                return Err(format!("turn {degrees} deg, must be -360..360 and not 0"));
            }
            finite_non_negative("rest_s", *rest_s)
        }
        SegmentKind::Capture {
            label, duration_s, ..
        } => {
            if label.is_empty() {
                return Err("capture without a label".into());
            }
            finite_positive("duration_s", *duration_s)
        }
    }
}

/// the throttle stick sign has never been checked on the real drone, so the
/// first throttle pulse of a phase must keep the height window either way:
/// a reversed sign then shows on a pulse too small to reach the floor
fn check_first_throttle(p: &Phase, lim: &Limits) -> Result<(), String> {
    let mut level = None;
    for s in &p.segments {
        match &s.kind {
            SegmentKind::Speed { level: l } => level = Some(*l),
            SegmentKind::Step {
                axis: Axis::Throttle,
                amount,
                duration_s,
                ..
            } => {
                let d = lim.top_climb_speed * lim.share(level) * f64::from(*amount).abs() / 100.0
                    * (duration_s + lim.coast_s);
                let (lo, hi) = (lim.takeoff_height - d, lim.takeoff_height + d);
                if lo < lim.min_height_m - LIMIT_EPS || hi > lim.max_height_m + LIMIT_EPS {
                    return Err(format!(
                        "{}: the first throttle pulse ({d:.2} m) must stay within {:.1} to {:.1} m \
                         with either stick sign (the sign is unverified); start with a smaller one",
                        segment_id(&p.id, &s.id),
                        lim.min_height_m,
                        lim.max_height_m
                    ));
                }
                return Ok(());
            }
            _ => {}
        }
    }
    Ok(())
}

/// one flight: structure, battery and the predicted path
fn check_flight(p: &Phase, lim: &Limits) -> Result<(), String> {
    let id = &p.id;
    if !(p.min_battery.is_finite() && p.min_battery >= lim.min_start_battery) {
        return Err(format!(
            "phase {id}: min_battery {} % is below {} %",
            p.min_battery, lim.min_start_battery
        ));
    }
    if !matches!(
        p.segments.first().map(|s| &s.kind),
        Some(SegmentKind::Takeoff)
    ) {
        return Err(format!("phase {id}: a flight phase starts with takeoff"));
    }
    let count = |f: fn(&SegmentKind) -> bool| p.segments.iter().filter(|s| f(&s.kind)).count();
    let takeoffs = count(|k| matches!(k, SegmentKind::Takeoff));
    let lands = count(|k| matches!(k, SegmentKind::Land));
    if takeoffs != 1 || lands != 1 {
        return Err(format!(
            "phase {id}: one flight per phase, one takeoff and one land (has {takeoffs} and {lands})"
        ));
    }
    let land = p
        .segments
        .iter()
        .position(|s| matches!(s.kind, SegmentKind::Land))
        .unwrap_or(0);
    for (i, s) in p.segments.iter().enumerate() {
        let sid = segment_id(id, &s.id);
        match &s.kind {
            SegmentKind::Capture { .. } => {
                return Err(format!("{sid}: a capture in a flight phase"));
            }
            SegmentKind::Truth { move_segment } => {
                if i < land {
                    return Err(format!("{sid}: truth comes after the land"));
                }
                let is_move = p
                    .segments
                    .iter()
                    .any(|m| &m.id == move_segment && matches!(m.kind, SegmentKind::Move { .. }));
                if !is_move {
                    return Err(format!(
                        "{sid}: truth for '{move_segment}', which is not a move in this phase"
                    ));
                }
            }
            _ if i > land => {
                return Err(format!("{sid}: only truth segments may follow the land"));
            }
            _ => {}
        }
    }
    check_first_throttle(p, lim)?;
    for pt in p.predict(lim) {
        let sid = segment_id(id, &pt.segment);
        let max = lim.max_excursion_m + LIMIT_EPS;
        for (axis, v) in [("x", pt.x), ("y", pt.y)] {
            if v.abs() > max {
                return Err(format!(
                    "{sid}: predicted {v:.2} m from the start point in {axis}, the limit is {:.1} m",
                    lim.max_excursion_m
                ));
            }
        }
        if pt.airborne
            && (pt.z < lim.min_height_m - LIMIT_EPS || pt.z > lim.max_height_m + LIMIT_EPS)
        {
            return Err(format!(
                "{sid}: predicted height {:.2} m, outside {:.1} to {:.1} m",
                pt.z, lim.min_height_m, lim.max_height_m
            ));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_routine_parses_with_typed_segments() {
        let r = Routine::bundled();
        assert!(!r.phases.is_empty());
        let hover = r.phase("hover").expect("a hover phase");
        assert!(hover.flight);
        assert!(
            hover
                .segments
                .iter()
                .any(|s| matches!(s.kind, SegmentKind::Hover { .. }))
        );
        // and it survives a json round trip
        let text = serde_json::to_string(&r).unwrap();
        assert_eq!(Routine::parse(&text).unwrap(), r);
    }

    #[test]
    fn duplicate_ids_are_refused() {
        let bad = r#"{"format":1,"name":"x","area_m":[3,3],"phases":[
            {"id":"a","title":"a","flight":true,"segments":[{"id":"t","kind":"takeoff"},{"id":"t","kind":"land"}]}]}"#;
        assert!(Routine::parse(bad).unwrap_err().contains("used twice"));
    }
}
