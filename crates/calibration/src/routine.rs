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

    /// unique phase and segment ids, format, ranges. owner L fills in the
    /// rest of the checks (area excursions, height limits)
    pub fn check(&self) -> Result<(), String> {
        if self.format > FORMAT {
            return Err(format!(
                "routine format {} is newer than {FORMAT}",
                self.format
            ));
        }
        let mut seen = std::collections::BTreeSet::new();
        for p in &self.phases {
            if !seen.insert(p.id.clone()) {
                return Err(format!("phase id {} used twice", p.id));
            }
            let mut segs = std::collections::BTreeSet::new();
            for s in &p.segments {
                if !segs.insert(s.id.clone()) {
                    return Err(format!("segment id {}.{} used twice", p.id, s.id));
                }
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
