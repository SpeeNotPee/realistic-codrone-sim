//! scoring rules as data, the score calculator and the scoring engine.
//! owner S.
//!
//! - `rules`: the rules file format (`Rules`, typed, json schema derived)
//! - `Rules::score`: a tally to points, the way the official online
//!   calculator adds them (caps, landing options, computed bonuses)
//! - `engine`: the `Scorer`, fed one `Snapshot` per drone per tick plus the
//!   piece counts; detects gate passes, fly-throughs, sequences, phases,
//!   landings, holds, net contact, out of bounds and crashes
//!
//! task ids of the official missions are pinned in the M5 contract (the
//! calculator test cases use them)

pub mod engine;
mod geometry;
pub mod rules;

pub use engine::{
    Bounds, EventKind, ManualEntry, Progress, ScoreEvent, Scorer, ScorerSetup, Stage, TimelinePoint,
};
pub use rules::{
    Better, Detector, Direction, DistanceScore, DrillResult, EngineSettings, EventSpec, FlightPath,
    Heading, Hold, Landing, LandingContact, LandingOption, ManualEffect, ManualRule, Measure,
    MeasureAt, Phase, PieceCount, Quantity, Region, ResultKind, Rules, Sequence, Strictness, Task,
    TaskKind, Timing, Turn,
};

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// how often each task was done and how each once-per-match task ended,
/// the way a referee's score sheet (or the official calculator) counts
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Tally {
    /// task id -> times done (per drone summed)
    pub counts: BTreeMap<String, u32>,
    /// task id -> outcome of each drone ("pad", "bullseye", "cube", ...)
    pub outcomes: BTreeMap<String, Vec<String>>,
}

impl Tally {
    pub fn count(&self, task: &str) -> u32 {
        self.counts.get(task).copied().unwrap_or(0)
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ScoreLine {
    pub task: String,
    pub label: String,
    pub points: i64,
}

/// one line per task (in the rules' order), plus a red card line that
/// takes the total to 0. the lines always add up to `total`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ScoreBreakdown {
    pub total: i64,
    pub lines: Vec<ScoreLine>,
}

impl ScoreBreakdown {
    /// points of one task's line
    pub fn points(&self, task: &str) -> i64 {
        self.lines
            .iter()
            .filter(|l| l.task == task)
            .map(|l| l.points)
            .sum()
    }
}

/// the task id of a red card line in a breakdown
pub const ZERO_SCORE_LINE: &str = "zero_score";

impl Rules {
    /// parse and check a rules file
    pub fn parse(text: &str) -> Result<Rules, String> {
        let de = &mut serde_json::Deserializer::from_str(text);
        let rules: Rules =
            serde_path_to_error::deserialize(de).map_err(|e| format!("{}: {}", e.path(), e))?;
        let problems = check(&rules);
        if problems.is_empty() {
            Ok(rules)
        } else {
            Err(problems.join("\n"))
        }
    }

    /// read a rules file
    pub fn load(path: &std::path::Path) -> Result<Rules, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Rules::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// canonical pretty json (2 space indent, trailing newline); parse gives
    /// the same rules back
    pub fn to_json(&self) -> String {
        let mut s = serde_json::to_string_pretty(self).unwrap_or_default();
        s.push('\n');
        s
    }

    /// match length, s
    pub fn length(&self) -> f64 {
        self.timing.length.value
    }

    /// the score a tally earns under these rules: counts times points with
    /// each task's cap, landing outcomes with their per-outcome caps,
    /// computed bonuses, and a red card (zero score) last
    pub fn score(&self, tally: &Tally) -> ScoreBreakdown {
        let mut lines = Vec::with_capacity(self.tasks.len() + 1);
        for task in &self.tasks {
            let (points, label) = match &task.kind {
                TaskKind::Landing(l) => landing_points(task, l, tally),
                TaskKind::MinOf(ids) => {
                    let n = ids
                        .iter()
                        .map(|id| self.task(id).map_or(0, |t| capped(t, tally.count(&t.id))))
                        .min()
                        .unwrap_or(0);
                    let n = task.max.map_or(n, |m| n.min(m));
                    (
                        i64::from(n) * task.points,
                        format!("{} ({} x {})", task.label, task.points, n),
                    )
                }
                _ => {
                    let n = capped(task, tally.count(&task.id));
                    (i64::from(n) * task.points, counted_label(&task.label, n))
                }
            };
            lines.push(ScoreLine {
                task: task.id.clone(),
                label,
                points,
            });
        }
        let subtotal: i64 = lines.iter().map(|l| l.points).sum();
        if let Some(m) = self
            .manual
            .iter()
            .find(|m| m.effect == ManualEffect::ZeroScore && tally.count(&m.id) > 0)
        {
            lines.push(ScoreLine {
                task: ZERO_SCORE_LINE.into(),
                label: m.label.clone(),
                points: -subtotal,
            });
            return ScoreBreakdown { total: 0, lines };
        }
        ScoreBreakdown {
            total: subtotal,
            lines,
        }
    }
}

impl Default for Rules {
    /// no tasks: free flight with a timer
    fn default() -> Rules {
        Rules {
            format: 1,
            mission: "free_flight".into(),
            name: "Free flight".into(),
            season: None,
            version: "1.0.0".into(),
            description: String::new(),
            sources: BTreeMap::new(),
            drones: 1,
            timing: Timing {
                length: Quantity::assumed(60.0, "s", "a solo piloting match's length"),
                countdown: Quantity::assumed(3.0, "s", "a short start countdown"),
                resets: true,
                end_when_done: Vec::new(),
                cite: Vec::new(),
                note: None,
            },
            events: Vec::new(),
            tasks: Vec::new(),
            path: None,
            manual: Vec::new(),
            engine: EngineSettings::default(),
            result: None,
            cite: Vec::new(),
            note: None,
        }
    }
}

fn capped(task: &Task, n: u32) -> u32 {
    task.max.map_or(n, |m| n.min(m))
}

fn counted_label(label: &str, n: u32) -> String {
    if n == 1 {
        label.to_string()
    } else {
        format!("{label} x{n}")
    }
}

/// landing points: each drone's outcome, the per-outcome caps (one drone
/// per cube), then the task's cap keeps the best ones
fn landing_points(task: &Task, l: &Landing, tally: &Tally) -> (i64, String) {
    let mut taken: BTreeMap<&str, u32> = BTreeMap::new();
    let mut won: Vec<(i64, &str)> = Vec::new();
    for out in tally.outcomes.get(&task.id).into_iter().flatten() {
        let Some(opt) = l.options.iter().find(|o| &o.id == out) else {
            continue;
        };
        let n = taken.entry(opt.id.as_str()).or_default();
        if opt.max_drones.is_some_and(|m| *n >= m) {
            continue;
        }
        *n += 1;
        won.push((opt.points, opt.id.as_str()));
    }
    // highest first (3.1.1.3: the higher value when in doubt)
    won.sort_by_key(|w| std::cmp::Reverse(w.0));
    if let Some(m) = task.max {
        won.truncate(m as usize);
    }
    let points = won.iter().map(|w| w.0).sum();
    let label = if won.is_empty() {
        task.label.clone()
    } else {
        let names: Vec<&str> = won.iter().map(|w| w.1).collect();
        format!("{} ({})", task.label, names.join(", "))
    };
    (points, label)
}

/// every trigger id a rules file names (sorted, no repeats), for the course
/// validator: each must be offered by some element of the course
pub fn referenced_triggers(rules: &Rules) -> Vec<String> {
    let mut out = BTreeSet::new();
    for e in &rules.events {
        for t in e.detect.triggers() {
            out.insert(t.to_string());
        }
    }
    for task in &rules.tasks {
        match &task.kind {
            TaskKind::Landing(l) => {
                for o in &l.options {
                    out.extend(o.areas.iter().cloned());
                }
            }
            TaskKind::Hold(h) => {
                out.insert(h.zone.clone());
            }
            TaskKind::Turn(t) => {
                out.insert(t.zone.clone());
            }
            TaskKind::Distance(d) => out.extend(d.targets.iter().cloned()),
            _ => {}
        }
    }
    out.into_iter().collect()
}

/// element ids a rules file names directly (goals, elements to avoid)
pub fn referenced_elements(rules: &Rules) -> Vec<String> {
    let mut out = BTreeSet::new();
    for task in &rules.tasks {
        match &task.kind {
            TaskKind::Pieces(PieceCount::Goal(g)) => {
                out.insert(g.clone());
            }
            TaskKind::Distance(d) => out.extend(d.avoid.iter().cloned()),
            _ => {}
        }
    }
    out.into_iter().collect()
}

/// problems inside a rules file (unknown ids, repeats, empty sequences).
/// empty = fine
pub fn check(rules: &Rules) -> Vec<String> {
    let mut p = Vec::new();
    if rules.format != 1 {
        p.push(format!("format {} is not supported (1)", rules.format));
    }
    let mut ids = BTreeSet::new();
    for e in &rules.events {
        if !ids.insert(e.id.as_str()) {
            p.push(format!("events: '{}' is listed twice", e.id));
        }
        if e.detect.triggers().iter().any(|t| t.is_empty()) {
            p.push(format!("events.{}: empty trigger id", e.id));
        }
    }
    let events: BTreeSet<&str> = rules.events.iter().map(|e| e.id.as_str()).collect();
    let mut tasks = BTreeSet::new();
    for t in &rules.tasks {
        if !tasks.insert(t.id.as_str()) {
            p.push(format!("tasks: '{}' is listed twice", t.id));
        }
    }
    for m in &rules.manual {
        if !tasks.insert(m.id.as_str()) {
            p.push(format!("manual: '{}' repeats a task or manual id", m.id));
        }
    }
    let need_event = |p: &mut Vec<String>, at: &str, id: &str| {
        if !events.contains(id) {
            p.push(format!("{at}: no event '{id}'"));
        }
    };
    for t in &rules.tasks {
        let at = format!("tasks.{}", t.id);
        match &t.kind {
            TaskKind::Event(e) => need_event(&mut p, &at, e),
            TaskKind::Sequence(s) => {
                if s.steps.is_empty() {
                    p.push(format!("{at}: a sequence needs steps"));
                }
                for e in &s.steps {
                    need_event(&mut p, &at, e);
                }
            }
            TaskKind::Phase(ph) => {
                if ph.steps.is_empty() {
                    p.push(format!("{at}: a phase needs steps"));
                }
                for e in &ph.steps {
                    need_event(&mut p, &at, e);
                }
                if !rules
                    .path
                    .as_ref()
                    .is_some_and(|path| path.phases.contains(&t.id))
                {
                    p.push(format!("{at}: a phase task must be listed in path.phases"));
                }
            }
            TaskKind::Landing(l) if l.options.is_empty() => {
                p.push(format!("{at}: a landing needs options"));
            }
            TaskKind::MinOf(list) => {
                for id in list {
                    if rules.task(id).is_none() {
                        p.push(format!("{at}: no task '{id}'"));
                    }
                }
            }
            TaskKind::Distance(d) if d.zero_at.is_nan() || d.zero_at <= 0.0 => {
                p.push(format!("{at}: zero_at must be > 0"));
            }
            TaskKind::Hold(h) if h.seconds.is_nan() || h.seconds <= 0.0 => {
                p.push(format!("{at}: seconds must be > 0"));
            }
            TaskKind::Turn(tu) if tu.degrees.is_nan() || tu.degrees <= 0.0 => {
                p.push(format!("{at}: degrees must be > 0"));
            }
            _ => {}
        }
        if let Some(a) = &t.after
            && rules.task(a).is_none()
        {
            p.push(format!("{at}.after: no task '{a}'"));
        }
    }
    if let Some(path) = &rules.path {
        for ph in &path.phases {
            match rules.task(ph).map(|t| &t.kind) {
                Some(TaskKind::Phase(_)) => {}
                _ => p.push(format!("path.phases: '{ph}' is not a phase task")),
            }
        }
        for e in &path.repeat {
            need_event(&mut p, "path.repeat", e);
        }
    }
    for id in &rules.timing.end_when_done {
        if rules.task(id).is_none() {
            p.push(format!("timing.end_when_done: no task '{id}'"));
        }
    }
    let len = rules.timing.length.value;
    if len.is_nan() || len <= 0.0 {
        p.push("timing.length must be > 0".into());
    }
    if rules.timing.countdown.value.is_nan() || rules.timing.countdown.value < 0.0 {
        p.push("timing.countdown must be >= 0".into());
    }
    p
}
