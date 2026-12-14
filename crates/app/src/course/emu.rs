//! the one adapter between the app and the emulator's course and match api
//! (device-emulator, owner S, M5 contract section 4). `SimLink`'s course and
//! match passthroughs call these; nothing else in the app touches that api,
//! so an api change lands in this file only.
//!
//! the emulator runs the match (courses::matchflow and the scorer on the
//! physics thread); `view_of` turns its `MatchState` into what the app
//! shows, for the drone the app flies.

use courses::LoadedCourse;
use courses::matchflow::{MatchOptions, MatchPhase, MatchState};
use courses::scoring::{Better, ManualEffect, ManualEntry, Rules, ScoreBreakdown};
use device_emulator::Emulator;
use sim_core::{PiecesSnapshot, World};

/// how a match starts (the app's side of the emulator's match options)
#[derive(Debug, Clone, PartialEq)]
pub struct MatchStart {
    /// countdown before the match clock runs, s
    pub countdown_s: f64,
    /// starting charge, %; None = the course's
    pub battery: Option<f64>,
}

/// one line of the event feed
#[derive(Debug, Clone, PartialEq)]
pub struct MatchEvent {
    /// match time, s from the start
    pub at_s: f64,
    pub text: String,
    /// the element a pass or landing happened at, for the highlight
    pub element: Option<String>,
    pub points: i64,
}

/// one row of the progress checklist
#[derive(Debug, Clone, PartialEq)]
pub struct TaskProgress {
    pub id: String,
    pub label: String,
    pub done: u32,
    /// most that count, None = no limit
    pub max: Option<u32>,
    pub points: i64,
}

/// a referee's judgment the sim can't measure: one button
#[derive(Debug, Clone, PartialEq)]
pub struct ManualButton {
    pub id: String,
    pub label: String,
}

/// a drill's main result (its rules pick score or time)
#[derive(Debug, Clone, PartialEq)]
pub struct DrillResult {
    pub label: String,
    /// the score, or the time every task was done in; None = not done
    pub value: Option<f64>,
    /// ranked by time, lower is better
    pub by_time: bool,
}

/// what the app shows of a match
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MatchView {
    pub phase: MatchPhase,
    /// countdown left while counting down, s
    pub countdown_left_s: f64,
    /// match time left, s
    pub time_left_s: f64,
    /// match length, s
    pub length_s: f64,
    pub score: ScoreBreakdown,
    pub events: Vec<MatchEvent>,
    /// (match time s, total score) at every change
    pub timeline: Vec<(f64, i64)>,
    pub tasks: Vec<TaskProgress>,
    pub manual: Vec<ManualButton>,
    /// drills
    pub result: Option<DrillResult>,
    /// the match was stopped by hand (no personal best)
    pub stopped: bool,
}

impl MatchView {
    pub fn elapsed_s(&self) -> f64 {
        (self.length_s - self.time_left_s).max(0.0)
    }
}

/// the emulator's match state as the app shows it, for one drone (1-based;
/// match wide rows and events, drone 0, are always in)
pub fn view_of(state: &MatchState, rules: Option<&Rules>, drone: u32) -> MatchView {
    let ours = |d: u32| d == 0 || d == drone;
    MatchView {
        phase: state.phase,
        stopped: state.ended == Some(courses::matchflow::EndReason::Stopped),
        countdown_left_s: state.countdown_left.max(0.0),
        time_left_s: state.time_left.max(0.0),
        length_s: state.length,
        score: state.score.clone(),
        events: state
            .events
            .iter()
            .filter(|e| ours(e.drone))
            .map(|e| MatchEvent {
                at_s: e.t,
                text: if e.note.is_empty() {
                    e.label.clone()
                } else {
                    format!("{} ({})", e.label, e.note)
                },
                element: e.element.clone(),
                points: e.points,
            })
            .collect(),
        timeline: state.timeline.iter().map(|p| (p.t, p.total)).collect(),
        tasks: state
            .progress
            .iter()
            .filter(|p| ours(p.drone))
            .map(|p| TaskProgress {
                id: p.task.clone(),
                label: if p.active && !p.steps.is_empty() {
                    format!("{} ({}/{} steps)", p.label, p.done, p.steps.len())
                } else {
                    p.label.clone()
                },
                done: p.count,
                max: p.max,
                points: p.points,
            })
            .collect(),
        manual: rules.map_or(Vec::new(), |r| {
            r.manual
                .iter()
                .filter(|m| manual_entry_for(r, &m.id, drone).is_some())
                .map(|m| ManualButton {
                    id: m.id.clone(),
                    label: m.label.clone(),
                })
                .collect()
        }),
        result: state.result.as_ref().map(|r| DrillResult {
            label: r.label.clone(),
            value: r.value,
            by_time: r.better == Better::Lower,
        }),
    }
}

/// the entry a manual-entry button sends. a ruling that needs a task and a
/// value or an outcome (adjust_task, set_outcome) has no single button: None
pub fn manual_entry_for(rules: &Rules, id: &str, drone: u32) -> Option<ManualEntry> {
    let rule = rules.manual.iter().find(|m| m.id == id)?;
    let entry = ManualEntry {
        id: id.to_string(),
        ..ManualEntry::default()
    };
    match rule.effect {
        ManualEffect::ZeroScore | ManualEffect::Notice => Some(entry),
        ManualEffect::Grounded => Some(ManualEntry {
            drone: Some(drone),
            ..entry
        }),
        ManualEffect::AdjustTask | ManualEffect::SetOutcome => None,
    }
}

/// what the adapter remembers: the rules of the course the sim runs (for
/// the manual-entry buttons, without cloning the course every frame)
#[derive(Debug, Default)]
pub struct Local {
    rules: Option<Rules>,
    /// mission and name of the rules above, to notice a course loaded
    /// elsewhere (the control port)
    seen: (String, String),
}

/// the course and the gym go to the sim (world = course world + room); the
/// drones go to their starts and a new match waits in setup
pub fn set_course(e: &Emulator, local: &mut Local, course: LoadedCourse, room: World) {
    local.rules = course.rules.clone();
    local.seen = local
        .rules
        .as_ref()
        .map_or_else(Default::default, |r| (r.mission.clone(), r.name.clone()));
    e.set_course(course, room);
}

/// no course: the scene file's field
pub fn clear_course(e: &Emulator, local: &mut Local, world: World) {
    e.clear_course();
    crate::ui::bridge::set_world(e, world);
    *local = Local::default();
}

pub fn course(e: &Emulator, _local: &Local) -> Option<LoadedCourse> {
    e.course()
}

pub fn match_start(e: &Emulator, _local: &mut Local, _drone: usize, start: MatchStart) {
    e.match_start(MatchOptions {
        countdown_s: Some(start.countdown_s),
        battery: start.battery,
        place: true,
    });
}

pub fn match_stop(e: &Emulator, _local: &mut Local, _drone: usize) {
    e.match_stop();
}

/// None without a course, and before a match starts (setup)
pub fn match_state(e: &Emulator, local: &mut Local, drone: usize) -> Option<MatchView> {
    let state = e.try_match_state()?;
    if state.phase == MatchPhase::Setup {
        return None;
    }
    let seen = (state.mission.clone(), state.name.clone());
    if local.seen != seen {
        local.rules = e.course().and_then(|c| c.rules);
        local.seen = seen;
    }
    Some(view_of(&state, local.rules.as_ref(), drone as u32 + 1))
}

/// a referee's call (a manual-entry button)
pub fn manual_entry(e: &Emulator, local: &mut Local, drone: usize, id: &str) {
    let Some(entry) = local
        .rules
        .as_ref()
        .and_then(|r| manual_entry_for(r, id, drone as u32 + 1))
    else {
        bevy::log::warn!("[match] no manual entry {id}");
        return;
    };
    match e.manual_entry(entry) {
        Ok(()) => bevy::log::info!("[match] manual entry {id}"),
        Err(err) => bevy::log::warn!("[match] manual entry {id}: {err}"),
    }
}

/// a visual observer loads a ball at a loading station (0-based)
pub fn load_ball(e: &Emulator, _local: &mut Local, station: u8) -> bool {
    e.load_ball(station)
}

/// where the game pieces are now
pub fn pieces(e: &Emulator, _local: &Local) -> Option<PiecesSnapshot> {
    Some(e.pieces())
}

/// the drone back on its start spot (landed, motors off). during a match
/// the match is told; a match whose rules allow no resets refuses (Err)
pub fn reset_to_start(e: &Emulator, _local: &mut Local, drone: usize) -> Result<(), String> {
    e.reset_to_start(drone)
}

#[cfg(test)]
mod tests {
    use super::*;
    use courses::matchflow::ResultValue;
    use courses::scoring::{
        EventKind, ManualRule, Progress, ResultKind, ScoreEvent, ScoreLine, Tally, TimelinePoint,
    };

    fn event(t: f64, drone: u32, label: &str, element: Option<&str>, points: i64) -> ScoreEvent {
        ScoreEvent {
            t,
            drone,
            kind: EventKind::Score,
            task: None,
            element: element.map(String::from),
            label: label.into(),
            points,
            note: String::new(),
        }
    }

    fn progress(drone: u32, task: &str, steps: usize, done: usize, active: bool) -> Progress {
        Progress {
            drone,
            task: task.into(),
            label: task.into(),
            steps: (0..steps).map(|i| format!("step {i}")).collect(),
            done,
            active,
            spoiled: false,
            count: 1,
            max: Some(4),
            points: 10,
        }
    }

    fn state() -> MatchState {
        MatchState {
            phase: MatchPhase::Running,
            mission: "solo_piloting".into(),
            name: "t".into(),
            length: 90.0,
            time: 30.0,
            time_left: 60.0,
            countdown_left: 0.0,
            score: ScoreBreakdown {
                total: 15,
                lines: vec![ScoreLine {
                    task: "phase_1".into(),
                    label: "Phase 1".into(),
                    points: 15,
                }],
            },
            tally: Tally::default(),
            events: vec![
                event(3.0, 0, "match started", None, 0),
                event(12.5, 1, "arch_red passed", Some("arch_red"), 5),
                event(13.0, 2, "the other drone", Some("arch_blue"), 5),
            ],
            timeline: vec![
                TimelinePoint { t: 12.5, total: 5 },
                TimelinePoint { t: 20.0, total: 15 },
            ],
            progress: vec![
                progress(1, "phase_1", 3, 2, true),
                progress(2, "phase_1", 3, 1, true),
                progress(0, "takeoff", 0, 0, false),
            ],
            result: Some(ResultValue {
                kind: ResultKind::Time,
                better: Better::Lower,
                label: "Time".into(),
                value: Some(41.5),
            }),
            ended: None,
            missing_triggers: Vec::new(),
            revision: 3,
        }
    }

    #[test]
    fn the_match_state_shows_one_drone_and_the_match_wide_rows() {
        let v = view_of(&state(), None, 1);
        assert_eq!(
            (v.phase, v.time_left_s, v.length_s),
            (MatchPhase::Running, 60.0, 90.0)
        );
        assert!((v.elapsed_s() - 30.0).abs() < 1e-12);
        assert_eq!(v.score.total, 15);
        let texts: Vec<&str> = v.events.iter().map(|e| e.text.as_str()).collect();
        assert_eq!(texts, ["match started", "arch_red passed"]);
        assert_eq!(v.events[1].element.as_deref(), Some("arch_red"));
        assert_eq!(v.timeline, vec![(12.5, 5), (20.0, 15)]);
        assert_eq!(v.tasks.len(), 2);
        assert_eq!(v.tasks[0].label, "phase_1 (2/3 steps)");
        assert_eq!(v.tasks[1].label, "takeoff");
        let r = v.result.unwrap();
        assert!(r.by_time && r.value == Some(41.5));
        assert!(!v.stopped);
    }

    #[test]
    fn a_match_stopped_by_hand_is_marked_so_it_sets_no_best() {
        use courses::matchflow::EndReason;
        for (ended, stopped) in [
            (Some(EndReason::Stopped), true),
            (Some(EndReason::Timer), false),
            (Some(EndReason::Done), false),
            (None, false),
        ] {
            let s = MatchState {
                phase: MatchPhase::Ended,
                ended,
                ..state()
            };
            assert_eq!(view_of(&s, None, 1).stopped, stopped, "{ended:?}");
        }
    }

    #[test]
    fn manual_buttons_only_for_entries_one_click_can_make() {
        // a real rules file, its manual entries replaced
        let mut rules = Rules::parse(include_str!(
            "../../../../assets/courses/rules/drill-hover-box.json"
        ))
        .unwrap();
        rules.manual.clear();
        for (id, effect) in [
            ("red_card", ManualEffect::ZeroScore),
            ("grounded", ManualEffect::Grounded),
            ("ruling", ManualEffect::AdjustTask),
            ("landing", ManualEffect::SetOutcome),
            ("note", ManualEffect::Notice),
        ] {
            rules.manual.push(ManualRule {
                id: id.into(),
                label: id.into(),
                effect,
                cite: Vec::new(),
                note: None,
            });
        }
        let v = view_of(&state(), Some(&rules), 1);
        let ids: Vec<&str> = v.manual.iter().map(|m| m.id.as_str()).collect();
        assert_eq!(ids, ["red_card", "grounded", "note"]);
        assert_eq!(
            manual_entry_for(&rules, "grounded", 1).unwrap().drone,
            Some(1)
        );
        assert_eq!(manual_entry_for(&rules, "red_card", 1).unwrap().drone, None);
        assert!(manual_entry_for(&rules, "nope", 1).is_none());
    }
}
