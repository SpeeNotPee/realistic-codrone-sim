//! a match: setup, start countdown, the match timer and the end of match
//! summary. owner S.
//!
//! ```text
//! Setup --start--> Countdown --countdown s--> Running --length s--> Ended
//!   ^                  |stop                    |stop / drill done     |
//!   '------------------'                        '----------------------'
//! ```
//!
//! the clock is sim time: one `step` per physics tick (sim_core::clock::DT),
//! so pausing and slow motion follow the sim and a replay gives the same
//! match. points only count while Running; the final landing is judged on
//! the tick the timer reaches 0 (or when a drill ends or the match is
//! stopped). the drones are placed by the caller (Sim::place).

use crate::scoring::engine::{
    EventKind, ManualEntry, Progress, ScoreEvent, Scorer, ScorerSetup, Stage, TimelinePoint,
};
use crate::scoring::rules::{Better, ResultKind};
use crate::scoring::{Rules, ScoreBreakdown, Tally};
use serde::{Deserialize, Serialize};
use sim_core::clock::DT;
use sim_core::{PieceCounts, Snapshot};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MatchPhase {
    /// drones placed at their starts, waiting for start
    #[default]
    Setup,
    Countdown,
    Running,
    Ended,
}

/// how a match starts
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MatchOptions {
    /// the start countdown, s; None = the rules'
    pub countdown_s: Option<f64>,
    /// starting charge for every drone, %; None = the course's start entry
    pub battery: Option<f64>,
    /// put the drones on their start spots first
    pub place: bool,
}

impl Default for MatchOptions {
    fn default() -> MatchOptions {
        MatchOptions {
            countdown_s: None,
            battery: None,
            place: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EndReason {
    /// the match timer reached 0
    Timer,
    /// a drill's tasks were all done
    Done,
    /// stopped by hand
    Stopped,
}

/// a drill's main result
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResultValue {
    pub kind: ResultKind,
    pub better: Better,
    pub label: String,
    /// the score, or the time when every task was done; None = not done
    pub value: Option<f64>,
}

/// everything the app and the control port show of a match
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MatchState {
    pub phase: MatchPhase,
    pub mission: String,
    pub name: String,
    /// match length, s
    pub length: f64,
    /// match clock, s since the timer started (negative in the countdown)
    pub time: f64,
    pub time_left: f64,
    pub countdown_left: f64,
    pub score: ScoreBreakdown,
    pub tally: Tally,
    pub events: Vec<ScoreEvent>,
    pub timeline: Vec<TimelinePoint>,
    pub progress: Vec<Progress>,
    /// drills
    pub result: Option<ResultValue>,
    pub ended: Option<EndReason>,
    /// trigger ids the rules name that the course doesn't have
    pub missing_triggers: Vec<String>,
    /// changes whenever anything but the clock changed
    pub revision: u64,
}

/// one match of a course
#[derive(Clone, Debug)]
pub struct Match {
    rules: Rules,
    setup: ScorerSetup,
    scorer: Scorer,
    phase: MatchPhase,
    countdown_ticks: u64,
    countdown_done: u64,
    length_ticks: u64,
    run_ticks: u64,
    ended: Option<EndReason>,
    end_time: Option<f64>,
    /// ticks since the end
    after_ticks: u64,
    revision: u64,
}

fn ticks_of(seconds: f64) -> u64 {
    if seconds.is_finite() && seconds > 0.0 {
        (seconds / DT).round() as u64
    } else {
        0
    }
}

impl Match {
    pub fn new(rules: Rules, setup: ScorerSetup) -> Match {
        let scorer = Scorer::new(&rules, setup.clone());
        let length_ticks = ticks_of(rules.length()).max(1);
        Match {
            rules,
            setup,
            scorer,
            phase: MatchPhase::Setup,
            countdown_ticks: 0,
            countdown_done: 0,
            length_ticks,
            run_ticks: 0,
            ended: None,
            end_time: None,
            after_ticks: 0,
            revision: 0,
        }
    }

    pub fn rules(&self) -> &Rules {
        &self.rules
    }

    pub fn setup(&self) -> &ScorerSetup {
        &self.setup
    }

    pub fn scorer(&self) -> &Scorer {
        &self.scorer
    }

    pub fn phase(&self) -> MatchPhase {
        self.phase
    }

    /// match clock, s since the timer started (negative in the countdown)
    pub fn time(&self) -> f64 {
        match self.phase {
            MatchPhase::Setup => 0.0,
            MatchPhase::Countdown => -self.countdown_left(),
            MatchPhase::Running => self.run_ticks as f64 * DT,
            MatchPhase::Ended => self.end_time.unwrap_or(self.run_ticks as f64 * DT),
        }
    }

    pub fn time_left(&self) -> f64 {
        match self.phase {
            MatchPhase::Setup | MatchPhase::Countdown => self.rules.length(),
            _ => ((self.length_ticks.saturating_sub(self.run_ticks)) as f64 * DT).max(0.0),
        }
    }

    pub fn countdown_left(&self) -> f64 {
        if self.phase == MatchPhase::Countdown {
            (self.countdown_ticks.saturating_sub(self.countdown_done)) as f64 * DT
        } else {
            0.0
        }
    }

    /// a fresh match: the scorer starts over, the countdown begins (or the
    /// timer, with no countdown)
    pub fn start(&mut self, options: &MatchOptions) {
        self.scorer = Scorer::new(&self.rules, self.setup.clone());
        let countdown = options
            .countdown_s
            .unwrap_or(self.rules.timing.countdown.value);
        self.countdown_ticks = ticks_of(countdown);
        self.countdown_done = 0;
        self.run_ticks = 0;
        self.ended = None;
        self.end_time = None;
        self.after_ticks = 0;
        self.revision += 1;
        if self.countdown_ticks == 0 {
            self.begin();
        } else {
            self.phase = MatchPhase::Countdown;
        }
    }

    fn begin(&mut self) {
        self.phase = MatchPhase::Running;
        let label = format!("{} started", self.rules.name);
        self.scorer.note(
            0.0,
            EventKind::Match,
            &label,
            &format!("{} s", self.rules.length()),
        );
        self.revision += 1;
    }

    /// stop now: a running match ends here with its landing judged on
    /// `snaps`; a countdown goes back to setup
    pub fn stop(&mut self, snaps: &[Snapshot]) {
        match self.phase {
            MatchPhase::Countdown => {
                self.phase = MatchPhase::Setup;
                self.revision += 1;
            }
            MatchPhase::Running => self.end(EndReason::Stopped, snaps),
            _ => {}
        }
    }

    fn end(&mut self, reason: EndReason, snaps: &[Snapshot]) {
        let t = self.run_ticks as f64 * DT;
        self.scorer.finish(t, snaps);
        let why = match reason {
            EndReason::Timer => "the timer reached 0",
            EndReason::Done => "every task done",
            EndReason::Stopped => "stopped",
        };
        self.scorer.note(t, EventKind::Match, "match ended", why);
        self.phase = MatchPhase::Ended;
        self.ended = Some(reason);
        self.end_time = Some(t);
        self.revision += 1;
    }

    /// one physics tick: the clock moves on by DT and the scorer sees the
    /// drones (one snapshot each, in drone order) and the piece counts
    pub fn step(&mut self, snaps: &[Snapshot], pieces: &PieceCounts) {
        match self.phase {
            MatchPhase::Setup => {}
            MatchPhase::Countdown => {
                self.countdown_done += 1;
                let t = -(self.countdown_ticks.saturating_sub(self.countdown_done) as f64 * DT);
                self.scorer.step(Stage::Pre, t, DT, snaps, pieces);
                if self.countdown_done >= self.countdown_ticks {
                    self.begin();
                }
            }
            MatchPhase::Running => {
                self.run_ticks += 1;
                let t = self.run_ticks as f64 * DT;
                if self.run_ticks >= self.length_ticks {
                    // the tick the timer reaches 0: judged, nothing counts
                    self.end(EndReason::Timer, snaps);
                    self.scorer.step(Stage::After, t, DT, snaps, pieces);
                    return;
                }
                self.scorer.step(Stage::Running, t, DT, snaps, pieces);
                if self.all_done() {
                    self.end(EndReason::Done, snaps);
                }
            }
            MatchPhase::Ended => {
                self.after_ticks += 1;
                let t = self.end_time.unwrap_or(0.0) + self.after_ticks as f64 * DT;
                self.scorer.step(Stage::After, t, DT, snaps, pieces);
            }
        }
    }

    fn all_done(&self) -> bool {
        let list = &self.rules.timing.end_when_done;
        !list.is_empty() && list.iter().all(|id| self.scorer.task_done(id))
    }

    /// a referee's call, stamped with the match clock
    pub fn manual_entry(&mut self, entry: &ManualEntry) -> Result<(), String> {
        let t = self.time();
        self.scorer.manual(t, entry)
    }

    /// the drone was put back at its start: attempts in progress end, the
    /// timer keeps running (solo autonomous 4.1.3). Err while running a
    /// mission that doesn't allow resets
    pub fn reset_drone(&mut self, drone: usize) -> Result<(), String> {
        if self.phase == MatchPhase::Running && !self.rules.timing.resets {
            return Err(format!(
                "{} doesn't allow resets during a match",
                self.rules.name
            ));
        }
        let t = self.time();
        self.scorer.reset_drone(t, drone);
        Ok(())
    }

    /// changes whenever anything but the clock changed
    pub fn revision(&self) -> u64 {
        self.revision + self.scorer.revision()
    }

    pub fn result(&self) -> Option<ResultValue> {
        let r = self.rules.result.as_ref()?;
        let value = match r.kind {
            ResultKind::Score => Some(self.scorer.breakdown().total as f64),
            ResultKind::Time => (self.ended == Some(EndReason::Done)).then(|| self.time()),
        };
        Some(ResultValue {
            kind: r.kind,
            better: r.better,
            label: r.label.clone(),
            value,
        })
    }

    pub fn ended(&self) -> Option<EndReason> {
        self.ended
    }

    pub fn state(&self) -> MatchState {
        MatchState {
            phase: self.phase,
            mission: self.rules.mission.clone(),
            name: self.rules.name.clone(),
            length: self.rules.length(),
            time: self.time(),
            time_left: self.time_left(),
            countdown_left: self.countdown_left(),
            score: self.scorer.breakdown().clone(),
            tally: self.scorer.tally().clone(),
            events: self.scorer.events().to_vec(),
            timeline: self.scorer.timeline().to_vec(),
            progress: self.scorer.progress(),
            result: self.result(),
            ended: self.ended,
            missing_triggers: self.scorer.missing_triggers().to_vec(),
            revision: self.revision(),
        }
    }
}
