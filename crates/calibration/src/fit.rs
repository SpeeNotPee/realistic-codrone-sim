//! the fit: tunes the profile's parameter groups in order against the
//! sessions' segments, holds 20 % of segments out for validation, and
//! returns the fitted values with uncertainty, the overlays and the metrics.
//!
//! owner: fitting engine (M6 agent F). the types and `run`'s signature are
//! pinned by the groundwork: the app (calibration screen) and the report
//! and cli code against them. add fields only with defaults the others
//! don't have to set (they read results, they don't build them).

use crate::groups::GroupId;
use crate::metrics::Metric;
use crate::session::Session;
use sim_core::Profile;
use std::fmt;
use std::sync::atomic::AtomicBool;

/// what to fit
#[derive(Clone, Debug)]
pub struct FitJob {
    /// the starting profile (usually cde-default or the drone's last fit)
    pub base: Profile,
    /// its toml text, so the written profile keeps the comments
    pub base_text: String,
    pub sessions: Vec<Session>,
    /// groups to fit, in GroupId order; empty = all of them
    pub groups: Vec<GroupId>,
    /// share of segments held out for validation (spec: 0.2)
    pub holdout_share: f64,
    /// seed for the holdout split and any noise in the replays
    pub seed: u64,
    /// cap per group; 0 = the engine's default
    pub max_iterations: u32,
}

impl FitJob {
    /// a job with the spec's defaults: every group, 20 % holdout
    pub fn new(base: Profile, base_text: String, sessions: Vec<Session>) -> FitJob {
        FitJob {
            base,
            base_text,
            sessions,
            groups: Vec::new(),
            holdout_share: 0.2,
            seed: 1,
            max_iterations: 0,
        }
    }
}

/// progress while fitting (the screen shows it, the cli prints it)
#[derive(Clone, Debug, PartialEq)]
pub struct Progress {
    pub group: GroupId,
    /// 0-based index of the group in this job, and how many there are
    pub group_index: usize,
    pub group_count: usize,
    pub iteration: u32,
    pub max_iterations: u32,
    /// current best cost of this group
    pub cost: f64,
    pub message: String,
}

/// one fitted profile parameter
#[derive(Clone, Debug, PartialEq)]
pub struct FittedParam {
    /// profile key "section.name"
    pub key: String,
    /// the profile file's unit string (values are in file units)
    pub unit: String,
    pub before: Vec<f64>,
    pub after: Vec<f64>,
    /// one standard deviation per value, NaN when it can't be estimated
    pub sigma: Vec<f64>,
    pub group: GroupId,
    /// what the fit saw, for the profile note, e.g. "12 throttle steps, 2 sessions"
    pub note: String,
}

/// how one group went
#[derive(Clone, Debug, PartialEq)]
pub struct GroupResult {
    pub group: GroupId,
    /// fit segments used (holdout ones excluded)
    pub segments: Vec<String>,
    pub cost_before: f64,
    pub cost_after: f64,
    pub iterations: u32,
    pub converged: bool,
    /// Some(reason) = not fitted (no usable segments, cancelled, ...)
    pub skipped: Option<String>,
}

/// real vs simulated trace of one signal over one segment
#[derive(Clone, Debug, PartialEq)]
pub struct Overlay {
    pub segment: String,
    /// e.g. "vx", "vy", "height", "yaw", "battery"
    pub signal: String,
    pub unit: String,
    /// a holdout segment (validation, not fitted)
    pub holdout: bool,
    /// [t, value], t in s from the segment start
    pub real: Vec<[f64; 2]>,
    pub sim_before: Vec<[f64; 2]>,
    pub sim_after: Vec<[f64; 2]>,
}

#[derive(Clone, Debug)]
pub struct FitResult {
    /// the fitted profile (base with the fitted values)
    pub profile: Profile,
    pub params: Vec<FittedParam>,
    pub groups: Vec<GroupResult>,
    /// fidelity metrics on the holdout segments, against the spec targets
    pub metrics: Vec<Metric>,
    /// holdout segment ids
    pub holdout: Vec<String>,
    pub overlays: Vec<Overlay>,
    /// Session::name of each session used
    pub sessions: Vec<String>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum FitError {
    /// nothing to fit with
    NoData(String),
    /// a session can't be replayed (unknown floor, bad commands, ...)
    Replay(String),
    Cancelled,
}

impl fmt::Display for FitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FitError::NoData(m) => write!(f, "nothing to fit: {m}"),
            FitError::Replay(m) => write!(f, "replay: {m}"),
            FitError::Cancelled => write!(f, "cancelled"),
        }
    }
}

impl std::error::Error for FitError {}

/// runs the fit. `progress` is called now and then from the calling thread;
/// setting `cancel` stops it within about a second (Err(Cancelled))
pub fn run(
    job: &FitJob,
    progress: &mut dyn FnMut(&Progress),
    cancel: &AtomicBool,
) -> Result<FitResult, FitError> {
    let _ = (job, progress, cancel);
    Err(FitError::NoData(
        "the fitting engine is not implemented yet (M6 agent F)".into(),
    ))
}
