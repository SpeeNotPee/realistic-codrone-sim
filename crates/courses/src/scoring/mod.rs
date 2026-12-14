//! scoring rules as data, the scoring engine and score sheets. owner S.
//!
//! groundwork: `Rules` holds the rules file's json as it is; S replaces it
//! with typed rules (same json) and fills in `score` and the engine. task
//! ids of the official missions are pinned in the M5 contract (the
//! calculator test cases use them)

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// a rules file (assets/courses/rules/*.json)
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Rules {
    pub raw: serde_json::Value,
}

/// how often each task was done and how each once-per-match task ended,
/// the way a referee's score sheet (or the official calculator) counts
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Tally {
    /// task id -> times done (per drone summed)
    pub counts: BTreeMap<String, u32>,
    /// task id -> outcome of each drone ("pad", "bullseye", "cube", ...)
    pub outcomes: BTreeMap<String, Vec<String>>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ScoreLine {
    pub task: String,
    pub label: String,
    pub points: i64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ScoreBreakdown {
    pub total: i64,
    pub lines: Vec<ScoreLine>,
}

impl Rules {
    pub fn parse(text: &str) -> Result<Rules, String> {
        serde_json::from_str(text).map_err(|e| e.to_string())
    }

    /// the score a tally earns under these rules (caps, bonuses, landing)
    pub fn score(&self, _tally: &Tally) -> ScoreBreakdown {
        ScoreBreakdown::default()
    }
}
