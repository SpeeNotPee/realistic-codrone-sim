//! session folders: one recorded session (real drone or sim) as
//! `session.json` plus csv files. the format is pinned in docs/log-format.md;
//! the python recorder (codrone_sim.record) writes the same thing.
//!
//! ```text
//!   <session>/session.json    SessionMeta
//!   <session>/commands.csv    t, data_type, to, payload, summary
//!   <session>/<kind>.csv      t, t_ask, <wire fields>   (one per telemetry DataType)
//!   <session>/events.csv      t, kind, detail
//!   <session>/truth.csv       sim sessions only: the true pose
//! ```
//!
//! owner: log format (M6 agent L). types are pinned by the groundwork; only
//! add fields with `#[serde(default)]`.

use cde_protocol::Packet;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;
use std::path::Path;

/// session.json "format"
pub const FORMAT: u32 = 1;

/// who flew it
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    Real,
    Sim,
}

/// one recorded session
#[derive(Clone, Debug, PartialEq)]
pub struct Session {
    pub meta: SessionMeta,
    /// everything the pc sent, in time order
    pub commands: Vec<CommandRow>,
    /// telemetry per DataType name ("State", "Position", ...), rows in arrival order
    pub telemetry: BTreeMap<String, Table>,
    pub events: Vec<EventRow>,
    /// sim sessions: the true pose (truth.csv), None for real sessions
    pub truth: Option<Table>,
}

/// session.json
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SessionMeta {
    pub format: u32,
    pub source: Source,
    /// rfc 3339 local time the session started
    pub created: String,
    pub drone: DroneInfo,
    pub venue: Venue,
    /// versions: codrone_edu, codrone_sim, python, os, ... (name -> version)
    #[serde(default)]
    pub software: BTreeMap<String, String>,
    /// sim sessions: how the sim was set up
    #[serde(default)]
    pub sim: Option<SimInfo>,
    #[serde(default)]
    pub routine: Option<RoutineRef>,
    #[serde(default)]
    pub phases: Vec<PhaseRecord>,
    #[serde(default)]
    pub segments: Vec<SegmentRecord>,
    /// measured ground truth (landing points on the taped grid)
    #[serde(default)]
    pub truth: Vec<TruthRecord>,
    /// no-fly captures (colour, range, controller)
    #[serde(default)]
    pub captures: Vec<CaptureRecord>,
    #[serde(default)]
    pub notes: String,
}

#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct DroneInfo {
    /// the team's name for this drone, e.g. "team-drone-a" (profiles/<name>.toml)
    pub name: String,
    /// which battery (they differ), e.g. "B2"
    #[serde(default)]
    pub battery_id: String,
    /// "standard", "jrotc" or "unknown"
    #[serde(default)]
    pub edition: String,
    /// drone firmware major, minor, build from Information
    #[serde(default)]
    pub firmware: Option<[u16; 3]>,
    #[serde(default)]
    pub controller_firmware: Option<[u16; 3]>,
    #[serde(default)]
    pub model_number: Option<u32>,
}

#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct Venue {
    /// a profiles/floors.toml key, e.g. "gym_hardwood"
    pub floor: String,
    /// "bright", "normal" or "dim"
    #[serde(default)]
    pub lighting: String,
    #[serde(default)]
    pub lux: Option<f64>,
    #[serde(default)]
    pub temperature_c: Option<f64>,
    #[serde(default)]
    pub elevation_m: Option<f64>,
    #[serde(default)]
    pub humidity_pct: Option<f64>,
    #[serde(default)]
    pub notes: String,
}

/// sim sessions: what made them
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct SimInfo {
    /// profile name or path
    pub profile: String,
    /// "ideal" or "realistic"
    pub realism: String,
    pub seed: u64,
}

#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct RoutineRef {
    pub name: String,
    pub format: u32,
    /// sha256 of the routine file as flown
    pub sha256: String,
}

/// one phase of the routine: usually one flight from takeoff to landing
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct PhaseRecord {
    pub id: String,
    pub t_start: f64,
    pub t_end: f64,
    /// % from State at the start and end
    #[serde(default)]
    pub battery_start: Option<f64>,
    #[serde(default)]
    pub battery_end: Option<f64>,
    /// "done", "estop", "limit", "low_battery", "aborted" or "error"
    pub ended: String,
    #[serde(default)]
    pub notes: String,
}

/// one segment (a step, a move, a hover...) as flown
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct SegmentRecord {
    /// unique in the session, e.g. "steps-s2.pitch+50-0.5"
    pub id: String,
    pub phase: String,
    /// the routine segment kind: takeoff, land, hover, step, move, turn, ...
    pub kind: String,
    /// the routine segment's parameters as flown
    #[serde(default)]
    pub params: BTreeMap<String, serde_json::Value>,
    pub t_start: f64,
    pub t_end: f64,
    /// false = cut short (e-stop, limit, low battery): don't fit it
    pub ok: bool,
    #[serde(default)]
    pub notes: String,
}

/// where the drone really ended up, measured with a tape
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct TruthRecord {
    /// the move segment this belongs to
    pub segment: String,
    pub t: f64,
    /// what the move asked for, cm, takeoff frame (x forward, y left, z up)
    pub commanded_cm: [f64; 3],
    /// the drone's own Position at landing, cm
    #[serde(default)]
    pub estimated_cm: Option<[f64; 3]>,
    /// the landing point on the floor from the takeoff mark, cm (x forward, y left)
    #[serde(default)]
    pub measured_cm: Option<[f64; 2]>,
    #[serde(default)]
    pub notes: String,
}

/// a no-fly capture window
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct CaptureRecord {
    /// "color", "range" or "controller"
    pub kind: String,
    /// e.g. "pad_red", "wall_50cm", "sticks_full_travel"
    pub label: String,
    pub t_start: f64,
    pub t_end: f64,
    /// e.g. surface, distance_cm, sensor
    #[serde(default)]
    pub params: BTreeMap<String, serde_json::Value>,
}

/// one csv table: every value as f64 (ints fit), empty cells NaN.
/// column 0 is always `t`; telemetry tables have `t_ask` next
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Table {
    pub columns: Vec<String>,
    pub rows: Vec<Vec<f64>>,
}

impl Table {
    pub fn col(&self, name: &str) -> Option<usize> {
        self.columns.iter().position(|c| c == name)
    }

    /// one column, None if it isn't there
    pub fn column(&self, name: &str) -> Option<Vec<f64>> {
        let i = self.col(name)?;
        Some(self.rows.iter().map(|r| r[i]).collect())
    }

    /// (t, value) pairs of one column
    pub fn series(&self, name: &str) -> Option<Vec<(f64, f64)>> {
        let i = self.col(name)?;
        Some(self.rows.iter().map(|r| (r[0], r[i])).collect())
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }
}

/// commands.csv
#[derive(Clone, Debug, PartialEq, Default)]
pub struct CommandRow {
    /// s since the session started, when the pc wrote it
    pub t: f64,
    /// DataType name, e.g. "Control", "Command"
    pub data_type: String,
    /// DeviceType name, "Drone" or "Controller"
    pub to: String,
    pub payload: Vec<u8>,
    /// human readable, ignored on load
    pub summary: String,
}

impl CommandRow {
    /// the decoded payload (cde-protocol layouts)
    pub fn packet(&self) -> Result<Packet, String> {
        let dt = cde_protocol::DataType::ALL
            .iter()
            .find(|d| d.name() == self.data_type)
            .ok_or_else(|| format!("unknown data type {}", self.data_type))?;
        Packet::decode(dt.raw(), &self.payload).map_err(|e| e.to_string())
    }
}

/// events.csv: segment starts/ends, e-stops, limits, notes
#[derive(Clone, Debug, PartialEq, Default)]
pub struct EventRow {
    pub t: f64,
    pub kind: String,
    pub detail: String,
}

/// why a session didn't load or save
#[derive(Debug)]
pub enum LogError {
    Io(std::io::Error),
    /// session.json doesn't parse or has the wrong shape
    Meta(String),
    /// a csv file is malformed: file, line, reason
    Csv {
        file: String,
        line: usize,
        reason: String,
    },
    /// a newer format than this build reads
    Format(u32),
}

impl fmt::Display for LogError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LogError::Io(e) => write!(f, "session: {e}"),
            LogError::Meta(m) => write!(f, "session.json: {m}"),
            LogError::Csv { file, line, reason } => write!(f, "{file} line {line}: {reason}"),
            LogError::Format(v) => write!(
                f,
                "session format {v} is newer than this build reads ({FORMAT})"
            ),
        }
    }
}

impl std::error::Error for LogError {}

impl From<std::io::Error> for LogError {
    fn from(e: std::io::Error) -> Self {
        LogError::Io(e)
    }
}

/// the csv file stem of a telemetry DataType name: "RawMotion" -> "raw_motion"
pub fn file_stem(data_type: &str) -> String {
    let mut out = String::new();
    for (i, ch) in data_type.chars().enumerate() {
        if ch.is_ascii_uppercase() {
            if i > 0 {
                out.push('_');
            }
            out.push(ch.to_ascii_lowercase());
        } else {
            out.push(ch);
        }
    }
    out
}

impl Session {
    /// reads a session folder
    pub fn load(dir: &Path) -> Result<Session, LogError> {
        let _ = dir;
        Err(LogError::Meta(
            "the session reader is not implemented yet (M6 agent L)".into(),
        ))
    }

    /// writes a session folder (creates it). writing what `load` read gives
    /// the same files back
    pub fn save(&self, dir: &Path) -> Result<(), LogError> {
        let _ = dir;
        Err(LogError::Meta(
            "the session writer is not implemented yet (M6 agent L)".into(),
        ))
    }

    /// a segment by id
    pub fn segment(&self, id: &str) -> Option<&SegmentRecord> {
        self.meta.segments.iter().find(|s| s.id == id)
    }

    /// a phase by id
    pub fn phase(&self, id: &str) -> Option<&PhaseRecord> {
        self.meta.phases.iter().find(|p| p.id == id)
    }

    /// one telemetry table by DataType name
    pub fn table(&self, data_type: &str) -> Option<&Table> {
        self.telemetry.get(data_type)
    }

    /// a short name for reports: the folder-style id "<created>_<drone>"
    pub fn name(&self) -> String {
        format!("{}_{}", self.meta.created, self.meta.drone.name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn file_stems_are_snake_case() {
        assert_eq!(file_stem("State"), "state");
        assert_eq!(file_stem("RawMotion"), "raw_motion");
        assert_eq!(file_stem("CardColor"), "card_color");
    }
}
