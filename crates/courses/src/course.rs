//! the course file format (json, `format: 1`) and loading. this file pins
//! the format the M5 agents share; owner C may add optional fields but
//! never rename or remove one (the field author writes files against it).
//!
//! frame: x forward (away from the main pilot station, the way the pilot
//! looks), y left, z up, origin on the floor where `meta.frame` says. lengths
//! and angles in `meta.units`, converted to SI on use.

use crate::library::ElementLibrary;
use crate::scoring::Rules;
use crate::units::Units;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// where a number came from
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Source {
    /// a number printed in an official document
    Official,
    /// scaled from an official drawing or figure (no number printed)
    Figure,
    /// measured on a real field or drone
    Measured,
    /// nobody gave it: picked, with a note why
    Assumed,
}

/// a page of a source document
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cite {
    /// a key of `meta.sources`
    pub doc: String,
    /// pdf page (the printed page number is the same in the RECF documents)
    pub page: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub figure: Option<String>,
    /// the original wording or number, e.g. "approximately 102\""
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub as_written: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceDoc {
    pub title: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub version: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub date: Option<String>,
    /// path in the repo (reference/ is gitignored, so it may be missing)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub url: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CourseKind {
    /// an official field and mission
    Competition,
    /// a practice drill
    Drill,
    /// free flight (the field enclosure only)
    FreeFlight,
    /// something a pilot built in the sandbox or the editor
    Custom,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Meta {
    pub name: String,
    pub kind: CourseKind,
    /// solo_piloting, solo_autonomous, alliance, or the drill's id
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mission: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub season: Option<String>,
    /// version of this file
    pub version: String,
    pub units: Units,
    #[serde(default)]
    pub sources: BTreeMap<String, SourceDoc>,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub description: String,
    /// where the origin is and which way x points, in words
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame: Option<String>,
}

/// floor position and heading. yaw turns the element's own x (its pass
/// direction, for gates) left from the course's x
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Perimeter {
    /// [length along x, width along y]
    pub size: [f64; 2],
    #[serde(default)]
    pub center: [f64; 2],
    #[serde(default)]
    pub yaw: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default)]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Net {
    pub height: f64,
    /// chance an infrared ray returns from the netting, 0..1
    pub ir_hit_probability: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default)]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StationKind {
    Pilot,
    Observer,
    Loading,
}

/// a pilot, visual observer or loading station beside the field
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Station {
    pub id: String,
    pub kind: StationKind,
    pub center: [f64; 2],
    /// [along its own x, along its own y]
    pub size: [f64; 2],
    #[serde(default)]
    pub yaw: f64,
    /// pilots: eye height above the floor
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eye_height: Option<f64>,
    /// alliance: red or blue
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub team: Option<String>,
    /// loading stations: balls at the start of a match
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supply: Option<u32>,
    /// loading stations: ids of the track elements whose loading zones it feeds
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub serves: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default)]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Field {
    /// the netted or marked boundary; None for the solo field, whose flight
    /// zone is the outer edges of its elements
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub perimeter: Option<Perimeter>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub net: Option<Net>,
    /// a surface key of profiles/floors.toml; None = the environment's
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lighting_lux: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flight_zone_height: Option<f64>,
    #[serde(default)]
    pub stations: Vec<Station>,
    #[serde(default)]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// one placed element. `type` is a key of the element library; `params`
/// override the library's defaults (same names, the course's units)
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Element {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: String,
    pub pose: Pose,
    #[serde(default, skip_serializing_if = "serde_json::Map::is_empty")]
    pub params: serde_json::Map<String, serde_json::Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default)]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// where a drone starts a match
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Start {
    /// 1-based, as the emulator numbers drones
    pub drone: u32,
    pub pose: Pose,
    /// starting charge, %; None = the environment's
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default)]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// scoring rules: a file next to the course (path relative to the course
/// file's folder) or inline
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum RulesRef {
    Path(String),
    Inline(Box<Rules>),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Course {
    /// 1
    pub format: u32,
    pub meta: Meta,
    pub field: Field,
    #[serde(default)]
    pub elements: Vec<Element>,
    #[serde(default)]
    pub start: Vec<Start>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rules: Option<RulesRef>,
}

#[derive(Debug)]
pub enum CourseError {
    Io(PathBuf, std::io::Error),
    /// json that doesn't parse or doesn't fit the format: where and why
    Format(String),
    /// fits the format but breaks a rule: every problem found
    Invalid(Vec<String>),
}

impl std::fmt::Display for CourseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CourseError::Io(p, e) => write!(f, "{}: {e}", p.display()),
            CourseError::Format(m) => write!(f, "{m}"),
            CourseError::Invalid(list) => write!(f, "{}", list.join("\n")),
        }
    }
}

impl std::error::Error for CourseError {}

/// a course with its rules resolved and the element library it was read
/// against
#[derive(Clone, Debug, PartialEq)]
pub struct LoadedCourse {
    pub course: Course,
    pub rules: Option<Rules>,
    pub library: ElementLibrary,
    /// the file it came from, if any
    pub path: Option<PathBuf>,
}

impl LoadedCourse {
    /// read, resolve the rules file and validate (owner C: groundwork only parses)
    pub fn load(path: &Path, library: &ElementLibrary) -> Result<LoadedCourse, CourseError> {
        let text =
            std::fs::read_to_string(path).map_err(|e| CourseError::Io(path.to_path_buf(), e))?;
        let course: Course =
            serde_json::from_str(&text).map_err(|e| CourseError::Format(e.to_string()))?;
        Ok(LoadedCourse {
            course,
            rules: None,
            library: library.clone(),
            path: Some(path.to_path_buf()),
        })
    }
}
