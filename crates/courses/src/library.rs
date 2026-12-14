//! the element library: every element type, its parameters and their
//! defaults with citations, read from assets/courses/elements.json. owner C
//! (the loader and format), the field author fills the file.
//!
//! format (pinned for M5):
//!
//! ```text
//! { "format": 1,
//!   "units": { "length": "in", "angle": "deg" },
//!   "sources": { "manual": { "title": ..., "version": "1.2", ... }, ... },
//!   "types": {
//!     "arch_gate": {
//!       "label": "Arch gate", "kit": "field",
//!       "description": "...",
//!       "params": {
//!         "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
//!         "outer_width": { "kind": "length", "default": 102, "source": "official",
//!                          "cite": [{ "doc": "manual", "page": 13, "section": "1.5.2",
//!                                     "as_written": "approximately 102\"" }] },
//!         ... } },
//!     ... } }
//! ```

use crate::course::{Cite, Source, SourceDoc};
use crate::units::Units;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kit {
    /// RECF field element kit, reused every season
    Field,
    /// this season's game elements
    Game,
    /// sim-only helpers (drill markers, zones)
    Marker,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ParamKind {
    /// in the file's length unit
    Length,
    /// in the file's angle unit
    Angle,
    /// a plain number
    Number,
    /// a whole number
    Count,
    /// one of `choices`
    Choice,
    Bool,
    /// a list of objects (track segments, spiral rings): owner C documents
    /// each list's object shape in the type's description
    List,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParamSpec {
    pub kind: ParamKind,
    pub default: serde_json::Value,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub choices: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ElementType {
    pub label: String,
    pub kit: Kit,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub description: String,
    #[serde(default)]
    pub params: BTreeMap<String, ParamSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ElementLibrary {
    pub format: u32,
    pub units: Units,
    #[serde(default)]
    pub sources: BTreeMap<String, SourceDoc>,
    #[serde(default)]
    pub types: BTreeMap<String, ElementType>,
}

impl ElementLibrary {
    pub fn parse(text: &str) -> Result<ElementLibrary, String> {
        serde_json::from_str(text).map_err(|e| e.to_string())
    }
}
