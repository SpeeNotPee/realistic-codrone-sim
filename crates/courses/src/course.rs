//! the course file format (json, `format: 1`), loading and the canonical
//! writer. this file pins the format the M5 agents share; owner C may add
//! optional fields but never rename or remove one (the field author writes
//! files against it).
//!
//! frame: x forward (away from the main pilot station, the way the pilot
//! looks), y left, z up, origin on the floor where `meta.frame` says. lengths
//! and angles in `meta.units`, converted to SI on use (crate::units).
//!
//! saving: `to_json` writes canonical text. struct fields in declaration
//! order, map keys (sources, params) sorted by name, 2 space indent, an
//! object or list on one line when it fits in 100 columns, whole numbers
//! without a fraction, a trailing newline. parsing that text gives the same
//! course again, and saving it again gives the same bytes. this doesn't
//! depend on serde_json's preserve_order feature (the writer sorts maps
//! itself)

use crate::library::{ElementLibrary, ParamError, Params};
use crate::scoring::Rules;
use crate::units::Units;
use crate::validate::{Problem, Severity};
use schemars::JsonSchema;
use serde::{Deserialize, Deserializer, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// where a number came from
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

/// floor position and heading. yaw turns the element's own x (its pass
/// direction, for gates) left from the course's x
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    /// height of the element's origin above the floor (stacked elements);
    /// left out of the file when 0
    #[serde(default, skip_serializing_if = "is_zero")]
    pub z: f64,
    #[serde(default)]
    pub yaw: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StationKind {
    Pilot,
    Observer,
    Loading,
}

/// a pilot, visual observer or loading station beside the field
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
#[serde(untagged)]
pub enum RulesRef {
    Path(String),
    Inline(Box<Rules>),
}

// by hand instead of untagged: an inline rules object that doesn't fit says
// where (the untagged derive only says "no variant matched")
impl<'de> Deserialize<'de> for RulesRef {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<RulesRef, D::Error> {
        use serde::de::Error;
        match serde_json::Value::deserialize(d)? {
            serde_json::Value::String(p) => Ok(RulesRef::Path(p)),
            v @ serde_json::Value::Object(_) => serde_path_to_error::deserialize(v)
                .map(|r| RulesRef::Inline(Box::new(r)))
                .map_err(|e| {
                    D::Error::custom(format!("inline rules at {}: {}", e.path(), e.inner()))
                }),
            _ => Err(D::Error::custom(
                "rules: a path to a rules file (a string) or an inline rules object",
            )),
        }
    }
}

/// a course file
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

/// the course format this crate reads and writes
pub const FORMAT: u32 = 1;

impl Course {
    /// canonical text (see the module doc)
    pub fn to_json(&self) -> String {
        let mut c = self.clone();
        for e in &mut c.elements {
            e.params = sorted_map(&e.params);
        }
        canonical_json(&c, false)
    }

    /// index and element with this id
    pub fn element(&self, id: &str) -> Option<(usize, &Element)> {
        self.elements.iter().enumerate().find(|(_, e)| e.id == id)
    }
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
    /// read, resolve the rules file and validate: errors fail the load
    /// (`CourseError::Invalid`), warnings don't
    pub fn load(path: &Path, library: &ElementLibrary) -> Result<LoadedCourse, CourseError> {
        LoadedCourse::load_unchecked(path, library)?.checked()
    }

    /// `load` from text. `base_dir` is the folder a rules path is relative
    /// to (the course file's folder); None refuses a rules path
    pub fn parse(
        text: &str,
        base_dir: Option<&Path>,
        library: &ElementLibrary,
    ) -> Result<LoadedCourse, CourseError> {
        LoadedCourse::parse_unchecked(text, base_dir, library)?.checked()
    }

    /// read and resolve the rules, without validating (the editor opens
    /// broken courses to fix them; `problems` lists what's wrong)
    pub fn load_unchecked(
        path: &Path,
        library: &ElementLibrary,
    ) -> Result<LoadedCourse, CourseError> {
        let text =
            std::fs::read_to_string(path).map_err(|e| CourseError::Io(path.to_path_buf(), e))?;
        let mut c =
            LoadedCourse::parse_unchecked(&text, path.parent(), library).map_err(|e| match e {
                CourseError::Format(m) => CourseError::Format(format!("{}: {m}", path.display())),
                other => other,
            })?;
        c.path = Some(path.to_path_buf());
        Ok(c)
    }

    /// `parse` without validating
    pub fn parse_unchecked(
        text: &str,
        base_dir: Option<&Path>,
        library: &ElementLibrary,
    ) -> Result<LoadedCourse, CourseError> {
        let mut course = parse_course(text)?;
        for e in &mut course.elements {
            normalize_numbers_in_map(&mut e.params);
        }
        let rules = match &mut course.rules {
            None => None,
            Some(RulesRef::Inline(r)) => {
                // the same checks a rules file gets
                let text = serde_json::to_string(&**r).unwrap_or_default();
                let checked = Rules::parse(&text)
                    .map_err(|e| CourseError::Format(format!("rules (inline): {e}")))?;
                **r = normalized_rules(&checked);
                Some((**r).clone())
            }
            Some(RulesRef::Path(p)) => {
                let Some(dir) = base_dir else {
                    return Err(CourseError::Format(format!(
                        "rules: \"{p}\" is a path, but the course has no folder to find it from"
                    )));
                };
                let path = dir.join(p.as_str());
                let text =
                    std::fs::read_to_string(&path).map_err(|e| CourseError::Io(path.clone(), e))?;
                let r = Rules::parse(&text)
                    .map_err(|e| CourseError::Format(format!("{}: {e}", path.display())))?;
                Some(r)
            }
        };
        Ok(LoadedCourse {
            course,
            rules,
            library: library.clone(),
            path: None,
        })
    }

    /// a course built in memory (editor, sandbox): inline rules only
    pub fn new(course: Course, library: &ElementLibrary) -> LoadedCourse {
        let rules = match &course.rules {
            Some(RulesRef::Inline(r)) => Some((**r).clone()),
            _ => None,
        };
        LoadedCourse {
            course,
            rules,
            library: library.clone(),
            path: None,
        }
    }

    fn checked(self) -> Result<LoadedCourse, CourseError> {
        let errors: Vec<String> = self
            .problems()
            .into_iter()
            .filter(|p| p.severity == Severity::Error)
            .map(|p| p.to_string())
            .collect();
        if errors.is_empty() {
            Ok(self)
        } else {
            Err(CourseError::Invalid(errors))
        }
    }

    /// everything the validator finds (errors and warnings)
    pub fn problems(&self) -> Vec<Problem> {
        crate::validate::validate(self)
    }

    /// canonical text of the course file (rules stay a path or inline, as
    /// they were)
    pub fn to_json(&self) -> String {
        self.course.to_json()
    }

    /// write `to_json` to a file
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        std::fs::write(path, self.to_json())
    }

    /// the rules file this course names, resolved from its folder (None for
    /// inline rules, no rules or a course without a file)
    pub fn rules_path(&self) -> Option<PathBuf> {
        match &self.course.rules {
            Some(RulesRef::Path(p)) => Some(self.path.as_ref()?.parent()?.join(p.as_str())),
            _ => None,
        }
    }

    pub fn units(&self) -> Units {
        self.course.meta.units
    }

    /// index and element with this id
    pub fn element(&self, id: &str) -> Option<(usize, &Element)> {
        self.course.element(id)
    }

    /// the element's params: library defaults merged with its overrides,
    /// type checked and converted to SI
    pub fn params(&self, index: usize) -> Result<Params, Vec<ParamError>> {
        match self.course.elements.get(index) {
            Some(e) => self.library.resolve(e, self.units()),
            None => Err(vec![ParamError {
                at: String::new(),
                message: format!("no element {index}"),
            }]),
        }
    }
}

/// typed parse with the json path and line of the first problem
fn parse_course(text: &str) -> Result<Course, CourseError> {
    let mut de = serde_json::Deserializer::from_str(text);
    let parsed: Result<Course, _> = serde_path_to_error::deserialize(&mut de);
    match parsed {
        Ok(c) if c.format == FORMAT => {
            de.end().map_err(|e| CourseError::Format(e.to_string()))?;
            Ok(c)
        }
        Ok(c) => Err(format_version_error(c.format)),
        Err(e) => {
            // a newer file fails on its new fields: say the version instead
            if let Some(n) = peek_format(text).filter(|n| *n != u64::from(FORMAT)) {
                return Err(format_version_error(n));
            }
            Err(CourseError::Format(path_error(&e)))
        }
    }
}

fn format_version_error(n: impl std::fmt::Display) -> CourseError {
    CourseError::Format(format!(
        "format {n}: this version reads course format {FORMAT} only"
    ))
}

fn peek_format(text: &str) -> Option<u64> {
    serde_json::from_str::<serde_json::Value>(text)
        .ok()?
        .get("format")?
        .as_u64()
}

/// "elements[1].pose.x: invalid type: ... at line 21 column 40"
pub(crate) fn path_error(e: &serde_path_to_error::Error<serde_json::Error>) -> String {
    let path = e.path().to_string();
    if path.is_empty() || path == "." {
        e.inner().to_string()
    } else {
        format!("{path}: {}", e.inner())
    }
}

// ---------------------------------------------------------------- numbers

/// whole numbers below this are written without a fraction (serde_json
/// writes larger floats with an exponent anyway)
const WHOLE_LIMIT: f64 = 1e16;

/// a float that's a whole number becomes an integer, as the writer prints
/// it, so a value read from a file compares equal after a save
pub(crate) fn normalize_number(v: &mut serde_json::Value) {
    match v {
        serde_json::Value::Number(n) if n.is_f64() => {
            let f = n.as_f64().unwrap_or(0.0);
            if f.fract() == 0.0 && f.abs() < WHOLE_LIMIT {
                *v = serde_json::Value::from(f as i64);
            }
        }
        serde_json::Value::Array(a) => a.iter_mut().for_each(normalize_number),
        serde_json::Value::Object(o) => o.values_mut().for_each(normalize_number),
        _ => {}
    }
}

fn normalize_numbers_in_map(m: &mut serde_json::Map<String, serde_json::Value>) {
    m.values_mut().for_each(normalize_number);
}

fn normalized_rules(r: &Rules) -> Rules {
    let Ok(mut v) = serde_json::to_value(r) else {
        return r.clone();
    };
    normalize_number(&mut v);
    serde_json::from_value(v).unwrap_or_else(|_| r.clone())
}

fn sorted_value(v: &serde_json::Value) -> serde_json::Value {
    match v {
        serde_json::Value::Array(a) => {
            serde_json::Value::Array(a.iter().map(sorted_value).collect())
        }
        serde_json::Value::Object(o) => serde_json::Value::Object(sorted_map(o)),
        other => other.clone(),
    }
}

/// a copy with its keys inserted in name order (with or without
/// preserve_order, it iterates sorted)
fn sorted_map(
    m: &serde_json::Map<String, serde_json::Value>,
) -> serde_json::Map<String, serde_json::Value> {
    let mut keys: Vec<&String> = m.keys().collect();
    keys.sort();
    keys.into_iter()
        .map(|k| (k.clone(), sorted_value(&m[k])))
        .collect()
}

// ---------------------------------------------------------------- writer

/// widest line the writer puts a whole object or list on
const WIDTH: usize = 100;

/// canonical pretty text of anything serde can write (see the module doc).
/// `sort_keys` sorts every object's keys (the schema files); otherwise
/// struct fields keep their declaration order
pub(crate) fn canonical_json<T: Serialize>(value: &T, sort_keys: bool) -> String {
    let compact = serde_json::to_string(value).unwrap_or_else(|_| "null".into());
    let mut i = 0;
    let mut node = Node::parse(compact.as_bytes(), &mut i);
    if sort_keys {
        node.sort_keys();
    }
    let mut out = String::with_capacity(compact.len() * 2);
    node.write(0, 0, false, &mut out);
    out.push('\n');
    out
}

/// a json value as serde_json's compact writer printed it: strings and
/// numbers keep their exact text
enum Node<'a> {
    Scalar(&'a str),
    List(Vec<Node<'a>>),
    Object(Vec<(&'a str, Node<'a>)>),
}

impl<'a> Node<'a> {
    // the input is serde_json's own output: no whitespace, valid json
    fn parse(s: &'a [u8], i: &mut usize) -> Node<'a> {
        let text = |a: usize, b: usize| std::str::from_utf8(&s[a..b]).unwrap_or("null");
        match s.get(*i) {
            Some(b'{') => {
                *i += 1;
                let mut members = Vec::new();
                while s.get(*i) != Some(&b'}') && *i < s.len() {
                    let start = *i;
                    Node::skip_string(s, i);
                    let key = text(start, *i);
                    *i += 1; // ':'
                    members.push((key, Node::parse(s, i)));
                    if s.get(*i) == Some(&b',') {
                        *i += 1;
                    }
                }
                *i += 1;
                Node::Object(members)
            }
            Some(b'[') => {
                *i += 1;
                let mut items = Vec::new();
                while s.get(*i) != Some(&b']') && *i < s.len() {
                    items.push(Node::parse(s, i));
                    if s.get(*i) == Some(&b',') {
                        *i += 1;
                    }
                }
                *i += 1;
                Node::List(items)
            }
            Some(b'"') => {
                let start = *i;
                Node::skip_string(s, i);
                Node::Scalar(text(start, *i))
            }
            _ => {
                let start = *i;
                while *i < s.len() && !matches!(s[*i], b',' | b']' | b'}') {
                    *i += 1;
                }
                Node::Scalar(text(start, *i))
            }
        }
    }

    fn skip_string(s: &[u8], i: &mut usize) {
        *i += 1;
        while *i < s.len() {
            match s[*i] {
                b'\\' => *i += 2,
                b'"' => {
                    *i += 1;
                    return;
                }
                _ => *i += 1,
            }
        }
    }

    fn sort_keys(&mut self) {
        match self {
            Node::Scalar(_) => {}
            Node::List(items) => items.iter_mut().for_each(Node::sort_keys),
            Node::Object(members) => {
                members.sort_by(|a, b| a.0.cmp(b.0));
                members.iter_mut().for_each(|(_, v)| v.sort_keys());
            }
        }
    }

    /// a number as the files write it: 102 not 102.0, 0 not -0.0
    fn scalar_text(t: &str) -> &str {
        let t = t
            .strip_suffix(".0")
            .filter(|w| {
                let digits = w.strip_prefix('-').unwrap_or(w);
                !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit())
            })
            .unwrap_or(t);
        if t == "-0" { "0" } else { t }
    }

    fn flat(&self, out: &mut String) {
        match self {
            Node::Scalar(t) => out.push_str(Node::scalar_text(t)),
            Node::List(items) => {
                out.push('[');
                for (k, item) in items.iter().enumerate() {
                    if k > 0 {
                        out.push_str(", ");
                    }
                    item.flat(out);
                }
                out.push(']');
            }
            Node::Object(members) if members.is_empty() => out.push_str("{}"),
            Node::Object(members) => {
                out.push_str("{ ");
                for (k, (key, v)) in members.iter().enumerate() {
                    if k > 0 {
                        out.push_str(", ");
                    }
                    out.push_str(key);
                    out.push_str(": ");
                    v.flat(out);
                }
                out.push_str(" }");
            }
        }
    }

    /// write at the current position; `used` = columns already taken on
    /// this line (indent and key), `comma` = a comma follows
    fn write(&self, indent: usize, used: usize, comma: bool, out: &mut String) {
        let mut flat = String::new();
        self.flat(&mut flat);
        let fits = used + flat.len() + usize::from(comma) <= WIDTH;
        let pad = |n: usize, out: &mut String| out.extend(std::iter::repeat_n(' ', n));
        match self {
            Node::List(items) if !fits && !items.is_empty() => {
                out.push_str("[\n");
                for (k, item) in items.iter().enumerate() {
                    pad(indent + 2, out);
                    let more = k + 1 < items.len();
                    item.write(indent + 2, indent + 2, more, out);
                    if more {
                        out.push(',');
                    }
                    out.push('\n');
                }
                pad(indent, out);
                out.push(']');
            }
            Node::Object(members) if !fits && !members.is_empty() => {
                out.push_str("{\n");
                for (k, (key, v)) in members.iter().enumerate() {
                    pad(indent + 2, out);
                    out.push_str(key);
                    out.push_str(": ");
                    let more = k + 1 < members.len();
                    v.write(indent + 2, indent + 2 + key.len() + 2, more, out);
                    if more {
                        out.push(',');
                    }
                    out.push('\n');
                }
                pad(indent, out);
                out.push('}');
            }
            _ => out.push_str(&flat),
        }
    }
}

// ---------------------------------------------------------------- schema

/// the JSON Schema of course files, generated from these types
pub fn schema() -> serde_json::Value {
    serde_json::to_value(schemars::schema_for!(Course)).unwrap_or_default()
}

/// `schema` as the committed assets/courses/schema/course.schema.json
pub fn schema_json() -> String {
    canonical_json(&schema(), true)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_writer_keeps_struct_order_and_breaks_long_lines() {
        #[derive(Serialize)]
        struct S {
            b: f64,
            a: Vec<f64>,
        }
        let short = canonical_json(
            &S {
                b: 1.0,
                a: vec![0.5, -0.0],
            },
            false,
        );
        assert_eq!(short, "{ \"b\": 1, \"a\": [0.5, 0] }\n");
        let long = canonical_json(
            &S {
                b: 2.0,
                a: vec![1234.5678; 12],
            },
            false,
        );
        assert!(
            long.starts_with("{\n  \"b\": 2,\n  \"a\": [\n    1234.5678,\n"),
            "{long}"
        );
        assert!(long.ends_with("\n  ]\n}\n"), "{long}");
        // sorted for the schema files
        assert_eq!(
            canonical_json(&S { b: 1.0, a: vec![] }, true),
            "{ \"a\": [], \"b\": 1 }\n"
        );
    }

    #[test]
    fn strings_with_escapes_pass_through_untouched() {
        let v = serde_json::json!({ "k\"ey": "a \"quoted\" \\ value, with } and ]" });
        let text = canonical_json(&v, false);
        let back: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(back, v);
    }

    #[test]
    fn whole_floats_in_params_become_integers() {
        let mut v = serde_json::json!({ "a": 14.0, "b": [2.0, 2.5], "c": 1e300 });
        normalize_number(&mut v);
        assert_eq!(v, serde_json::json!({ "a": 14, "b": [2, 2.5], "c": 1e300 }));
    }
}
