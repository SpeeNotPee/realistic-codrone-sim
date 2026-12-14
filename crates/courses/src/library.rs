//! the element library: every element type, its parameters and their
//! defaults with citations, read from assets/courses/elements.json. owner C
//! (the loader, the format and the resolver), the field author fills the
//! file.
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
//!     "cube": { ...
//!         "size": { "kind": "choice", "choices": ["large", "small"], "default": "large" },
//!         "width": { "kind": "length", "default": 17, "follows": "size",
//!                    "defaults": { "large": 17, "small": 12 }, ... },
//!     "ball": { ...
//!         "mass": { "kind": "number", "unit": "g", "default": 3.4, ... } },
//!     ... } }
//! ```
//!
//! optional additions by C (M5): `unit` on plain numbers (g, kg, oz, s, ms,
//! %; converted to SI by `resolve`), `follows` + `defaults` (a param whose
//! default depends on a choice param, e.g. the cube's sizes), and the
//! `text` kind (any string, e.g. an element id; a `choice` with no
//! `choices` means the same).
//!
//! list params have a fixed object shape per type (see `list_fields`):
//! `spiral.rings` items are `{ outer_diameter, inner_diameter,
//! center_height, offset_x, offset_y (lengths), yaw (angle) }`, ring 1 the
//! lowest; `track.segments` items are `{ piece: straight | turn45 | turn90 |
//! turn180, color: green | blue | yellow, side: left | right (turns) }`.

use crate::course::{Cite, CourseError, Element, Source, SourceDoc};
use crate::units::{Units, number_unit_si};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Kit {
    /// RECF field element kit, reused every season
    Field,
    /// this season's game elements
    Game,
    /// sim-only helpers (drill markers, zones)
    Marker,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ParamKind {
    /// in the file's length unit
    Length,
    /// in the file's angle unit
    Angle,
    /// a plain number (in `unit`, if the spec gives one)
    #[default]
    Number,
    /// a whole number
    Count,
    /// one of `choices` (any string when `choices` is empty)
    Choice,
    Bool,
    /// a list of objects (track segments, spiral rings): the object shape
    /// per type is in the module doc and `list_fields`
    List,
    /// any string (element ids)
    Text,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ParamSpec {
    pub kind: ParamKind,
    pub default: Value,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub choices: Vec<String>,
    /// in the library's units (for lengths and angles) or `unit`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    /// plain numbers: g, kg, oz, lb, s, ms or % (`resolve` gives SI)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
    /// a choice param of the same type whose value picks this param's
    /// default from `defaults` (cube sizes)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub follows: Option<String>,
    /// with `follows`: the default for each choice; `default` for the rest
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub defaults: BTreeMap<String, Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<Source>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cite: Vec<Cite>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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

/// an element library file
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ElementLibrary {
    pub format: u32,
    pub units: Units,
    #[serde(default)]
    pub sources: BTreeMap<String, SourceDoc>,
    #[serde(default)]
    pub types: BTreeMap<String, ElementType>,
}

/// the element types and param names pinned in the M5 contract (3.2):
/// every type the library has must define these params
pub const PINNED: &[(&str, &[&str])] = &[
    (
        "arch_gate",
        &[
            "color",
            "outer_width",
            "outer_height",
            "inner_width",
            "inner_height",
            "wire_span",
            "band_depth",
            "foot_span",
        ],
    ),
    (
        "keyhole_gate",
        &[
            "color",
            "outer_diameter",
            "inner_diameter",
            "center_height",
            "stand",
        ],
    ),
    ("spiral", &["rings", "stand"]),
    ("cube", &["size", "width", "height", "open_sides"]),
    (
        "landing_pad",
        &["color", "outer_diameter", "bullseye_diameter", "thickness"],
    ),
    ("programming_mat", &["length", "width", "thickness"]),
    ("tunnel", &["diameter", "length", "bottom_height", "axis"]),
    ("pillar", &["height", "diameter"]),
    (
        "track",
        &[
            "segments",
            "piece_length",
            "turn_radius",
            "channel_width",
            "channel_depth",
            "loading_raise",
        ],
    ),
    ("goal", &["side_length", "wall_height", "wall_thickness"]),
    (
        "low_switch",
        &[
            "plate_color",
            "plate_length",
            "plate_width",
            "pivot_height",
            "rest_angle",
            "travel",
        ],
    ),
    (
        "high_switch",
        &[
            "pole_height",
            "plate_length",
            "plate_width",
            "level_plate_length",
            "level_plate_width",
            "rest_angle",
            "travel",
            "wire_to",
        ],
    ),
    ("block", &["length", "width", "height"]),
    ("bean_bag", &["size", "thickness", "on"]),
    ("ball", &["diameter", "on", "at"]),
    ("zone", &["size_x", "size_y", "bottom", "top"]),
    ("wall", &["width", "height", "thickness"]),
    ("color_card", &["color", "length", "width"]),
    ("blackout_curtain", &["width", "height"]),
];

/// the object shape of a list param: field name, kind, choices, required
pub type ListField = (&'static str, ParamKind, &'static [&'static str], bool);

/// the fields of a list param's objects (None: a list this crate doesn't
/// know, taken as written)
pub fn list_fields(type_name: &str, param: &str) -> Option<&'static [ListField]> {
    const RING: &[ListField] = &[
        ("outer_diameter", ParamKind::Length, &[], true),
        ("inner_diameter", ParamKind::Length, &[], true),
        ("center_height", ParamKind::Length, &[], true),
        ("offset_x", ParamKind::Length, &[], false),
        ("offset_y", ParamKind::Length, &[], false),
        ("yaw", ParamKind::Angle, &[], false),
    ];
    const SEGMENT: &[ListField] = &[
        (
            "piece",
            ParamKind::Choice,
            &["straight", "turn45", "turn90", "turn180"],
            true,
        ),
        (
            "color",
            ParamKind::Choice,
            &["green", "blue", "yellow"],
            true,
        ),
        ("side", ParamKind::Choice, &["left", "right"], false),
    ];
    match (type_name, param) {
        ("spiral", "rings") => Some(RING),
        ("track", "segments") => Some(SEGMENT),
        _ => None,
    }
}

/// a param after `resolve`: lengths in m, angles in rad, numbers in SI
/// (their `unit`), the rest as written
#[derive(Clone, Debug, PartialEq)]
pub enum ParamValue {
    Length(f64),
    Angle(f64),
    Number(f64),
    Count(i64),
    Choice(String),
    Text(String),
    Bool(bool),
    List(Vec<BTreeMap<String, ParamValue>>),
    /// a list this crate has no shape for, as written
    Raw(Value),
}

/// an element's params resolved: the library defaults merged with the
/// element's own values, checked and in SI
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Params {
    pub values: BTreeMap<String, ParamValue>,
}

impl Params {
    pub fn get(&self, name: &str) -> Option<&ParamValue> {
        self.values.get(name)
    }

    /// a length, m
    pub fn length(&self, name: &str) -> Option<f64> {
        match self.get(name)? {
            ParamValue::Length(v) => Some(*v),
            _ => None,
        }
    }

    /// an angle, rad
    pub fn angle(&self, name: &str) -> Option<f64> {
        match self.get(name)? {
            ParamValue::Angle(v) => Some(*v),
            _ => None,
        }
    }

    /// a plain number in SI (kg for masses given in g)
    pub fn number(&self, name: &str) -> Option<f64> {
        match self.get(name)? {
            ParamValue::Number(v) => Some(*v),
            ParamValue::Count(n) => Some(*n as f64),
            _ => None,
        }
    }

    pub fn count(&self, name: &str) -> Option<i64> {
        match self.get(name)? {
            ParamValue::Count(n) => Some(*n),
            _ => None,
        }
    }

    /// a choice or text param
    pub fn choice(&self, name: &str) -> Option<&str> {
        match self.get(name)? {
            ParamValue::Choice(s) | ParamValue::Text(s) => Some(s),
            _ => None,
        }
    }

    pub fn flag(&self, name: &str) -> Option<bool> {
        match self.get(name)? {
            ParamValue::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn list(&self, name: &str) -> Option<&[BTreeMap<String, ParamValue>]> {
        match self.get(name)? {
            ParamValue::List(l) => Some(l),
            _ => None,
        }
    }
}

/// one thing wrong with an element's params. `at` is relative to the
/// element: "type", "params.color", "params.rings[1].inner_diameter"
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParamError {
    pub at: String,
    pub message: String,
}

impl std::fmt::Display for ParamError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.at.is_empty() {
            write!(f, "{}", self.message)
        } else {
            write!(f, "{}: {}", self.at, self.message)
        }
    }
}

/// the library format this crate reads
pub const FORMAT: u32 = 1;

/// the bundled library: assets/courses/elements.json
const BUNDLED: &str = include_str!("../../../assets/courses/elements.json");

impl ElementLibrary {
    /// parse a library file's text (format only; `check` finds the rest)
    pub fn parse(text: &str) -> Result<ElementLibrary, String> {
        let mut de = serde_json::Deserializer::from_str(text);
        let mut lib: ElementLibrary =
            serde_path_to_error::deserialize(&mut de).map_err(|e| crate::course::path_error(&e))?;
        de.end().map_err(|e| e.to_string())?;
        if lib.format != FORMAT {
            return Err(format!(
                "format {}: this version reads element library format {FORMAT} only",
                lib.format
            ));
        }
        // whole floats as integers, the way the writer prints them
        for t in lib.types.values_mut() {
            for spec in t.params.values_mut() {
                crate::course::normalize_number(&mut spec.default);
                spec.defaults
                    .values_mut()
                    .for_each(crate::course::normalize_number);
            }
        }
        Ok(lib)
    }

    /// read a library file: format errors and `check` errors fail it
    pub fn load(path: &Path) -> Result<ElementLibrary, CourseError> {
        let text =
            std::fs::read_to_string(path).map_err(|e| CourseError::Io(path.to_path_buf(), e))?;
        let lib = ElementLibrary::parse(&text)
            .map_err(|e| CourseError::Format(format!("{}: {e}", path.display())))?;
        let problems = lib.check();
        if problems.is_empty() {
            Ok(lib)
        } else {
            Err(CourseError::Invalid(
                problems
                    .into_iter()
                    .map(|p| format!("{}: {p}", path.display()))
                    .collect(),
            ))
        }
    }

    /// the library built into the binary (assets/courses/elements.json)
    pub fn bundled() -> ElementLibrary {
        static LIB: OnceLock<ElementLibrary> = OnceLock::new();
        LIB.get_or_init(|| {
            ElementLibrary::parse(BUNDLED).expect("the bundled element library parses")
        })
        .clone()
    }

    /// canonical text (same writer as course files)
    pub fn to_json(&self) -> String {
        let mut lib = self.clone();
        for t in lib.types.values_mut() {
            for s in t.params.values_mut() {
                s.default = sort_value(&s.default);
            }
        }
        crate::course::canonical_json(&lib, false)
    }

    pub fn spec(&self, type_name: &str, param: &str) -> Option<&ParamSpec> {
        self.types.get(type_name)?.params.get(param)
    }

    /// problems in the library itself: defaults that don't fit their kind,
    /// pinned params missing, `follows` naming no choice param, unknown
    /// units, citations of unknown documents
    pub fn check(&self) -> Vec<String> {
        let mut out = Vec::new();
        for (tname, t) in &self.types {
            if let Some((_, names)) = PINNED.iter().find(|(n, _)| n == tname) {
                for n in *names {
                    if !t.params.contains_key(*n) {
                        out.push(format!(
                            "types.{tname}: no param \"{n}\" (pinned in the M5 contract)"
                        ));
                    }
                }
            }
            for c in &t.cite {
                if !self.sources.contains_key(&c.doc) {
                    out.push(format!(
                        "types.{tname}.cite: unknown document \"{}\"",
                        c.doc
                    ));
                }
            }
            for (pname, spec) in &t.params {
                let at = format!("types.{tname}.params.{pname}");
                let lib = self.units;
                if let Err(e) = resolve_value(tname, pname, spec, &spec.default, lib) {
                    out.extend(e.into_iter().map(|e| format!("{at}.default{}", tail(&e))));
                }
                if let Some(u) = &spec.unit
                    && number_unit_si(u).is_none()
                {
                    out.push(format!("{at}.unit: unknown unit \"{u}\""));
                }
                if let Some(f) = &spec.follows {
                    match t.params.get(f) {
                        Some(fs) if fs.kind == ParamKind::Choice => {
                            for (k, v) in &spec.defaults {
                                if !fs.choices.is_empty() && !fs.choices.contains(k) {
                                    out.push(format!(
                                        "{at}.defaults.{k}: \"{k}\" isn't a choice of {f}"
                                    ));
                                }
                                if let Err(e) = resolve_value(tname, pname, spec, v, lib) {
                                    out.extend(
                                        e.into_iter()
                                            .map(|e| format!("{at}.defaults.{k}{}", tail(&e))),
                                    );
                                }
                            }
                        }
                        _ => out.push(format!(
                            "{at}.follows: \"{f}\" isn't a choice param of {tname}"
                        )),
                    }
                } else if !spec.defaults.is_empty() {
                    out.push(format!("{at}.defaults: needs \"follows\""));
                }
                for c in &spec.cite {
                    if !self.sources.contains_key(&c.doc) {
                        out.push(format!("{at}.cite: unknown document \"{}\"", c.doc));
                    }
                }
            }
        }
        out
    }

    /// an element's params: the library defaults (library units) merged
    /// with the element's own (course units, `units`), type checked
    /// (unknown param, wrong kind, a choice not offered, out of min/max) and
    /// converted to SI
    pub fn resolve(&self, element: &Element, units: Units) -> Result<Params, Vec<ParamError>> {
        let Some(t) = self.types.get(&element.kind) else {
            return Err(vec![ParamError {
                at: "type".into(),
                message: format!(
                    "unknown element type \"{}\" (the library has {})",
                    element.kind,
                    self.types.keys().cloned().collect::<Vec<_>>().join(", ")
                ),
            }]);
        };
        let mut errors = Vec::new();
        for name in element.params.keys() {
            if !t.params.contains_key(name) {
                errors.push(ParamError {
                    at: format!("params.{name}"),
                    message: format!(
                        "\"{name}\" isn't a param of {} (it has {})",
                        element.kind,
                        t.params.keys().cloned().collect::<Vec<_>>().join(", ")
                    ),
                });
            }
        }
        let mut values = BTreeMap::new();
        // choices first: params that follow one take their default from it
        let (plain, following): (Vec<_>, Vec<_>) =
            t.params.iter().partition(|(_, s)| s.follows.is_none());
        for (name, spec) in plain.into_iter().chain(following) {
            let (raw, raw_units) = match element.params.get(name) {
                Some(v) => (v, units),
                None => {
                    let picked = spec.follows.as_ref().and_then(|f| match values.get(f) {
                        Some(ParamValue::Choice(c)) => spec.defaults.get(c),
                        _ => None,
                    });
                    (picked.unwrap_or(&spec.default), self.units)
                }
            };
            match resolve_value(&element.kind, name, spec, raw, raw_units) {
                Ok(v) => {
                    if let Some(e) = range_error(spec, &v, self.units) {
                        errors.push(ParamError {
                            at: format!("params.{name}"),
                            message: e,
                        });
                    }
                    values.insert(name.clone(), v);
                }
                Err(e) => errors.extend(e),
            }
        }
        if errors.is_empty() {
            Ok(Params { values })
        } else {
            Err(errors)
        }
    }
}

fn tail(e: &ParamError) -> String {
    // "params.x.rings[0].yaw: ..." -> the part after the param name
    let rest = e.at.split_once('.').map(|(_, r)| r).unwrap_or("");
    let rest = rest.find(['[', '.']).map(|i| &rest[i..]).unwrap_or("");
    format!("{rest}: {}", e.message)
}

fn sort_value(v: &Value) -> Value {
    match v {
        Value::Array(a) => Value::Array(a.iter().map(sort_value).collect()),
        Value::Object(o) => {
            let mut keys: Vec<&String> = o.keys().collect();
            keys.sort();
            Value::Object(
                keys.into_iter()
                    .map(|k| (k.clone(), sort_value(&o[k])))
                    .collect(),
            )
        }
        other => other.clone(),
    }
}

fn brief(v: &Value) -> String {
    match v {
        Value::String(s) => format!("\"{s}\""),
        Value::Array(_) => "a list".into(),
        Value::Object(_) => "an object".into(),
        other => other.to_string(),
    }
}

/// one value of kind `spec.kind` in `units` -> SI
fn resolve_value(
    type_name: &str,
    name: &str,
    spec: &ParamSpec,
    v: &Value,
    units: Units,
) -> Result<ParamValue, Vec<ParamError>> {
    let at = format!("params.{name}");
    scalar(spec.kind, &spec.choices, spec.unit.as_deref(), v, units)
        .map_err(|m| {
            vec![ParamError {
                at: at.clone(),
                message: m,
            }]
        })
        .or_else(|e| {
            if spec.kind == ParamKind::List {
                list(type_name, name, v, units)
            } else {
                Err(e)
            }
        })
}

fn wants(kind: ParamKind) -> &'static str {
    match kind {
        ParamKind::Length => "a length (a number)",
        ParamKind::Angle => "an angle (a number)",
        ParamKind::Number => "a number",
        ParamKind::Count => "a whole number",
        ParamKind::Choice => "a choice (a string)",
        ParamKind::Bool => "true or false",
        ParamKind::List => "a list",
        ParamKind::Text => "a string",
    }
}

/// every kind but lists
fn scalar(
    kind: ParamKind,
    choices: &[String],
    unit: Option<&str>,
    v: &Value,
    units: Units,
) -> Result<ParamValue, String> {
    let wrong = || format!("wants {}, not {}", wants(kind), brief(v));
    match kind {
        ParamKind::Length => v
            .as_f64()
            .map(|x| ParamValue::Length(units.length_si(x)))
            .ok_or_else(wrong),
        ParamKind::Angle => v
            .as_f64()
            .map(|x| ParamValue::Angle(units.angle_si(x)))
            .ok_or_else(wrong),
        ParamKind::Number => {
            let f = unit.and_then(number_unit_si).unwrap_or(1.0);
            v.as_f64()
                .map(|x| ParamValue::Number(x * f))
                .ok_or_else(wrong)
        }
        ParamKind::Count => match v.as_i64() {
            Some(n) => Ok(ParamValue::Count(n)),
            None => match v.as_f64() {
                Some(x) if x.fract() == 0.0 && x.abs() < 9e15 => Ok(ParamValue::Count(x as i64)),
                _ => Err(wrong()),
            },
        },
        ParamKind::Choice => {
            let s = v.as_str().ok_or_else(wrong)?;
            if choices.is_empty() || choices.iter().any(|c| c == s) {
                Ok(ParamValue::Choice(s.to_string()))
            } else {
                Err(format!("\"{s}\" is not one of {}", choices.join(", ")))
            }
        }
        ParamKind::Text => v
            .as_str()
            .map(|s| ParamValue::Text(s.to_string()))
            .ok_or_else(wrong),
        ParamKind::Bool => v.as_bool().map(ParamValue::Bool).ok_or_else(wrong),
        ParamKind::List => Err(wrong()),
    }
}

fn list(
    type_name: &str,
    name: &str,
    v: &Value,
    units: Units,
) -> Result<ParamValue, Vec<ParamError>> {
    let at = format!("params.{name}");
    let Some(items) = v.as_array() else {
        return Err(vec![ParamError {
            at,
            message: format!("wants a list, not {}", brief(v)),
        }]);
    };
    let Some(fields) = list_fields(type_name, name) else {
        return Ok(ParamValue::Raw(v.clone()));
    };
    let mut errors = Vec::new();
    let mut out = Vec::new();
    for (i, item) in items.iter().enumerate() {
        let at_i = format!("{at}[{i}]");
        let Some(obj) = item.as_object() else {
            errors.push(ParamError {
                at: at_i,
                message: format!("wants an object, not {}", brief(item)),
            });
            continue;
        };
        for k in obj.keys() {
            if !fields.iter().any(|f| f.0 == k) {
                errors.push(ParamError {
                    at: format!("{at_i}.{k}"),
                    message: format!(
                        "\"{k}\" isn't a field of {name} (fields: {})",
                        fields.iter().map(|f| f.0).collect::<Vec<_>>().join(", ")
                    ),
                });
            }
        }
        let mut m = BTreeMap::new();
        for (fname, kind, choices, required) in fields {
            let choices: Vec<String> = choices.iter().map(|c| c.to_string()).collect();
            match obj.get(*fname) {
                Some(fv) => match scalar(*kind, &choices, None, fv, units) {
                    Ok(pv) => {
                        m.insert(fname.to_string(), pv);
                    }
                    Err(e) => errors.push(ParamError {
                        at: format!("{at_i}.{fname}"),
                        message: e,
                    }),
                },
                None if *required => errors.push(ParamError {
                    at: format!("{at_i}.{fname}"),
                    message: "missing".into(),
                }),
                None => {}
            }
        }
        // turns need a side
        if type_name == "track"
            && matches!(m.get("piece"), Some(ParamValue::Choice(p)) if p != "straight")
            && !m.contains_key("side")
        {
            errors.push(ParamError {
                at: format!("{at_i}.side"),
                message: "a turn needs a side (left or right)".into(),
            });
        }
        out.push(m);
    }
    if errors.is_empty() {
        Ok(ParamValue::List(out))
    } else {
        Err(errors)
    }
}

/// min/max are in the library's units (or the number's `unit`)
fn range_error(spec: &ParamSpec, v: &ParamValue, lib: Units) -> Option<String> {
    let (si, to_si): (f64, &dyn Fn(f64) -> f64) = match v {
        ParamValue::Length(x) => (*x, &|m| lib.length_si(m)),
        ParamValue::Angle(x) => (*x, &|m| lib.angle_si(m)),
        ParamValue::Number(x) => {
            let f = spec.unit.as_deref().and_then(number_unit_si).unwrap_or(1.0);
            (*x, &move |m| m * f)
        }
        ParamValue::Count(n) => (*n as f64, &|m| m),
        _ => return None,
    };
    // a little slack for the unit conversion
    let eps = 1e-9 * si.abs().max(1.0);
    if let Some(min) = spec.min
        && si < to_si(min) - eps
    {
        return Some(format!("below the minimum {min} (library units)"));
    }
    if let Some(max) = spec.max
        && si > to_si(max) + eps
    {
        return Some(format!("above the maximum {max} (library units)"));
    }
    None
}

/// the JSON Schema of element library files, generated from these types
pub fn schema() -> Value {
    serde_json::to_value(schemars::schema_for!(ElementLibrary)).unwrap_or_default()
}

/// `schema` as the committed assets/courses/schema/elements.schema.json
pub fn schema_json() -> String {
    crate::course::canonical_json(&schema(), true)
}
