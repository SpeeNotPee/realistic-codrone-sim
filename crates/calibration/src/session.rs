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

use cde_protocol::{FieldValue, Packet};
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

/// the telemetry kinds that get a `<kind>.csv` table (DataType names), in
/// the order of the pinned column lists in docs/log-format.md
pub const TELEMETRY: &[&str] = &[
    "State",
    "Attitude",
    "Position",
    "Altitude",
    "Motion",
    "RawMotion",
    "RawFlow",
    "Range",
    "Trim",
    "Count",
    "CardColor",
    "Joystick",
    "Button",
];

/// truth.csv header (sim sessions): world frame, origin at the takeoff spot
/// (x along the takeoff heading, y left, z up), m, m/s, deg, V, 0..1
pub const TRUTH_COLUMNS: &[&str] = &[
    "t",
    "x",
    "y",
    "z",
    "vx",
    "vy",
    "vz",
    "roll",
    "pitch",
    "yaw",
    "battery_v",
    "soc",
];

pub const SESSION_FILE: &str = "session.json";
pub const COMMANDS_FILE: &str = "commands.csv";
pub const EVENTS_FILE: &str = "events.csv";
pub const TRUTH_FILE: &str = "truth.csv";
const COMMANDS_HEADER: [&str; 5] = ["t", "data_type", "to", "payload", "summary"];
const EVENTS_HEADER: [&str; 3] = ["t", "kind", "detail"];

/// how a csv cell is written
#[derive(Clone, Copy, PartialEq)]
enum Cell {
    /// s, up to 6 decimals
    Time,
    /// a wire integer
    Int,
    /// a wire f32 (or a truth value): shortest round trip decimal, python repr style
    Float,
}

/// one leaf field of a payload: name, value, f32 or not
fn flatten(prefix: &str, v: &FieldValue, out: &mut Vec<(String, f64, bool)>) -> Option<()> {
    match v {
        // wire integers are at most 32 bits, exact in f64
        FieldValue::Int(i) => out.push((prefix.to_string(), *i as f64, false)),
        FieldValue::Float(f) => out.push((prefix.to_string(), f32_value(*f), true)),
        FieldValue::List(items) => {
            for (i, item) in items.iter().enumerate() {
                flatten(&format!("{prefix}_{i}"), item, out)?;
            }
        }
        FieldValue::Struct(fields) => {
            for (name, item) in fields {
                flatten(&format!("{prefix}_{name}"), item, out)?;
            }
        }
        FieldValue::Bytes(_) => return None,
    }
    Some(())
}

fn flat_fields(packet: &Packet) -> Option<Vec<(String, f64, bool)>> {
    let mut out = Vec::new();
    for (name, v) in packet.fields() {
        flatten(name, &v, &mut out)?;
    }
    Some(out)
}

/// the single fixed layout of a telemetry kind
fn telemetry_layout(data_type: &str) -> Option<&'static cde_protocol::Layout> {
    if !TELEMETRY.contains(&data_type) {
        return None;
    }
    let mut it = cde_protocol::LAYOUTS
        .iter()
        .filter(|l| l.data_type.name() == data_type);
    let layout = it.next()?;
    (it.next().is_none() && layout.min_len == layout.max_len).then_some(layout)
}

/// (column, f32 or not) for a telemetry kind, without t and t_ask
fn field_kinds(data_type: &str) -> Option<Vec<(String, bool)>> {
    let layout = telemetry_layout(data_type)?;
    let blank = (layout.decode)(&vec![0; layout.min_len])?;
    let fields = flat_fields(&blank)?;
    Some(fields.into_iter().map(|(n, _, f)| (n, f)).collect())
}

/// the csv columns of a telemetry kind (DataType name), without `t,t_ask`:
/// the cde-protocol wire fields in wire order, nested structs joined with
/// `_`, arrays indexed `_0`, `_1`. None for anything that isn't telemetry
pub fn columns(data_type: &str) -> Option<Vec<String>> {
    Some(
        field_kinds(data_type)?
            .into_iter()
            .map(|(n, _)| n)
            .collect(),
    )
}

/// the full header of a telemetry table: `t`, `t_ask`, then `columns`
pub fn telemetry_columns(data_type: &str) -> Option<Vec<String>> {
    let mut c = vec!["t".to_string(), "t_ask".to_string()];
    c.extend(columns(data_type)?);
    Some(c)
}

/// the csv view of a telemetry packet: its DataType name and the raw wire
/// values in `columns` order (f32 widened exactly). None for commands and
/// other non-telemetry packets
pub fn row(packet: &Packet) -> Option<(String, Vec<f64>)> {
    let dt = cde_protocol::DataType::from_raw(packet.data_type())?;
    let layout = telemetry_layout(dt.name())?;
    if layout.name != packet.name() {
        return None;
    }
    let values = flat_fields(packet)?
        .into_iter()
        .map(|(_, v, _)| v)
        .collect();
    Some((dt.name().to_string(), values))
}

/// tests/fixtures/columns.json: every telemetry kind's columns, for the
/// python recorder's tests
pub fn columns_json() -> String {
    let mut kinds: Vec<&str> = TELEMETRY.to_vec();
    kinds.sort_unstable();
    let mut out = String::from("{\n");
    for (i, kind) in kinds.iter().enumerate() {
        let cols: Vec<String> = columns(kind)
            .unwrap_or_default()
            .iter()
            .map(|c| format!("\"{c}\""))
            .collect();
        let sep = if i + 1 < kinds.len() { "," } else { "" };
        out.push_str(&format!("  \"{kind}\": [{}]{sep}\n", cols.join(", ")));
    }
    out.push_str("}\n");
    out
}

/// an f32 wire value as the csv keeps it: the f64 of the shortest decimal
/// that reads back as the same f32 (0.76f32 -> 0.76, not 0.7599999904632568),
/// so the text is short and `v as f32` gives the wire value back
pub fn f32_value(v: f32) -> f64 {
    if v.is_finite() {
        v.to_string().parse().unwrap_or(f64::from(v))
    } else {
        f64::from(v)
    }
}

/// a time as the csv keeps it: rounded to the microsecond
pub fn round_t(t: f64) -> f64 {
    fmt_time(t).parse().unwrap_or(t)
}

/// up to 6 decimals, trailing zeros dropped: 0.5, 3, 1.000001
fn fmt_time(t: f64) -> String {
    if t.is_nan() {
        return String::new();
    }
    let s = format!("{t:.6}");
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        &s
    };
    if s == "-0" { "0".into() } else { s.into() }
}

/// python's repr(float): shortest round trip digits, positional for
/// exponents -4..16, else like 1e-05 or 1.5e+16; always a '.' or an 'e'
fn fmt_float(v: f64) -> String {
    if v.is_nan() {
        return String::new();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    let sign = if v.is_sign_negative() { "-" } else { "" };
    let sci = format!("{:e}", v.abs());
    let (mantissa, exp) = sci.split_once('e').unwrap_or((&sci, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let n = digits.len() as i32;
    if (-4..16).contains(&exp) {
        if exp < 0 {
            let zeros = "0".repeat((-exp - 1) as usize);
            format!("{sign}0.{zeros}{digits}")
        } else if exp + 1 >= n {
            let zeros = "0".repeat((exp + 1 - n) as usize);
            format!("{sign}{digits}{zeros}.0")
        } else {
            let (int, frac) = digits.split_at((exp + 1) as usize);
            format!("{sign}{int}.{frac}")
        }
    } else {
        let (first, rest) = digits.split_at(1);
        let rest = if rest.is_empty() {
            String::new()
        } else {
            format!(".{rest}")
        };
        let esign = if exp < 0 { '-' } else { '+' };
        format!("{sign}{first}{rest}e{esign}{:02}", exp.abs())
    }
}

/// largest integer f64 counts exactly
const MAX_EXACT_INT: f64 = 9_007_199_254_740_992.0;

fn fmt_cell(v: f64, kind: Cell) -> String {
    match kind {
        Cell::Time => fmt_time(v),
        Cell::Int if v.fract() == 0.0 && v.abs() < MAX_EXACT_INT => format!("{}", v as i64),
        Cell::Int | Cell::Float => fmt_float(v),
    }
}

/// a csv cell, quoted when it has a comma, a quote or a line break
fn csv_text(s: &str) -> String {
    if s.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn unhex(s: &str) -> Result<Vec<u8>, String> {
    if !s.len().is_multiple_of(2) || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(format!("payload '{s}' is not hex (pairs of 0-9 a-f)"));
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|e| e.to_string()))
        .collect()
}

/// one csv record and the line it starts on
struct Record {
    line: usize,
    cells: Vec<String>,
}

/// rfc 4180 style: quoted cells may hold commas, doubled quotes and line
/// breaks. lf or crlf line ends, blank lines skipped, a utf-8 bom ignored
fn parse_csv(text: &str, file: &str) -> Result<Vec<Record>, LogError> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let bad = |line: usize, reason: String| LogError::Csv {
        file: file.to_string(),
        line,
        reason,
    };
    let mut out = Vec::new();
    let mut cells: Vec<String> = Vec::new();
    let mut cell = String::new();
    let mut line = 1;
    let mut start = 1;
    let mut chars = text.chars().peekable();
    let mut quoted = false;
    // the current cell was quoted and its closing quote seen
    let mut closed = false;
    while let Some(c) = chars.next() {
        if quoted {
            match c {
                '"' if chars.peek() == Some(&'"') => {
                    chars.next();
                    cell.push('"');
                }
                '"' => {
                    quoted = false;
                    closed = true;
                }
                _ => {
                    if c == '\n' {
                        line += 1;
                    }
                    cell.push(c);
                }
            }
            continue;
        }
        match c {
            ',' => {
                cells.push(std::mem::take(&mut cell));
                closed = false;
            }
            '\r' if chars.peek() == Some(&'\n') => {}
            '\n' => {
                cells.push(std::mem::take(&mut cell));
                if !(cells.len() == 1 && cells[0].is_empty() && !closed) {
                    out.push(Record {
                        line: start,
                        cells: std::mem::take(&mut cells),
                    });
                }
                cells.clear();
                closed = false;
                line += 1;
                start = line;
            }
            '"' if cell.is_empty() && !closed => quoted = true,
            _ if closed => {
                return Err(bad(line, format!("text after a closing quote: '{c}'")));
            }
            _ => cell.push(c),
        }
    }
    if quoted {
        return Err(bad(start, "a quoted cell never ends".into()));
    }
    if !cell.is_empty() || !cells.is_empty() || closed {
        cells.push(cell);
        out.push(Record { line: start, cells });
    }
    Ok(out)
}

/// the header row must be exactly `want`
fn check_header(records: &[Record], want: &[String], file: &str) -> Result<(), LogError> {
    let Some(first) = records.first() else {
        return Err(LogError::Csv {
            file: file.to_string(),
            line: 1,
            reason: "empty file, no header".into(),
        });
    };
    if first.cells != want {
        return Err(LogError::Csv {
            file: file.to_string(),
            line: first.line,
            reason: format!(
                "header '{}' should be '{}'",
                first.cells.join(","),
                want.join(",")
            ),
        });
    }
    Ok(())
}

fn check_width(r: &Record, n: usize, file: &str) -> Result<(), LogError> {
    if r.cells.len() != n {
        return Err(LogError::Csv {
            file: file.to_string(),
            line: r.line,
            reason: format!("{} cells, the header has {n}", r.cells.len()),
        });
    }
    Ok(())
}

/// a number cell; empty is NaN when `empty_ok`
fn number(r: &Record, i: usize, column: &str, file: &str, empty_ok: bool) -> Result<f64, LogError> {
    let s = r.cells[i].trim();
    if s.is_empty() && empty_ok {
        return Ok(f64::NAN);
    }
    s.parse::<f64>()
        .ok()
        .filter(|v| !v.is_nan())
        .ok_or_else(|| LogError::Csv {
            file: file.to_string(),
            line: r.line,
            reason: format!("'{s}' in column {column} is not a number"),
        })
}

fn strings(cols: &[&str]) -> Vec<String> {
    cols.iter().map(|c| c.to_string()).collect()
}

fn parse_table(text: &str, file: &str, header: &[String]) -> Result<Table, LogError> {
    let records = parse_csv(text, file)?;
    check_header(&records, header, file)?;
    let mut rows = Vec::with_capacity(records.len().saturating_sub(1));
    for r in &records[1..] {
        check_width(r, header.len(), file)?;
        let row = header
            .iter()
            .enumerate()
            .map(|(i, c)| number(r, i, c, file, i > 0))
            .collect::<Result<Vec<f64>, _>>()?;
        rows.push(row);
    }
    Ok(Table {
        columns: header.to_vec(),
        rows,
    })
}

fn parse_commands(text: &str) -> Result<Vec<CommandRow>, LogError> {
    let file = COMMANDS_FILE;
    let records = parse_csv(text, file)?;
    check_header(&records, &strings(&COMMANDS_HEADER), file)?;
    let mut out = Vec::with_capacity(records.len().saturating_sub(1));
    for r in &records[1..] {
        check_width(r, COMMANDS_HEADER.len(), file)?;
        let bad = |reason: String| LogError::Csv {
            file: file.to_string(),
            line: r.line,
            reason,
        };
        let t = number(r, 0, "t", file, false)?;
        let data_type = r.cells[1].clone();
        if !cde_protocol::DataType::ALL
            .iter()
            .any(|d| d.name() == data_type)
        {
            return Err(bad(format!("unknown data_type '{data_type}'")));
        }
        let to = r.cells[2].clone();
        if !cde_protocol::DeviceType::ALL.iter().any(|d| d.name() == to) {
            return Err(bad(format!("unknown device '{to}' in column to")));
        }
        let payload = unhex(&r.cells[3]).map_err(bad)?;
        out.push(CommandRow {
            t,
            data_type,
            to,
            payload,
            summary: r.cells[4].clone(),
        });
    }
    Ok(out)
}

fn parse_events(text: &str) -> Result<Vec<EventRow>, LogError> {
    let file = EVENTS_FILE;
    let records = parse_csv(text, file)?;
    check_header(&records, &strings(&EVENTS_HEADER), file)?;
    let mut out = Vec::with_capacity(records.len().saturating_sub(1));
    for r in &records[1..] {
        check_width(r, EVENTS_HEADER.len(), file)?;
        let t = number(r, 0, "t", file, false)?;
        if r.cells[1].is_empty() {
            return Err(LogError::Csv {
                file: file.to_string(),
                line: r.line,
                reason: "an event without a kind".into(),
            });
        }
        out.push(EventRow {
            t,
            kind: r.cells[1].clone(),
            detail: r.cells[2].clone(),
        });
    }
    Ok(out)
}

fn parse_meta(text: &str) -> Result<SessionMeta, LogError> {
    // a newer file says so before its unknown shape can fail the parse
    let value: serde_json::Value =
        serde_json::from_str(text).map_err(|e| LogError::Meta(e.to_string()))?;
    if let Some(f) = value.get("format").and_then(serde_json::Value::as_u64)
        && f > u64::from(FORMAT)
    {
        return Err(LogError::Format(u32::try_from(f).unwrap_or(u32::MAX)));
    }
    serde_json::from_str(text).map_err(|e| LogError::Meta(e.to_string()))
}

fn read_text(path: &Path) -> Result<String, LogError> {
    std::fs::read_to_string(path).map_err(|e| {
        LogError::Io(std::io::Error::new(
            e.kind(),
            format!("{}: {e}", path.display()),
        ))
    })
}

fn write_text(path: &Path, text: &str) -> Result<(), LogError> {
    std::fs::write(path, text).map_err(|e| {
        LogError::Io(std::io::Error::new(
            e.kind(),
            format!("{}: {e}", path.display()),
        ))
    })
}

fn remove_if_there(path: &Path) -> Result<(), LogError> {
    match std::fs::remove_file(path) {
        Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(LogError::Io(
            std::io::Error::new(e.kind(), format!("{}: {e}", path.display())),
        )),
        _ => Ok(()),
    }
}

/// a table's csv text with per column cell formats
fn table_text(table: &Table, kinds: &[Cell]) -> String {
    let mut out = table.columns.join(",");
    out.push('\n');
    for row in &table.rows {
        let cells: Vec<String> = row
            .iter()
            .zip(kinds)
            .map(|(v, k)| fmt_cell(*v, *k))
            .collect();
        out.push_str(&cells.join(","));
        out.push('\n');
    }
    out
}

/// columns must match and every row must be as wide
fn check_table(table: &Table, header: &[String], file: &str) -> Result<(), LogError> {
    if table.columns != header {
        return Err(LogError::Csv {
            file: file.to_string(),
            line: 1,
            reason: format!(
                "columns '{}' should be '{}'",
                table.columns.join(","),
                header.join(",")
            ),
        });
    }
    if let Some(i) = table.rows.iter().position(|r| r.len() != header.len()) {
        return Err(LogError::Csv {
            file: file.to_string(),
            line: i + 2,
            reason: format!(
                "{} cells, the header has {}",
                table.rows[i].len(),
                header.len()
            ),
        });
    }
    Ok(())
}

fn telemetry_cells(kind: &str) -> Option<Vec<Cell>> {
    let mut cells = vec![Cell::Time, Cell::Time];
    cells.extend(
        field_kinds(kind)?
            .into_iter()
            .map(|(_, f)| if f { Cell::Float } else { Cell::Int }),
    );
    Some(cells)
}

impl Session {
    /// reads a session folder. session.json, commands.csv and events.csv
    /// must be there; telemetry tables and truth.csv are read when present.
    /// other files are ignored
    pub fn load(dir: &Path) -> Result<Session, LogError> {
        let meta = parse_meta(&read_text(&dir.join(SESSION_FILE))?)?;
        let commands = parse_commands(&read_text(&dir.join(COMMANDS_FILE))?)?;
        let events = parse_events(&read_text(&dir.join(EVENTS_FILE))?)?;
        let mut telemetry = BTreeMap::new();
        for kind in TELEMETRY {
            let file = format!("{}.csv", file_stem(kind));
            let path = dir.join(&file);
            if path.is_file() {
                let header = telemetry_columns(kind).unwrap_or_default();
                let table = parse_table(&read_text(&path)?, &file, &header)?;
                telemetry.insert(kind.to_string(), table);
            }
        }
        let truth_path = dir.join(TRUTH_FILE);
        let truth = if truth_path.is_file() {
            Some(parse_table(
                &read_text(&truth_path)?,
                TRUTH_FILE,
                &strings(TRUTH_COLUMNS),
            )?)
        } else {
            None
        };
        Ok(Session {
            meta,
            commands,
            telemetry,
            events,
            truth,
        })
    }

    /// writes a session folder (creates it). writing what `load` read gives
    /// the same files back. tables of kinds not in this session and a
    /// truth.csv it doesn't have are removed; other files are left alone.
    /// times are kept to the microsecond (`round_t`)
    pub fn save(&self, dir: &Path) -> Result<(), LogError> {
        // check everything before writing anything
        let mut tables = Vec::new();
        for (kind, table) in &self.telemetry {
            let file = format!("{}.csv", file_stem(kind));
            let (Some(header), Some(cells)) = (telemetry_columns(kind), telemetry_cells(kind))
            else {
                return Err(LogError::Csv {
                    file,
                    line: 0,
                    reason: format!("{kind} is not a telemetry kind with a table"),
                });
            };
            check_table(table, &header, &file)?;
            tables.push((file, table_text(table, &cells)));
        }
        if let Some(truth) = &self.truth {
            check_table(truth, &strings(TRUTH_COLUMNS), TRUTH_FILE)?;
        }
        let meta =
            serde_json::to_string_pretty(&self.meta).map_err(|e| LogError::Meta(e.to_string()))?;

        std::fs::create_dir_all(dir).map_err(|e| {
            LogError::Io(std::io::Error::new(
                e.kind(),
                format!("{}: {e}", dir.display()),
            ))
        })?;
        write_text(&dir.join(SESSION_FILE), &(meta + "\n"))?;

        let mut text = COMMANDS_HEADER.join(",");
        text.push('\n');
        for c in &self.commands {
            text.push_str(&format!(
                "{},{},{},{},{}\n",
                fmt_time(c.t),
                csv_text(&c.data_type),
                csv_text(&c.to),
                hex(&c.payload),
                csv_text(&c.summary)
            ));
        }
        write_text(&dir.join(COMMANDS_FILE), &text)?;

        let mut text = EVENTS_HEADER.join(",");
        text.push('\n');
        for e in &self.events {
            text.push_str(&format!(
                "{},{},{}\n",
                fmt_time(e.t),
                csv_text(&e.kind),
                csv_text(&e.detail)
            ));
        }
        write_text(&dir.join(EVENTS_FILE), &text)?;

        for (file, text) in &tables {
            write_text(&dir.join(file), text)?;
        }
        for kind in TELEMETRY {
            if !self.telemetry.contains_key(*kind) {
                remove_if_there(&dir.join(format!("{}.csv", file_stem(kind))))?;
            }
        }
        match &self.truth {
            Some(truth) => {
                let mut cells = vec![Cell::Time];
                cells.resize(TRUTH_COLUMNS.len(), Cell::Float);
                write_text(&dir.join(TRUTH_FILE), &table_text(truth, &cells))?;
            }
            None => remove_if_there(&dir.join(TRUTH_FILE))?,
        }
        Ok(())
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
