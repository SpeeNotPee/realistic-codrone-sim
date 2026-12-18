//! writing fitted profiles: the base profile's toml text with the fitted
//! values swapped in (comments and order kept, so profiles diff cleanly),
//! each marked `calibrated` with what it came from; the team average of
//! several drones' profiles; firmware version checks.
//!
//! owner: profiles and reports (M6 agent P). signatures pinned by the
//! groundwork (the app saves through them).
//!
//! the edits go through toml_edit, so everything the writer doesn't touch
//! keeps its exact bytes. every written text is loaded again with
//! `Profile::from_toml_str` before it is returned: a value the loader
//! refuses (a negative time constant, a falling ocv curve) is an error here
//! rather than a broken file later.

use crate::fit::FittedParam;
use crate::session::SessionMeta;
use sim_core::Profile;
use sim_core::profile::Source;
use toml_edit::{DocumentMut, Item, TableLike, Value};

/// what goes into the written profile's [meta]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CalibrationMeta {
    /// profile name, e.g. "team-drone-a"
    pub name: String,
    /// human description of the drone
    pub drone: String,
    /// firmware the logs were recorded with
    pub firmware: Option<[u16; 3]>,
    /// Session::name of each session used
    pub sessions: Vec<String>,
    /// one line, e.g. "4 of 4 targets met on 23 holdout segments"
    pub fit_quality: String,
    /// rfc 3339 date of the fit
    pub date: String,
    /// the base profile's name
    pub base: String,
}

/// [meta] firmware of a profile fitted on logs without a firmware version
pub const UNKNOWN_FIRMWARE: &str = "unknown";
/// [meta] firmware of a team average over drones on different firmware
pub const MIXED_FIRMWARE: &str = "mixed";
/// the first line of a header this module wrote contains this, so writing
/// over a written profile replaces the header instead of stacking another
const HEADER_TAG: &str = "written by the calibration fit";
/// the same for a profile calibrated by hand
const HAND_TAG: &str = "written by the hand calibration";
/// values outside this range are written with an exponent, like the
/// hand-written profile does for small values (7.3e-5); inside, plain decimals
const PLAIN_DECIMAL_RANGE: std::ops::Range<f64> = 1e-4..1e15;
/// the profile's unit string of plain numbers; notes leave it out
const DIMENSIONLESS: &str = "1";
/// whole numbers up to this are exact in f64 (2^53)
const MAX_EXACT_INTEGER: f64 = 9_007_199_254_740_992.0;

/// the base profile text with `fitted` written in. Err names the key that
/// couldn't be written (unknown key, wrong length)
pub fn write_profile(
    base_text: &str,
    fitted: &[FittedParam],
    meta: &CalibrationMeta,
) -> Result<String, String> {
    let mut doc = parse(base_text, "base profile")?;
    let date = meta.date.get(..10).unwrap_or(&meta.date);
    let n = meta.sessions.len();
    let sessions = format!("{n} session{}", if n == 1 { "" } else { "s" });
    for f in fitted {
        let old = read_param(&doc, &f.key)?;
        if old.unit != f.unit {
            return Err(format!(
                "{}: fitted in '{}', the profile has '{}'",
                f.key, f.unit, old.unit
            ));
        }
        let what = one_line(&f.note);
        let what = if what.is_empty() {
            String::new()
        } else {
            format!(": {what}")
        };
        let unit = if old.unit.is_empty() || old.unit == DIMENSIONLESS {
            String::new()
        } else {
            format!(" {}", old.unit)
        };
        let note = format!(
            "calibrated {date} from {sessions} ({}){what}; was {}{unit} ({})",
            f.group.id(),
            old.shown,
            old.source
        );
        set_param(&mut doc, &f.key, &f.after, Some(&note))?;
    }

    let firmware = meta
        .firmware
        .map_or_else(|| UNKNOWN_FIRMWARE.to_string(), firmware_string);
    let description = format!(
        "calibrated on {date} from {sessions}, starting from {base}; parameters not marked calibrated are still {base}'s",
        base = meta.base
    );
    let m = meta_table(&mut doc)?;
    set_meta(m, "name", Value::from(meta.name.as_str()));
    set_meta(m, "drone", Value::from(one_line(&meta.drone)));
    set_meta(m, "firmware", Value::from(firmware));
    set_meta(m, "description", Value::from(description));
    set_meta(m, "calibrated", Value::from(meta.date.as_str()));
    set_meta(m, "base", Value::from(meta.base.as_str()));
    set_meta(m, "sessions", string_array(&meta.sessions));
    set_meta(m, "fit_quality", Value::from(one_line(&meta.fit_quality)));
    m.remove("average_of");

    let header = [
        format!(
            "# {}: calibrated profile, {HEADER_TAG} on {date} from {}.",
            meta.name, meta.base
        ),
        format!(
            "# the comments below are {}'s; values with source = \"calibrated\" were fitted.",
            meta.base
        ),
    ];
    finish(doc, &header)
}

/// what goes into a profile calibrated by hand: its [meta] and the words
/// each value's note gets
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HandMeta {
    /// profile name, e.g. "team-drone-b"
    pub name: String,
    /// human description of the drone; empty keeps the base profile's
    pub drone: String,
    /// the drone's firmware ("25.2.1"); empty keeps the base profile's
    pub firmware: String,
    /// how the values were measured, written into each value's note
    pub how: String,
    /// rfc 3339 date (or just the day)
    pub date: String,
    /// the base profile's name
    pub base: String,
}

/// the base profile text with values the team measured by hand written in
/// (keys and values in profile units, e.g. from `hand::edits`). each value
/// that differs from the base is marked `calibrated` with a note saying it
/// was set by hand, when, how and what it was. values equal to the base's
/// are left alone; Err when nothing differs, for an unknown key or a list
/// of the wrong length, or when the result doesn't load
pub fn write_by_hand(
    base_text: &str,
    values: &[(String, Vec<f64>)],
    meta: &HandMeta,
) -> Result<String, String> {
    let base = Profile::from_toml_str(base_text).map_err(|e| format!("base profile: {e}"))?;
    let mut doc = parse(base_text, "base profile")?;
    let date = meta.date.get(..10).unwrap_or(&meta.date);
    let how = one_line(&meta.how);
    let mut changed = 0usize;
    for (key, v) in values {
        let old = read_param(&doc, key)?;
        let same = base.params.get(key).is_some_and(|p| {
            p.value.len() == v.len()
                && p.value
                    .iter()
                    .zip(v)
                    .all(|(a, b)| a.to_bits() == b.to_bits())
        });
        if same {
            continue;
        }
        let unit = if old.unit.is_empty() || old.unit == DIMENSIONLESS {
            String::new()
        } else {
            format!(" {}", old.unit)
        };
        let what = if how.is_empty() {
            String::new()
        } else {
            format!(": {how}")
        };
        let note = format!(
            "set by hand {date}{what}; was {}{unit} ({})",
            old.shown, old.source
        );
        set_param(&mut doc, key, v, Some(&note))?;
        changed += 1;
    }
    if changed == 0 {
        return Err("nothing to write: every value is the same as in the base profile".into());
    }

    let firmware = one_line(&meta.firmware);
    let firmware = if firmware.is_empty() {
        base.meta.firmware.clone()
    } else if firmware == UNKNOWN_FIRMWARE || parse_firmware(&firmware).is_some() {
        firmware
    } else {
        return Err(format!(
            "firmware {firmware:?}: write it like 25.2.1 (the drone's firmware, shown by codrone-sim record check), or leave it empty"
        ));
    };
    let drone = match one_line(&meta.drone) {
        d if d.is_empty() => base.meta.drone.clone(),
        d => d,
    };
    let values_word = if changed == 1 { "value" } else { "values" };
    let fit_quality = match &base.meta.fit_quality {
        Some(q) if !q.is_empty() => {
            format!(
                "{changed} {values_word} set by hand on top of {}: {q}",
                meta.base
            )
        }
        _ => format!("{changed} {values_word} set by hand, not fitted to flight logs"),
    };
    let description = format!(
        "calibrated by hand on {date}, starting from {base}: the values with source = \"calibrated\" and a \"set by hand\" note were measured by the team; everything else is {base}'s",
        base = meta.base
    );
    let m = meta_table(&mut doc)?;
    set_meta(m, "name", Value::from(meta.name.as_str()));
    set_meta(m, "drone", Value::from(drone));
    set_meta(m, "firmware", Value::from(firmware));
    set_meta(m, "description", Value::from(description));
    set_meta(m, "calibrated", Value::from(meta.date.as_str()));
    set_meta(m, "base", Value::from(meta.base.as_str()));
    set_meta(m, "fit_quality", Value::from(fit_quality));

    let header = [
        format!(
            "# {}: profile calibrated by hand, {HAND_TAG} on {date} from {}.",
            meta.name, meta.base
        ),
        format!(
            "# the comments below are {}'s; values with source = \"calibrated\" were set by hand or fitted (their notes say which).",
            meta.base
        ),
    ];
    finish(doc, &header)
}

/// the average of several drones' profiles (names and toml texts): every
/// calibrated value averaged, the rest taken from the first
pub fn team_average(profiles: &[(String, String)], name: &str) -> Result<String, String> {
    let Some((first_name, first_text)) = profiles.first() else {
        return Err("a team average needs at least one profile".into());
    };
    let loaded = profiles
        .iter()
        .map(|(n, t)| {
            Profile::from_toml_str(t)
                .map(|p| (n.as_str(), p))
                .map_err(|e| format!("{n}: {e}"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut doc = parse(first_text, first_name)?;

    for key in loaded[0].1.params.keys() {
        // only the drones calibrated for this value take part
        let calibrated: Vec<(&str, &[f64])> = loaded
            .iter()
            .filter_map(|(n, p)| {
                let v = p.params.get(key)?;
                (v.source == Source::Calibrated).then_some((*n, v.value.as_slice()))
            })
            .collect();
        let Some(&(first_member, first_values)) = calibrated.first() else {
            continue;
        };
        if let Some((n, v)) = calibrated
            .iter()
            .find(|(_, v)| v.len() != first_values.len())
        {
            return Err(format!(
                "{key}: {n} has {} values, {first_member} has {}; they can't be averaged",
                v.len(),
                first_values.len()
            ));
        }
        let count = calibrated.len() as f64;
        let mean: Vec<f64> = (0..first_values.len())
            .map(|i| calibrated.iter().map(|(_, v)| v[i]).sum::<f64>() / count)
            .collect();
        let each: Vec<String> = calibrated
            .iter()
            .map(|(n, v)| format!("{n}: {}", shown(v)))
            .collect();
        let note = format!(
            "team average of {} drone{} ({})",
            calibrated.len(),
            if calibrated.len() == 1 { "" } else { "s" },
            each.join(", ")
        );
        set_param(&mut doc, key, &mean, Some(&note))?;
    }

    let names: Vec<String> = loaded.iter().map(|(n, _)| n.to_string()).collect();
    let firmwares: Vec<&str> = loaded
        .iter()
        .map(|(_, p)| p.meta.firmware.as_str())
        .collect();
    let (firmware, firmware_note) = if firmwares.iter().all(|f| *f == firmwares[0]) {
        (
            firmwares[0].to_string(),
            format!("firmware {}", firmwares[0]),
        )
    } else {
        let each: Vec<String> = names
            .iter()
            .zip(&firmwares)
            .map(|(n, f)| format!("{n} {f}"))
            .collect();
        (
            MIXED_FIRMWARE.to_string(),
            format!("mixed firmware: {}", each.join(", ")),
        )
    };
    let mut sessions: Vec<String> = Vec::new();
    for s in loaded.iter().flat_map(|(_, p)| &p.meta.sessions) {
        if !sessions.contains(s) {
            sessions.push(s.clone());
        }
    }
    let latest = loaded
        .iter()
        .filter_map(|(_, p)| p.meta.calibrated.clone())
        .max();
    let list = names.join(", ");

    let m = meta_table(&mut doc)?;
    set_meta(m, "name", Value::from(name));
    set_meta(m, "drone", Value::from(format!("team average of {list}")));
    set_meta(m, "firmware", Value::from(firmware));
    set_meta(
        m,
        "description",
        Value::from(format!(
            "team average of {list} ({firmware_note}): calibrated values averaged over the drones calibrated for them, everything else from {first_name}"
        )),
    );
    match latest {
        Some(d) => set_meta(m, "calibrated", Value::from(d)),
        None => {
            m.remove("calibrated");
        }
    }
    set_meta(m, "base", Value::from(first_name.as_str()));
    set_meta(m, "sessions", string_array(&sessions));
    set_meta(
        m,
        "fit_quality",
        Value::from(format!(
            "team average of {} profiles; each member's fit quality is in its own profile",
            names.len()
        )),
    );
    set_meta(m, "average_of", string_array(&names));

    let header = [
        format!("# {name}: team average profile of {list}, {HEADER_TAG}."),
        format!(
            "# the comments below are {first_name}'s; values with source = \"calibrated\" are averages."
        ),
    ];
    finish(doc, &header)
}

/// Some(warning) when the profile was fitted on a different firmware than
/// the session was flown with (spec: re-calibrate after firmware updates)
pub fn firmware_mismatch(profile: &Profile, session: &SessionMeta) -> Option<String> {
    let flown = session.drone.firmware?;
    let who = format!(
        "session {} ({}) was flown with drone firmware {}",
        session.created,
        session.drone.name,
        firmware_string(flown)
    );
    match parse_firmware(&profile.meta.firmware) {
        Some(v) if v == flown => None,
        Some(v) => Some(format!(
            "profile {} is for drone firmware {}, but {who}: re-calibrate after firmware updates",
            profile.meta.name,
            firmware_string(v)
        )),
        None => Some(format!(
            "profile {} doesn't record one drone firmware version (\"{}\"), and {who}: check that the profile fits this drone, or re-calibrate",
            profile.meta.name, profile.meta.firmware
        )),
    }
}

/// "25.2.1" -> [25, 2, 1]
pub fn parse_firmware(s: &str) -> Option<[u16; 3]> {
    let mut out = [0u16; 3];
    let mut parts = s.trim().split('.');
    for o in &mut out {
        *o = parts.next()?.parse().ok()?;
    }
    parts.next().is_none().then_some(out)
}

/// [25, 2, 1] -> "25.2.1"
pub fn firmware_string(v: [u16; 3]) -> String {
    format!("{}.{}.{}", v[0], v[1], v[2])
}

/// the base text with some values replaced and nothing else changed (no
/// source, note or meta edits), for building trial profiles. Err names the
/// key (unknown key, wrong length) or says why the result doesn't load
pub fn with_values(base_text: &str, values: &[(String, Vec<f64>)]) -> Result<String, String> {
    let mut doc = parse(base_text, "base profile")?;
    for (key, v) in values {
        set_param(&mut doc, key, v, None)?;
    }
    let text = doc.to_string();
    Profile::from_toml_str(&text).map_err(|e| format!("the edited profile doesn't load: {e}"))?;
    Ok(text)
}

// ---------------------------------------------------------------- toml editing

fn parse(text: &str, what: &str) -> Result<DocumentMut, String> {
    text.parse::<DocumentMut>()
        .map_err(|e| format!("{what}: {}", one_line(&e.to_string())))
}

/// one parameter's table as written
struct OldParam {
    unit: String,
    source: String,
    /// the old value as the note shows it
    shown: String,
}

fn split_key(key: &str) -> Result<(&str, &str), String> {
    key.split_once('.')
        .ok_or_else(|| format!("{key}: not a \"section.name\" profile key"))
}

fn no_such(key: &str) -> String {
    format!("{key}: no such parameter in the profile")
}

fn param_table<'a>(doc: &'a DocumentMut, key: &str) -> Result<&'a dyn TableLike, String> {
    let (section, name) = split_key(key)?;
    doc.get(section)
        .and_then(Item::as_table_like)
        .and_then(|s| s.get(name))
        .and_then(Item::as_table_like)
        .ok_or_else(|| no_such(key))
}

fn param_table_mut<'a>(
    doc: &'a mut DocumentMut,
    key: &str,
) -> Result<&'a mut dyn TableLike, String> {
    let (section, name) = split_key(key)?;
    doc.get_mut(section)
        .and_then(Item::as_table_like_mut)
        .and_then(|s| s.get_mut(name))
        .and_then(Item::as_table_like_mut)
        .ok_or_else(|| no_such(key))
}

fn read_param(doc: &DocumentMut, key: &str) -> Result<OldParam, String> {
    let t = param_table(doc, key)?;
    let text = |field: &str| -> Result<String, String> {
        t.get(field)
            .and_then(Item::as_str)
            .map(String::from)
            .ok_or_else(|| format!("{key}: no {field} string"))
    };
    let value = t
        .get("value")
        .and_then(Item::as_value)
        .ok_or_else(|| format!("{key}: no value"))?;
    let shown = match value {
        Value::Array(a) => {
            let items = a
                .iter()
                .map(|v| number_of(v).map(|x| number_text(x, Some(v))))
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| format!("{key}: value is not a list of numbers"))?;
            format!("[{}]", items.join(", "))
        }
        v => number_text(
            number_of(v).ok_or_else(|| format!("{key}: value is not a number"))?,
            Some(v),
        ),
    };
    Ok(OldParam {
        unit: text("unit")?,
        source: text("source")?,
        shown,
    })
}

/// writes `values` into the parameter's value (keeping its layout and the
/// number style of each element); with a note, also marks it calibrated
fn set_param(
    doc: &mut DocumentMut,
    key: &str,
    values: &[f64],
    note: Option<&str>,
) -> Result<(), String> {
    if let Some(x) = values.iter().find(|x| !x.is_finite()) {
        return Err(format!("{key}: {x} is not a finite number"));
    }
    let t = param_table_mut(doc, key)?;
    let item = t
        .get_mut("value")
        .and_then(Item::as_value_mut)
        .ok_or_else(|| format!("{key}: no value"))?;
    let old_len = match item {
        Value::Array(a) => a.len(),
        _ => 1,
    };
    if values.len() != old_len {
        return Err(format!(
            "{key}: {} value(s) given, the profile has {old_len}",
            values.len()
        ));
    }
    match item {
        Value::Array(a) => {
            for (i, x) in values.iter().enumerate() {
                if !same_number(a.get(i), *x) {
                    let new = number_value(*x, a.get(i))?;
                    a.replace(i, new);
                }
            }
        }
        old => {
            if !same_number(Some(old), values[0]) {
                let new = number_value(values[0], Some(old))?;
                replace_value(old, new);
            }
        }
    }
    if let Some(note) = note {
        for (field, text) in [("source", "calibrated"), ("note", note)] {
            match t.get_mut(field).and_then(Item::as_value_mut) {
                Some(v) => replace_value(v, Value::from(text)),
                None => {
                    t.insert(field, Item::Value(Value::from(text)));
                }
            }
        }
    }
    Ok(())
}

/// swaps a value, keeping the whitespace and comments around the old one
fn replace_value(old: &mut Value, mut new: Value) {
    *new.decor_mut() = old.decor().clone();
    *old = new;
}

fn meta_table(doc: &mut DocumentMut) -> Result<&mut dyn TableLike, String> {
    doc.get_mut("meta")
        .and_then(Item::as_table_like_mut)
        .ok_or_else(|| "the base profile has no [meta] table".to_string())
}

fn set_meta(m: &mut dyn TableLike, key: &str, value: Value) {
    match m.get_mut(key).and_then(Item::as_value_mut) {
        Some(old) => replace_value(old, value),
        None => {
            m.insert(key, Item::Value(value));
        }
    }
}

fn string_array(items: &[String]) -> Value {
    Value::Array(items.iter().map(String::as_str).collect())
}

/// the new header on top (an old one of ours replaced), then a load check
fn finish(doc: DocumentMut, header: &[String]) -> Result<String, String> {
    let body = doc.to_string();
    let body = match body.lines().next() {
        Some(first)
            if first.starts_with('#')
                && (first.contains(HEADER_TAG) || first.contains(HAND_TAG)) =>
        {
            // drop our old header up to and including its blank line
            match body.find("\n\n") {
                Some(i) => body[i + 2..].to_string(),
                None => String::new(),
            }
        }
        _ => body,
    };
    let text = format!("{}\n\n{body}", header.join("\n"));
    Profile::from_toml_str(&text).map_err(|e| format!("the written profile doesn't load: {e}"))?;
    Ok(text)
}

// ---------------------------------------------------------------- numbers

/// an unchanged number keeps its exact text (0.040 stays 0.040)
fn same_number(old: Option<&Value>, x: f64) -> bool {
    old.and_then(number_of)
        .is_some_and(|o| o.to_bits() == x.to_bits())
}

fn number_of(v: &Value) -> Option<f64> {
    match v {
        Value::Float(f) => Some(*f.value()),
        Value::Integer(i) => Some(*i.value() as f64),
        _ => None,
    }
}

/// a number as toml text in the style of `like`: an integer where `like`
/// was one and the value is whole, an exponent where `like` had one or
/// the value is tiny or huge, else the shortest decimal that reads back
/// bit for bit
fn number_text(x: f64, like: Option<&Value>) -> String {
    let was_integer = matches!(like, Some(Value::Integer(_)));
    if was_integer && x.fract() == 0.0 && x.abs() <= MAX_EXACT_INTEGER {
        return format!("{}", x as i64);
    }
    let was_exponent = match like {
        Some(Value::Float(f)) => f.display_repr().contains(['e', 'E']),
        _ => false,
    };
    if was_exponent || (x != 0.0 && !PLAIN_DECIMAL_RANGE.contains(&x.abs())) {
        return format!("{x:e}");
    }
    let s = format!("{x}");
    if s.contains('.') { s } else { format!("{s}.0") }
}

fn number_value(x: f64, like: Option<&Value>) -> Result<Value, String> {
    let text = number_text(x, like);
    text.parse::<Value>()
        .map_err(|e| format!("{text}: {}", one_line(&e.to_string())))
}

/// values as the team average note shows them: one number, or a list
fn shown(values: &[f64]) -> String {
    match values {
        [x] => number_text(*x, None),
        many => {
            let items: Vec<String> = many.iter().map(|x| number_text(*x, None)).collect();
            format!("[{}]", items.join(", "))
        }
    }
}

/// newlines and runs of whitespace become single spaces
fn one_line(s: &str) -> String {
    s.split_whitespace().collect::<Vec<_>>().join(" ")
}
