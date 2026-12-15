//! the fit report: real and simulated traces overlaid per axis, error
//! metrics, parameter values with uncertainty, pass or fail against the
//! targets. one self-contained html file (inline svg, no scripts) plus a
//! json twin for tools.
//!
//! owner: profiles and reports (M6 agent P). signatures pinned by the
//! groundwork (the app writes reports through them).
//!
//! both outputs are built from one json model so they always carry the same
//! content. the html has no scripts, fonts, images or links: it opens from
//! a usb stick or an email attachment and prints on paper. colours are the
//! okabe-ito palette (colourblind safe) with dash patterns on top, so the
//! traces stay apart in greyscale too.

use crate::captures::CaptureResult;
use crate::fit::{FitResult, FittedParam, Overlay};
use crate::metrics::Metric;
use crate::profile_out::firmware_mismatch;
use crate::session::SessionMeta;
use serde_json::{Map, Value, json};
use sim_core::Profile;
use sim_core::profile::Source;

/// report.json "format"
pub const FORMAT: u32 = 1;

/// a self-contained html report
pub fn to_html(
    result: &FitResult,
    captures: Option<&CaptureResult>,
    sessions: &[SessionMeta],
) -> String {
    html::render(&model(result, captures, sessions))
}

/// the same content as json (metrics, params, groups, warnings; overlays
/// included)
pub fn to_json(
    result: &FitResult,
    captures: Option<&CaptureResult>,
    sessions: &[SessionMeta],
) -> String {
    let mut out = String::new();
    write_json(&mut out, &model(result, captures, sessions), 0);
    out.push('\n');
    out
}

/// the report's content, as json. html::render reads it back
fn model(result: &FitResult, captures: Option<&CaptureResult>, sessions: &[SessionMeta]) -> Value {
    let p = &result.profile;
    let mut warnings: Vec<String> = result.warnings.clone();
    warnings.extend(sessions.iter().filter_map(|s| firmware_mismatch(p, s)));
    if let Some(c) = captures {
        warnings.extend(c.warnings.iter().map(|w| format!("captures: {w}")));
    }
    json!({
        "format": FORMAT,
        "kind": "codrone-sim calibration report",
        "profile": {
            "name": p.meta.name,
            "drone": p.meta.drone,
            "firmware": p.meta.firmware,
            "calibrated": p.meta.calibrated,
            "base": p.meta.base,
            "fit_quality": p.meta.fit_quality,
        },
        "summary": summary(&result.metrics),
        "metrics": result.metrics.iter().map(metric).collect::<Vec<_>>(),
        "session_names": result.sessions,
        "sessions": sessions.iter().map(session).collect::<Vec<_>>(),
        "groups": result.groups.iter().map(|g| json!({
            "id": g.group.id(),
            "title": g.group.title(),
            "segments": g.segments,
            "cost_before": num(g.cost_before),
            "cost_after": num(g.cost_after),
            "iterations": g.iterations,
            "converged": g.converged,
            "skipped": g.skipped,
        })).collect::<Vec<_>>(),
        "params": result.params.iter().map(|f| param(f, Some(p))).collect::<Vec<_>>(),
        "holdout": result.holdout,
        "overlays": overlays_in_order(&result.overlays).into_iter().map(overlay).collect::<Vec<_>>(),
        "captures": captures.map(|c| json!({
            "params": c.params.iter().map(|f| param(f, Some(p))).collect::<Vec<_>>(),
            "checks": c.checks.iter().map(metric).collect::<Vec<_>>(),
            "colors_toml": c.colors_toml,
            "warnings": c.warnings,
        })),
        "warnings": warnings,
    })
}

/// json numbers: NaN and infinities become null
fn num(x: f64) -> Value {
    serde_json::Number::from_f64(x).map_or(Value::Null, Value::Number)
}

fn nums(xs: &[f64]) -> Value {
    Value::Array(xs.iter().map(|x| num(*x)).collect())
}

fn summary(metrics: &[Metric]) -> Value {
    let met = metrics.iter().filter(|m| m.pass == Some(true)).count();
    let missed = metrics.iter().filter(|m| m.pass == Some(false)).count();
    let not_measured = metrics.len() - met - missed;
    // pass only when every target was measured and met
    let pass = if missed > 0 {
        Some(false)
    } else if not_measured > 0 || metrics.is_empty() {
        None
    } else {
        Some(true)
    };
    json!({
        "targets": metrics.len(),
        "met": met,
        "missed": missed,
        "not_measured": not_measured,
        "pass": pass,
    })
}

fn metric(m: &Metric) -> Value {
    json!({
        "id": m.id,
        "name": m.name,
        "value": m.value.map_or(Value::Null, num),
        "unit": m.unit,
        "target": num(m.target),
        "pass": m.pass,
        "segments": m.segments,
        "note": m.note,
    })
}

fn param(f: &FittedParam, profile: Option<&Profile>) -> Value {
    json!({
        "key": f.key,
        "group": f.group.id(),
        "unit": f.unit,
        "before": nums(&f.before),
        "after": nums(&f.after),
        "sigma": nums(&f.sigma),
        "source": profile.and_then(|p| source_before(p, &f.key)),
        "note": f.note,
    })
}

/// the profile's source names
const SOURCES: [(Source, &str); 5] = [
    (Source::Published, "published"),
    (Source::Measured, "measured"),
    (Source::Estimated, "estimated"),
    (Source::Assumed, "assumed"),
    (Source::Calibrated, "calibrated"),
];

/// where the value before the fit came from: the result profile's source,
/// or, where the fitted profile already says calibrated, the "(source)"
/// that profile_out's note ends with
fn source_before(p: &Profile, key: &str) -> Option<String> {
    let param = p.params.get(key)?;
    let from_note = param
        .note
        .strip_suffix(')')
        .and_then(|n| n.rsplit_once('('))
        .map(|(_, s)| s)
        .filter(|s| SOURCES.iter().any(|(_, name)| name == s));
    match from_note {
        Some(s) if param.source == Source::Calibrated => Some(s.to_string()),
        _ => SOURCES
            .iter()
            .find(|(src, _)| *src == param.source)
            .map(|(_, name)| name.to_string()),
    }
}

fn session(m: &SessionMeta) -> Value {
    let ok = m.segments.iter().filter(|s| s.ok).count();
    json!({
        "name": format!("{}_{}", m.created, m.drone.name),
        "created": m.created,
        "source": m.source,
        "drone": m.drone,
        "venue": m.venue,
        "sim": m.sim,
        "software": m.software,
        "routine": m.routine,
        "phases": m.phases,
        "segments": {"total": m.segments.len(), "ok": ok},
        "truth": m.truth.len(),
        "captures": m.captures.len(),
        "notes": m.notes,
    })
}

/// holdout overlays first (they are the validation), each group in the
/// fit's order
fn overlays_in_order(all: &[Overlay]) -> Vec<&Overlay> {
    let mut out: Vec<&Overlay> = all.iter().filter(|o| o.holdout).collect();
    out.extend(all.iter().filter(|o| !o.holdout));
    out
}

fn overlay(o: &Overlay) -> Value {
    let points =
        |p: &[[f64; 2]]| Value::Array(p.iter().map(|[t, v]| json!([num(*t), num(*v)])).collect());
    json!({
        "segment": o.segment,
        "signal": o.signal,
        "unit": o.unit,
        "holdout": o.holdout,
        "rmse_before": rmse(&o.real, &o.sim_before).map_or(Value::Null, num),
        "rmse_after": rmse(&o.real, &o.sim_after).map_or(Value::Null, num),
        "real": points(&o.real),
        "sim_before": points(&o.sim_before),
        "sim_after": points(&o.sim_after),
    })
}

/// rms of real minus sim, sim linearly interpolated at the real times
/// (real samples outside the sim's time span are skipped)
fn rmse(real: &[[f64; 2]], sim: &[[f64; 2]]) -> Option<f64> {
    let sim: Vec<[f64; 2]> = sim
        .iter()
        .copied()
        .filter(|p| p[0].is_finite() && p[1].is_finite())
        .collect();
    let mut sum = 0.0;
    let mut n = 0usize;
    for &[t, v] in real.iter().filter(|p| p[0].is_finite() && p[1].is_finite()) {
        let i = sim.partition_point(|p| p[0] < t);
        let s = if i < sim.len() && sim[i][0] == t {
            sim[i][1]
        } else if i == 0 || i == sim.len() {
            continue;
        } else {
            let (a, b) = (sim[i - 1], sim[i]);
            a[1] + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0])
        };
        sum += (v - s) * (v - s);
        n += 1;
    }
    (n > 0).then(|| (sum / n as f64).sqrt())
}

// ---------------------------------------------------------------- json text

/// pretty json, but arrays of numbers (and of number pairs) on one line, so
/// overlays stay compact and the file still reads well
fn write_json(out: &mut String, v: &Value, indent: usize) {
    let pad = |n: usize| "  ".repeat(n);
    match v {
        Value::Array(items) if items.is_empty() => out.push_str("[]"),
        Value::Array(items) if items.iter().all(flat) => {
            out.push('[');
            for (i, x) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                out.push_str(&compact(x));
            }
            out.push(']');
        }
        Value::Array(items) => {
            out.push_str("[\n");
            for (i, x) in items.iter().enumerate() {
                out.push_str(&pad(indent + 1));
                write_json(out, x, indent + 1);
                out.push_str(if i + 1 < items.len() { ",\n" } else { "\n" });
            }
            out.push_str(&pad(indent));
            out.push(']');
        }
        Value::Object(map) if map.is_empty() => out.push_str("{}"),
        Value::Object(map) => write_object(out, map, indent),
        scalar => out.push_str(&compact(scalar)),
    }
}

/// keys that read best first, in this order; the rest follow alphabetically
const KEY_ORDER: &[&str] = &[
    "format",
    "kind",
    "profile",
    "summary",
    "metrics",
    "session_names",
    "sessions",
    "groups",
    "params",
    "holdout",
    "overlays",
    "captures",
    "warnings",
    "id",
    "key",
    "name",
    "title",
    "segment",
    "signal",
    "unit",
    "created",
    "source",
];

fn write_object(out: &mut String, map: &Map<String, Value>, indent: usize) {
    let rank = |k: &str| {
        KEY_ORDER
            .iter()
            .position(|o| *o == k)
            .unwrap_or(KEY_ORDER.len())
    };
    let mut entries: Vec<(&String, &Value)> = map.iter().collect();
    entries.sort_by_key(|(k, _)| (rank(k), *k));
    out.push_str("{\n");
    for (i, (k, x)) in entries.into_iter().enumerate() {
        out.push_str(&"  ".repeat(indent + 1));
        out.push_str(&compact(&Value::String(k.clone())));
        out.push_str(": ");
        write_json(out, x, indent + 1);
        out.push_str(if i + 1 < map.len() { ",\n" } else { "\n" });
    }
    out.push_str(&"  ".repeat(indent));
    out.push('}');
}

/// a scalar, or an array of scalars
fn flat(v: &Value) -> bool {
    match v {
        Value::Array(a) => a.iter().all(|x| !x.is_array() && !x.is_object()),
        Value::Object(_) => false,
        _ => true,
    }
}

fn compact(v: &Value) -> String {
    serde_json::to_string(v).unwrap_or_default()
}

// ---------------------------------------------------------------- html

mod html {
    //! the html page from the report model

    use super::Value;
    use std::fmt::Write as _;

    /// okabe-ito: real black, sim before orange (dashed), sim after blue
    const REAL_COLOUR: &str = "#000000";
    const BEFORE_COLOUR: &str = "#e69f00";
    const AFTER_COLOUR: &str = "#0072b2";
    /// svg plot size in user units and its margins
    const PLOT_W: f64 = 640.0;
    const PLOT_H: f64 = 210.0;
    const MARGIN_LEFT: f64 = 62.0;
    const MARGIN_RIGHT: f64 = 12.0;
    const MARGIN_TOP: f64 = 10.0;
    const MARGIN_BOTTOM: f64 = 28.0;
    /// share of the value span added above and below the traces
    const Y_PAD: f64 = 0.06;
    /// significant digits in tables and axis labels
    const DIGITS: i32 = 4;
    /// about this many value and time ticks per plot
    const Y_TICKS: f64 = 4.0;
    const T_TICKS: f64 = 6.0;

    const STYLE: &str = "\
body { font: 14px/1.45 system-ui, -apple-system, 'Segoe UI', Roboto, sans-serif; color: #111; background: #fff; margin: 2em auto; max-width: 70em; padding: 0 1em; }
h1 { font-size: 1.6em; margin-bottom: 0.2em; }
h2 { font-size: 1.25em; border-bottom: 1px solid #bbb; padding-bottom: 0.2em; margin-top: 1.8em; }
h3 { font-size: 1.05em; margin-top: 1.4em; }
table { border-collapse: collapse; width: 100%; margin: 0.6em 0; font-size: 0.93em; }
th, td { border: 1px solid #ccc; padding: 0.25em 0.45em; text-align: left; vertical-align: top; }
th { background: #f2f2f2; }
td.num { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
.pass { color: #006b3c; font-weight: bold; }
.fail { color: #b00020; font-weight: bold; }
.nodata { color: #666; font-weight: bold; }
.verdict { font-size: 1.1em; padding: 0.5em 0.8em; border: 2px solid #999; display: inline-block; }
.verdict.pass { border-color: #006b3c; }
.verdict.fail { border-color: #b00020; }
.meta { color: #444; }
.badge { font-size: 0.8em; border: 1px solid #555; border-radius: 3px; padding: 0 0.3em; margin-left: 0.4em; }
figure { margin: 1em 0; break-inside: avoid; page-break-inside: avoid; }
figure.holdout { border-left: 4px solid #555; padding-left: 0.6em; }
figcaption { font-weight: bold; margin-bottom: 0.2em; }
figcaption .rmse { font-weight: normal; color: #444; }
svg { width: 100%; max-width: 48em; height: auto; display: block; }
.legend span { margin-right: 1.4em; white-space: nowrap; }
pre { background: #f6f6f6; border: 1px solid #ddd; padding: 0.6em; overflow-x: auto; font-size: 0.85em; }
footer { margin-top: 2.5em; color: #666; font-size: 0.85em; }
@media print {
  body { margin: 0; max-width: none; font-size: 11pt; }
  h2 { break-after: avoid; page-break-after: avoid; }
  table, tr { break-inside: avoid; page-break-inside: avoid; }
  pre { white-space: pre-wrap; }
}
";

    pub(super) fn render(m: &Value) -> String {
        let mut h = String::new();
        let name = text(&m["profile"]["name"]);
        h.push_str("<!doctype html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n");
        let _ = writeln!(h, "<title>Calibration report: {}</title>", esc(&name));
        let _ = writeln!(h, "<style>\n{STYLE}</style>\n</head>\n<body>");
        header(&mut h, m);
        summary(&mut h, m);
        sessions(&mut h, m);
        groups(&mut h, m);
        params_section(&mut h, m);
        overlays(&mut h, m);
        captures(&mut h, m);
        warnings(&mut h, m);
        h.push_str(
            "<footer>Written by codrone-sim-calibrate. The same content is in report.json. \
             Targets: docs/SPEC.md, Testing and validation, layer 4; how to read this report: docs/calibration.md.</footer>\n",
        );
        h.push_str("</body>\n</html>\n");
        h
    }

    fn header(h: &mut String, m: &Value) {
        let p = &m["profile"];
        let _ = writeln!(h, "<h1>Calibration report: {}</h1>", esc(&text(&p["name"])));
        let mut facts = vec![
            format!("Drone: {}", esc(&text(&p["drone"]))),
            format!("firmware {}", esc(&text(&p["firmware"]))),
        ];
        if let Some(c) = p["calibrated"].as_str() {
            facts.push(format!("calibrated {}", esc(c)));
        }
        if let Some(b) = p["base"].as_str() {
            facts.push(format!("from {}", esc(b)));
        }
        let n = m["session_names"].as_array().map_or(0, Vec::len);
        facts.push(format!("{n} session{}", plural(n)));
        let _ = writeln!(h, "<p class=\"meta\">{}</p>", facts.join(" · "));
        if let Some(q) = p["fit_quality"].as_str() {
            let _ = writeln!(h, "<p class=\"meta\">Fit quality: {}</p>", esc(q));
        }
    }

    fn summary(h: &mut String, m: &Value) {
        h.push_str("<section id=\"summary\">\n<h2>Summary</h2>\n");
        let s = &m["summary"];
        let count = |k: &str| s[k].as_u64().unwrap_or(0);
        let (targets, met, missed, none) = (
            count("targets"),
            count("met"),
            count("missed"),
            count("not_measured"),
        );
        if targets == 0 || met + missed == 0 {
            h.push_str("<p class=\"verdict\">No targets measured: the holdout segments had no data for them.</p>\n");
        } else {
            let (class, word) = match s["pass"].as_bool() {
                Some(true) => ("pass", "PASS"),
                Some(false) => ("fail", "FAIL"),
                None => ("", "INCOMPLETE"),
            };
            let mut line = format!("{word}: {met} of {targets} targets met on holdout segments");
            if missed > 0 {
                let _ = write!(line, ", {missed} missed");
            }
            if none > 0 {
                let _ = write!(line, ", {none} not measured");
            }
            let _ = writeln!(h, "<p class=\"verdict {class}\">{line}.</p>");
        }
        let rows: Vec<Vec<Cell>> = list(&m["metrics"])
            .iter()
            .map(|x| {
                let unit = text(&x["unit"]);
                vec![
                    Cell::text(&text(&x["name"])),
                    Cell::num(&with_unit(fmt(x["value"].as_f64()), &unit)),
                    Cell::num(&format!(
                        "≤ {}",
                        with_unit(fmt(x["target"].as_f64()), &unit)
                    )),
                    verdict(&x["pass"]),
                    Cell::num(&x["segments"].to_string()),
                    Cell::text(&text(&x["note"])),
                ]
            })
            .collect();
        if !rows.is_empty() {
            table(
                h,
                &[
                    "Target",
                    "Value",
                    "Target value",
                    "Result",
                    "Segments",
                    "Note",
                ],
                &rows,
            );
        }
        let holdout: Vec<String> = list(&m["holdout"]).iter().map(text).collect();
        if !holdout.is_empty() {
            let _ = writeln!(
                h,
                "<p class=\"meta\">Holdout segments ({}): {}</p>",
                holdout.len(),
                esc(&holdout.join(", "))
            );
        }
        h.push_str("</section>\n");
    }

    fn sessions(h: &mut String, m: &Value) {
        h.push_str("<section id=\"sessions\">\n<h2>Sessions</h2>\n");
        let metas = list(&m["sessions"]);
        if metas.is_empty() {
            let names: Vec<String> = list(&m["session_names"]).iter().map(text).collect();
            if names.is_empty() {
                h.push_str("<p>No sessions.</p>\n");
            } else {
                let _ = writeln!(h, "<p>{}</p>", esc(&names.join(", ")));
            }
            h.push_str("</section>\n");
            return;
        }
        let rows: Vec<Vec<Cell>> = metas
            .iter()
            .map(|s| {
                let d = &s["drone"];
                let v = &s["venue"];
                let mut source = text(&s["source"]);
                if let Some(sim) = s["sim"].as_object() {
                    let _ = write!(
                        source,
                        " ({}, {}, seed {})",
                        text(&sim["profile"]),
                        text(&sim["realism"]),
                        sim["seed"]
                    );
                }
                let mut drone = text(&d["name"]);
                for (k, label) in [("edition", ""), ("battery_id", "battery ")] {
                    if let Some(x) = d[k].as_str().filter(|x| !x.is_empty()) {
                        let _ = write!(drone, ", {label}{x}");
                    }
                }
                let firmware = format!(
                    "drone {}, controller {}",
                    version(&d["firmware"]),
                    version(&d["controller_firmware"])
                );
                let mut venue = text(&v["floor"]);
                if let Some(l) = v["lighting"].as_str().filter(|x| !x.is_empty()) {
                    let _ = write!(venue, ", {l} light");
                }
                if let Some(t) = v["temperature_c"].as_f64() {
                    let _ = write!(venue, ", {} °C", fmt(Some(t)));
                }
                if let Some(e) = v["elevation_m"].as_f64() {
                    let _ = write!(venue, ", {} m elevation", fmt(Some(e)));
                }
                let phases: Vec<String> = list(&s["phases"])
                    .iter()
                    .map(|p| {
                        let span = p["t_end"].as_f64().unwrap_or(0.0)
                            - p["t_start"].as_f64().unwrap_or(0.0);
                        let mut line = format!(
                            "{} ({} s, {}",
                            text(&p["id"]),
                            fmt(Some(span)),
                            text(&p["ended"])
                        );
                        if let (Some(a), Some(b)) =
                            (p["battery_start"].as_f64(), p["battery_end"].as_f64())
                        {
                            let _ = write!(line, ", {} → {} %", fmt(Some(a)), fmt(Some(b)));
                        }
                        line.push(')');
                        line
                    })
                    .collect();
                let segs = &s["segments"];
                vec![
                    Cell::text(&text(&s["created"])),
                    Cell::text(&source),
                    Cell::text(&drone),
                    Cell::text(&firmware),
                    Cell::text(&venue),
                    Cell::text(&phases.join("; ")),
                    Cell::num(&format!("{} of {}", segs["ok"], segs["total"])),
                    Cell::num(&s["truth"].to_string()),
                    Cell::num(&s["captures"].to_string()),
                ]
            })
            .collect();
        table(
            h,
            &[
                "Started",
                "Source",
                "Drone",
                "Firmware",
                "Venue",
                "Phases",
                "Segments ok",
                "Truth",
                "Captures",
            ],
            &rows,
        );
        h.push_str("</section>\n");
    }

    fn groups(h: &mut String, m: &Value) {
        h.push_str("<section id=\"groups\">\n<h2>Parameter groups</h2>\n");
        let rows: Vec<Vec<Cell>> = list(&m["groups"])
            .iter()
            .map(|g| {
                let note = match g["skipped"].as_str() {
                    Some(s) => format!("not fitted: {s}"),
                    None if g["converged"].as_bool() == Some(true) => "converged".to_string(),
                    None => "stopped at the iteration limit".to_string(),
                };
                vec![
                    Cell::text(&text(&g["title"])),
                    Cell::num(&list(&g["segments"]).len().to_string()),
                    Cell::num(&fmt(g["cost_before"].as_f64())),
                    Cell::num(&fmt(g["cost_after"].as_f64())),
                    Cell::num(&g["iterations"].to_string()),
                    Cell::text(&note),
                ]
            })
            .collect();
        if rows.is_empty() {
            h.push_str("<p>No groups were fitted.</p>\n");
        } else {
            table(
                h,
                &[
                    "Group",
                    "Fit segments",
                    "Cost before",
                    "Cost after",
                    "Iterations",
                    "Result",
                ],
                &rows,
            );
        }
        h.push_str("</section>\n");
    }

    fn params_section(h: &mut String, m: &Value) {
        h.push_str("<section id=\"params\">\n<h2>Parameters</h2>\n");
        if list(&m["params"]).is_empty() {
            h.push_str("<p>No parameters were fitted.</p>\n");
        } else {
            h.push_str("<p class=\"meta\">Before → after ± one standard deviation, in the profile file's units. Source is where the value before the fit came from; ± ? means the data didn't pin the value down.</p>\n");
            params_table(h, &m["params"]);
        }
        h.push_str("</section>\n");
    }

    fn params_table(h: &mut String, params: &Value) {
        let rows: Vec<Vec<Cell>> = list(params)
            .iter()
            .map(|p| {
                let before: Vec<String> =
                    list(&p["before"]).iter().map(|x| fmt(x.as_f64())).collect();
                let after: Vec<String> = list(&p["after"])
                    .iter()
                    .enumerate()
                    .map(|(i, x)| {
                        let s = p["sigma"][i].as_f64();
                        let s = if s.is_some() { fmt(s) } else { "?".into() };
                        format!("{} ± {s}", fmt(x.as_f64()))
                    })
                    .collect();
                vec![
                    Cell::code(&text(&p["key"])),
                    Cell::text(&text(&p["group"])),
                    Cell::num(&before.join(", ")),
                    Cell::num(&after.join(", ")),
                    Cell::text(&text(&p["unit"])),
                    Cell::text(&p["source"].as_str().map_or("–".to_string(), String::from)),
                    Cell::text(&text(&p["note"])),
                ]
            })
            .collect();
        table(
            h,
            &[
                "Key",
                "Group",
                "Before",
                "After ± σ",
                "Unit",
                "Source",
                "Note",
            ],
            &rows,
        );
    }

    fn overlays(h: &mut String, m: &Value) {
        h.push_str("<section id=\"overlays\">\n<h2>Overlays</h2>\n");
        let all = list(&m["overlays"]);
        if all.is_empty() {
            h.push_str("<p>No overlays.</p>\n</section>\n");
            return;
        }
        let _ = writeln!(
            h,
            "<p class=\"legend\"><span style=\"color:{REAL_COLOUR}\">━ real</span><span style=\"color:{BEFORE_COLOUR}\">╍ sim before</span><span style=\"color:{AFTER_COLOUR}\">━ sim after</span> (t in s from the segment start)</p>"
        );
        for (holdout, title) in [
            (true, "Holdout segments (validation, not fitted)"),
            (false, "Fit segments"),
        ] {
            let these: Vec<&Value> = all
                .iter()
                .filter(|o| o["holdout"].as_bool() == Some(holdout))
                .collect();
            if these.is_empty() {
                continue;
            }
            let _ = writeln!(h, "<h3>{title}</h3>");
            for o in these {
                figure(h, o);
            }
        }
        h.push_str("</section>\n");
    }

    fn figure(h: &mut String, o: &Value) {
        let holdout = o["holdout"].as_bool() == Some(true);
        let unit = text(&o["unit"]);
        let _ = write!(
            h,
            "<figure{}>\n<figcaption>{} <span class=\"sig\">{} ({})</span>",
            if holdout { " class=\"holdout\"" } else { "" },
            esc(&text(&o["segment"])),
            esc(&text(&o["signal"])),
            esc(&unit)
        );
        if holdout {
            h.push_str("<span class=\"badge\">holdout</span>");
        }
        let _ = writeln!(
            h,
            " <span class=\"rmse\">RMSE before {}, after {}</span></figcaption>",
            with_unit(fmt(o["rmse_before"].as_f64()), &unit),
            with_unit(fmt(o["rmse_after"].as_f64()), &unit)
        );
        let series: [(&str, &str, &str); 3] = [
            ("sim_before", BEFORE_COLOUR, " stroke-dasharray=\"6 4\""),
            ("sim_after", AFTER_COLOUR, ""),
            ("real", REAL_COLOUR, ""),
        ];
        let points = |k: &str| -> Vec<Option<(f64, f64)>> {
            list(&o[k])
                .iter()
                .map(|p| Some((p[0].as_f64()?, p[1].as_f64()?)))
                .collect()
        };
        let finite: Vec<(f64, f64)> = series
            .iter()
            .flat_map(|(k, _, _)| points(k))
            .flatten()
            .filter(|(t, v)| t.is_finite() && v.is_finite())
            .collect();
        let span = |vals: &mut dyn Iterator<Item = f64>| {
            vals.fold(None, |acc: Option<(f64, f64)>, x| match acc {
                None => Some((x, x)),
                Some((lo, hi)) => Some((lo.min(x), hi.max(x))),
            })
        };
        let (t0, t1) = widen(span(&mut finite.iter().map(|p| p.0)).unwrap_or((0.0, 1.0)));
        let (v0, v1) = widen(span(&mut finite.iter().map(|p| p.1)).unwrap_or((0.0, 1.0)));
        let pad = (v1 - v0) * Y_PAD;
        let (v0, v1) = (v0 - pad, v1 + pad);
        let (x0, x1) = (MARGIN_LEFT, PLOT_W - MARGIN_RIGHT);
        let (y0, y1) = (PLOT_H - MARGIN_BOTTOM, MARGIN_TOP);
        let x = |t: f64| x0 + (t - t0) / (t1 - t0) * (x1 - x0);
        let y = |v: f64| y0 + (v - v0) / (v1 - v0) * (y1 - y0);

        let _ = writeln!(
            h,
            "<svg viewBox=\"0 0 {PLOT_W} {PLOT_H}\" role=\"img\" aria-label=\"{} {}: real, sim before, sim after\">",
            esc(&text(&o["segment"])),
            esc(&text(&o["signal"]))
        );
        let _ = writeln!(
            h,
            "<rect x=\"{x0:.1}\" y=\"{y1:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"none\" stroke=\"#999\"/>",
            x1 - x0,
            y0 - y1
        );
        // gridlines with round value labels, round time labels
        for v in ticks(v0, v1, Y_TICKS) {
            let yy = y(v);
            let _ = writeln!(
                h,
                "<line x1=\"{x0:.1}\" y1=\"{yy:.1}\" x2=\"{x1:.1}\" y2=\"{yy:.1}\" stroke=\"#e3e3e3\"/><text x=\"{:.1}\" y=\"{:.1}\" font-size=\"11\" text-anchor=\"end\">{}</text>",
                x0 - 4.0,
                yy + 4.0,
                esc(&fmt(Some(v)))
            );
        }
        for t in ticks(t0, t1, T_TICKS) {
            let xx = x(t);
            let _ = writeln!(
                h,
                "<line x1=\"{xx:.1}\" y1=\"{y0:.1}\" x2=\"{xx:.1}\" y2=\"{:.1}\" stroke=\"#999\"/><text x=\"{xx:.1}\" y=\"{:.1}\" font-size=\"11\" text-anchor=\"middle\">{} s</text>",
                y0 + 4.0,
                y0 + 16.0,
                esc(&fmt(Some(t)))
            );
        }
        for (k, colour, dash) in series {
            for run in runs(&points(k)) {
                if run.len() == 1 {
                    let (t, v) = run[0];
                    let _ = writeln!(
                        h,
                        "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"2\" fill=\"{colour}\"/>",
                        x(t),
                        y(v)
                    );
                    continue;
                }
                let mut pts = String::new();
                for (t, v) in run {
                    let _ = write!(pts, "{:.1},{:.1} ", x(t), y(v));
                }
                let _ = writeln!(
                    h,
                    "<polyline points=\"{}\" fill=\"none\" stroke=\"{colour}\" stroke-width=\"1.6\"{dash}/>",
                    pts.trim_end()
                );
            }
        }
        h.push_str("</svg>\n</figure>\n");
    }

    /// round tick values (1, 2 or 5 times a power of ten apart) inside lo..hi,
    /// about `n` of them
    fn ticks(lo: f64, hi: f64, n: f64) -> Vec<f64> {
        let raw = (hi - lo) / n;
        if !(raw.is_finite() && raw > 0.0) {
            return vec![lo];
        }
        let mag = 10f64.powf(raw.log10().floor());
        let step = mag
            * match raw / mag {
                r if r <= 1.0 => 1.0,
                r if r <= 2.0 => 2.0,
                r if r <= 5.0 => 5.0,
                _ => 10.0,
            };
        let mut out = Vec::new();
        let mut k = (lo / step).ceil();
        while k * step <= hi + step * 1e-9 {
            out.push(if k == 0.0 { 0.0 } else { k * step });
            k += 1.0;
        }
        out
    }

    /// stretches an empty span so the axes have room
    fn widen((lo, hi): (f64, f64)) -> (f64, f64) {
        if hi > lo {
            (lo, hi)
        } else {
            let d = (lo.abs() * 0.1).max(1e-3);
            (lo - d, hi + d)
        }
    }

    /// the finite stretches of a trace (a missing sample splits the line)
    fn runs(points: &[Option<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
        let mut out: Vec<Vec<(f64, f64)>> = vec![Vec::new()];
        for p in points {
            match p {
                Some((t, v)) if t.is_finite() && v.is_finite() => {
                    if let Some(last) = out.last_mut() {
                        last.push((*t, *v));
                    }
                }
                _ => {
                    if out.last().is_some_and(|r| !r.is_empty()) {
                        out.push(Vec::new());
                    }
                }
            }
        }
        out.retain(|r| !r.is_empty());
        out
    }

    fn captures(h: &mut String, m: &Value) {
        h.push_str("<section id=\"captures\">\n<h2>Captures</h2>\n");
        let c = &m["captures"];
        if c.is_null() {
            h.push_str("<p>No captures in this report.</p>\n</section>\n");
            return;
        }
        if list(&c["params"]).is_empty() {
            h.push_str("<p>No parameters measured from captures.</p>\n");
        } else {
            h.push_str("<h3>Measured parameters</h3>\n");
            params_table(h, &c["params"]);
        }
        let checks: Vec<Vec<Cell>> = list(&c["checks"])
            .iter()
            .map(|x| {
                let unit = text(&x["unit"]);
                vec![
                    Cell::text(&text(&x["name"])),
                    Cell::num(&with_unit(fmt(x["value"].as_f64()), &unit)),
                    Cell::num(&format!(
                        "≤ {}",
                        with_unit(fmt(x["target"].as_f64()), &unit)
                    )),
                    verdict(&x["pass"]),
                    Cell::text(&text(&x["note"])),
                ]
            })
            .collect();
        if !checks.is_empty() {
            h.push_str("<h3>Checks</h3>\n");
            table(h, &["Check", "Value", "Target", "Result", "Note"], &checks);
        }
        if let Some(colors) = c["colors_toml"].as_str() {
            h.push_str("<h3>Surface colours for this drone and lighting</h3>\n");
            let _ = writeln!(h, "<pre>{}</pre>", esc(colors));
        }
        h.push_str("</section>\n");
    }

    fn warnings(h: &mut String, m: &Value) {
        h.push_str("<section id=\"warnings\">\n<h2>Warnings</h2>\n");
        let w = list(&m["warnings"]);
        if w.is_empty() {
            h.push_str("<p>None.</p>\n");
        } else {
            h.push_str("<ul>\n");
            for x in w {
                let _ = writeln!(h, "<li>{}</li>", esc(&text(x)));
            }
            h.push_str("</ul>\n");
        }
        h.push_str("</section>\n");
    }

    // ------------------------------------------------------------ helpers

    struct Cell {
        html: String,
        class: &'static str,
    }

    impl Cell {
        fn text(s: &str) -> Cell {
            Cell {
                html: esc(s),
                class: "",
            }
        }
        fn num(s: &str) -> Cell {
            Cell {
                html: esc(s),
                class: "num",
            }
        }
        fn code(s: &str) -> Cell {
            Cell {
                html: format!("<code>{}</code>", esc(s)),
                class: "",
            }
        }
    }

    fn verdict(pass: &Value) -> Cell {
        let (class, word) = match pass.as_bool() {
            Some(true) => ("pass", "PASS"),
            Some(false) => ("fail", "FAIL"),
            None => ("nodata", "NO DATA"),
        };
        Cell {
            html: format!("<span class=\"{class}\">{word}</span>"),
            class: "",
        }
    }

    fn table(h: &mut String, head: &[&str], rows: &[Vec<Cell>]) {
        h.push_str("<table>\n<thead><tr>");
        for c in head {
            let _ = write!(h, "<th>{}</th>", esc(c));
        }
        h.push_str("</tr></thead>\n<tbody>\n");
        for r in rows {
            h.push_str("<tr>");
            for c in r {
                if c.class.is_empty() {
                    let _ = write!(h, "<td>{}</td>", c.html);
                } else {
                    let _ = write!(h, "<td class=\"{}\">{}</td>", c.class, c.html);
                }
            }
            h.push_str("</tr>\n");
        }
        h.push_str("</tbody>\n</table>\n");
    }

    fn list(v: &Value) -> &[Value] {
        v.as_array().map_or(&[], Vec::as_slice)
    }

    fn text(v: &Value) -> String {
        match v {
            Value::String(s) => s.clone(),
            Value::Null => String::new(),
            other => other.to_string(),
        }
    }

    fn plural(n: usize) -> &'static str {
        if n == 1 { "" } else { "s" }
    }

    fn version(v: &Value) -> String {
        match v.as_array() {
            Some(parts) => parts.iter().map(text).collect::<Vec<_>>().join("."),
            None => "unknown".into(),
        }
    }

    fn with_unit(value: String, unit: &str) -> String {
        if value == "–" || unit.is_empty() || unit == "1" {
            value
        } else {
            format!("{value} {unit}")
        }
    }

    /// a number for people: up to DIGITS significant digits, an exponent
    /// when tiny or huge, "–" for none
    pub(super) fn fmt(x: Option<f64>) -> String {
        let Some(x) = x.filter(|x| x.is_finite()) else {
            return "–".into();
        };
        if x == 0.0 {
            return "0".into();
        }
        let mag = x.abs().log10().floor() as i32;
        if !(-4..5).contains(&mag) {
            let s = format!("{:.*e}", (DIGITS - 1) as usize, x);
            let (mantissa, exp) = s.split_once('e').unwrap_or((&s, "0"));
            return format!("{}e{exp}", trim_zeros(mantissa));
        }
        let decimals = (DIGITS - 1 - mag).max(0) as usize;
        trim_zeros(&format!("{x:.decimals$}")).to_string()
    }

    fn trim_zeros(s: &str) -> &str {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.')
        } else {
            s
        }
    }

    pub(super) fn esc(s: &str) -> String {
        let mut out = String::with_capacity(s.len());
        for c in s.chars() {
            match c {
                '&' => out.push_str("&amp;"),
                '<' => out.push_str("&lt;"),
                '>' => out.push_str("&gt;"),
                '"' => out.push_str("&quot;"),
                '\'' => out.push_str("&#39;"),
                c => out.push(c),
            }
        }
        out
    }
}
