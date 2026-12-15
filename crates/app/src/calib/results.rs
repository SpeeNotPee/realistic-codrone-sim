//! what the results page shows of a fit, as text: metric rows with pass or
//! fail, parameter rows (before -> after ± sigma), group rows, the overlay
//! picker's labels, the one-line fit quality; and what saving writes: the
//! profile's [meta], the report folder's name, the date. pure, so it's
//! tested without a window

use calibration::captures::CaptureResult;
use calibration::fit::{FitResult, FittedParam, GroupResult, Overlay};
use calibration::metrics::Metric;
use calibration::profile_out::CalibrationMeta;
use calibration::session::SessionMeta;

/// pass, fail or not measured. every verdict is a word as well as a colour
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Pass,
    Fail,
    NoData,
}

impl Verdict {
    pub fn word(self) -> &'static str {
        match self {
            Verdict::Pass => "PASS",
            Verdict::Fail => "FAIL",
            Verdict::NoData => "no data",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MetricRow {
    pub name: String,
    pub value: String,
    pub target: String,
    pub verdict: Verdict,
    pub segments: String,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParamRow {
    pub key: String,
    pub group: String,
    pub before: String,
    /// after, with sigma
    pub after: String,
    pub unit: String,
    /// relative change of the largest moving component, e.g. "+22 %"
    pub change: String,
    /// some sigma couldn't be estimated
    pub unidentified: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GroupRow {
    pub title: String,
    pub segments: String,
    pub cost: String,
    pub iterations: String,
    pub status: String,
    pub fitted: bool,
}

/// which overlays the picker lists
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OverlayFilter {
    #[default]
    All,
    Fit,
    Holdout,
}

/// a number with about three significant digits, "n/a" when not finite
pub fn num(v: f64) -> String {
    if !v.is_finite() {
        return "n/a".into();
    }
    if v == 0.0 {
        return "0".into();
    }
    // below this the decimals get unreadable: scientific
    const SMALLEST_PLAIN: f64 = 1e-4;
    let mag = v.abs();
    if mag < SMALLEST_PLAIN {
        let text = format!("{v:.1e}");
        // "1.2e-5", and "1.0e-5" -> "1e-5"
        return text.replace(".0e", "e");
    }
    let digits = mag.log10().floor() as i32;
    let decimals = (2 - digits).clamp(0, 6) as usize;
    let text = format!("{v:.decimals$}");
    if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        text
    }
}

fn with_unit(value: String, unit: &str) -> String {
    if unit.is_empty() {
        value
    } else {
        format!("{value} {unit}")
    }
}

pub fn metric_row(m: &Metric) -> MetricRow {
    let verdict = match m.pass {
        Some(true) => Verdict::Pass,
        Some(false) => Verdict::Fail,
        None => Verdict::NoData,
    };
    MetricRow {
        name: m.name.clone(),
        value: m.value.map_or("-".into(), |v| with_unit(num(v), &m.unit)),
        target: format!("at most {}", with_unit(num(m.target), &m.unit)),
        verdict,
        segments: m.segments.to_string(),
        note: m.note.clone(),
    }
}

/// one value, or a list in brackets
fn values(v: &[f64], each: impl Fn(usize, f64) -> String) -> String {
    let parts: Vec<String> = v.iter().enumerate().map(|(i, x)| each(i, *x)).collect();
    if parts.len() == 1 {
        parts.into_iter().next().unwrap_or_default()
    } else {
        format!("[{}]", parts.join(", "))
    }
}

pub fn param_row(p: &FittedParam) -> ParamRow {
    let sigma = |i: usize| p.sigma.get(i).copied().unwrap_or(f64::NAN);
    let after = values(&p.after, |i, x| {
        let s = sigma(i);
        if s.is_finite() {
            format!("{} ± {}", num(x), num(s))
        } else {
            format!("{} ± ?", num(x))
        }
    });
    // the component that moved most, relative to where it was
    let change = p
        .before
        .iter()
        .zip(&p.after)
        .filter(|(b, a)| **b != 0.0 && b.is_finite() && a.is_finite())
        .map(|(b, a)| (a - b) / b.abs())
        .max_by(|x, y| x.abs().total_cmp(&y.abs()))
        .map_or(String::new(), |c| format!("{:+.0} %", c * 100.0));
    ParamRow {
        key: p.key.clone(),
        group: p.group.title().into(),
        before: values(&p.before, |_, x| num(x)),
        after,
        unit: p.unit.clone(),
        change,
        unidentified: (0..p.after.len()).any(|i| !sigma(i).is_finite()),
    }
}

pub fn group_row(g: &GroupResult) -> GroupRow {
    let fitted = g.skipped.is_none();
    let cost = if g.cost_before.is_finite() || g.cost_after.is_finite() {
        format!("{} -> {}", num(g.cost_before), num(g.cost_after))
    } else {
        "-".into()
    };
    GroupRow {
        title: g.group.title().into(),
        segments: g.segments.len().to_string(),
        cost,
        iterations: g.iterations.to_string(),
        status: match (&g.skipped, g.converged) {
            (Some(why), _) => format!("skipped: {why}"),
            (None, true) => "converged".into(),
            (None, false) => "stopped at the iteration cap".into(),
        },
        fitted,
    }
}

/// e.g. "4 of 5 targets met on 23 holdout segments (1 without data)"
pub fn fit_quality(r: &FitResult) -> String {
    let measured = r.metrics.iter().filter(|m| m.pass.is_some()).count();
    let met = r.metrics.iter().filter(|m| m.pass == Some(true)).count();
    let missing = r.metrics.len() - measured;
    let mut text = format!(
        "{met} of {measured} targets met on {} holdout segments",
        r.holdout.len()
    );
    if missing > 0 {
        text.push_str(&format!(" ({missing} without data)"));
    }
    text
}

/// a segment id as the picker shows it: the fit prefixes ids with
/// "<Session::name()>/" ("<created>_<drone>/") when it has several
/// sessions; that prefix reads "<drone> <date time>/"
pub fn short_segment(id: &str) -> String {
    let Some((prefix, segment)) = id.split_once('/') else {
        return id.to_string();
    };
    // rfc 3339 has no '_', so the first one ends the date
    match prefix.split_once('_') {
        Some((created, drone)) => {
            let date = crate::calib::sessions::short_date(created);
            if date == created {
                id.to_string()
            } else {
                format!("{drone} {date}/{segment}")
            }
        }
        None => id.to_string(),
    }
}

/// the picker's line for an overlay; holdout ones say so
pub fn overlay_label(o: &Overlay) -> String {
    let mut text = format!("{} · {}", short_segment(&o.segment), o.signal);
    if !o.unit.is_empty() {
        text.push_str(&format!(" ({})", o.unit));
    }
    if o.holdout {
        text.push_str(" · HOLDOUT");
    }
    text
}

/// indices of the overlays the filter keeps, in their order
pub fn overlay_indices(overlays: &[Overlay], filter: OverlayFilter) -> Vec<usize> {
    overlays
        .iter()
        .enumerate()
        .filter(|(_, o)| match filter {
            OverlayFilter::All => true,
            OverlayFilter::Fit => !o.holdout,
            OverlayFilter::Holdout => o.holdout,
        })
        .map(|(i, _)| i)
        .collect()
}

/// only characters that are safe in a file name on every os
pub fn safe_file_name(text: &str) -> String {
    text.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.' | '+') {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// the report folder under `<data>/reports`: the session's folder name, or
/// the first one's plus how many more; only safe file name characters
pub fn report_dir_name(folders: &[String]) -> String {
    match folders {
        [] => "report".into(),
        [one] => safe_file_name(one),
        [first, rest @ ..] => format!("{}+{}", safe_file_name(first), rest.len()),
    }
}

/// the firmware the sessions were flown with: the newest session's, and a
/// warning when they differ
pub fn sessions_firmware(metas: &[SessionMeta]) -> (Option<[u16; 3]>, Option<String>) {
    let mut known: Vec<(&str, [u16; 3])> = metas
        .iter()
        .filter_map(|m| m.drone.firmware.map(|f| (m.created.as_str(), f)))
        .collect();
    known.sort_by(|a, b| b.0.cmp(a.0));
    let Some((_, newest)) = known.first().copied() else {
        return (None, None);
    };
    let mut versions: Vec<[u16; 3]> = known.iter().map(|k| k.1).collect();
    versions.sort();
    versions.dedup();
    if versions.len() == 1 {
        return (Some(newest), None);
    }
    let list: Vec<String> = versions
        .iter()
        .map(|v| crate::calib::sessions::firmware_text(Some(*v)))
        .collect();
    let warning = format!(
        "the sessions were flown on firmware {}; the profile records {} (the newest session's)",
        list.join(" and "),
        crate::calib::sessions::firmware_text(Some(newest))
    );
    (Some(newest), Some(warning))
}

/// unix seconds -> "YYYY-MM-DD" (utc)
pub fn utc_date(unix_s: u64) -> String {
    // days to civil date, howard hinnant's algorithm
    let days = (unix_s / 86_400) as i64 + 719_468;
    let era = days.div_euclid(146_097);
    let doe = days.rem_euclid(146_097);
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02}")
}

/// today, utc
pub fn today() -> String {
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    utc_date(now)
}

/// the fitted parameters and the captures' measured ones, a key only once
/// (the fit's value wins)
pub fn params_to_save(
    fit: Option<&FitResult>,
    captures: Option<&CaptureResult>,
) -> Vec<FittedParam> {
    let mut out: Vec<FittedParam> = fit.map(|f| f.params.clone()).unwrap_or_default();
    for p in captures.map(|c| c.params.as_slice()).unwrap_or_default() {
        if !out.iter().any(|q| q.key == p.key) {
            out.push(p.clone());
        }
    }
    out
}

/// the written profile's [meta]
pub fn calibration_meta(
    name: &str,
    drone: &str,
    base: &str,
    fit: Option<&FitResult>,
    metas: &[SessionMeta],
    session_names: &[String],
    date: &str,
) -> CalibrationMeta {
    CalibrationMeta {
        name: name.trim().into(),
        drone: drone.trim().into(),
        firmware: sessions_firmware(metas).0,
        sessions: session_names.to_vec(),
        fit_quality: fit.map_or("captures only, no flight fit".into(), fit_quality),
        date: date.into(),
        base: base.into(),
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::calib::sessions::tests::meta;
    use calibration::groups::GroupId;
    use calibration::session::Source;
    use sim_core::Profile;

    /// a fit result as the engine would return it: two groups, one skipped;
    /// three metrics (pass, fail, no data); two overlays, one holdout
    pub fn sample_result() -> FitResult {
        let target =
            |id: &str, name: &str, unit: &str, t: f64| Metric::missing(id, name, unit, t, "");
        FitResult {
            profile: Profile::cde_default(),
            params: vec![
                FittedParam {
                    key: "motors.time_constant".into(),
                    unit: "s".into(),
                    before: vec![0.05],
                    after: vec![0.061],
                    sigma: vec![0.0031],
                    group: GroupId::MotorThrust,
                    note: "12 throttle steps, 1 session".into(),
                },
                FittedParam {
                    key: "aero.drag".into(),
                    unit: "N s/m".into(),
                    before: vec![0.02, 0.02, 0.04],
                    after: vec![0.018, 0.025, 0.04],
                    sigma: vec![0.001, f64::NAN, 0.002],
                    group: GroupId::Drag,
                    note: "coasts".into(),
                },
            ],
            groups: vec![
                GroupResult {
                    group: GroupId::MotorThrust,
                    segments: vec!["a".into(), "b".into()],
                    cost_before: 0.84,
                    cost_after: 0.12,
                    iterations: 143,
                    converged: true,
                    skipped: None,
                },
                GroupResult {
                    group: GroupId::Battery,
                    segments: vec![],
                    cost_before: f64::NAN,
                    cost_after: f64::NAN,
                    iterations: 0,
                    converged: false,
                    skipped: Some("no battery phase".into()),
                },
            ],
            metrics: vec![
                target(
                    "step_velocity_rmse",
                    "Velocity RMSE on step responses",
                    "m/s",
                    0.10,
                )
                .with_value(0.072, 9),
                target("hover_height_rmse", "Hover height RMSE", "m", 0.03).with_value(0.041, 2),
                target("battery_voltage_rmse", "Battery voltage RMSE", "V", 0.05),
            ],
            holdout: vec!["steps-s1.pitch+50-0.5".into(), "hover.hover".into()],
            overlays: vec![
                Overlay {
                    segment: "steps-s1.roll+50-0.5".into(),
                    signal: "vy".into(),
                    unit: "m/s".into(),
                    holdout: false,
                    real: vec![[0.0, 0.0], [0.5, 0.4], [1.0, 0.1]],
                    sim_before: vec![[0.0, 0.0], [0.5, 0.3], [1.0, 0.05]],
                    sim_after: vec![[0.0, 0.0], [0.5, 0.38], [1.0, 0.09]],
                },
                Overlay {
                    segment: "steps-s1.pitch+50-0.5".into(),
                    signal: "vx".into(),
                    unit: "m/s".into(),
                    holdout: true,
                    real: vec![[0.0, 0.0], [0.5, 0.41], [1.0, 0.12]],
                    sim_before: vec![[0.0, 0.0], [0.5, 0.3], [1.0, 0.06]],
                    sim_after: vec![[0.0, 0.0], [0.5, 0.4], [1.0, 0.1]],
                },
            ],
            sessions: vec!["2026-12-15T14:03:22-06:00_team-drone-a".into()],
            warnings: vec!["aero.drag[1] can't be identified from these segments".into()],
        }
    }

    #[test]
    fn numbers_keep_about_three_significant_digits() {
        assert_eq!(num(0.0), "0");
        assert_eq!(num(0.072), "0.072");
        assert_eq!(num(0.0031), "0.0031");
        assert_eq!(num(1.2345), "1.23");
        assert_eq!(num(12.345), "12.3");
        assert_eq!(num(143.0), "143");
        assert_eq!(num(-0.5), "-0.5");
        assert_eq!(num(2600.0), "2600");
        assert_eq!(num(0.000012), "1.2e-5");
        assert_eq!(num(f64::NAN), "n/a");
    }

    #[test]
    fn metrics_read_as_value_target_and_a_word() {
        let r = sample_result();
        let pass = metric_row(&r.metrics[0]);
        assert_eq!(pass.value, "0.072 m/s");
        assert_eq!(pass.target, "at most 0.1 m/s");
        assert_eq!(pass.verdict, Verdict::Pass);
        assert_eq!(pass.segments, "9");
        assert_eq!(metric_row(&r.metrics[1]).verdict, Verdict::Fail);
        let missing = metric_row(&r.metrics[2]);
        assert_eq!(missing.verdict, Verdict::NoData);
        assert_eq!(missing.value, "-");
        assert_eq!(Verdict::NoData.word(), "no data");
    }

    #[test]
    fn parameters_read_before_after_sigma_and_change() {
        let r = sample_result();
        let p = param_row(&r.params[0]);
        assert_eq!(p.key, "motors.time_constant");
        assert_eq!(p.group, "Motor lag and thrust");
        assert_eq!(p.before, "0.05");
        assert_eq!(p.after, "0.061 ± 0.0031");
        assert_eq!(p.unit, "s");
        assert_eq!(p.change, "+22 %");
        assert!(!p.unidentified);
        let v = param_row(&r.params[1]);
        assert_eq!(v.before, "[0.02, 0.02, 0.04]");
        assert_eq!(v.after, "[0.018 ± 0.001, 0.025 ± ?, 0.04 ± 0.002]");
        // the component that moved most: 0.02 -> 0.025
        assert_eq!(v.change, "+25 %");
        assert!(v.unidentified);
    }

    #[test]
    fn groups_say_cost_iterations_and_why_skipped() {
        let r = sample_result();
        let g = group_row(&r.groups[0]);
        assert_eq!(g.title, "Motor lag and thrust");
        assert_eq!(g.segments, "2");
        assert_eq!(g.cost, "0.84 -> 0.12", "the egui font has no arrow glyph");
        assert_eq!(g.iterations, "143");
        assert_eq!(g.status, "converged");
        assert!(g.fitted);
        let s = group_row(&r.groups[1]);
        assert_eq!(s.status, "skipped: no battery phase");
        assert_eq!(s.cost, "-");
        assert!(!s.fitted);
    }

    #[test]
    fn the_fit_quality_line_counts_targets_and_holdout() {
        let r = sample_result();
        assert_eq!(
            fit_quality(&r),
            "1 of 2 targets met on 2 holdout segments (1 without data)"
        );
    }

    #[test]
    fn overlays_are_labelled_and_filtered_with_holdout_marked() {
        let r = sample_result();
        assert_eq!(
            overlay_label(&r.overlays[0]),
            "steps-s1.roll+50-0.5 · vy (m/s)"
        );
        assert_eq!(
            overlay_label(&r.overlays[1]),
            "steps-s1.pitch+50-0.5 · vx (m/s) · HOLDOUT"
        );
        assert_eq!(overlay_indices(&r.overlays, OverlayFilter::All), [0, 1]);
        assert_eq!(overlay_indices(&r.overlays, OverlayFilter::Fit), [0]);
        assert_eq!(overlay_indices(&r.overlays, OverlayFilter::Holdout), [1]);
    }

    #[test]
    fn segment_ids_with_a_session_prefix_read_short() {
        assert_eq!(
            short_segment("steps-s1-pitch.pitch+50-500ms"),
            "steps-s1-pitch.pitch+50-500ms"
        );
        assert_eq!(
            short_segment("2026-12-15T12:07:01.123456-06:00_team-drone-a/hover.hover"),
            "team-drone-a 2026-12-15 12:07/hover.hover"
        );
        assert_eq!(
            short_segment("2026-12-15T12:07:01-06:00_team_drone_b/turns.left-90"),
            "team_drone_b 2026-12-15 12:07/turns.left-90"
        );
        assert_eq!(short_segment("odd/x"), "odd/x");
        let mut o = sample_result().overlays[1].clone();
        o.segment = "2026-12-15T12:07:01-06:00_a/steps.p".into();
        assert_eq!(
            overlay_label(&o),
            "a 2026-12-15 12:07/steps.p · vx (m/s) · HOLDOUT"
        );
    }

    #[test]
    fn report_folders_are_named_after_the_sessions() {
        assert_eq!(
            report_dir_name(&["2026-12-15_140322_team-drone-a".into()]),
            "2026-12-15_140322_team-drone-a"
        );
        assert_eq!(
            report_dir_name(&["2026-12-15_140322_a".into(), "x".into(), "y".into()]),
            "2026-12-15_140322_a+2"
        );
        assert_eq!(report_dir_name(&["a b:c/d".into()]), "a_b_c_d");
        assert_eq!(report_dir_name(&[]), "report");
    }

    #[test]
    fn the_newest_sessions_firmware_wins_and_a_difference_warns() {
        let old = meta("a", "2026-12-01T10:00:00-06:00", Source::Real);
        let mut new = meta("a", "2026-12-15T10:00:00-06:00", Source::Real);
        new.drone.firmware = Some([25, 3, 0]);
        let (fw, warn) = sessions_firmware(&[new.clone(), old.clone()]);
        assert_eq!(fw, Some([25, 3, 0]));
        let w = warn.unwrap();
        assert!(w.contains("25.2.1") && w.contains("25.3.0"), "{w}");
        assert_eq!(
            sessions_firmware(&[old.clone(), old.clone()]),
            (Some([25, 2, 1]), None)
        );
        let mut unknown = old;
        unknown.drone.firmware = None;
        assert_eq!(sessions_firmware(&[unknown]), (None, None));
        assert_eq!(sessions_firmware(&[]), (None, None));
    }

    #[test]
    fn utc_dates_come_from_unix_seconds() {
        assert_eq!(utc_date(0), "1970-01-01");
        assert_eq!(utc_date(951_782_400), "2000-02-29");
        assert_eq!(utc_date(1_797_269_814), "2026-12-14");
    }

    #[test]
    fn captured_params_join_the_fitted_ones_without_duplicates() {
        let r = sample_result();
        let mut range = r.params[0].clone();
        range.key = "sensors.range_noise".into();
        let mut dup = r.params[0].clone();
        dup.after = vec![1.0];
        let caps = CaptureResult {
            params: vec![range, dup],
            ..CaptureResult::default()
        };
        let all = params_to_save(Some(&r), Some(&caps));
        let keys: Vec<&str> = all.iter().map(|p| p.key.as_str()).collect();
        assert_eq!(
            keys,
            ["motors.time_constant", "aero.drag", "sensors.range_noise"]
        );
        assert_eq!(all[0].after, vec![0.061], "the fit's value wins");
        assert_eq!(params_to_save(None, Some(&caps)).len(), 2);
        assert!(params_to_save(None, None).is_empty());
    }

    #[test]
    fn the_written_meta_names_the_sessions_quality_and_base() {
        let r = sample_result();
        let m = meta("team-drone-a", "2026-12-15T14:03:22-06:00", Source::Real);
        let cm = calibration_meta(
            "team-drone-a",
            "CoDrone EDU, team drone A",
            "cde-default",
            Some(&r),
            &[m],
            &r.sessions,
            "2026-12-15",
        );
        assert_eq!(cm.name, "team-drone-a");
        assert_eq!(cm.drone, "CoDrone EDU, team drone A");
        assert_eq!(cm.firmware, Some([25, 2, 1]));
        assert_eq!(cm.sessions, r.sessions);
        assert_eq!(cm.fit_quality, fit_quality(&r));
        assert_eq!(cm.date, "2026-12-15");
        assert_eq!(cm.base, "cde-default");
        let captures_only = calibration_meta("x", "", "cde-default", None, &[], &[], "2026-12-15");
        assert_eq!(captures_only.fit_quality, "captures only, no flight fit");
    }
}
