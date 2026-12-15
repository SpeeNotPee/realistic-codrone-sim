//! report: the self-contained html report and its json twin, from a
//! hand-built FitResult (the fitting engine isn't needed for this).

use calibration::captures::CaptureResult;
use calibration::fit::{FitResult, FittedParam, GroupResult, Overlay};
use calibration::groups::GroupId;
use calibration::metrics::Metric;
use calibration::report::{to_html, to_json};
use calibration::session::SessionMeta;
use serde_json::Value;
use sim_core::Profile;

fn metrics() -> Vec<Metric> {
    vec![
        Metric::missing(
            "step_velocity_rmse",
            "Velocity RMSE on step responses",
            "m/s",
            0.10,
            "",
        )
        .with_value(0.062, 14),
        Metric::missing("hover_height_rmse", "Hover height RMSE", "m", 0.03, "")
            .with_value(0.041, 3),
        Metric::missing(
            "turn_yaw_error",
            "Yaw error over a 360 deg turn",
            "deg",
            5.0,
            "no 360 deg turn held out",
        ),
        Metric::missing(
            "battery_voltage_rmse",
            "Battery voltage RMSE",
            "V",
            0.05,
            "implied voltage: State.battery % mapped back through the profile's ocv curve",
        )
        .with_value(0.021, 2),
        Metric::missing(
            "move_landing_median",
            "Median landing error, 100 cm moves",
            "m",
            0.05,
            "",
        )
        .with_value(0.032, 4),
    ]
}

fn overlay(segment: &str, signal: &str, holdout: bool) -> Overlay {
    let t: Vec<f64> = (0..50).map(|i| i as f64 * 0.05).collect();
    let real: Vec<[f64; 2]> = t.iter().map(|t| [*t, (t * 2.0).sin() * 0.5]).collect();
    let mut before: Vec<[f64; 2]> = t.iter().map(|t| [*t, (t * 2.0).sin() * 0.6]).collect();
    before[10][1] = f64::NAN; // a dropped sample must not break the plot
    let after: Vec<[f64; 2]> = t.iter().map(|t| [*t, (t * 2.0).sin() * 0.52]).collect();
    Overlay {
        segment: segment.into(),
        signal: signal.into(),
        unit: "m/s".into(),
        holdout,
        real,
        sim_before: before,
        sim_after: after,
    }
}

fn result() -> FitResult {
    FitResult {
        profile: Profile::cde_default(),
        params: vec![
            FittedParam {
                key: "motors.time_constant".into(),
                unit: "s".into(),
                before: vec![0.03],
                after: vec![0.0412],
                sigma: vec![0.0021],
                group: GroupId::MotorThrust,
                note: "12 throttle steps, 2 sessions".into(),
            },
            FittedParam {
                key: "aero.body_drag_area".into(),
                unit: "m^2".into(),
                before: vec![0.003, 0.003, 0.004],
                after: vec![0.0034, 0.0031, 0.004],
                sigma: vec![0.0002, f64::NAN, 0.0003],
                group: GroupId::Drag,
                note: "coasts after 24 steps".into(),
            },
        ],
        groups: vec![
            GroupResult {
                group: GroupId::MotorThrust,
                segments: vec![
                    "takeoff-land.takeoff-1".into(),
                    "steps-s1.throttle+50-0.5".into(),
                ],
                cost_before: 0.84,
                cost_after: 0.12,
                iterations: 61,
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
                skipped: Some("no battery phase in these sessions".into()),
            },
        ],
        metrics: metrics(),
        holdout: vec!["steps-s2.pitch+50-0.5".into()],
        overlays: vec![
            overlay("steps-s2.pitch+50-0.5", "vx", true),
            overlay("steps-s1.roll+25-1.5", "vy", false),
        ],
        sessions: vec!["2026-12-20T14:00:00-06:00_team-drone-a".into()],
        warnings: vec![
            "sigma of aero.body_drag_area[1] can't be estimated <unidentifiable>".into(),
        ],
    }
}

fn session_meta(firmware: [u16; 3]) -> SessionMeta {
    serde_json::from_value(serde_json::json!({
        "format": 1,
        "source": "real",
        "created": "2026-12-20T14:00:00-06:00",
        "drone": {"name": "team-drone-a", "battery_id": "B2", "edition": "standard", "firmware": firmware},
        "venue": {"floor": "gym_hardwood", "lighting": "normal", "temperature_c": 19.5, "elevation_m": 220.0},
        "phases": [
            {"id": "hover", "t_start": 12.0, "t_end": 41.5, "ended": "done", "battery_start": 92.0, "battery_end": 84.0},
            {"id": "steps-s1", "t_start": 80.0, "t_end": 160.0, "ended": "estop"}
        ],
        "segments": [
            {"id": "hover.takeoff", "phase": "hover", "kind": "takeoff", "t_start": 12.0, "t_end": 17.0, "ok": true}
        ]
    }))
    .unwrap()
}

fn captures() -> CaptureResult {
    CaptureResult {
        params: vec![FittedParam {
            key: "sensors.range_noise".into(),
            unit: "m".into(),
            before: vec![0.003, 0.02],
            after: vec![0.004, 0.025],
            sigma: vec![0.0005, 0.004],
            group: GroupId::SensorNoise,
            note: "front range at 20-150 cm, wall".into(),
        }],
        colors_toml: Some("[red]\nfront = [0.0, 0.9, 0.6, 0.3]\n".into()),
        checks: vec![
            Metric::missing(
                "color_class_pad_red",
                "Colour class on pad_red",
                "share",
                0.0,
                "",
            )
            .with_value(0.0, 1),
        ],
        warnings: vec!["no controller captures".into()],
    }
}

fn html() -> String {
    to_html(&result(), Some(&captures()), &[session_meta([25, 2, 1])])
}

#[test]
fn the_html_is_self_contained() {
    let h = html();
    assert!(h.starts_with("<!doctype html>"), "{}", &h[..40]);
    assert!(h.trim_end().ends_with("</html>"));
    let lower = h.to_lowercase();
    for banned in [
        "<script", "http://", "https://", " src=", "<link", "@import", "url(",
    ] {
        // the svg namespace is the one url allowed
        let n = lower.matches(banned).count();
        let allowed = if banned == "http://" {
            lower.matches("http://www.w3.org/2000/svg").count()
        } else {
            0
        };
        assert_eq!(n, allowed, "{banned}");
    }
    assert!(h.contains("<style>"), "inline styles");
    assert!(h.contains("@media print"), "readable when printed");
}

#[test]
fn the_summary_says_pass_or_fail_per_metric() {
    let h = html();
    for m in metrics() {
        assert!(h.contains(&m.name), "{}", m.name);
    }
    // 3 met, 1 missed, 1 not measured
    assert!(h.contains("3 of 5 targets met"), "{h}");
    assert!(h.contains("1 missed"));
    assert!(h.contains("1 not measured"));
    assert!(h.contains("FAIL") && h.contains("PASS") && h.contains("NO DATA"));
}

#[test]
fn sessions_groups_and_params_are_listed() {
    let h = html();
    for s in [
        "team-drone-a",
        "gym_hardwood",
        "25.2.1",
        "B2",
        "hover",
        "steps-s1",
        "estop",
    ] {
        assert!(h.contains(s), "{s}");
    }
    for g in [GroupId::MotorThrust, GroupId::Battery] {
        assert!(h.contains(g.title()), "{}", g.title());
    }
    assert!(h.contains("no battery phase in these sessions"));
    assert!(h.contains("motors.time_constant"));
    assert!(h.contains("0.03") && h.contains("0.0412") && h.contains("0.0021"));
    assert!(h.contains("aero.body_drag_area"));
    assert!(h.contains("±"), "sigma shown");
    // the source column says where each fitted value now comes from
    assert!(h.contains("assumed"), "base sources shown");
}

#[test]
fn overlays_are_inline_svg_with_holdout_marked() {
    let h = html();
    assert_eq!(h.matches("<svg").count(), 2);
    assert_eq!(h.matches("</svg>").count(), 2);
    assert!(h.contains("<polyline"), "traces are polylines");
    assert!(
        !h.contains("NaN"),
        "a dropped sample splits the line instead"
    );
    assert!(h.contains("steps-s2.pitch+50-0.5") && h.contains("holdout"));
    let holdout_at = h.find("steps-s2.pitch+50-0.5 ").unwrap_or(0);
    let fit_at = h.find("steps-s1.roll+25-1.5 ").unwrap_or(0);
    assert!(holdout_at < fit_at, "holdout overlays first");
    for legend in ["real", "sim before", "sim after"] {
        assert!(h.contains(legend), "{legend}");
    }
}

#[test]
fn captures_and_warnings_are_shown_and_escaped() {
    let h = html();
    assert!(h.contains("sensors.range_noise"));
    assert!(h.contains("Colour class on pad_red"));
    assert!(h.contains("no controller captures"));
    assert!(h.contains("&lt;unidentifiable&gt;"), "html is escaped");
    assert!(!h.contains("<unidentifiable>"));
}

#[test]
fn a_firmware_mismatch_is_a_warning() {
    let h = to_html(&result(), None, &[session_meta([25, 3, 0])]);
    assert!(h.contains("re-calibrate"), "{h}");
    let j: Value =
        serde_json::from_str(&to_json(&result(), None, &[session_meta([25, 3, 0])])).unwrap();
    let w = j["warnings"].as_array().unwrap();
    assert!(
        w.iter()
            .any(|w| w.as_str().unwrap().contains("re-calibrate"))
    );
}

#[test]
fn without_captures_the_report_says_so() {
    let h = to_html(&result(), None, &[]);
    assert!(h.contains("No captures"), "{h}");
    let j: Value = serde_json::from_str(&to_json(&result(), None, &[])).unwrap();
    assert!(j["captures"].is_null());
}

#[test]
fn the_json_twin_has_the_same_content() {
    let j: Value = serde_json::from_str(&to_json(
        &result(),
        Some(&captures()),
        &[session_meta([25, 2, 1])],
    ))
    .unwrap();
    assert_eq!(j["format"], 1);
    assert_eq!(j["profile"]["name"], "cde-default");
    assert_eq!(j["summary"]["met"], 3);
    assert_eq!(j["summary"]["missed"], 1);
    assert_eq!(j["summary"]["not_measured"], 1);
    assert_eq!(j["summary"]["pass"], false);
    let m = j["metrics"].as_array().unwrap();
    assert_eq!(m.len(), 5);
    assert_eq!(m[0]["id"], "step_velocity_rmse");
    assert_eq!(m[0]["value"], 0.062);
    assert_eq!(m[2]["value"], Value::Null);
    assert_eq!(m[2]["pass"], Value::Null);
    let p = j["params"].as_array().unwrap();
    assert_eq!(p[0]["key"], "motors.time_constant");
    assert_eq!(p[0]["group"], "motor_thrust");
    assert_eq!(p[0]["after"][0], 0.0412);
    assert_eq!(p[0]["source"], "assumed");
    assert_eq!(p[1]["sigma"][1], Value::Null, "NaN sigma is null");
    let g = j["groups"].as_array().unwrap();
    assert_eq!(g[0]["id"], "motor_thrust");
    assert_eq!(g[0]["title"], GroupId::MotorThrust.title());
    assert_eq!(g[1]["cost_before"], Value::Null);
    assert_eq!(g[1]["skipped"], "no battery phase in these sessions");
    let s = j["sessions"].as_array().unwrap();
    assert_eq!(s[0]["drone"]["firmware"][1], 2);
    assert_eq!(s[0]["phases"][1]["ended"], "estop");
    assert_eq!(j["holdout"][0], "steps-s2.pitch+50-0.5");
    let o = j["overlays"].as_array().unwrap();
    assert_eq!(o.len(), 2);
    assert_eq!(o[0]["holdout"], true);
    assert_eq!(o[0]["real"].as_array().unwrap().len(), 50);
    assert_eq!(o[0]["sim_before"][10][1], Value::Null);
    let t3 = 3.0f64 * 0.05;
    assert_eq!(o[0]["real"][3][1], (t3 * 2.0).sin() * 0.5, "bit for bit");
    assert_eq!(j["captures"]["params"][0]["key"], "sensors.range_noise");
    assert_eq!(j["captures"]["checks"][0]["pass"], true);
    assert!(
        j["captures"]["colors_toml"]
            .as_str()
            .unwrap()
            .contains("[red]")
    );
    let w = j["warnings"].as_array().unwrap();
    assert!(
        w.iter()
            .any(|w| w.as_str().unwrap().contains("<unidentifiable>"))
    );
    assert!(
        w.iter()
            .any(|w| w.as_str().unwrap().contains("no controller captures"))
    );
}

#[test]
fn reports_are_deterministic() {
    assert_eq!(html(), html());
    let j = || to_json(&result(), Some(&captures()), &[session_meta([25, 2, 1])]);
    assert_eq!(j(), j());
}

#[test]
fn an_empty_result_still_renders() {
    let empty = FitResult {
        profile: Profile::cde_default(),
        params: vec![],
        groups: vec![],
        metrics: vec![],
        holdout: vec![],
        overlays: vec![],
        sessions: vec![],
        warnings: vec![],
    };
    let h = to_html(&empty, None, &[]);
    assert!(h.contains("</html>"));
    assert!(h.contains("No targets measured"), "{h}");
    let j: Value = serde_json::from_str(&to_json(&empty, None, &[])).unwrap();
    assert_eq!(j["summary"]["pass"], Value::Null);
}

#[test]
fn a_flat_or_single_point_trace_still_plots() {
    let mut r = result();
    r.overlays = vec![Overlay {
        segment: "hover.hover".into(),
        signal: "height".into(),
        unit: "m".into(),
        holdout: false,
        real: vec![[0.0, 0.75]],
        sim_before: vec![[0.0, 0.75], [1.0, 0.75]],
        sim_after: vec![],
    }];
    let h = to_html(&r, None, &[]);
    assert_eq!(h.matches("<svg").count(), 1);
    assert!(!h.contains("NaN") && !h.contains("inf"));
}

#[test]
fn the_source_column_reads_through_a_calibrated_profile() {
    // a result profile that profile_out already marked calibrated still
    // shows what the value was before the fit
    use calibration::profile_out::{CalibrationMeta, write_profile};
    let mut r = result();
    let meta = CalibrationMeta {
        name: "team-drone-a".into(),
        sessions: vec!["s".into()],
        date: "2026-12-21".into(),
        base: "cde-default".into(),
        ..CalibrationMeta::default()
    };
    let text = write_profile(sim_core::profile::DEFAULT_PROFILE_TOML, &r.params, &meta).unwrap();
    r.profile = Profile::from_toml_str(&text).unwrap();
    let j: Value = serde_json::from_str(&to_json(&r, None, &[])).unwrap();
    assert_eq!(j["params"][0]["source"], "assumed");
    assert_eq!(j["params"][1]["source"], "assumed");
}
