//! profile_out: the calibrated profile writer, the team average and the
//! firmware check, against the bundled cde-default profile.

use calibration::fit::FittedParam;
use calibration::groups::GroupId;
use calibration::profile_out::{CalibrationMeta, firmware_mismatch, team_average, write_profile};
use calibration::session::SessionMeta;
use sim_core::Profile;
use sim_core::profile::{DEFAULT_PROFILE_TOML, Source};

fn fp(key: &str, unit: &str, before: &[f64], after: &[f64], group: GroupId) -> FittedParam {
    FittedParam {
        key: key.into(),
        unit: unit.into(),
        before: before.to_vec(),
        after: after.to_vec(),
        sigma: vec![0.001; after.len()],
        group,
        note: "12 throttle steps, 2 sessions".into(),
    }
}

fn meta() -> CalibrationMeta {
    CalibrationMeta {
        name: "team-drone-a".into(),
        drone: "CoDrone EDU standard, team drone A".into(),
        firmware: Some([25, 3, 0]),
        sessions: vec![
            "2026-12-20_140000_team-drone-a".into(),
            "2026-12-21_101500_team-drone-a".into(),
        ],
        fit_quality: "5 of 5 targets met on 23 holdout segments".into(),
        date: "2026-12-21T10:42:00-06:00".into(),
        base: "cde-default".into(),
    }
}

fn time_constant(after: f64) -> FittedParam {
    fp(
        "motors.time_constant",
        "s",
        &[0.03],
        &[after],
        GroupId::MotorThrust,
    )
}

fn written(fitted: &[FittedParam]) -> (String, Profile) {
    let text = write_profile(DEFAULT_PROFILE_TOML, fitted, &meta()).expect("writes");
    let p = Profile::from_toml_str(&text).expect("the written profile loads");
    (text, p)
}

#[test]
fn a_fitted_value_is_written_calibrated_and_reloads() {
    let (_, p) = written(&[time_constant(0.0412)]);
    let tc = &p.params["motors.time_constant"];
    assert_eq!(tc.value, vec![0.0412]);
    assert_eq!(tc.source, Source::Calibrated);
    assert_eq!(p.motors.time_constant, 0.0412);
}

#[test]
fn the_note_says_where_the_value_came_from_on_one_line() {
    let mut f = time_constant(0.0412);
    f.note = "12 throttle steps,\n2 sessions".into();
    let (_, p) = written(&[f]);
    let note = &p.params["motors.time_constant"].note;
    assert!(!note.contains('\n'), "{note}");
    assert!(
        note.starts_with("calibrated 2026-12-21 from 2 sessions"),
        "{note}"
    );
    assert!(note.contains("(motor_thrust)"), "{note}");
    assert!(note.contains("12 throttle steps, 2 sessions"), "{note}");
    assert!(note.contains("was 0.03 s (assumed)"), "{note}");
}

#[test]
fn everything_else_is_left_as_it_was() {
    let base = Profile::cde_default();
    let (text, p) = written(&[time_constant(0.0412)]);
    for (k, v) in &base.params {
        if k != "motors.time_constant" {
            assert_eq!(&p.params[k], v, "{k} changed");
        }
    }
    // every comment of the base survives
    for line in DEFAULT_PROFILE_TOML.lines().filter(|l| l.starts_with('#')) {
        assert!(text.contains(line), "lost comment {line}");
    }
}

#[test]
fn the_diff_against_the_base_is_only_the_fitted_lines_and_the_meta() {
    let (text, _) = written(&[time_constant(0.0412)]);
    let out: std::collections::BTreeSet<&str> = text.lines().collect();
    let gone: Vec<&str> = DEFAULT_PROFILE_TOML
        .lines()
        .filter(|l| !out.contains(l))
        .collect();
    let allowed = [
        "value = 0.03",
        "source = \"assumed\"",
        "name = \"cde-default\"",
        "firmware = \"25.2.1\"",
    ];
    for l in &gone {
        assert!(
            allowed.contains(l)
                || l.starts_with("note = \"first order motor lag")
                || l.starts_with("drone = ")
                || l.starts_with("description = "),
            "unexpected change: {l}"
        );
    }
    // and the order of the tables is the base's
    let tables = |t: &str| -> Vec<String> {
        t.lines()
            .filter(|l| l.starts_with('['))
            .map(String::from)
            .collect()
    };
    assert_eq!(tables(&text), tables(DEFAULT_PROFILE_TOML));
}

#[test]
fn arrays_keep_their_length_layout_and_exponent_style() {
    let f = fp(
        "airframe.inertia",
        "kg m^2",
        &[7.3e-5, 7.7e-5, 1.5e-4],
        &[7.1e-5, 8.25e-5, 1.62e-4],
        GroupId::MotorThrust,
    );
    let (text, p) = written(&[f]);
    assert_eq!(
        p.params["airframe.inertia"].value,
        vec![7.1e-5, 8.25e-5, 1.62e-4]
    );
    assert!(
        text.contains("value = [7.1e-5, 8.25e-5, 1.62e-4]"),
        "{text}"
    );
    let note = &p.params["airframe.inertia"].note;
    assert!(
        note.contains("was [7.3e-5, 7.7e-5, 1.5e-4] kg m^2 (estimated)"),
        "{note}"
    );
}

#[test]
fn awkward_floats_reload_bit_for_bit() {
    for x in [
        1.0 / 3.0,
        0.1 + 0.2,
        1e-9,
        123456.789,
        2.0,
        0.030000000000000002,
    ] {
        let (_, p) = written(&[time_constant(x)]);
        assert_eq!(
            p.params["motors.time_constant"].value[0].to_bits(),
            x.to_bits(),
            "{x}"
        );
    }
}

#[test]
fn whole_numbers_stay_integers_where_the_base_had_integers() {
    let f = fp(
        "identity.firmware_version",
        "version",
        &[25.0, 2.0, 1.0],
        &[25.0, 3.0, 0.0],
        GroupId::SensorNoise,
    );
    let (text, p) = written(&[f]);
    assert!(text.contains("value = [25, 3, 0]"), "{text}");
    assert_eq!(p.identity.firmware_version, [25, 3, 0]);
}

#[test]
fn the_meta_records_the_calibration() {
    let (text, p) = written(&[time_constant(0.0412)]);
    let m = &p.meta;
    assert_eq!(m.name, "team-drone-a");
    assert_eq!(m.drone, "CoDrone EDU standard, team drone A");
    assert_eq!(m.firmware, "25.3.0");
    assert_eq!(m.calibrated.as_deref(), Some("2026-12-21T10:42:00-06:00"));
    assert_eq!(m.base.as_deref(), Some("cde-default"));
    assert_eq!(m.sessions, meta().sessions);
    assert_eq!(
        m.fit_quality.as_deref(),
        Some("5 of 5 targets met on 23 holdout segments")
    );
    assert!(m.description.contains("calibrated"), "{}", m.description);
    // a header line says what the file is; the base's header comments follow
    assert!(
        text.starts_with("# team-drone-a: calibrated profile"),
        "{text}"
    );
}

#[test]
fn an_unknown_firmware_is_written_as_unknown() {
    let mut m = meta();
    m.firmware = None;
    let text = write_profile(DEFAULT_PROFILE_TOML, &[time_constant(0.04)], &m).unwrap();
    assert_eq!(
        Profile::from_toml_str(&text).unwrap().meta.firmware,
        "unknown"
    );
}

#[test]
fn writing_over_a_calibrated_profile_replaces_rather_than_stacks() {
    let (first, _) = written(&[time_constant(0.0412)]);
    let mut m = meta();
    m.date = "2027-01-05T09:00:00-06:00".into();
    m.sessions = vec!["2027-01-05_090000_team-drone-a".into()];
    let mut again = time_constant(0.0398);
    again.before = vec![0.0412];
    let second = write_profile(&first, &[again], &m).unwrap();
    let p = Profile::from_toml_str(&second).unwrap();
    assert_eq!(p.motors.time_constant, 0.0398);
    assert_eq!(
        p.meta.calibrated.as_deref(),
        Some("2027-01-05T09:00:00-06:00")
    );
    assert_eq!(p.meta.sessions, m.sessions);
    assert!(
        p.params["motors.time_constant"]
            .note
            .contains("was 0.0412 s (calibrated)")
    );
    assert_eq!(
        second.matches(": calibrated profile").count(),
        1,
        "{second}"
    );
    assert_eq!(second.lines().count(), first.lines().count());
}

#[test]
fn errors_name_the_key() {
    let bad = |f: FittedParam| write_profile(DEFAULT_PROFILE_TOML, &[f], &meta()).unwrap_err();
    let e = bad(fp("motors.wobble", "s", &[0.0], &[1.0], GroupId::Drag));
    assert!(e.contains("motors.wobble"), "{e}");
    let e = bad(fp(
        "airframe.inertia",
        "kg m^2",
        &[7.3e-5, 7.7e-5, 1.5e-4],
        &[7.1e-5, 8.2e-5],
        GroupId::Yaw,
    ));
    assert!(e.contains("airframe.inertia") && e.contains("3"), "{e}");
    let e = bad(fp(
        "motors.time_constant",
        "ms",
        &[30.0],
        &[41.0],
        GroupId::MotorThrust,
    ));
    assert!(
        e.contains("motors.time_constant") && e.contains("ms"),
        "{e}"
    );
    let e = bad(time_constant(f64::NAN));
    assert!(e.contains("motors.time_constant"), "{e}");
    // the loader's own checks still apply: a negative time constant
    let e = bad(time_constant(-0.01));
    assert!(e.contains("motors.time_constant"), "{e}");
}

#[test]
fn a_bad_base_text_is_an_error() {
    let e = write_profile("[meta\nname = ", &[], &meta()).unwrap_err();
    assert!(!e.is_empty());
}

#[test]
fn nothing_fitted_still_writes_the_meta() {
    let text = write_profile(DEFAULT_PROFILE_TOML, &[], &meta()).unwrap();
    let p = Profile::from_toml_str(&text).unwrap();
    assert_eq!(p.meta.name, "team-drone-a");
    assert_eq!(p.params, Profile::cde_default().params);
}

// ---------------------------------------------------------------- team average

fn drone(name: &str, tc: f64, firmware: [u16; 3], extra: &[FittedParam]) -> (String, String) {
    let mut m = meta();
    m.name = name.into();
    m.firmware = Some(firmware);
    m.sessions = vec![format!("2026-12-20_140000_{name}")];
    let mut fitted = vec![time_constant(tc)];
    fitted.extend_from_slice(extra);
    (
        name.to_string(),
        write_profile(DEFAULT_PROFILE_TOML, &fitted, &m).unwrap(),
    )
}

#[test]
fn the_team_average_averages_calibrated_values() {
    let a = drone("drone-a", 0.03, [25, 2, 1], &[]);
    let b = drone("drone-b", 0.05, [25, 2, 1], &[]);
    let text = team_average(&[a, b], "team-average").unwrap();
    let p = Profile::from_toml_str(&text).unwrap();
    let tc = &p.params["motors.time_constant"];
    assert!((tc.value[0] - 0.04).abs() < 1e-15, "{:?}", tc.value);
    assert_eq!(tc.source, Source::Calibrated);
    assert!(
        tc.note.contains("drone-a") && tc.note.contains("drone-b"),
        "{}",
        tc.note
    );
    assert!(!tc.note.contains('\n'));
    // uncalibrated values come from the first profile unchanged
    let base = Profile::cde_default();
    assert_eq!(p.params["airframe.mass"], base.params["airframe.mass"]);
}

#[test]
fn a_value_calibrated_on_some_drones_averages_only_those() {
    let flow = fp(
        "sensors.flow_noise",
        "m/s",
        &[0.02],
        &[0.03],
        GroupId::SensorNoise,
    );
    let a = drone("drone-a", 0.03, [25, 2, 1], &[]);
    let b = drone("drone-b", 0.05, [25, 2, 1], &[flow]);
    let p = Profile::from_toml_str(&team_average(&[a, b], "avg").unwrap()).unwrap();
    assert_eq!(p.params["sensors.flow_noise"].value, vec![0.03]);
    assert_eq!(p.params["sensors.flow_noise"].source, Source::Calibrated);
    assert!(p.params["sensors.flow_noise"].note.contains("drone-b"));
    assert!(!p.params["sensors.flow_noise"].note.contains("drone-a"));
}

#[test]
fn the_team_average_meta_names_its_members() {
    let a = drone("drone-a", 0.03, [25, 2, 1], &[]);
    let b = drone("drone-b", 0.05, [25, 2, 1], &[]);
    let p = Profile::from_toml_str(&team_average(&[a, b], "team-average").unwrap()).unwrap();
    assert_eq!(p.meta.name, "team-average");
    assert_eq!(p.meta.average_of, vec!["drone-a", "drone-b"]);
    assert_eq!(p.meta.firmware, "25.2.1");
    assert_eq!(p.meta.base.as_deref(), Some("drone-a"));
    assert_eq!(
        p.meta.sessions,
        vec![
            "2026-12-20_140000_drone-a".to_string(),
            "2026-12-20_140000_drone-b".to_string()
        ]
    );
    assert!(p.meta.description.contains("drone-a"));
}

#[test]
fn mixed_firmware_is_marked_mixed() {
    let a = drone("drone-a", 0.03, [25, 2, 1], &[]);
    let b = drone("drone-b", 0.05, [25, 3, 0], &[]);
    let p = Profile::from_toml_str(&team_average(&[a, b], "avg").unwrap()).unwrap();
    assert!(p.meta.firmware.starts_with("mixed"), "{}", p.meta.firmware);
    assert!(
        p.meta.description.contains("25.3.0"),
        "{}",
        p.meta.description
    );
}

#[test]
fn team_average_errors() {
    assert!(team_average(&[], "x").is_err());
    let e = team_average(
        &[
            drone("drone-a", 0.03, [25, 2, 1], &[]),
            ("broken".into(), "[meta]\nname = 1".into()),
        ],
        "x",
    )
    .unwrap_err();
    assert!(e.contains("broken"), "{e}");
    // a curve of a different length can't be averaged element by element
    let curve = |n: usize| -> FittedParam {
        let after: Vec<f64> = (0..n)
            .map(|i| 3.3 + 0.9 * i as f64 / (n - 1) as f64)
            .collect();
        let mut f = fp("battery.ocv_curve", "V", &[], &after, GroupId::Battery);
        f.before = Profile::cde_default().params["battery.ocv_curve"]
            .value
            .clone();
        f
    };
    let a = drone("drone-a", 0.03, [25, 2, 1], &[curve(21)]);
    // b's base has an 11 point curve
    let short: Vec<String> = (0..11)
        .map(|i| format!("{:.2}", 3.3 + 0.09 * i as f64))
        .collect();
    let base_b = DEFAULT_PROFILE_TOML.replace(
        "value = [3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.80, 3.82, 3.84, 3.85, 3.87, 3.91, 3.95, 3.98, 4.02, 4.08, 4.11, 4.15, 4.20]",
        &format!("value = [{}]", short.join(", ")),
    );
    let mut fb = curve(11);
    fb.before = vec![0.0; 11];
    let b = (
        "drone-b".to_string(),
        write_profile(&base_b, &[fb], &meta()).unwrap(),
    );
    let e = team_average(&[a, b], "x").unwrap_err();
    assert!(e.contains("battery.ocv_curve"), "{e}");
}

#[test]
fn one_profile_averages_to_itself() {
    let a = drone("drone-a", 0.03, [25, 2, 1], &[]);
    let p =
        Profile::from_toml_str(&team_average(std::slice::from_ref(&a), "solo").unwrap()).unwrap();
    let pa = Profile::from_toml_str(&a.1).unwrap();
    assert_eq!(p.motors.time_constant, pa.motors.time_constant);
    assert_eq!(p.meta.name, "solo");
}

// ---------------------------------------------------------------- firmware

fn session(firmware: Option<[u16; 3]>) -> SessionMeta {
    serde_json::from_value(serde_json::json!({
        "format": 1,
        "source": "real",
        "created": "2026-12-20T14:00:00-06:00",
        "drone": {"name": "team-drone-a", "firmware": firmware},
        "venue": {"floor": "gym_hardwood"},
    }))
    .unwrap()
}

#[test]
fn the_same_firmware_is_no_warning() {
    let p = Profile::cde_default();
    assert_eq!(firmware_mismatch(&p, &session(Some([25, 2, 1]))), None);
}

#[test]
fn a_different_firmware_is_flagged() {
    let p = Profile::cde_default();
    let w = firmware_mismatch(&p, &session(Some([25, 3, 0]))).expect("a warning");
    assert!(w.contains("25.2.1") && w.contains("25.3.0"), "{w}");
    assert!(w.contains("cde-default"), "{w}");
    assert!(w.contains("re-calibrate"), "{w}");
}

#[test]
fn a_session_without_firmware_is_no_warning() {
    assert_eq!(
        firmware_mismatch(&Profile::cde_default(), &session(None)),
        None
    );
}

#[test]
fn a_profile_without_one_firmware_is_flagged_against_a_known_session() {
    let mut m = meta();
    m.firmware = None;
    let text = write_profile(DEFAULT_PROFILE_TOML, &[], &m).unwrap();
    let p = Profile::from_toml_str(&text).unwrap();
    let w = firmware_mismatch(&p, &session(Some([25, 2, 1]))).expect("a warning");
    assert!(w.contains("unknown") && w.contains("25.2.1"), "{w}");
}

#[test]
fn an_unchanged_value_keeps_its_exact_text() {
    // battery.polarization_resistance is written "0.040" in the base
    let f = fp(
        "battery.polarization_resistance",
        "Ohm",
        &[0.04],
        &[0.04],
        GroupId::Battery,
    );
    let (text, p) = written(&[f]);
    assert!(
        text.contains("value = 0.040\n"),
        "the base's 0.040 stays as written"
    );
    assert_eq!(
        p.params["battery.polarization_resistance"].source,
        Source::Calibrated
    );
}

#[test]
fn a_dimensionless_unit_is_left_out_of_the_note() {
    let f = fp(
        "firmware.speed_levels",
        "1",
        &[0.3, 0.7, 1.0],
        &[0.33, 0.69, 1.0],
        GroupId::Velocity,
    );
    let (_, p) = written(&[f]);
    let note = &p.params["firmware.speed_levels"].note;
    assert!(note.ends_with("was [0.3, 0.7, 1.0] (published)"), "{note}");
}
