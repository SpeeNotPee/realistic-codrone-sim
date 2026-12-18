//! calibrating by hand: hand::edits turns what the team measured into
//! profile values, profile_out::write_by_hand writes them over a base
//! profile (cde-default here), and the result works everywhere a fitted
//! profile does (it loads, the team average takes it, a second edit
//! replaces the header).

use calibration::hand;
use calibration::profile_out::{HandMeta, team_average, write_by_hand};
use sim_core::Profile;
use sim_core::profile::{DEFAULT_PROFILE_TOML, Source};

fn meta(name: &str) -> HandMeta {
    HandMeta {
        name: name.into(),
        drone: "CoDrone EDU standard, team drone B".into(),
        firmware: String::new(),
        how: "tape and stopwatch, gym floor".into(),
        date: "2026-12-18T15:20:00-06:00".into(),
        base: "cde-default".into(),
    }
}

fn hover_and_speed() -> Vec<(String, Vec<f64>)> {
    let base = Profile::cde_default();
    hand::edits(
        &base,
        &[
            ("hover_height", 80.0),
            ("top_speed", 1.45),
            ("speed_level_1", 43.0),
            ("speed_level_2", 73.0),
        ],
    )
    .expect("in range")
}

fn written(name: &str) -> (String, Profile) {
    let text =
        write_by_hand(DEFAULT_PROFILE_TOML, &hover_and_speed(), &meta(name)).expect("writes");
    let p = Profile::from_toml_str(&text).expect("loads");
    (text, p)
}

#[test]
fn hand_values_are_written_calibrated_with_a_note_and_reload() {
    let (_, p) = written("team-drone-b");
    assert_eq!(p.firmware.takeoff_height, 0.8);
    assert_eq!(p.firmware.top_speed, 1.45);
    assert_eq!(p.firmware.speed_levels, [0.43, 0.73, 1.0]);
    let h = &p.params["firmware.takeoff_height"];
    assert_eq!(h.source, Source::Calibrated);
    assert!(
        h.note
            .starts_with("set by hand 2026-12-18: tape and stopwatch, gym floor;"),
        "{}",
        h.note
    );
    assert!(h.note.contains("was 0.75 m (measured)"), "{}", h.note);
    let levels = &p.params["firmware.speed_levels"].note;
    assert!(
        levels.contains("was [0.3, 0.7, 1.0] (published)"),
        "{levels}"
    );
    // the rest is the base's
    let base = Profile::cde_default();
    for (k, v) in &base.params {
        if ![
            "firmware.takeoff_height",
            "firmware.top_speed",
            "firmware.speed_levels",
        ]
        .contains(&k.as_str())
        {
            assert_eq!(&p.params[k], v, "{k} changed");
        }
    }
}

#[test]
fn the_meta_says_it_was_set_by_hand() {
    let (text, p) = written("team-drone-b");
    assert_eq!(p.meta.name, "team-drone-b");
    assert_eq!(p.meta.drone, "CoDrone EDU standard, team drone B");
    assert_eq!(p.meta.firmware, "25.2.1", "empty keeps the base's firmware");
    assert_eq!(
        p.meta.calibrated.as_deref(),
        Some("2026-12-18T15:20:00-06:00")
    );
    assert_eq!(p.meta.base.as_deref(), Some("cde-default"));
    assert_eq!(
        p.meta.fit_quality.as_deref(),
        Some("3 values set by hand, not fitted to flight logs")
    );
    assert!(p.meta.description.contains("calibrated by hand"));
    assert!(
        text.starts_with("# team-drone-b: profile calibrated by hand, written by the hand calibration on 2026-12-18 from cde-default."),
        "{}",
        text.lines().next().unwrap()
    );
    // every comment of the base survives
    for line in DEFAULT_PROFILE_TOML.lines().filter(|l| l.starts_with('#')) {
        assert!(text.contains(line), "lost comment {line}");
    }
}

#[test]
fn a_second_edit_replaces_the_header_and_keeps_the_first_values() {
    let (first, _) = written("team-drone-b");
    let mut m = meta("team-drone-b");
    m.base = "team-drone-b".into();
    m.firmware = "25.3.0".into();
    let base = Profile::from_toml_str(&first).unwrap();
    let edits = hand::edits(&base, &[("yaw_rate", 175.0)]).unwrap();
    let second = write_by_hand(&first, &edits, &m).unwrap();
    assert_eq!(
        second.matches("written by the hand calibration").count(),
        1,
        "one header"
    );
    let p = Profile::from_toml_str(&second).unwrap();
    assert_eq!(p.firmware.takeoff_height, 0.8, "the first edit stays");
    assert!((p.firmware.top_yaw_rate.to_degrees() - 175.0).abs() < 1e-9);
    assert_eq!(p.meta.firmware, "25.3.0");
    let yaw = &p.params["firmware.top_yaw_rate"].note;
    assert!(yaw.contains("was 180.0 deg/s (assumed)"), "{yaw}");
    // the fit quality line builds on the base's
    assert_eq!(
        p.meta.fit_quality.as_deref(),
        Some(
            "1 value set by hand on top of team-drone-b: 3 values set by hand, not fitted to flight logs"
        )
    );
}

#[test]
fn nothing_changed_bad_keys_and_bad_firmware_are_errors() {
    let same = vec![("firmware.top_speed".to_string(), vec![2.5])];
    let e = write_by_hand(DEFAULT_PROFILE_TOML, &same, &meta("x")).unwrap_err();
    assert!(e.contains("nothing to write"), "{e}");
    let e = write_by_hand(DEFAULT_PROFILE_TOML, &[], &meta("x")).unwrap_err();
    assert!(e.contains("nothing to write"), "{e}");
    let bad = vec![("firmware.warp_speed".to_string(), vec![9.0])];
    let e = write_by_hand(DEFAULT_PROFILE_TOML, &bad, &meta("x")).unwrap_err();
    assert!(e.contains("firmware.warp_speed"), "{e}");
    let short = vec![("firmware.speed_levels".to_string(), vec![0.5, 1.0])];
    let e = write_by_hand(DEFAULT_PROFILE_TOML, &short, &meta("x")).unwrap_err();
    assert!(e.contains("firmware.speed_levels"), "{e}");
    // a value the loader refuses (a negative top speed) is caught before saving
    let negative = vec![("firmware.top_speed".to_string(), vec![-1.0])];
    let e = write_by_hand(DEFAULT_PROFILE_TOML, &negative, &meta("x")).unwrap_err();
    assert!(e.contains("doesn't load"), "{e}");
    let mut m = meta("x");
    m.firmware = "the new one".into();
    let e = write_by_hand(DEFAULT_PROFILE_TOML, &hover_and_speed(), &m).unwrap_err();
    assert!(e.contains("25.2.1"), "{e}");
    m.firmware = "unknown".into();
    assert!(write_by_hand(DEFAULT_PROFILE_TOML, &hover_and_speed(), &m).is_ok());
}

#[test]
fn an_empty_drone_text_keeps_the_base_profiles() {
    let mut m = meta("x");
    m.drone = "  ".into();
    let text = write_by_hand(DEFAULT_PROFILE_TOML, &hover_and_speed(), &m).unwrap();
    let p = Profile::from_toml_str(&text).unwrap();
    assert_eq!(p.meta.drone, Profile::cde_default().meta.drone);
}

#[test]
fn the_team_average_takes_hand_values_like_fitted_ones() {
    let (a, _) = written("drone-a");
    let base = Profile::cde_default();
    let edits = hand::edits(&base, &[("hover_height", 70.0)]).unwrap();
    let b = write_by_hand(DEFAULT_PROFILE_TOML, &edits, &meta("drone-b")).unwrap();
    let avg = team_average(
        &[("drone-a".into(), a), ("drone-b".into(), b)],
        "team-average",
    )
    .unwrap();
    let p = Profile::from_toml_str(&avg).unwrap();
    assert!(
        (p.firmware.takeoff_height - 0.75).abs() < 1e-12,
        "(0.8 + 0.7) / 2"
    );
    // only drone-a set the top speed: it alone takes part
    assert_eq!(p.firmware.top_speed, 1.45);
}
