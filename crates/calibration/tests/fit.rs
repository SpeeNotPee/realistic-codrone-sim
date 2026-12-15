//! fit tests: profile_with, run on small generated sessions (a known
//! parameter comes back, holdout kept apart, progress and cancel), and
//! evaluate on a fixed profile.

mod common;

use calibration::fit::{FitError, FitJob, Progress, evaluate, profile_with, run};
use calibration::groups::GroupId;
use calibration::session::Session;
use common::{Axis, Options, Seg, generate};
use sim_core::Profile;
use sim_core::profile::DEFAULT_PROFILE_TOML;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

fn yaw_phases() -> Vec<(&'static str, Vec<(&'static str, Seg)>)> {
    let mut v = Vec::new();
    for (name, level) in [("yaw-s2", 2), ("yaw-s3", 3)] {
        v.push((
            name,
            vec![
                ("speed", Seg::Speed(level)),
                ("takeoff", Seg::Takeoff),
                ("y1", Seg::Step(Axis::Yaw, 50, 0.5, 1.5)),
                ("y2", Seg::Step(Axis::Yaw, -50, 0.5, 1.5)),
                ("y3", Seg::Step(Axis::Yaw, 100, 0.5, 1.5)),
                ("y4", Seg::Step(Axis::Yaw, -100, 0.5, 1.5)),
                ("y5", Seg::Step(Axis::Yaw, 25, 1.5, 1.5)),
                ("y6", Seg::Step(Axis::Yaw, -25, 1.5, 1.5)),
                ("land", Seg::Land),
            ],
        ));
    }
    v
}

fn steps_and_hover() -> Vec<(&'static str, Vec<(&'static str, Seg)>)> {
    vec![
        (
            "steps",
            vec![
                ("takeoff", Seg::Takeoff),
                ("p1", Seg::Step(Axis::Pitch, 50, 0.5, 2.0)),
                ("p2", Seg::Step(Axis::Pitch, -50, 0.5, 2.0)),
                ("r1", Seg::Step(Axis::Roll, 50, 0.5, 2.0)),
                ("r2", Seg::Step(Axis::Roll, -50, 0.5, 2.0)),
                ("land", Seg::Land),
            ],
        ),
        common::hover_phase("hover", 4.0),
    ]
}

fn secret(key_line: &str, new_line: &str) -> (String, Profile) {
    assert!(DEFAULT_PROFILE_TOML.contains(key_line), "{key_line}");
    let text = DEFAULT_PROFILE_TOML.replace(key_line, new_line);
    let p = Profile::from_toml_str(&text).unwrap();
    (text, p)
}

fn job(sessions: Vec<Session>, groups: Vec<GroupId>) -> FitJob {
    let mut j = FitJob::new(
        Profile::cde_default(),
        DEFAULT_PROFILE_TOML.to_string(),
        sessions,
    );
    j.groups = groups;
    j
}

#[test]
fn profile_with_writes_values_and_refuses_bad_keys() {
    let (text, p) = profile_with(
        DEFAULT_PROFILE_TOML,
        &[
            ("firmware.top_yaw_rate".into(), vec![222.5]),
            ("firmware.speed_levels".into(), vec![0.25, 0.6, 1.0]),
        ],
    )
    .unwrap();
    assert_eq!(p.params["firmware.top_yaw_rate"].value, vec![222.5]);
    assert!((p.firmware.top_yaw_rate - 222.5f64.to_radians()).abs() < 1e-12);
    assert_eq!(p.firmware.speed_levels, [0.25, 0.6, 1.0]);
    assert!(
        text.contains("yaw rate at full yaw stick"),
        "comments and notes stay"
    );
    let e = profile_with(DEFAULT_PROFILE_TOML, &[("firmware.nope".into(), vec![1.0])]).unwrap_err();
    assert!(e.contains("firmware.nope"), "{e}");
    let e = profile_with(
        DEFAULT_PROFILE_TOML,
        &[("firmware.speed_levels".into(), vec![1.0])],
    )
    .unwrap_err();
    assert!(e.contains("speed_levels"), "{e}");
}

#[test]
fn run_recovers_a_yaw_rate_and_keeps_the_holdout_apart() {
    let (_, truth) = secret(
        "[firmware.top_yaw_rate]\nvalue = 180.0",
        "[firmware.top_yaw_rate]\nvalue = 230.0",
    );
    let s = generate(&truth, &yaw_phases(), &Options::default());
    let j = job(vec![s], vec![GroupId::Yaw]);
    let r = run(&j, &mut |_| {}, &AtomicBool::new(false)).unwrap();
    let p = r
        .params
        .iter()
        .find(|p| p.key == "firmware.top_yaw_rate")
        .expect("fitted");
    assert_eq!(p.before, vec![180.0]);
    assert!((p.after[0] - 230.0).abs() < 230.0 * 0.02, "{:?}", p.after);
    assert_eq!(p.group, GroupId::Yaw);
    assert_eq!(p.unit, "deg/s");
    assert!(!p.note.is_empty());
    assert_eq!(r.profile.params["firmware.top_yaw_rate"].value, p.after);
    let g = &r.groups[0];
    assert_eq!(g.group, GroupId::Yaw);
    assert!(g.cost_after < g.cost_before / 10.0, "{g:?}");
    assert!(g.skipped.is_none());
    assert!(!r.holdout.is_empty());
    assert!(
        g.segments.iter().all(|s| !r.holdout.contains(s)),
        "holdout not fitted"
    );
    assert_eq!(r.sessions, vec![j.sessions[0].name()]);
    assert_eq!(r.metrics.len(), 5);
}

#[test]
fn groups_without_segments_are_skipped_with_a_reason() {
    let s = generate(&Profile::cde_default(), &yaw_phases(), &Options::default());
    let j = job(vec![s], vec![GroupId::Velocity]);
    let r = run(&j, &mut |_| {}, &AtomicBool::new(false)).unwrap();
    assert_eq!(r.groups.len(), 1);
    let reason = r.groups[0].skipped.as_deref().expect("skipped");
    assert!(reason.contains("step:pitch"), "{reason}");
    assert!(r.params.is_empty());
}

#[test]
fn progress_comes_from_the_calling_thread_and_cancel_stops_within_a_second() {
    let s = generate(&Profile::cde_default(), &yaw_phases(), &Options::default());
    let j = job(vec![s], vec![GroupId::Yaw]);
    let cancel = AtomicBool::new(false);
    let caller = std::thread::current().id();
    let mut seen: Vec<Progress> = Vec::new();
    let mut cancelled_at = None;
    let r = run(
        &j,
        &mut |p| {
            assert_eq!(std::thread::current().id(), caller);
            seen.push(p.clone());
            if seen.len() == 4 {
                cancel.store(true, Ordering::Relaxed);
                cancelled_at = Some(Instant::now());
            }
        },
        &cancel,
    );
    assert_eq!(r.unwrap_err(), FitError::Cancelled);
    let waited = cancelled_at.unwrap().elapsed().as_secs_f64();
    assert!(waited < 1.0, "{waited} s");
    assert!(
        seen.iter()
            .all(|p| p.group == GroupId::Yaw && p.group_count == 1)
    );
    assert!(seen.iter().all(|p| p.iteration <= p.max_iterations));
}

#[test]
fn evaluate_scores_a_fixed_profile_on_every_segment() {
    let p = Profile::cde_default();
    let s = generate(&p, &steps_and_hover(), &Options::default());
    let j = job(vec![s], vec![]);
    let r = evaluate(&j, &mut |_| {}, &AtomicBool::new(false)).unwrap();
    assert!(r.params.is_empty());
    let v = r
        .metrics
        .iter()
        .find(|m| m.id == "step_velocity_rmse")
        .unwrap();
    assert!(v.value.unwrap() < 1e-9, "{v:?}");
    assert_eq!(v.segments, 4);
    let h = r
        .metrics
        .iter()
        .find(|m| m.id == "hover_height_rmse")
        .unwrap();
    assert!(h.value.unwrap() < 1e-6, "{h:?}");
    assert_eq!(h.pass, Some(true));
    let missing = r.metrics.iter().find(|m| m.id == "turn_yaw_error").unwrap();
    assert_eq!(missing.value, None);
    assert!(
        r.holdout.contains(&"steps.p1".to_string()),
        "{:?}",
        r.holdout
    );
    for o in &r.overlays {
        assert_eq!(o.sim_before, o.sim_after);
        assert!(o.holdout);
    }
}

#[test]
fn overlays_are_downsampled_and_mark_holdout_segments() {
    let p = Profile::cde_default();
    let s = generate(&p, &steps_and_hover(), &Options::default());
    let mut j = job(vec![s], vec![GroupId::Drag]);
    j.max_iterations = 3;
    let r = run(&j, &mut |_| {}, &AtomicBool::new(false)).unwrap();
    assert!(!r.overlays.is_empty());
    let max = calibration::settings::settings().count("overlays.max_points");
    for o in &r.overlays {
        assert!(
            o.real.len() <= max && o.sim_after.len() <= max,
            "{}",
            o.real.len()
        );
        assert!(!o.real.is_empty(), "{} {}", o.segment, o.signal);
        assert_eq!(o.holdout, r.holdout.contains(&o.segment));
        assert!(
            o.real.first().unwrap()[0] >= -0.01,
            "t from the segment start"
        );
    }
    let signals: Vec<&str> = r.overlays.iter().map(|o| o.signal.as_str()).collect();
    assert!(
        signals.contains(&"vx") && signals.contains(&"height"),
        "{signals:?}"
    );
}

#[test]
fn no_sessions_is_no_data_and_a_bad_floor_is_a_replay_error() {
    let j = job(vec![], vec![]);
    assert!(matches!(
        run(&j, &mut |_| {}, &AtomicBool::new(false)),
        Err(FitError::NoData(_))
    ));
    let mut s = generate(
        &Profile::cde_default(),
        &steps_and_hover(),
        &Options::default(),
    );
    s.meta.venue.floor = "lava".into();
    let j = job(vec![s], vec![]);
    match run(&j, &mut |_| {}, &AtomicBool::new(false)) {
        Err(FitError::Replay(m)) => assert!(m.contains("lava"), "{m}"),
        other => panic!("{other:?}"),
    }
}
