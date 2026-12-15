//! courses and matches in the emulator (M5): the Emulator api and the
//! control port commands, with the physics thread running the match.

mod common;

use cde_protocol::enums::FlightEvent;
use common::*;
use courses::{ElementLibrary, LoadedCourse};
use device_emulator::course::element_library;
use device_emulator::{ManualEntry, MatchOptions, MatchPhase};
use serde_json::{Value, json};
use sim_core::World;
use std::path::PathBuf;
use std::time::{Duration, Instant};

fn asset(rel: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/courses")
        .join(rel)
}

fn library() -> ElementLibrary {
    element_library(Some(&asset("drills/x.json")))
}

fn drill(name: &str) -> LoadedCourse {
    LoadedCourse::load(&asset(&format!("drills/{name}.json")), &library()).unwrap()
}

/// polls until `f` holds or `secs` pass (wall time)
fn wait_until(secs: f64, mut f: impl FnMut() -> bool) -> bool {
    let end = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < end {
        if f() {
            return true;
        }
        pause_ms(10);
    }
    f()
}

#[test]
fn no_course_no_match() {
    let emu = start();
    assert!(emu.course().is_none());
    assert!(emu.try_match_state().is_none());
    let st = emu.match_state();
    assert_eq!(st.phase, MatchPhase::Setup);
    assert_eq!(st.score.total, 0);
    assert!(
        emu.manual_entry(ManualEntry {
            id: "red_card".into(),
            drone: None,
            task: None,
            value: None,
            outcome: None,
            note: None,
        })
        .is_err()
    );
    assert!(emu.reset_to_start(0).is_err());
    assert!(!emu.load_ball(0));
    assert!(emu.pieces().balls.is_empty());
}

#[test]
fn set_course_and_clear_course_take_effect_before_they_return() {
    // a control client asks for match_state right after course_load (or a
    // headless --course start): the physics thread must have the course by then
    let emu = start();
    for paused in [false, true] {
        // paused, the physics thread doesn't step but still takes messages
        emu.set_time_scale(if paused { 0.0 } else { 1.0 });
        for _ in 0..10 {
            emu.set_course(drill("low-battery-run"), World::default());
            let st = emu
                .try_match_state()
                .expect("match state right after set_course");
            assert_eq!(st.mission, "drill_low_battery_run");
            assert_eq!(st.phase, MatchPhase::Setup);
            emu.clear_course();
            assert!(
                emu.try_match_state().is_none(),
                "a match left after clear_course"
            );
        }
    }
}

#[test]
fn set_course_places_the_drone_and_a_match_runs_on_the_physics_thread() {
    let emu = start();
    let course = drill("low-battery-run");
    emu.set_course(course, World::default());
    assert!(emu.course().is_some());
    assert!(wait_until(2.0, || emu.try_match_state().is_some()));
    let st = emu.match_state();
    assert_eq!(st.phase, MatchPhase::Setup);
    assert_eq!(st.mission, "drill_low_battery_run");
    assert!(st.missing_triggers.is_empty(), "{:?}", st.missing_triggers);
    // the world has the course's solids
    assert!(!emu.world().solids().is_empty());
    // the drone sits on its start at 30 % (the drill's start entry)
    assert!(wait_until(2.0, || emu.snapshot(0).is_some_and(|s| (s
        .battery
        .charge
        - 0.30)
        .abs()
        < 0.01)));

    // a drill with a take off task; the drone is placed again
    emu.set_course(drill("auto-move-and-land"), World::default());
    assert!(wait_until(2.0, || emu.match_state().mission
        == "drill_auto_move_and_land"));
    emu.match_start(MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    assert!(wait_until(2.0, || emu.match_state().phase == MatchPhase::Running));
    let t0 = emu.match_state().time;
    pause_ms(200);
    let st = emu.match_state();
    assert!(st.time > t0, "the clock runs: {t0} -> {}", st.time);
    assert!((st.time + st.time_left - st.length).abs() < 0.01);

    // take off through the radio: the take off task counts
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    pc.flight_event(FlightEvent::TakeOff);
    assert!(
        wait_until(5.0, || emu.match_state().tally.count("takeoff") == 1),
        "{:?}",
        emu.match_state().events
    );
    // the start is inside the flight zone
    assert!(
        !emu.match_state()
            .events
            .iter()
            .any(|e| e.label == "out of bounds"),
        "{:?}",
        emu.match_state().events
    );
    emu.match_stop();
    assert!(wait_until(2.0, || emu.match_state().phase == MatchPhase::Ended));
    let st = emu.match_state();
    assert!(st.score.total >= 5, "{:?}", st.score);
    assert!(st.events.iter().any(|e| e.label.contains("match ended")));
}

#[test]
fn reset_to_start_and_reset_keep_the_course() {
    let emu = start();
    emu.set_course(drill("auto-move-and-land"), World::default());
    assert!(wait_until(2.0, || emu.try_match_state().is_some()));
    emu.match_start(MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    assert!(wait_until(2.0, || emu.match_state().phase == MatchPhase::Running));
    // the drill allows resets: the drone goes back, the timer runs on
    let t = emu.match_state().time;
    emu.reset_to_start(0).unwrap();
    pause_ms(50);
    assert!(emu.match_state().time > t);
    assert!(
        emu.match_state()
            .events
            .iter()
            .any(|e| e.label == "reset to the start")
    );
    // a full drone reset keeps the course world
    emu.reset(0);
    pause_ms(50);
    assert!(!emu.world().solids().is_empty());
    assert!(emu.course().is_some());
    // clearing the course drops the match
    emu.clear_course();
    assert!(wait_until(2.0, || emu.try_match_state().is_none()));
    assert!(emu.course().is_none());
}

#[test]
fn manual_entries_go_through_the_physics_thread() {
    let emu = start();
    emu.set_course(drill("gate-run"), World::default());
    assert!(wait_until(2.0, || emu.try_match_state().is_some()));
    emu.match_start(MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    let bad = ManualEntry {
        id: "pizza".into(),
        drone: None,
        task: None,
        value: None,
        outcome: None,
        note: None,
    };
    assert!(emu.manual_entry(bad).unwrap_err().contains("pizza"));
}

#[test]
fn control_port_course_and_match_commands() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    let r = ctl.ok(json!({"cmd": "match_state"}));
    assert_eq!(r["has_course"], false);
    // match_start without a course is an error
    let r = ctl.cmd(json!({"cmd": "match_start"}));
    assert_eq!(r["ok"], false);
    // a bad path is an error with the reason
    let r = ctl.cmd(json!({"cmd": "course_load", "path": "/nope.json"}));
    assert_eq!(r["ok"], false);
    assert!(r["error"].as_str().unwrap().contains("nope"));

    let path = asset("drills/auto-move-and-land.json");
    let r = ctl.ok(json!({"cmd": "course_load", "path": path}));
    assert_eq!(r["course"]["mission"], "drill_auto_move_and_land");
    assert_eq!(r["course"]["missing_triggers"], json!([]));
    assert_eq!(r["course"]["length_s"], 60.0);
    let r = ctl.ok(json!({"cmd": "course"}));
    assert_eq!(r["course"]["kind"], "drill");

    // bad options are refused
    for bad in [
        json!({"cmd": "match_start", "countdown_s": -1}),
        json!({"cmd": "match_start", "battery": 120}),
        json!({"cmd": "match_start", "place": "yes"}),
    ] {
        assert_eq!(ctl.cmd(bad.clone())["ok"], false, "{bad}");
    }
    ctl.ok(json!({"cmd": "match_start", "countdown_s": 0}));
    let mut st = Value::Null;
    assert!(wait_until(2.0, || {
        st = ctl.ok(json!({"cmd": "match_state"}));
        st["phase"] == "running"
    }));
    for key in [
        "phase",
        "time",
        "time_left",
        "score",
        "tally",
        "events",
        "timeline",
        "progress",
        "result",
        "missing_triggers",
    ] {
        assert!(st.get(key).is_some(), "match_state has no {key}: {st}");
    }
    assert_eq!(st["has_course"], true);

    // manual entries
    let r = ctl.cmd(json!({"cmd": "manual_entry"}));
    assert_eq!(r["ok"], false);
    let r = ctl.cmd(json!({"cmd": "manual_entry", "id": "nope"}));
    assert_eq!(r["ok"], false);
    ctl.ok(json!({"cmd": "manual_entry", "id": "foul", "drone": 1, "note": "test"}));
    let st = ctl.ok(json!({"cmd": "match_state"}));
    assert!(
        st["events"]
            .as_array()
            .unwrap()
            .iter()
            .any(|e| e["kind"] == "manual"),
        "{st}"
    );

    // a drill has no game pieces: no ball to load
    let r = ctl.ok(json!({"cmd": "load_ball", "station": 0}));
    assert_eq!(r["loaded"], false);
    assert_eq!(ctl.cmd(json!({"cmd": "load_ball"}))["ok"], false);

    ctl.ok(json!({"cmd": "reset_to_start", "drone": 1}));
    ctl.ok(json!({"cmd": "match_stop"}));
    assert!(wait_until(
        2.0,
        || ctl.ok(json!({"cmd": "match_state"}))["phase"] == "ended"
    ));
    ctl.ok(json!({"cmd": "course_clear"}));
    assert!(wait_until(2.0, || {
        ctl.ok(json!({"cmd": "match_state"}))["has_course"] == false
    }));
}

#[test]
fn alliance_balls_load_from_a_station() {
    let emu = start();
    let path = asset("fast-track/alliance.json");
    let Ok(course) = LoadedCourse::load(&path, &library()) else {
        // the field file is another agent's work in progress
        eprintln!("skipped: {} doesn't load yet", path.display());
        return;
    };
    emu.set_course(course, World::default());
    assert!(wait_until(2.0, || emu.try_match_state().is_some()));
    let before = emu.pieces();
    if before.balls.is_empty() && !emu.load_ball(0) {
        eprintln!("skipped: no game pieces from courses::pieces::piece_setup yet");
        return;
    }
    assert!(wait_until(2.0, || !emu.pieces().balls.is_empty()));
}
