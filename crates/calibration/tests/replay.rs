//! replay tests: the venue environment, and replaying session phases
//! through sim-core (timing, sticky settings, battery start, sampling).

mod common;

use calibration::env::environment;
use calibration::replay::{POLLED, PhasePlan, ReplayError, ReplayOptions, replay};
use calibration::session::{CommandRow, Session, Venue};
use common::{Axis, Options, Seg, generate};
use sim_core::environment::{FloorSurface, STANDARD_PRESSURE};
use sim_core::{Command, Profile, Realism};
use std::sync::atomic::AtomicBool;

fn two_phases() -> Vec<(&'static str, Vec<(&'static str, Seg)>)> {
    vec![
        (
            "steps",
            vec![
                ("speed", Seg::Speed(3)),
                ("takeoff", Seg::Takeoff),
                ("pitch", Seg::Step(Axis::Pitch, 50, 0.5, 2.5)),
                ("yaw", Seg::Step(Axis::Yaw, -50, 0.5, 2.0)),
                ("land", Seg::Land),
            ],
        ),
        (
            "hover",
            vec![
                ("takeoff", Seg::Takeoff),
                ("hover", Seg::Hover(2.0)),
                ("land", Seg::Land),
            ],
        ),
    ]
}

fn ideal_session(profile: &Profile) -> Session {
    generate(profile, &two_phases(), &Options::default())
}

fn opts(realism: Realism) -> ReplayOptions {
    ReplayOptions {
        realism,
        seed: 1,
        until: None,
    }
}

#[test]
fn an_ideal_replay_reproduces_an_ideal_session_row_for_row() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    for phase in ["steps", "hover"] {
        let plan = PhasePlan::new(&s, phase, &p).unwrap();
        assert_eq!(plan.kinds.len(), POLLED.len());
        let trace = replay(&p, &plan, &opts(Realism::Ideal), &AtomicBool::new(false)).unwrap();
        for (k, (real, sim)) in plan.real.iter().zip(&trace.tables).enumerate() {
            assert!(!real.rows.is_empty(), "{phase} {}", plan.kinds[k]);
            assert_eq!(real.columns, sim.columns);
            assert_eq!(real.rows.len(), sim.rows.len(), "{phase} {}", plan.kinds[k]);
            for (a, b) in real.rows.iter().zip(&sim.rows) {
                assert_eq!(a, b, "{phase} {}", plan.kinds[k]);
            }
        }
    }
}

#[test]
fn a_different_profile_flies_differently() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let text = sim_core::profile::DEFAULT_PROFILE_TOML.replace(
        "[firmware.top_speed]\nvalue = 2.5",
        "[firmware.top_speed]\nvalue = 1.5",
    );
    let slow = Profile::from_toml_str(&text).unwrap();
    let plan = PhasePlan::new(&s, "steps", &p).unwrap();
    let trace = replay(&slow, &plan, &opts(Realism::Ideal), &AtomicBool::new(false)).unwrap();
    let k = plan.kinds.iter().position(|k| k == "Position").unwrap();
    let differs = plan.real[k]
        .rows
        .iter()
        .zip(&trace.tables[k].rows)
        .any(|(a, b)| (a[2] - b[2]).abs() > 0.02);
    assert!(differs, "a slower top speed moves the position trace");
}

#[test]
fn commands_reach_the_firmware_after_the_link_delay() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "hover", &p).unwrap();
    let phase = s.phase("hover").unwrap();
    let takeoff = s
        .commands
        .iter()
        .find(|c| c.t > phase.t_start && c.data_type == "Command")
        .unwrap();
    let delay = p.link.drone_round_trip * p.link.command_delay_share;
    let (at, cmd) = plan.commands[0];
    assert_eq!(cmd, Command::TakeOff);
    assert!(
        (at - (takeoff.t + delay - phase.t_start)).abs() < 1e-12,
        "{at}"
    );
    // requests are not commands, so the control packets come next
    assert!(matches!(plan.commands[1].1, Command::Control(_)));
}

#[test]
fn settings_from_earlier_phases_carry_over() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "hover", &p).unwrap();
    assert_eq!(plan.sticky, vec![Command::SetSpeedLevel(3)]);
    let first = PhasePlan::new(&s, "steps", &p).unwrap();
    assert!(first.sticky.is_empty());
}

#[test]
fn the_battery_starts_at_the_first_state_percent() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "hover", &p).unwrap();
    let state = s.table("State").unwrap();
    let b = state.col("battery").unwrap();
    let t0 = s.phase("hover").unwrap().t_start;
    let first = state.rows.iter().find(|r| r[0] >= t0).unwrap()[b];
    assert_eq!(plan.start_soc, first / 100.0);
}

#[test]
fn samples_are_taken_when_the_drone_built_the_reply() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "steps", &p).unwrap();
    let smp = &plan.samples[3];
    let row = &plan.real[smp.kind].rows[smp.row];
    let (t, t_ask) = (row[0], row[1]);
    assert!((smp.at - (t_ask + (t - t_ask) / 2.0 - plan.t0)).abs() < 1e-12);
    assert!(plan.samples.windows(2).all(|w| w[0].at <= w[1].at));
}

#[test]
fn an_unasked_reply_is_taken_half_a_round_trip_before_it_arrived() {
    let p = Profile::cde_default();
    let mut s = ideal_session(&p);
    let state = s.telemetry.get_mut("State").unwrap();
    let t = state.rows[5][0];
    state.rows[5][1] = f64::NAN;
    let plan = PhasePlan::new(&s, "steps", &p).unwrap();
    let k = plan.kinds.iter().position(|k| k == "State").unwrap();
    let smp = plan
        .samples
        .iter()
        .find(|x| x.kind == k && plan.real[k].rows[x.row][0] == t)
        .unwrap();
    assert!((smp.at - (t - p.link.drone_round_trip / 2.0 - plan.t0)).abs() < 1e-12);
}

#[test]
fn packets_too_close_together_are_lost_like_on_the_radio() {
    let p = Profile::cde_default();
    let mut s = ideal_session(&p);
    let phase = s.phase("hover").unwrap().clone();
    let i = s
        .commands
        .iter()
        .position(|c| c.t > phase.t_start && c.data_type == "Command")
        .unwrap();
    // a stop 1 ms after the takeoff never reaches the drone
    let mut stop = s.commands[i].clone();
    stop.t += 0.001;
    stop.payload = vec![0x01, 0x00];
    s.commands.insert(i + 1, stop);
    let plan = PhasePlan::new(&s, "hover", &p).unwrap();
    assert!(
        !plan
            .commands
            .iter()
            .any(|(_, c)| *c == Command::EmergencyStop)
    );
    assert!(
        plan.warnings.iter().any(|w| w.contains("close")),
        "{:?}",
        plan.warnings
    );
}

#[test]
fn a_missing_phase_or_a_bad_floor_is_an_error() {
    let p = Profile::cde_default();
    let mut s = ideal_session(&p);
    assert!(PhasePlan::new(&s, "nope", &p).unwrap_err().contains("nope"));
    s.meta.venue.floor = "lava".into();
    assert!(
        PhasePlan::new(&s, "hover", &p)
            .unwrap_err()
            .contains("lava")
    );
}

#[test]
fn a_bad_command_payload_is_skipped_with_a_warning() {
    let p = Profile::cde_default();
    let mut s = ideal_session(&p);
    let t0 = s.phase("hover").unwrap().t_start;
    // in a quiet spot, so the close packet rule doesn't take it first
    let gap = s
        .commands
        .windows(2)
        .find(|w| w[0].t > t0 && w[1].t - w[0].t > 0.01)
        .unwrap();
    let t = (gap[0].t + gap[1].t) / 2.0;
    s.commands.push(CommandRow {
        t,
        data_type: "Control".into(),
        to: "Drone".into(),
        payload: vec![1, 2, 3],
        summary: String::new(),
    });
    s.commands.sort_by(|a, b| a.t.total_cmp(&b.t));
    let plan = PhasePlan::new(&s, "hover", &p).unwrap();
    assert!(
        plan.warnings.iter().any(|w| w.contains("Control")),
        "{:?}",
        plan.warnings
    );
}

#[test]
fn until_cuts_the_replay_short() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "steps", &p).unwrap();
    let until = plan.t0 + 3.0;
    let o = ReplayOptions {
        until: Some(until),
        ..opts(Realism::Ideal)
    };
    let trace = replay(&p, &plan, &o, &AtomicBool::new(false)).unwrap();
    for t in &trace.tables {
        assert!(t.rows.iter().all(|r| r[0] <= until + 0.05));
    }
    assert!((trace.end.time - 3.0).abs() < 0.002, "{}", trace.end.time);
}

#[test]
fn a_cancelled_replay_stops() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "steps", &p).unwrap();
    let r = replay(&p, &plan, &opts(Realism::Ideal), &AtomicBool::new(true));
    assert_eq!(r.unwrap_err(), ReplayError::Cancelled);
}

#[test]
fn realistic_replays_repeat_with_the_same_seed_and_differ_with_another() {
    let p = Profile::cde_default();
    let s = ideal_session(&p);
    let plan = PhasePlan::new(&s, "hover", &p).unwrap();
    let run = |seed| {
        let o = ReplayOptions {
            realism: Realism::Realistic,
            seed,
            until: None,
        };
        replay(&p, &plan, &o, &AtomicBool::new(false))
            .unwrap()
            .tables
    };
    assert_eq!(run(3), run(3));
    assert_ne!(run(3), run(4));
}

fn venue(floor: &str, lighting: &str) -> Venue {
    Venue {
        floor: floor.into(),
        lighting: lighting.into(),
        ..Venue::default()
    }
}

#[test]
fn floor_keys_map_to_presets_and_an_empty_floor_is_the_reference() {
    let env = environment(&venue("dark_carpet", ""), Realism::Realistic).unwrap();
    assert!(env.floor.enabled);
    assert_eq!(env.floor.surface, FloorSurface::DarkCarpet);
    let env = environment(&venue("", ""), Realism::Realistic).unwrap();
    assert!(
        !env.floor.enabled,
        "no floor recorded = the reference floor"
    );
    let env = environment(&venue("gym_hardwood", "normal"), Realism::Ideal).unwrap();
    assert_eq!(env.realism, Realism::Ideal);
    assert_eq!(env.floor.surface, FloorSurface::GymHardwood);
}

#[test]
fn unknown_floor_and_lighting_names_are_errors() {
    let e = environment(&venue("lava", ""), Realism::Ideal).unwrap_err();
    assert!(e.contains("lava") && e.contains("gym_hardwood"), "{e}");
    let e = environment(&venue("gym_hardwood", "disco"), Realism::Ideal).unwrap_err();
    assert!(e.contains("disco"), "{e}");
}

#[test]
fn lighting_comes_from_lux_or_the_name() {
    let s = calibration::settings::settings();
    let env = environment(&venue("", "bright"), Realism::Realistic).unwrap();
    assert!(env.lighting.enabled);
    assert_eq!(env.lighting.illuminance_lux, s.get("venue.bright_lux"));
    let env = environment(&venue("", "dim"), Realism::Realistic).unwrap();
    assert_eq!(env.lighting.illuminance_lux, s.get("venue.dim_lux"));
    let env = environment(&venue("", "normal"), Realism::Realistic).unwrap();
    assert!(
        !env.lighting.enabled,
        "normal light = the profile's reference light"
    );
    let v = Venue {
        lux: Some(420.0),
        ..venue("", "dim")
    };
    let env = environment(&v, Realism::Realistic).unwrap();
    assert_eq!(
        env.lighting.illuminance_lux, 420.0,
        "a lux reading wins over the name"
    );
}

#[test]
fn air_comes_from_elevation_temperature_and_humidity() {
    let v = Venue {
        elevation_m: Some(1600.0),
        temperature_c: Some(21.0),
        humidity_pct: Some(40.0),
        ..venue("", "")
    };
    let env = environment(&v, Realism::Realistic).unwrap();
    assert!(
        env.pressure_pa < STANDARD_PRESSURE * 0.85,
        "{}",
        env.pressure_pa
    );
    assert_eq!(env.air_temperature_c, 21.0);
    assert_eq!(env.relative_humidity, 0.4);
    assert_eq!(
        env.battery_temperature_c,
        Some(21.0),
        "the battery sits at room temperature before the flight"
    );
    let plain = environment(&venue("", ""), Realism::Realistic).unwrap();
    assert_eq!(plain.pressure_pa, STANDARD_PRESSURE);
    assert_eq!(plain.battery_temperature_c, None);
}

/// per kind: rows that differ, rows compared and the largest difference
/// outside the battery column, between a replay and the session
fn mismatches(s: &Session, p: &Profile, phase: &str) -> Vec<(String, usize, usize, f64)> {
    let plan = PhasePlan::new(s, phase, p).unwrap();
    let trace = replay(p, &plan, &opts(Realism::Ideal), &AtomicBool::new(false)).unwrap();
    let mut out = Vec::new();
    for (k, (real, sim)) in plan.real.iter().zip(&trace.tables).enumerate() {
        assert_eq!(real.rows.len(), sim.rows.len());
        let battery = real.col("battery");
        let (mut bad, mut worst) = (0, 0.0f64);
        for (a, b) in real.rows.iter().zip(&sim.rows) {
            if a != b {
                bad += 1;
            }
            for (i, (x, y)) in a.iter().zip(b).enumerate() {
                if Some(i) != battery {
                    worst = worst.max((x - y).abs());
                }
            }
        }
        out.push((plan.kinds[k].clone(), bad, real.rows.len(), worst));
    }
    out
}

#[test]
fn ideal_synth_sessions_replay_exactly_even_after_a_save_and_load() {
    // L's synth is an independent implementation of the recorder's timing,
    // so this checks the replay's conventions against it
    use calibration::synth::{SynthOptions, synthesize};
    let p = Profile::cde_default();
    let routine = calibration::Routine::bundled();
    let o = SynthOptions {
        realism: Realism::Ideal,
        phases: vec!["hover".into(), "steps-s2-pitch".into()],
        ..SynthOptions::default()
    };
    let s = synthesize(&p, &routine, &o).unwrap();
    let dir = std::env::temp_dir().join(format!("f-replay-{}", std::process::id()));
    s.save(&dir).unwrap();
    let loaded = Session::load(&dir).unwrap();
    std::fs::remove_dir_all(&dir).ok();
    for (name, session) in [("synth", &s), ("reloaded", &loaded)] {
        for phase in ["hover", "steps-s2-pitch"] {
            let m = mismatches(session, &p, phase);
            eprintln!("{name} {phase}: {m:?}");
            let rows: usize = m.iter().map(|x| x.2).sum();
            assert!(rows > 500, "{phase}: {rows} rows");
            if phase == "hover" && name == "synth" {
                // a whole % start: every row the same
                assert!(m.iter().all(|x| x.1 == 0), "{phase}: {m:?}");
            }
            // a later phase starts on the % the drone reported, up to half a
            // % off the charge synth carried over: well under a mm
            assert!(m.iter().all(|x| x.3 < 1e-4), "{name} {phase}: {m:?}");
        }
    }
}
