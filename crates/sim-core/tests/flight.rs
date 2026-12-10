//! firmware and flight behaviour through the public Sim api: states, sticks,
//! speed levels, ground effect, air density, notices, battery and the
//! accelerometer. the M1 acceptance checks live in m1_acceptance.rs.

mod common;

use common::*;
use sim_core::environment::STANDARD_GRAVITY as G;
use sim_core::{Command, Environment, FlightState, MovementState, Notice, PositionMove, Sim};

#[test]
fn starts_ready_and_resting_on_the_floor() {
    let mut sim = ideal();
    sim.run_for(1.0);
    let s = sim.snapshot();
    assert_eq!(s.flight_state, FlightState::Ready);
    assert_eq!(s.movement_state, MovementState::Ready);
    assert_eq!(s.speed_level, 2);
    assert!(s.height.abs() < 1e-6 && s.on_ground);
    assert_eq!(s.motor_speeds, [0.0; 4]);
    // avionics draw a little even on the ground
    assert!(s.battery.percent > 99.5 && s.battery.percent <= 100.0);
    assert_eq!(s.time, 1.0);
}

#[test]
fn accelerometer_reads_one_g_up_at_rest_and_in_hover() {
    let mut sim = ideal();
    sim.run_for(0.5);
    assert!((sim.snapshot().specific_force.z - G).abs() < 1e-6);
    take_off(&mut sim, 3.0);
    let f = sim.snapshot().specific_force;
    assert!(
        (f.z - G).abs() < 0.01 && f.x.abs() < 0.01 && f.y.abs() < 0.01,
        "{f:?}"
    );
}

#[test]
fn hover_throttle_is_lower_just_above_the_floor() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 3.0);
    let high = mean_motor_speed(&record(&mut sim, 1.0));
    let down = 0.04 - p.firmware.takeoff_height;
    sim.apply(Command::PositionMove(PositionMove {
        z: down,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(&mut sim, 10.0, |s| {
        s.movement_state == MovementState::Hovering
    })
    .unwrap();
    sim.run_for(3.0);
    let trace = record(&mut sim, 1.0);
    let low = mean_motor_speed(&trace);
    let h = trace.last().unwrap().height;
    println!("ground effect: {low:.1} rad/s at {h:.3} m vs {high:.1} rad/s at takeoff height");
    assert!((h - 0.04).abs() < 0.01, "hovering at {h}");
    assert!(
        low < high,
        "near floor {low} rad/s vs {high} rad/s at takeoff height"
    );
}

fn top_speed_at(level: u8) -> f64 {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    sim.apply(Command::SetSpeedLevel(level));
    sim.apply(sticks(0.0, 100.0, 0.0, 0.0));
    sim.run_for(6.0);
    mean(record(&mut sim, 1.0).iter().map(horizontal_speed))
}

#[test]
fn speed_levels_scale_the_top_speed() {
    let p = profile();
    for level in 1..=3u8 {
        let want = p.firmware.speed_levels[level as usize - 1] * p.firmware.top_speed;
        let got = top_speed_at(level);
        println!("speed level {level}: {got:.3} m/s (want {want:.3})");
        assert!(
            (got - want).abs() / want < 0.05,
            "S{level}: {got} m/s, want {want}"
        );
    }
}

#[test]
fn speed_level_is_clamped_like_the_library() {
    let mut sim = ideal();
    sim.apply(Command::SetSpeedLevel(9));
    sim.step();
    assert_eq!(sim.snapshot().speed_level, 3);
    sim.apply(Command::SetSpeedLevel(0));
    sim.step();
    assert_eq!(sim.snapshot().speed_level, 1);
}

#[test]
fn sticks_move_the_drone_the_documented_way() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    let start = sim.snapshot();
    sim.apply(sticks(0.0, 50.0, 0.0, 0.0));
    sim.run_for(1.0);
    assert!(
        sim.snapshot().truth.position.x > start.truth.position.x + 0.2,
        "pitch flies forward"
    );
    sim.apply(sticks(50.0, 0.0, 0.0, 0.0));
    sim.run_for(1.5);
    assert!(
        sim.snapshot().truth.velocity.y < -0.2,
        "roll flies right (-y)"
    );
    sim.apply(sticks(0.0, 0.0, 50.0, 0.0));
    sim.run_for(1.0);
    assert!(
        sim.snapshot().estimate.heading > 0.3,
        "yaw turns left (assumed sign)"
    );
    let h = sim.snapshot().height;
    sim.apply(sticks(0.0, 0.0, 0.0, 50.0));
    sim.run_for(1.0);
    assert!(
        sim.snapshot().height > h + 0.2,
        "throttle climbs (assumed sign)"
    );
}

#[test]
fn centred_sticks_hold_the_new_spot() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    sim.apply(sticks(-40.0, 40.0, 30.0, 20.0));
    sim.run_for(1.5);
    sim.apply(sticks(0.0, 0.0, 0.0, 0.0));
    sim.run_for(4.0);
    let a = sim.snapshot();
    sim.run_for(5.0);
    let b = sim.snapshot();
    assert!((b.truth.position - a.truth.position).norm() < 0.005);
    assert!((b.estimate.heading - a.estimate.heading).abs() < 0.01);
    assert!(a.truth.position.y > 0.1, "it really moved left first");
}

#[test]
fn thinner_air_spins_the_motors_faster_but_still_holds() {
    let p = profile();
    let hover = |env: Environment| {
        let mut sim = Sim::new(&p, env, 1);
        take_off(&mut sim, 4.0);
        let trace = record(&mut sim, 1.0);
        let h = trace.last().unwrap().height;
        (mean_motor_speed(&trace), h, trace[0].air_density)
    };
    let (w0, h0, rho0) = hover(Environment::isa(0.0));
    let (w1, h1, rho1) = hover(Environment::isa(1600.0));
    let expect = (rho0 / rho1).sqrt();
    assert!(
        (w1 / w0 - expect).abs() < 0.01,
        "ratio {} vs {expect}",
        w1 / w0
    );
    assert!(
        (h0 - p.firmware.takeoff_height).abs() < 0.02
            && (h1 - p.firmware.takeoff_height).abs() < 0.02
    );
}

#[test]
fn ideal_mode_flies_in_standard_air_whatever_the_weather() {
    let p = profile();
    let mut env = Environment::ideal().at_elevation(2000.0);
    env.air_temperature_c = 40.0;
    env.relative_humidity = 1.0;
    let sim = Sim::new(&p, env, 1);
    let s = sim.snapshot();
    assert!((s.air_density - sim_core::environment::standard_air_density()).abs() < 1e-12);
}

#[test]
fn commands_that_make_no_sense_are_ignored_with_a_notice() {
    let mut sim = ideal();
    sim.apply(Command::PositionMove(PositionMove {
        x: 1.0,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    sim.apply(Command::Land);
    sim.step();
    let notices = sim.drain_notices();
    assert_eq!(notices.len(), 2);
    assert!(notices.iter().all(|(t, n)| *t == 0
        && matches!(
            n,
            Notice::Ignored {
                state: FlightState::Ready,
                ..
            }
        )));
    assert_eq!(sim.snapshot().flight_state, FlightState::Ready);
}

#[test]
fn repeated_takeoffs_during_arming_change_nothing() {
    // the library resends TakeOff every few ms until it sees TakeOff
    let mut a = ideal();
    let mut b = ideal();
    a.apply(Command::TakeOff);
    b.apply(Command::TakeOff);
    for _ in 0..400 {
        b.apply(Command::TakeOff);
        a.step();
        b.step();
    }
    let t = run_until(&mut b, 1.0, |s| s.flight_state == FlightState::TakeOff).unwrap();
    let ta = run_until(&mut a, 1.0, |s| s.flight_state == FlightState::TakeOff).unwrap();
    assert_eq!(t, ta);
}

#[test]
fn land_or_stop_while_arming_cancels_the_takeoff() {
    for cancel in [Command::Land, Command::EmergencyStop] {
        let mut sim = ideal();
        sim.apply(Command::TakeOff);
        sim.run_for(0.2);
        sim.apply(cancel);
        sim.run_for(3.0);
        let s = sim.snapshot();
        assert_eq!(s.flight_state, FlightState::Ready, "{cancel:?}");
        assert!(s.motor_speeds.iter().all(|w| *w < 1.0) && s.height.abs() < 1e-3);
    }
}

#[test]
fn stop_on_the_ground_is_harmless() {
    let mut sim = ideal();
    sim.apply(Command::Stop);
    sim.run_for(1.0);
    assert_eq!(sim.snapshot().flight_state, FlightState::Ready);
}

#[test]
fn it_can_take_off_again_after_landing() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    sim.apply(Command::Land);
    run_until(&mut sim, 10.0, |s| s.flight_state == FlightState::Ready).unwrap();
    sim.run_for(0.5);
    take_off(&mut sim, 2.0);
    let h = sim.snapshot().height;
    assert!(
        (h - profile().firmware.takeoff_height).abs() < 0.03,
        "second hover at {h}"
    );
}

#[test]
fn battery_percent_sags_in_flight_and_recovers_after_landing() {
    let mut sim = Sim::new(&profile(), Environment::standard(), 1);
    sim.run_for(0.5);
    let before = sim.snapshot().battery.percent;
    take_off(&mut sim, 5.0);
    let flying = sim.snapshot().battery.percent;
    sim.apply(Command::Land);
    run_until(&mut sim, 10.0, |s| s.flight_state == FlightState::Ready).unwrap();
    let landed = sim.snapshot().battery.percent;
    sim.run_for(20.0);
    let rested = sim.snapshot().battery.percent;
    assert!(flying < before - 5.0, "{before} -> {flying} in flight");
    assert!(landed > flying, "jumps back when the load goes");
    assert!(
        rested > landed + 1.0,
        "keeps recovering at rest: {landed} -> {rested}"
    );
    assert!(rested < before);
}

#[test]
fn position_moves_turn_too() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    sim.apply(Command::PositionMove(PositionMove {
        heading_deg: 90.0,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(&mut sim, 6.0, |s| {
        s.movement_state == MovementState::Hovering
    })
    .unwrap();
    sim.run_for(1.0);
    let s = sim.snapshot();
    assert!(
        (s.estimate.heading - std::f64::consts::FRAC_PI_2).abs() < 0.02,
        "{}",
        s.estimate.heading
    );
    assert!(s.truth.position.horizontal().norm() < 0.02);
}

#[test]
fn sticks_cancel_a_position_move() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    sim.apply(Command::PositionMove(PositionMove {
        x: 3.0,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    sim.run_for(1.0);
    assert_eq!(sim.snapshot().movement_state, MovementState::Moving);
    sim.apply(sticks(0.0, 0.0, 30.0, 0.0));
    sim.step();
    sim.step();
    assert_eq!(sim.snapshot().movement_state, MovementState::Hovering);
}

// owner, 2026-12-10: the real drone lands by itself once a throttle descent gets
// it to about 20-30 cm off the floor. position moves are left alone (unknown),
// hover_throttle_is_lower_just_above_the_floor still flies one down to 4 cm
#[test]
fn throttle_down_close_to_the_floor_lands_by_itself() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    let auto = profile().firmware.auto_land_height;
    sim.apply(sticks(0.0, 0.0, 0.0, -60.0));
    let landed_from = run_until(&mut sim, 6.0, |s| s.flight_state == FlightState::Landing)
        .map(|_| sim.snapshot().estimate.height);
    let h = landed_from.expect("a throttle-down descent ends in Landing");
    assert!(
        h <= auto + 0.01 && h > auto - 0.05,
        "Landing began at {h:.3} m, auto land height {auto}"
    );
    // the stick is still held down: landing carries on to Ready, motors off
    let ready = run_until(&mut sim, 5.0, |s| s.flight_state == FlightState::Ready);
    assert!(
        ready.is_some(),
        "an auto landing finishes like a normal one"
    );
    assert_eq!(sim.snapshot().counts.landings, 1);
    assert!(sim.snapshot().motor_duty.iter().all(|d| *d == 0.0));
}

#[test]
fn takeoff_and_a_hover_above_the_auto_land_height_stay_up() {
    let mut sim = ideal();
    sim.apply(Command::TakeOff);
    // takeoff climbs through the low band: no landing on the way up
    let flight = run_until(&mut sim, 10.0, |s| {
        assert_ne!(
            s.flight_state,
            FlightState::Landing,
            "landed during takeoff"
        );
        s.flight_state == FlightState::Flight
    });
    assert!(flight.is_some());
    // a slow descent that stops above the band keeps flying
    let auto = profile().firmware.auto_land_height;
    sim.apply(sticks(0.0, 0.0, 0.0, -30.0));
    run_until(&mut sim, 5.0, |s| s.estimate.height < auto + 0.15).expect("descends");
    sim.apply(sticks(0.0, 0.0, 0.0, 0.0));
    let trace = record(&mut sim, 3.0);
    assert!(trace.iter().all(|s| s.flight_state == FlightState::Flight));
    assert!(trace.last().unwrap().estimate.height > auto);
}
