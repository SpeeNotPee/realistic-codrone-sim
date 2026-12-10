//! physics sanity, layer 3 of the spec's "Testing and validation", in both
//! realism modes where the spec asks for it. run with
//! `cargo test -p sim-core --test sanity -- --nocapture` to see the numbers.
//!
//! - Ideal hover holds +-1 cm and +-2 cm for 60 s (also m1_acceptance a).
//!   the Realistic drift statistics are the sensors' (tests/sensors.rs)
//! - top speed at S3 about 2.5 m/s, S1 and S2 scaled (also flight.rs)
//! - hover endurance from full about 7-8 min in standard conditions (also
//!   m1_acceptance f), in virtual time
//! - 1600 m: hover throttle rises and max climb falls consistently with
//!   thrust ~ density, and the firmware compensates (also flight.rs)
//! - humidity 0 -> 100 % at 25 C changes density by about 1.2 % (also
//!   environment.rs)
//! - hover throttle lower just above the floor, by the modelled ground effect
//!   (also flight.rs)
//! - an emergency stop at 1 m hits the floor at about 4.4 m/s (also
//!   m1_acceptance c)
//! - range and colour sensor sanity live with the sensors (tests/sensors.rs)
//!
//! Realistic here means the standard environment with every M4 group off, so
//! the checks measure the airframe, not the drafts or the drone's condition
//! (tests/env_physics.rs does those). truth, not the estimate, is measured.

mod common;

use common::*;
use sim_core::aero::ground_effect_factor;
use sim_core::environment::{STANDARD_GRAVITY as G, standard_air_density};
use sim_core::{
    Command, Environment, FlightState, MovementState, PositionMove, Realism, Sim, Snapshot,
};

const MODES: [Realism; 2] = [Realism::Ideal, Realism::Realistic];

fn env(mode: Realism) -> Environment {
    Environment {
        realism: mode,
        ..Environment::standard()
    }
}

fn sim(e: Environment) -> Sim {
    Sim::new(&profile(), e, 1)
}

/// hover at `height` (feet above the floor) after a position move there
fn hover_at(sim: &mut Sim, height: f64) {
    take_off(sim, 1.0);
    let dz = height - sim.snapshot().estimate.height;
    sim.apply(Command::PositionMove(PositionMove {
        z: dz,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(sim, 10.0, |s| s.movement_state == MovementState::Hovering).unwrap();
    sim.run_for(3.0);
}

fn mean_duty(trace: &[Snapshot]) -> f64 {
    mean(trace.iter().map(|s| s.motor_duty.iter().sum::<f64>() / 4.0))
}

/// mean total thrust as the mean summed squared rotor speed (thrust ~ w^2;
/// the attitude control's differential part cancels in the sum)
fn mean_thrust(trace: &[Snapshot]) -> f64 {
    mean(
        trace
            .iter()
            .map(|s| s.motor_speeds.iter().map(|w| w * w).sum::<f64>()),
    )
}

#[test]
fn ideal_hover_holds_position_and_height_for_60_s() {
    let p = profile();
    let mut sim = sim(env(Realism::Ideal));
    take_off(&mut sim, 3.0);
    let home = sim.snapshot().truth.position;
    let trace = record(&mut sim, 60.0);
    let height_err = trace
        .iter()
        .map(|s| (s.height - p.firmware.takeoff_height).abs())
        .fold(0.0, f64::max);
    let pos_err = trace
        .iter()
        .map(|s| (s.truth.position - home).horizontal().norm())
        .fold(0.0, f64::max);
    println!("ideal hover 60 s: height error {height_err:.2e} m, position error {pos_err:.2e} m");
    assert!(height_err <= 0.02 && pos_err <= 0.01);
}

fn top_speed(mode: Realism, level: u8) -> f64 {
    let mut sim = sim(env(mode));
    take_off(&mut sim, 1.0);
    sim.apply(Command::SetSpeedLevel(level));
    sim.apply(sticks(0.0, 100.0, 0.0, 0.0));
    sim.run_for(6.0);
    mean(record(&mut sim, 1.0).iter().map(horizontal_speed))
}

#[test]
fn top_speed_at_s3_is_about_2_5_m_s_and_s1_s2_scale_in_both_modes() {
    let p = profile();
    for mode in MODES {
        for level in 1..=3u8 {
            let want = p.firmware.speed_levels[level as usize - 1] * p.firmware.top_speed;
            let got = top_speed(mode, level);
            println!("{mode:?} S{level}: {got:.3} m/s (want {want:.3})");
            // Realistic flies on the sensors' velocity estimate: a looser band
            let tolerance = if mode == Realism::Ideal { 0.05 } else { 0.10 };
            assert!(
                (got / want - 1.0).abs() < tolerance,
                "{mode:?} S{level}: {got} vs {want}"
            );
        }
    }
}

/// minutes of hover from a full battery, until it can't hold height
fn endurance(e: Environment) -> (f64, Snapshot) {
    let p = profile();
    let mut sim = Sim::new(&p, e, 1);
    sim.apply(Command::TakeOff);
    let floor = p.firmware.takeoff_height - 0.10;
    let mut airborne = false;
    let t = run_until(&mut sim, 1200.0, |s| {
        airborne |= s.flight_state == FlightState::Flight;
        airborne && (s.height < floor || s.battery.charge <= 0.0)
    })
    .expect("the battery runs out within 20 min");
    (t / 60.0, sim.snapshot())
}

#[test]
fn hover_endurance_from_full_is_7_to_8_minutes_in_standard_conditions() {
    let p = profile();
    let [lo, hi] = p.targets.flight_time.map(|s| s / 60.0);
    let (real, s) = endurance(env(Realism::Realistic));
    println!(
        "Realistic hover endurance {real:.2} min (ends at {:.3} V, {:.0} %, charge {:.3})",
        s.battery.voltage, s.battery.percent, s.battery.charge
    );
    assert!((lo..=hi).contains(&real), "{real} min");
    // Ideal has no sag, so it hovers until the charge is gone: never shorter
    let (ideal, s) = endurance(env(Realism::Ideal));
    println!(
        "Ideal hover endurance {ideal:.2} min (charge {:.3})",
        s.battery.charge
    );
    assert!(ideal >= real && ideal < hi * 1.25);
}

/// hover motor speed and duty after takeoff, and the density used
fn hover_numbers(e: Environment) -> (f64, f64, f64, f64) {
    let mut sim = Sim::new(&profile(), e, 1);
    take_off(&mut sim, 4.0);
    let trace = record(&mut sim, 1.0);
    let volts = mean(trace.iter().map(|s| s.battery.voltage));
    (
        mean_motor_speed(&trace),
        mean_duty(&trace),
        volts,
        trace[0].air_density,
    )
}

/// specific force (thrust per kg plus drag) at full duty just after lifting
/// off the floor on direct motor packets, the mean motor speed^2 then, and
/// the density
fn full_duty_climb(e: Environment) -> (f64, f64, f64) {
    let mut sim = Sim::new(&profile(), e, 1);
    sim.apply(Command::SetMotors([1000; 4]));
    run_until(&mut sim, 2.0, |s| s.height > 0.10).expect("full duty lifts off");
    let s = sim.snapshot();
    let w2 = mean(s.motor_speeds.iter().map(|w| w * w));
    (s.specific_force.z, w2, s.air_density)
}

#[test]
fn at_1600_m_hover_throttle_rises_and_max_climb_falls_like_thrust_with_density() {
    let p = profile();
    let sea = Environment::isa(0.0);
    let high = Environment::isa(1600.0);
    // Realistic: thinner air
    let (w0, d0, v0, rho0) = hover_numbers(sea);
    let (w1, d1, v1, rho1) = hover_numbers(high);
    let thinner = 1.0 - rho1 / rho0;
    println!(
        "1600 m: {:.1} % thinner; hover {w0:.0} -> {w1:.0} rad/s, duty {d0:.3} -> {d1:.3}",
        thinner * 100.0
    );
    assert!((0.13..=0.17).contains(&thinner), "{thinner}");
    // same thrust (the weight) from thinner air: w^2 ~ 1/rho
    assert!(((w1 / w0) / (rho0 / rho1).sqrt() - 1.0).abs() < 0.01);
    // duty = w / (speed_per_volt V): rises with w, and a little more with the sag
    assert!(d1 > d0);
    let expect = (w1 / w0) * (v0 / v1);
    assert!(
        ((d1 / d0) / expect - 1.0).abs() < 0.01,
        "{} vs {expect}",
        d1 / d0
    );

    let (f0, sq0, _) = full_duty_climb(sea);
    let (f1, sq1, _) = full_duty_climb(high);
    let (a0, a1) = (f0 - G, f1 - G);
    // thrust ~ rho w^2 at the speeds the motors actually reached
    let predicted = f0 * (rho1 / rho0) * (sq1 / sq0);
    println!(
        "full duty: {:.2} -> {:.2} m/s2 of climb acceleration (predicted {:.2}), thrust/weight {:.2} -> {:.2}",
        a0,
        a1,
        predicted - G,
        f0 / G,
        f1 / G
    );
    assert!((f1 / predicted - 1.0).abs() < 0.01);
    assert!(a1 < a0 * 0.85, "max climb falls more than the density does");

    // the firmware compensates: full throttle still climbs at the capped rate
    // (it holds its estimated climb rate; Realistic's estimate is noisy).
    // measured below the range sensor's 1.5 m limit
    let climb = |e: Environment| {
        let mut sim = Sim::new(&p, e, 1);
        take_off(&mut sim, 2.0);
        sim.apply(sticks(0.0, 0.0, 0.0, 100.0));
        sim.run_for(0.6);
        let trace = record(&mut sim, 0.3);
        (
            mean(trace.iter().map(|s| s.estimate.velocity.z)),
            mean(trace.iter().map(|s| s.truth.velocity.z)),
        )
    };
    let cap = p.firmware.top_climb_speed
        * p.firmware.speed_levels[p.firmware.default_speed_level as usize - 1];
    let ((e0, c0), (e1, c1)) = (climb(sea), climb(high));
    println!(
        "full throttle climb (estimate / truth): {e0:.3} / {c0:.3} m/s at sea level, {e1:.3} / {c1:.3} m/s at 1600 m (cap {cap})"
    );
    // same climb in thin air: the height loop's integral soaks up the density
    assert!((e1 - e0).abs() < 0.1 * cap, "{e0} vs {e1}");
    assert!((e0 / cap - 1.0).abs() < 0.15 && (e1 / cap - 1.0).abs() < 0.15);
    assert!(c0 > 0.85 * cap && c1 > 0.85 * cap);

    // Ideal: standard air whatever the elevation
    let ideal = |e: Environment| Environment {
        realism: Realism::Ideal,
        ..e
    };
    assert_eq!(hover_numbers(ideal(sea)), hover_numbers(ideal(high)));
    assert_eq!(full_duty_climb(ideal(sea)), full_duty_climb(ideal(high)));
    assert_eq!(hover_numbers(ideal(high)).3, standard_air_density());
}

#[test]
fn humidity_0_to_100_percent_at_25_c_is_about_1_2_percent_of_density() {
    let at = |mode: Realism, rh: f64| Environment {
        realism: mode,
        air_temperature_c: 25.0,
        relative_humidity: rh,
        ..Environment::standard()
    };
    let (w_dry, _, _, dry) = hover_numbers(at(Realism::Realistic, 0.0));
    let (w_wet, _, _, wet) = hover_numbers(at(Realism::Realistic, 1.0));
    let change = (dry - wet) / dry;
    println!(
        "humidity 0 -> 100 % at 25 C: density {:.2} % lower, hover speed {:+.2} %",
        change * 100.0,
        (w_wet / w_dry - 1.0) * 100.0
    );
    assert!((0.010..=0.015).contains(&change), "{change}");
    // and it does no more than that: hover speed goes up by sqrt of it
    assert!(((w_wet / w_dry) - (dry / wet).sqrt()).abs() < 0.002);
    let i_dry = hover_numbers(at(Realism::Ideal, 0.0));
    let i_wet = hover_numbers(at(Realism::Ideal, 1.0));
    assert_eq!(i_dry, i_wet, "Ideal ignores the humidity");
}

#[test]
fn hover_throttle_is_lower_just_above_the_floor_by_the_ground_effect() {
    let p = profile();
    let r = p.motors.prop_diameter / 2.0;
    // Realistic flies on noisy sensors: hover a bit higher and average longer
    for (mode, low_height, window) in [
        (Realism::Ideal, 0.04, 1.0),
        (Realism::Realistic, 0.05, 10.0),
    ] {
        let mut sim = sim(env(mode));
        take_off(&mut sim, 3.0);
        let high_trace = record(&mut sim, window);
        let high = mean_motor_speed(&high_trace);
        let high_thrust = mean_thrust(&high_trace);
        let h_high = mean(high_trace.iter().map(|s| s.height));
        hover_at(&mut sim, low_height);
        let trace = record(&mut sim, window);
        let low = mean_motor_speed(&trace);
        let low_thrust = mean_thrust(&trace);
        let h = mean(trace.iter().map(|s| s.height));
        // same thrust from more lift per rotor: w^2 ~ 1 / ground effect
        let ge = |feet: f64| ground_effect_factor(&p.aero, r, feet + p.motors.rotor_height);
        let expect = ge(h_high) / ge(h);
        println!(
            "{mode:?}: {low:.1} rad/s at {h:.3} m vs {high:.1} at {h_high:.3} m, w^2 ratio {:.5} (ground effect model {expect:.5})",
            low_thrust / high_thrust
        );
        assert!((h - low_height).abs() < 0.015, "hovering at {h}");
        assert!(low < high);
        let tolerance = if mode == Realism::Ideal { 0.001 } else { 0.002 };
        assert!((low_thrust / high_thrust - expect).abs() < tolerance);
        assert_eq!(
            sim.snapshot().flight_state,
            FlightState::Flight,
            "no auto land on a position move"
        );
    }
}

#[test]
fn an_emergency_stop_at_1_m_hits_the_floor_at_about_4_4_m_s() {
    for mode in MODES {
        let mut sim = sim(env(mode));
        hover_at(&mut sim, 1.0);
        let h = sim.snapshot().height;
        sim.apply(Command::EmergencyStop);
        run_until(&mut sim, 2.0, |s| s.on_ground).unwrap();
        let impact = sim.last_contact().impact_speed;
        println!(
            "{mode:?}: emergency stop at {h:.3} m hit at {impact:.3} m/s (no air {:.3})",
            (2.0 * G * h).sqrt()
        );
        assert!((h - 1.0).abs() < 0.03, "{h}");
        assert!((impact - 4.4).abs() <= 0.15, "{impact}");
        run_until(&mut sim, 3.0, |s| s.flight_state == FlightState::Ready)
            .expect("Ready once resting");
        assert!(
            sim.snapshot().truth.position.z > 0.0 && sim.snapshot().truth.velocity.norm() < 0.05
        );
    }
}
