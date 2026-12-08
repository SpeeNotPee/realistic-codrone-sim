//! M1 acceptance checks (SPEC "Milestones" M1 and "Testing and validation"
//! layer 3), against the default profile. every check prints its numbers;
//! run with `cargo test -p sim-core --test m1_acceptance -- --nocapture`.

mod common;

use common::*;
use sim_core::clock::{DT, ticks};
use sim_core::environment::STANDARD_GRAVITY as G;
use sim_core::{
    Command, Environment, FlightState, MovementState, PositionMove, Sim, Snapshot, Vec3, replay,
};

/// a) Ideal hover holds height within +-2 cm and position within +-1 cm for 60 s
#[test]
fn a_ideal_hover_holds_for_60_s() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 3.0);
    let home = Vec3::ZERO;
    let trace = record(&mut sim, 60.0);
    let height_err = trace
        .iter()
        .map(|s| (s.height - p.firmware.takeoff_height).abs())
        .fold(0.0, f64::max);
    let pos_err = trace
        .iter()
        .map(|s| (s.truth.position - home).horizontal().norm())
        .fold(0.0, f64::max);
    let tilt = trace
        .iter()
        .map(|s| {
            let (r, pi, _) = sim_core::frames::euler(s.truth.attitude);
            r.abs().max(pi.abs())
        })
        .fold(0.0, f64::max);
    println!(
        "a) 60 s hover: max height error {height_err:.6} m, max horizontal error {pos_err:.2e} m, max tilt {tilt:.2e} rad"
    );
    assert!(height_err <= 0.02);
    assert!(pos_err <= 0.01);
    assert!(tilt <= p.targets.hover_attitude);
}

/// b) takeoff: Ready -> TakeOff -> Flight on the measured timings, settles near
/// the profile's takeoff height after overshooting like the real one
#[test]
fn b_takeoff_timing_and_height() {
    let p = profile();
    let mut sim = ideal();
    sim.apply(Command::TakeOff);
    let trace = record(&mut sim, 6.0);
    let mut states = vec![FlightState::Ready];
    let mut t_takeoff = None;
    let mut t_flight = None;
    for s in &trace {
        if *states.last().unwrap() != s.flight_state {
            states.push(s.flight_state);
            match s.flight_state {
                FlightState::TakeOff => t_takeoff = Some(s.time),
                FlightState::Flight => t_flight = Some(s.time),
                _ => {}
            }
        }
    }
    let (t_takeoff, t_flight) = (t_takeoff.unwrap(), t_flight.unwrap());
    let peak = trace.iter().map(|s| s.height).fold(0.0, f64::max);
    let settled = mean(trace.iter().filter(|s| s.time > 5.0).map(|s| s.height));
    let at_flight = trace.iter().find(|s| s.time >= t_flight).unwrap().height;
    println!(
        "b) takeoff: TakeOff at {t_takeoff:.3} s, Flight at {t_flight:.3} s ({:.3} s later), peak {peak:.3} m, height at Flight {at_flight:.3} m, settled {settled:.4} m",
        t_flight - t_takeoff
    );
    assert_eq!(
        states,
        [
            FlightState::Ready,
            FlightState::TakeOff,
            FlightState::Flight
        ]
    );
    let f = &p.firmware;
    assert!((t_takeoff - f.takeoff_arm_delay).abs() <= 0.3);
    assert!((t_flight - (f.takeoff_arm_delay + f.takeoff_time)).abs() <= 0.3);
    assert!((settled - f.takeoff_height).abs() <= 0.03);
    let [lo, hi] = p.targets.takeoff_settle_band;
    assert!(
        (lo..=hi).contains(&at_flight),
        "settled by the time it reports Flight"
    );
    assert!(
        (peak - p.targets.takeoff_peak_height).abs() <= 0.05,
        "overshoot to about 0.85 m"
    );
}

fn hover_at(sim: &mut Sim, height: f64) {
    take_off(sim, 1.0);
    let dz = height - sim.snapshot().height;
    sim.apply(Command::PositionMove(PositionMove {
        z: dz,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(sim, 10.0, |s| s.movement_state == MovementState::Hovering).unwrap();
    sim.run_for(3.0);
}

/// c) after Stop the drone falls like 0.5 g t^2 (less a little drag and the
/// motor spin down), and an emergency stop at 1 m hits at about 4.4 m/s
#[test]
fn c_free_fall_after_stop() {
    let p = profile();
    let tau = p.motors.time_constant;
    let mut sim = ideal();
    take_off(&mut sim, 3.0);
    let z0 = sim.snapshot().truth.position.z;
    sim.apply(Command::Stop);
    sim.step();
    assert!(
        sim.snapshot().motor_duty.iter().all(|d| *d == 0.0),
        "motors cut at once"
    );
    let mut worst_fast: f64 = 0.0;
    let mut worst_slow: f64 = 0.0;
    let mut t_fall = 0.0;
    loop {
        sim.step();
        let s = sim.snapshot();
        if s.on_ground {
            break;
        }
        t_fall += DT;
        let fallen = z0 - s.truth.position.z;
        let free = 0.5 * G * t_fall * t_fall;
        // no faster than gravity; no slower than gravity less the spin down tail
        // (about g tau t / 2) and 3% for drag
        let slowest = free - 0.5 * G * tau * t_fall - 0.03 * free;
        worst_fast = worst_fast.max(fallen - free);
        worst_slow = worst_slow.max(slowest - fallen);
    }
    println!(
        "c) stop at {z0:.3} m: fell in {t_fall:.3} s, never faster than 0.5 g t^2 by more than {worst_fast:.2e} m, never slower than the allowance by more than {worst_slow:.2e} m"
    );
    assert!(worst_fast < 1e-3);
    assert!(worst_slow <= 0.0);
    assert_eq!(sim.snapshot().flight_state, FlightState::Stop);
    run_until(&mut sim, 3.0, |s| s.flight_state == FlightState::Ready).expect("Ready once resting");

    // emergency stop with the feet 1 m up
    let mut sim = ideal();
    hover_at(&mut sim, 1.0);
    let h = sim.snapshot().height;
    sim.apply(Command::EmergencyStop);
    run_until(&mut sim, 2.0, |s| s.on_ground).unwrap();
    let impact = sim.last_contact().impact_speed;
    println!(
        "c) emergency stop at {h:.3} m: hit the floor at {impact:.3} m/s (no air: {:.3} m/s)",
        (2.0 * G * h).sqrt()
    );
    assert!((h - 1.0).abs() < 0.01);
    assert!((impact - 4.4).abs() <= 0.15);
}

/// d) landing: back to Ready with the motors off in about the measured time,
/// and it rests on the floor
#[test]
fn d_landing_time_and_rest() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 3.0);
    let t0 = sim.tick();
    sim.apply(Command::Land);
    let trace = record(&mut sim, 6.0);
    let since = |s: &Snapshot| (s.tick - t0) as f64 * DT;
    let t_landing = trace
        .iter()
        .find(|s| s.flight_state == FlightState::Landing)
        .map(since)
        .unwrap();
    let t_touch = trace.iter().find(|s| s.on_ground).map(since).unwrap();
    let ready = trace
        .iter()
        .find(|s| s.flight_state == FlightState::Ready)
        .unwrap();
    let t_ready = since(ready);
    let touch_speed = trace
        .iter()
        .map(|s| -s.truth.velocity.z)
        .fold(0.0, f64::max);
    println!(
        "d) land: Landing after {t_landing:.3} s, touchdown after {t_touch:.3} s (peak descent {touch_speed:.2} m/s), Ready after {t_ready:.3} s"
    );
    assert!(
        t_landing <= 0.05,
        "Landing shows at once so the library sees it"
    );
    assert!((t_touch - p.targets.land_descent_time).abs() <= 0.3);
    assert!((t_ready - p.firmware.land_time).abs() <= 0.3);
    assert!(
        ready.motor_speeds.iter().all(|w| *w < 1.0),
        "motors off: {:?}",
        ready.motor_speeds
    );
    let rest = record(&mut sim, 2.0);
    let first = rest[0].truth.position;
    assert!(
        rest.iter()
            .all(|s| (s.truth.position - first).norm() < 1e-4 && s.on_ground)
    );
    assert!(rest.iter().all(|s| s.flight_state == FlightState::Ready));
    assert!(rest.last().unwrap().truth.velocity.norm() < 1e-4);
}

fn scripted_run(seed: u64) -> Sim {
    let mut sim = Sim::new(&profile(), Environment::standard(), seed);
    let script: Vec<(f64, Command)> = vec![
        (0.2, Command::TakeOff),
        (4.0, sticks(10.0, 40.0, -20.0, 15.0)),
        (6.0, sticks(0.0, 0.0, 0.0, 0.0)),
        (8.0, Command::SetSpeedLevel(3)),
        (
            9.0,
            Command::PositionMove(PositionMove {
                x: -0.5,
                y: 0.4,
                z: 0.1,
                speed: 1.0,
                heading_deg: -45.0,
                rotation_speed_deg: 60.0,
            }),
        ),
        (16.0, sticks(-30.0, 0.0, 0.0, 0.0)),
        (17.0, sticks(0.0, 0.0, 0.0, 0.0)),
        (20.0, Command::Land),
        (26.0, Command::TakeOff),
    ];
    for (t, cmd) in script {
        while sim.tick() < ticks(t) {
            sim.step();
        }
        sim.apply(cmd);
    }
    while sim.tick() < ticks(30.0) {
        sim.step();
    }
    sim
}

/// e) same seed and inputs -> bit identical after 30 s; the input log replays it
#[test]
fn e_deterministic_replay() {
    let a = scripted_run(42);
    let b = scripted_run(42);
    let sa = format!("{:?}", a.snapshot());
    let sb = format!("{:?}", b.snapshot());
    assert_eq!(sa, sb);
    let log = a.input_log();
    assert_eq!(log.seed, 42);
    assert_eq!(log.entries.len(), 9);
    let r = replay(&profile(), Environment::standard(), log, a.tick());
    assert_eq!(format!("{:?}", r.snapshot()), sa);
    assert_eq!(r.input_log(), log);
    let s = a.snapshot();
    println!(
        "e) replay: bit identical after {:.1} s ({} commands), final state {:?} at {:.3} m",
        s.time,
        log.entries.len(),
        s.flight_state,
        s.height
    );
}

/// f) hover endurance from a full battery is 7-8 min in standard air
#[test]
fn f_hover_endurance_in_standard_air() {
    let p = profile();
    let mut sim = Sim::new(&p, Environment::standard(), 1);
    sim.apply(Command::TakeOff);
    let floor = p.firmware.takeoff_height - 0.10;
    let mut airborne = false;
    let t = run_until(&mut sim, 900.0, |s| {
        airborne |= s.flight_state == FlightState::Flight;
        airborne && (s.height < floor || s.battery.charge <= 0.0)
    })
    .expect("battery runs out within 15 min");
    let s = sim.snapshot();
    println!(
        "f) hover endurance: {:.2} min (battery {:.3} V loaded, {:.0}% reported, charge {:.3} at the end)",
        t / 60.0,
        s.battery.voltage,
        s.battery.percent,
        s.battery.charge
    );
    let [lo, hi] = p.targets.flight_time;
    assert!((lo..=hi).contains(&t), "{t} s");
}

/// g) a 1 m position move ends within 2 cm of the target and reports Moving
/// then Hovering
#[test]
fn g_one_metre_position_move() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    let start = sim.snapshot().truth.position;
    let speed = 0.5;
    sim.apply(Command::PositionMove(PositionMove {
        x: 1.0,
        speed,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    sim.step();
    assert_eq!(
        sim.snapshot().movement_state,
        MovementState::Moving,
        "Moving on the next tick"
    );
    let t_done = run_until(&mut sim, 10.0, |s| {
        s.movement_state == MovementState::Hovering
    })
    .unwrap();
    sim.run_for(1.0);
    let end = sim.snapshot();
    let err = (end.truth.position - (start + Vec3::new(1.0, 0.0, 0.0))).norm();
    println!(
        "g) 1 m move at {speed} m/s: Moving for {t_done:.3} s, then Hovering; final error {err:.4} m"
    );
    assert!(err <= 0.02);
    // the library sleeps distance/speed + 1 s after it sees Moving, then carries on
    assert!(t_done < 1.0 / speed + 1.0);
}

/// h) centring the sticks at about 0.35 m/s coasts about 0.3-0.6 s and 10-30 cm
#[test]
fn h_coast_after_centring_the_sticks() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    let level = p.firmware.speed_levels[p.firmware.default_speed_level as usize - 1];
    let stick = p.targets.coast_speed / (level * p.firmware.top_speed) * 100.0;
    sim.apply(sticks(0.0, stick, 0.0, 0.0));
    sim.run_for(3.0);
    let at_centre = sim.snapshot();
    let v0 = horizontal_speed(&at_centre);
    sim.apply(sticks(0.0, 0.0, 0.0, 0.0));
    let t_coast = run_until(&mut sim, 3.0, |s| horizontal_speed(s) < 0.1 * v0).unwrap();
    sim.run_for(3.0);
    let d = sim.snapshot().truth.position.x - at_centre.truth.position.x;
    println!(
        "h) coast: stick {stick:.1} gave {v0:.3} m/s; after centring it took {t_coast:.3} s to slow below 10% and travelled {d:.3} m"
    );
    assert!((v0 - p.targets.coast_speed).abs() < 0.02);
    let [lo, hi] = p.targets.coast_time;
    assert!((lo..=hi).contains(&t_coast));
    assert!((0.10..=0.30).contains(&d));
}
