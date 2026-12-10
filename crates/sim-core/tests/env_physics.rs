//! what the M4 physical factors do to a flying drone, in Realistic mode:
//! drafts (steady wind, vents, gusts, turbulence), the drone's condition
//! (payload, worn props, centre of mass, trim offset) and battery health.
//!
//! the firmware only sees its estimate, so these runs compare truth against
//! a calm run with the same seed: whatever the sensors' own drift does is the
//! same in both and cancels. `cargo test -p sim-core --test env_physics --
//! --nocapture` prints the numbers.

mod common;

use common::*;
use sim_core::aero::{body_drag, rotor_drag};
use sim_core::clock::DT;
use sim_core::drafts;
use sim_core::environment::{
    BatteryHealth, Drafts, DroneCondition, MAX_VENTS, STANDARD_GRAVITY as G, Vent, VentKind,
};
use sim_core::{
    Command, ControlMode, Environment, FlightState, PositionMove, Sim, Snapshot, Trim, Vec3, replay,
};

fn realistic() -> Environment {
    Environment::standard()
}

fn windy(wind: Vec3, gusts: f64, turbulence: f64) -> Environment {
    Environment {
        drafts: Drafts {
            enabled: true,
            wind,
            gust_strength: gusts,
            turbulence,
            vents: [None; MAX_VENTS],
        },
        ..realistic()
    }
}

fn worn(c: DroneCondition) -> Environment {
    Environment {
        condition: DroneCondition { enabled: true, ..c },
        ..realistic()
    }
}

/// airborne and settled in Position mode
fn hovering(e: Environment) -> Sim {
    let mut sim = Sim::new(&profile(), e, 3);
    take_off(&mut sim, 4.0);
    sim
}

/// roll and pitch of the true attitude, rad
fn tilt(s: &Snapshot) -> (f64, f64) {
    let (r, p, _) = sim_core::frames::euler(s.truth.attitude);
    (r, p)
}

fn power(s: &Snapshot) -> f64 {
    s.battery.voltage * s.battery.current
}

/// the steady lean (rad, nose into the wind) and thrust / weight that hold a
/// drone still in `airspeed` m/s of level wind: thrust along the body z axis
/// plus the body and rotor drag (aero.rs) on the tilted body balance the
/// weight. the rotor drag lies in the rotor plane, so leaning into the wind
/// tips part of it upward and the thrust needed drops a little
fn lean_against(airspeed: f64) -> (f64, f64) {
    let p = profile();
    let w = p.airframe.mass * G;
    let (mut lean, mut thrust) = (0.0f64, w);
    for _ in 0..50 {
        // body frame of a drone pitched nose up by `lean`, air coming from +x
        let (s, c) = lean.sin_cos();
        let air = Vec3::new(-airspeed * c, 0.0, airspeed * s);
        let drag = body_drag(&p.aero, 1.225, air) + rotor_drag(&p.aero, thrust, air);
        // back to world (x, z): x_b = (c, s), z_b = (-s, c)
        let fx = drag.x * c - drag.z * s;
        let fz = drag.x * s + drag.z * c;
        // thrust (-s, c) * T balances: T c + fz = w, -T s + fx = 0
        thrust = (w - fz) / c;
        lean = (fx / thrust).asin();
    }
    (lean, thrust / w)
}

/// switch to Attitude mode with centred sticks and fly `seconds`; the mean
/// true velocity over the last half second
fn drift_in_attitude_mode(sim: &mut Sim, seconds: f64) -> Vec3 {
    sim.apply(Command::SetControlMode(ControlMode::Attitude));
    sim.run_for(seconds - 0.5);
    let trace = record(sim, 0.5);
    let n = trace.len() as f64;
    trace.iter().fold(Vec3::ZERO, |a, s| a + s.truth.velocity) / n
}

/// mean true horizontal velocity over a trace
fn mean_velocity(trace: &[Snapshot]) -> Vec3 {
    let n = trace.len() as f64;
    trace
        .iter()
        .fold(Vec3::ZERO, |a, s| a + s.truth.velocity.horizontal())
        / n
}

/// mean total thrust over a trace, as the mean of the summed squared rotor
/// speeds (thrust ~ w^2; the differential part cancels in the sum)
fn mean_thrust(trace: &[Snapshot]) -> f64 {
    mean(
        trace
            .iter()
            .map(|s| s.motor_speeds.iter().map(|w| w * w).sum::<f64>()),
    )
}

#[test]
fn a_steady_wind_makes_it_lean_into_the_wind_hold_its_spot_and_spend_more_power() {
    let wind = Vec3::new(2.0, 0.0, 0.0);
    let mut calm = hovering(realistic());
    let mut blown = hovering(windy(wind, 0.0, 0.0));
    calm.run_for(4.0);
    blown.run_for(4.0);
    // long windows: the sensors' noise moves the motors far more than this does
    let c = record(&mut calm, 20.0);
    let b = record(&mut blown, 20.0);
    let pitch = mean(b.iter().map(|s| tilt(s).1));
    let (want, thrust_model) = lean_against(wind.x);
    let thrust_ratio = mean_thrust(&b) / mean_thrust(&c);
    let power_ratio = mean(b.iter().map(power)) / mean(c.iter().map(power));
    let v_end = mean_velocity(&b[b.len() - 2000..]).norm();
    println!(
        "2 m/s wind: leans {:.2} deg (model {:.2}), thrust {:+.2} % (model {:+.2} %), power {:+.2} %, drifting {v_end:.3} m/s",
        pitch.to_degrees(),
        -want.to_degrees(),
        (thrust_ratio - 1.0) * 100.0,
        (thrust_model - 1.0) * 100.0,
        (power_ratio - 1.0) * 100.0,
    );
    // the wind blows +x, so it pitches nose up (negative) into it
    assert!(pitch < 0.0);
    assert!((-pitch / want - 1.0).abs() < 0.15, "{pitch} vs {want}");
    // the force balance sets the thrust (a touch less: the rotor drag lifts),
    // and the power follows it (P ~ T^1.5); no drama either way
    assert!(
        (thrust_ratio - thrust_model).abs() < 0.002,
        "{thrust_ratio}"
    );
    assert!(
        (power_ratio - thrust_ratio.powf(1.5)).abs() < 0.005,
        "{power_ratio}"
    );
    // position hold: it isn't blown away (the air alone would take it to 2 m/s)
    assert!(v_end < 0.25, "{v_end}");
    assert_eq!(b.last().unwrap().wind, wind);
}

#[test]
fn attitude_mode_drifts_away_with_the_air() {
    let wind = Vec3::new(0.0, 0.8, 0.0);
    let mut calm = hovering(realistic());
    let mut blown = hovering(windy(wind, 0.0, 0.0));
    let v_calm = drift_in_attitude_mode(&mut calm, 8.0);
    let v_blown = drift_in_attitude_mode(&mut blown, 8.0);
    let dv = v_blown - v_calm;
    println!("attitude mode in 0.8 m/s wind: drifting at {dv:?} m/s more than calm");
    // rotor drag pulls it toward the air speed with a time constant of about
    // 1 / (rotor_drag_coeff g) = 2.5 s (0.76 m/s after 8 s). the attitude
    // estimate's own error adds a few tenths either way in Realistic mode
    assert!((0.45..=1.2).contains(&dv.y), "{dv:?}");
    assert!(dv.x.abs() < 0.4);
}

#[test]
fn a_vent_blows_it_only_inside_its_jet() {
    let p = profile();
    let fan = Vent {
        kind: VentKind::Fan,
        position: Vec3::new(-2.0, 0.0, 0.8),
        direction: Vec3::X,
        speed: 2.0,
        radius: 0.1,
        reach: 6.0,
    };
    let mut e = windy(Vec3::ZERO, 0.0, 0.0);
    e.drafts.vents[0] = Some(fan);
    let mut sim = hovering(e);
    let trace = record(&mut sim, 3.0);
    let n = trace.len() as f64;
    let seen = trace.iter().fold(Vec3::ZERO, |a, s| a + s.wind) / n;
    let at = trace.last().unwrap().truth.position;
    let model = drafts::jet_velocity(&fan, &p.air, at);
    let pitch = mean(trace.iter().map(|s| tilt(s).1));
    println!(
        "fan 2 m from the drone: {:.3} m/s at the drone (jet model {:.3}), leaning {:.2} deg",
        seen.x,
        model.x,
        pitch.to_degrees()
    );
    assert!(model.x > 1.0, "the drone sits in the jet");
    assert!(
        (seen.x / model.x - 1.0).abs() < 0.2,
        "{seen:?} vs {model:?}"
    );
    assert!(pitch < -0.01, "leans into the jet");
    // aimed away: nothing reaches the drone, and no turbulence either
    e.drafts.vents[0] = Some(Vent {
        direction: -Vec3::X,
        ..fan
    });
    let mut sim = hovering(e);
    assert!(record(&mut sim, 1.0).iter().all(|s| s.wind == Vec3::ZERO));
}

#[test]
fn gusts_push_it_off_its_spot_and_position_hold_brings_it_back() {
    let mut calm = hovering(realistic());
    let mut gusty = hovering(windy(Vec3::ZERO, 1.5, 0.0));
    let mut worst: f64 = 0.0;
    let mut peak_air: f64 = 0.0;
    for _ in 0..(40.0 / DT) as usize {
        calm.step();
        gusty.step();
        let (a, b) = (calm.snapshot(), gusty.snapshot());
        worst = worst.max((b.truth.position - a.truth.position).horizontal().norm());
        peak_air = peak_air.max(b.wind.norm());
    }
    println!(
        "1.5 m/s gusts over 40 s: air peaked at {peak_air:.2} m/s, pushed it {worst:.3} m off"
    );
    assert!(peak_air > 1.0 && peak_air <= 1.5 + 1e-9);
    assert!((0.01..0.5).contains(&worst), "{worst}");
}

#[test]
fn turbulence_makes_it_wobble_and_work_harder() {
    let spread = |e: Environment| {
        let mut sim = hovering(e);
        let trace = record(&mut sim, 20.0);
        let m = mean(trace.iter().map(|s| tilt(s).1));
        let wobble = mean(trace.iter().map(|s| (tilt(s).1 - m).powi(2))).sqrt();
        (wobble, mean(trace.iter().map(power)))
    };
    let (calm, p_calm) = spread(realistic());
    let (rough, p_rough) = spread(windy(Vec3::ZERO, 0.0, 0.5));
    println!(
        "pitch wobble: {:.3} deg calm, {:.3} deg in 0.5 m/s rms turbulence; power {:+.2} %",
        calm.to_degrees(),
        rough.to_degrees(),
        (p_rough / p_calm - 1.0) * 100.0
    );
    assert!(rough > calm + 0.002 && rough < 0.2);
    // P ~ T^1.5 is convex, so a thrust that keeps changing costs more on average
    assert!(p_rough > p_calm, "{p_rough} vs {p_calm}");
}

#[test]
fn a_payload_needs_more_thrust_and_power_and_is_capped_at_5_g() {
    let p = profile();
    let mut light = hovering(realistic());
    let mut loaded = hovering(worn(DroneCondition {
        payload_kg: 0.005,
        ..DroneCondition::default()
    }));
    loaded.run_for(2.0);
    light.run_for(2.0);
    let a = record(&mut light, 10.0);
    let b = record(&mut loaded, 10.0);
    let heavier = (p.airframe.mass + 0.005) / p.airframe.mass;
    let thrust = mean_thrust(&b) / mean_thrust(&a);
    let power = mean(b.iter().map(power)) / mean(a.iter().map(power));
    let h = mean(b.iter().map(|s| s.height)) - mean(a.iter().map(|s| s.height));
    println!(
        "5 g payload: thrust {:+.2} % (model {:+.2} %), power {:+.1} % (model {:+.1} %), height {:+.3} m",
        (thrust - 1.0) * 100.0,
        (heavier - 1.0) * 100.0,
        (power - 1.0) * 100.0,
        (heavier.powf(1.5) - 1.0) * 100.0,
        h
    );
    assert!((thrust - heavier).abs() < 0.005);
    assert!(power > heavier.powf(1.5) - 0.03);
    assert!(h.abs() < 0.02, "the height hold soaks it up");
    // more than the published 5 g flies as 5 g
    let fly = |kg: f64| {
        let mut sim = hovering(worn(DroneCondition {
            payload_kg: kg,
            ..DroneCondition::default()
        }));
        sim.run_for(1.0);
        format!("{:?}", sim.snapshot())
    };
    assert_eq!(fly(0.02), fly(0.005));
}

/// steady attitude error the firmware's P loops leave against a torque, rad
fn steady_error(torque: f64, inertia: f64) -> f64 {
    let f = profile().firmware;
    torque / (inertia * f.rate_gain * f.attitude_gain)
}

#[test]
fn a_weak_motor_leans_it_toward_that_motor_in_attitude_mode() {
    let weak = worn(DroneCondition {
        motor_thrust_factor: [0.85, 1.0, 1.0, 1.0],
        ..DroneCondition::default()
    });
    // Position mode holds it: no lasting drift beyond the sensors' own
    let mut calm = hovering(realistic());
    let mut w = hovering(weak);
    calm.run_for(5.0);
    w.run_for(5.0);
    let v = mean_velocity(&record(&mut w, 2.0)).norm();
    let (roll, pitch) = tilt(&w.snapshot());
    println!(
        "weak front right motor: position mode drifting {v:.3} m/s, level ({:.2}, {:.2}) deg",
        roll.to_degrees(),
        pitch.to_degrees()
    );
    assert!(v < 0.2, "position hold: {v}");
    calm.run_for(2.0);
    // Attitude mode: tilts toward the weak front right motor and slides there
    let dv = drift_in_attitude_mode(&mut w, 2.0) - drift_in_attitude_mode(&mut calm, 2.0);
    println!("attitude mode: drifting {dv:?} m/s more than a healthy drone");
    assert!(dv.x > 0.1 && dv.y < -0.1, "forward right: {dv:?}");
    assert_eq!(w.snapshot().flight_state, FlightState::Flight);
}

#[test]
fn a_nose_heavy_drone_drifts_forward_until_trimmed_by_the_predicted_steps() {
    let p = profile();
    let c = 0.002;
    let heavy = worn(DroneCondition {
        com_offset: Vec3::new(c, 0.0, 0.0),
        ..DroneCondition::default()
    });
    let lean = steady_error(c * p.airframe.mass * G, p.airframe.inertia.y);
    let steps = (lean / p.firmware.trim_angle_per_step).round() as i16;
    let drift = |trim: i16| {
        let mut sim = hovering(heavy);
        sim.apply(Command::SetTrim(Trim {
            pitch: trim,
            ..Trim::default()
        }));
        sim.run_for(1.0);
        let mut calm = hovering(realistic());
        calm.run_for(1.0);
        drift_in_attitude_mode(&mut sim, 3.0) - drift_in_attitude_mode(&mut calm, 3.0)
    };
    let untrimmed = drift(0);
    let trimmed = drift(-steps);
    println!(
        "2 mm nose heavy: steady lean {:.2} deg = {steps} trim steps; attitude mode drift {:.3} m/s, trimmed {:.3} m/s",
        lean.to_degrees(),
        untrimmed.x,
        trimmed.x
    );
    assert!(untrimmed.x > 0.2, "{untrimmed:?}");
    assert!(trimmed.x.abs() < 0.2 * untrimmed.x, "{trimmed:?}");
}

#[test]
fn a_trim_offset_drifts_until_trimmed_by_the_same_angle() {
    let p = profile();
    let bent = worn(DroneCondition {
        trim_offset_deg: [0.0, 1.0],
        ..DroneCondition::default()
    });
    let steps = (1f64.to_radians() / p.firmware.trim_angle_per_step).round() as i16;
    let drift = |trim: i16| {
        let mut sim = hovering(bent);
        sim.apply(Command::SetTrim(Trim {
            pitch: trim,
            ..Trim::default()
        }));
        sim.run_for(1.0);
        let mut calm = hovering(realistic());
        calm.run_for(1.0);
        drift_in_attitude_mode(&mut sim, 3.0) - drift_in_attitude_mode(&mut calm, 3.0)
    };
    let (untrimmed, trimmed) = (drift(0), drift(-steps));
    println!(
        "1 deg trim offset: drift {:.3} m/s, trimmed with {steps} steps {:.3} m/s",
        untrimmed.x, trimmed.x
    );
    assert!(untrimmed.x > 0.1);
    assert!(trimmed.x.abs() < 0.2 * untrimmed.x);
}

#[test]
fn a_dead_motor_brings_it_down_without_breaking_anything() {
    let mut sim = hovering(realistic());
    let mut e = realistic();
    e.condition = DroneCondition {
        enabled: true,
        motor_thrust_factor: [0.0, 1.0, 1.0, 1.0],
        ..DroneCondition::default()
    };
    sim.set_environment(e);
    let mut lowest: f64 = f64::MAX;
    for _ in 0..(6.0 / DT) as usize {
        sim.step();
        let s = sim.snapshot();
        let b = s.truth;
        let numbers = [
            b.position.norm(),
            b.velocity.norm(),
            b.body_rates.norm(),
            b.attitude.norm(),
            s.estimate.position.norm(),
            s.battery.voltage,
            s.motor_speeds.iter().sum::<f64>(),
        ];
        assert!(numbers.iter().all(|x| x.is_finite()), "{s:?}");
        lowest = lowest.min(s.height);
    }
    println!("motor out at 0.75 m: lowest point {lowest:.3} m");
    assert!(lowest < 0.1, "it can't stay up on three motors");
}

/// minutes of hover until it can't hold height, from a full battery
fn endurance(e: Environment) -> f64 {
    let p = profile();
    let mut sim = Sim::new(&p, e, 1);
    sim.apply(Command::TakeOff);
    let floor = p.firmware.takeoff_height - 0.10;
    let mut airborne = false;
    run_until(&mut sim, 1200.0, |s| {
        airborne |= s.flight_state == FlightState::Flight;
        airborne && (s.height < floor || s.battery.charge <= 0.0)
    })
    .expect("ends within 20 min")
        / 60.0
}

fn aged(capacity: f64, resistance: f64) -> Environment {
    Environment {
        battery_health: BatteryHealth {
            enabled: true,
            capacity_factor: capacity,
            resistance_factor: resistance,
        },
        ..realistic()
    }
}

#[test]
fn an_aged_battery_ends_the_hover_sooner() {
    let new = endurance(realistic());
    let small = endurance(aged(0.8, 1.0));
    let worn = endurance(aged(0.8, 2.0));
    println!(
        "hover endurance: new {new:.2} min, 80 % capacity {small:.2}, and 2x resistance {worn:.2}"
    );
    assert!((small / new - 0.8).abs() < 0.03, "{}", small / new);
    assert!(worn < small, "more sag ends it earlier");
}

#[test]
fn an_aged_battery_has_less_full_throttle_thrust_late_in_a_flight() {
    let thrust_at = |e: Environment, charge: f64| {
        let mut sim = Sim::new(&profile(), e, 1);
        sim.set_battery_charge(charge);
        sim.apply(Command::SetMotors([1000; 4]));
        run_until(&mut sim, 2.0, |s| s.height > 0.10).expect("lifts off");
        sim.snapshot().specific_force.z / G
    };
    let new_full = thrust_at(realistic(), 1.0);
    let new_late = thrust_at(realistic(), 0.3);
    let old_late = thrust_at(aged(1.0, 2.5), 0.3);
    println!(
        "full throttle thrust/weight: new battery {new_full:.2} full, {new_late:.2} at 30 %, aged (2.5x resistance) {old_late:.2} at 30 %"
    );
    assert!(new_late < new_full);
    assert!(old_late < new_late - 0.05);
}

#[test]
fn a_new_environment_mid_flight_brings_the_wind_at_once() {
    let mut sim = hovering(realistic());
    let e = windy(Vec3::new(0.0, -1.0, 0.0), 0.0, 0.0);
    sim.set_environment(e);
    sim.step();
    let s = sim.snapshot();
    assert_eq!(s.wind, Vec3::new(0.0, -1.0, 0.0));
    assert_eq!(s.flight_state, FlightState::Flight);
    sim.run_for(3.0);
    // a -y wind pushes right: it rolls left (negative) into it
    assert!(tilt(&sim.snapshot()).0 < 0.0);
}

#[test]
fn a_run_with_every_physical_factor_on_replays_bit_for_bit() {
    let mut vents = [None; MAX_VENTS];
    vents[0] = Some(Vent {
        kind: VentKind::Fan,
        position: Vec3::new(-2.0, 0.5, 0.8),
        direction: Vec3::X,
        speed: 2.5,
        radius: 0.15,
        reach: 6.0,
    });
    let env = Environment {
        drafts: Drafts {
            enabled: true,
            wind: Vec3::new(0.8, -0.3, 0.0),
            gust_strength: 1.2,
            turbulence: 0.4,
            vents,
        },
        battery_health: BatteryHealth {
            enabled: true,
            capacity_factor: 0.7,
            resistance_factor: 1.8,
        },
        condition: DroneCondition {
            enabled: true,
            motor_thrust_factor: [0.9, 1.0, 0.95, 1.0],
            payload_kg: 0.004,
            com_offset: Vec3::new(0.001, -0.001, 0.0),
            trim_offset_deg: [0.3, -0.2],
            ..DroneCondition::default()
        },
        ..realistic()
    };
    let p = profile();
    let fly = || {
        let mut sim = Sim::new(&p, env, 9);
        sim.apply(Command::TakeOff);
        sim.run_for(5.0);
        sim.apply(Command::PositionMove(PositionMove {
            x: 0.5,
            y: 0.0,
            z: 0.2,
            speed: 0.5,
            heading_deg: 0.0,
            rotation_speed_deg: 0.0,
        }));
        sim.run_for(4.0);
        sim.apply(Command::Land);
        sim.run_for(4.0);
        sim
    };
    let a = fly();
    let b = fly();
    let sa = format!("{:?}", a.snapshot());
    assert_eq!(sa, format!("{:?}", b.snapshot()));
    // the air really moved
    assert!(a.snapshot().time > 12.0);
    let r = replay(&p, env, a.input_log(), a.tick());
    assert_eq!(format!("{:?}", r.snapshot()), sa);
    // and a different seed gives different air
    let mut c = Sim::new(&p, env, 10);
    c.apply(Command::TakeOff);
    c.run_for(5.0);
    let mut d = Sim::new(&p, env, 9);
    d.apply(Command::TakeOff);
    d.run_for(5.0);
    assert_ne!(c.snapshot().wind, d.snapshot().wind);
}
