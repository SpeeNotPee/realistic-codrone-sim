//! the firmware behaviour codrone_edu needs beyond M1: flips, trim, headless,
//! reset heading, gyro calibration, control modes, counters, leds, the
//! telemetry frame, walls for the front range sensor and setting the battery.

mod common;

use common::*;
use sim_core::frames;
use sim_core::math::Vec3;
use sim_core::{
    Command, ControlMode, FlightState, FlipDirection, Led, MovementState, Notice, PositionMove,
    Sim, Snapshot, Trim,
};

fn turn_left_90(sim: &mut Sim) {
    sim.apply(Command::PositionMove(PositionMove {
        heading_deg: 90.0,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(sim, 10.0, |s| s.movement_state == MovementState::Hovering).expect("turn ends");
    sim.run_for(1.0);
}

fn notices(sim: &mut Sim) -> Vec<Notice> {
    sim.drain_notices().into_iter().map(|(_, n)| n).collect()
}

/// world z of the body's up axis: 1 level, -1 upside down
fn up_z(s: &Snapshot) -> f64 {
    s.truth.attitude.rotate(Vec3::Z).z
}

// ---------------------------------------------------------------- flips

#[test]
fn a_flip_reports_flip_rolls_over_and_comes_back_level() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 3.0);
    let h0 = sim.snapshot().height;
    sim.apply(Command::Flip(FlipDirection::Front));
    let trace = record(&mut sim, p.firmware.flip_time + 3.0);
    assert_eq!(trace[0].flight_state, FlightState::Flip);
    let flip_ticks = trace
        .iter()
        .take_while(|s| s.flight_state == FlightState::Flip)
        .count();
    let flip_s = flip_ticks as f64 * sim_core::clock::DT;
    assert!(
        (flip_s - p.firmware.flip_time).abs() < 0.002,
        "Flip lasted {flip_s} s"
    );
    let lowest = trace.iter().map(|s| s.height).fold(f64::MAX, f64::min);
    let highest = trace.iter().map(|s| s.height).fold(f64::MIN, f64::max);
    let flipped = trace.iter().map(up_z).fold(f64::MAX, f64::min);
    let end = trace.last().unwrap();
    println!(
        "flip: Flip for {flip_s:.3} s, from {h0:.3} m up to {highest:.3} m and down to {lowest:.3} m, most upside down {flipped:.2}, ends at {:.3} m",
        end.height
    );
    assert!(flipped < -0.9, "never went upside down ({flipped})");
    assert!(lowest > 0.25, "dipped to {lowest} m");
    assert!(highest - h0 < 0.5, "climbed to {highest} m");
    assert_eq!(end.flight_state, FlightState::Flight);
    assert_eq!(end.movement_state, MovementState::Hovering);
    assert!((end.height - h0).abs() < 0.05, "ends at {} m", end.height);
    assert!(up_z(end) > 2f64.to_radians().cos(), "not level at the end");
}

#[test]
fn flips_turn_the_asked_way() {
    // front: nose down (+pitch), rear: nose up, left: left side down (-roll), right: +roll
    let cases = [
        (FlipDirection::Front, 1, 0),
        (FlipDirection::Rear, -1, 0),
        (FlipDirection::Left, 0, -1),
        (FlipDirection::Right, 0, 1),
    ];
    for (dir, pitch_sign, roll_sign) in cases {
        let mut sim = ideal();
        take_off(&mut sim, 3.0);
        sim.apply(Command::Flip(dir));
        run_until(&mut sim, 2.0, |s| up_z(s) < 45f64.to_radians().cos()).expect("tilts");
        let (roll, pitch, _) = frames::euler(sim.snapshot().truth.attitude);
        let sign = |v: f64| if v.abs() < 0.2 { 0 } else { v.signum() as i32 };
        assert_eq!(
            (sign(pitch), sign(roll)),
            (pitch_sign, roll_sign),
            "{dir:?}: roll {roll:.2} pitch {pitch:.2}"
        );
    }
}

#[test]
fn flips_are_refused_on_the_ground_and_when_too_low() {
    let p = profile();
    let mut sim = ideal();
    sim.apply(Command::Flip(FlipDirection::Left));
    sim.step();
    assert!(matches!(
        notices(&mut sim)[..],
        [Notice::Ignored {
            state: FlightState::Ready,
            ..
        }]
    ));
    take_off(&mut sim, 2.0);
    let down = p.firmware.flip_min_height - 0.1 - sim.snapshot().height;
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
    sim.drain_notices();
    sim.apply(Command::Flip(FlipDirection::Front));
    sim.run_for(0.5);
    assert_eq!(sim.snapshot().flight_state, FlightState::Flight);
    assert!(matches!(
        notices(&mut sim)[..],
        [Notice::Ignored {
            command: "flip",
            ..
        }]
    ));
}

#[test]
fn flips_still_count_as_flying_and_take_no_second_flip() {
    let mut sim = ideal();
    take_off(&mut sim, 3.0);
    sim.apply(Command::Flip(FlipDirection::Rear));
    sim.run_for(0.2);
    sim.drain_notices();
    sim.apply(Command::Flip(FlipDirection::Rear));
    sim.step();
    assert!(matches!(
        notices(&mut sim)[..],
        [Notice::Ignored {
            state: FlightState::Flip,
            ..
        }]
    ));
}

#[test]
fn reverse_and_return_home_are_not_emulated_yet() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    sim.drain_notices();
    sim.apply(Command::Reverse);
    sim.apply(Command::ReturnHome);
    sim.step();
    let n = notices(&mut sim);
    assert_eq!(n.len(), 2);
    assert!(n.iter().all(|n| matches!(n, Notice::NotEmulated(_))));
    assert_eq!(sim.snapshot().flight_state, FlightState::Flight);
}

// ---------------------------------------------------------------- trim

#[test]
fn trim_is_stored_clamped_and_cleared() {
    let mut sim = ideal();
    assert_eq!(sim.snapshot().trim, Trim::default());
    sim.apply(Command::SetTrim(Trim {
        roll: 150,
        pitch: -20,
        yaw: 5,
        throttle: -200,
    }));
    sim.step();
    assert_eq!(
        sim.snapshot().trim,
        Trim {
            roll: 100,
            pitch: -20,
            yaw: 5,
            throttle: -100
        }
    );
    sim.apply(Command::ClearTrim);
    sim.step();
    assert_eq!(sim.snapshot().trim, Trim::default());
}

#[test]
fn pitch_trim_tilts_the_drone_and_attitude_mode_drifts_with_it() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    sim.apply(Command::SetControlMode(ControlMode::Attitude));
    sim.apply(Command::SetTrim(Trim {
        pitch: 100,
        ..Trim::default()
    }));
    sim.run_for(1.5);
    let s = sim.snapshot();
    let (_, pitch, _) = frames::euler(s.truth.attitude);
    let want = 100.0 * p.firmware.trim_angle_per_step;
    println!(
        "trim 100: pitch {:.2} deg, forward speed {:.3} m/s",
        pitch.to_degrees(),
        s.truth.velocity.x
    );
    assert!((pitch - want).abs() < 0.5f64.to_radians(), "pitch {pitch}");
    assert!(s.truth.velocity.x > 0.2, "drifts forward");
}

#[test]
fn position_mode_holds_against_a_steady_trim() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    sim.apply(Command::SetTrim(Trim {
        roll: 100,
        ..Trim::default()
    }));
    sim.run_for(8.0);
    let s = sim.snapshot();
    assert!(
        horizontal_speed(&s) < 0.02,
        "still drifting {:?}",
        s.truth.velocity
    );
    assert!(s.truth.position.horizontal().norm() < 0.3);
}

// ---------------------------------------------------------------- headless and heading

#[test]
fn headless_flies_the_sticks_in_the_takeoff_frame() {
    for headless in [false, true] {
        let mut sim = ideal();
        take_off(&mut sim, 1.0);
        turn_left_90(&mut sim);
        sim.apply(Command::SetHeadless(headless));
        let start = sim.snapshot().truth.position;
        sim.apply(sticks(0.0, 50.0, 0.0, 0.0));
        sim.run_for(1.5);
        let s = sim.snapshot();
        assert_eq!(s.headless, headless);
        let d = s.truth.position - start;
        // facing +y: normal mode flies +y, headless flies the takeoff heading (+x)
        if headless {
            assert!(d.x > 0.3 && d.y.abs() < 0.05, "headless moved {d:?}");
        } else {
            assert!(d.y > 0.3 && d.x.abs() < 0.05, "normal moved {d:?}");
        }
    }
}

#[test]
fn reset_heading_moves_the_headless_reference_and_zeroes_yaw() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    turn_left_90(&mut sim);
    let before = sim.snapshot();
    assert!((before.telemetry_yaw() - std::f64::consts::FRAC_PI_2).abs() < 0.05);
    sim.apply(Command::ResetHeading);
    sim.apply(Command::SetHeadless(true));
    sim.step();
    assert!(sim.snapshot().telemetry_yaw().abs() < 1e-3);
    let start = sim.snapshot().truth.position;
    sim.apply(sticks(0.0, 50.0, 0.0, 0.0));
    sim.run_for(1.5);
    let d = sim.snapshot().truth.position - start;
    assert!(d.y > 0.3 && d.x.abs() < 0.05, "moved {d:?}");
}

#[test]
fn clear_bias_raises_the_calibrating_flag_for_the_calibration_time() {
    let p = profile();
    let mut sim = ideal();
    assert!(!sim.snapshot().gyro_calibrating);
    sim.apply(Command::ClearBias);
    sim.step();
    assert!(sim.snapshot().gyro_calibrating);
    let t = run_until(&mut sim, 5.0, |s| !s.gyro_calibrating).unwrap();
    assert!((t - p.firmware.gyro_calibration_time).abs() < 0.002, "{t}");
}

// ---------------------------------------------------------------- control modes

#[test]
fn attitude_mode_sticks_command_tilt_angles() {
    let p = profile();
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    sim.apply(Command::SetControlMode(ControlMode::Attitude));
    sim.apply(sticks(50.0, 0.0, 0.0, 0.0));
    sim.run_for(0.6);
    let s = sim.snapshot();
    let (roll, _, _) = frames::euler(s.truth.attitude);
    let level = p.firmware.speed_levels[1];
    let want = 0.5 * p.firmware.max_tilt * level;
    assert_eq!(s.control_mode, ControlMode::Attitude);
    assert!(
        (roll - want).abs() < 1f64.to_radians(),
        "roll {roll} want {want}"
    );
    // centred sticks level the drone but nothing holds the position
    sim.apply(sticks(0.0, 0.0, 0.0, 0.0));
    sim.run_for(1.0);
    let s = sim.snapshot();
    assert!(up_z(&s) > 1f64.to_radians().cos());
    assert!(horizontal_speed(&s) > 0.2, "attitude mode keeps drifting");
    assert!((s.height - p.firmware.takeoff_height).abs() < 0.05);
}

#[test]
fn rate_and_manual_are_reported_but_fly_like_position_mode() {
    for mode in [ControlMode::Rate, ControlMode::Manual] {
        let mut sim = ideal();
        take_off(&mut sim, 1.0);
        sim.drain_notices();
        sim.apply(Command::SetControlMode(mode));
        sim.run_for(1.0);
        let s = sim.snapshot();
        assert_eq!(s.control_mode, mode);
        assert!(matches!(notices(&mut sim)[..], [Notice::NotEmulated(_)]));
        assert!(horizontal_speed(&s) < 0.01);
    }
    let sim = ideal();
    assert_eq!(sim.snapshot().control_mode, ControlMode::Position);
}

// ---------------------------------------------------------------- counters, leds

#[test]
fn counts_takeoffs_landings_and_flight_time() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    // resends while flying change nothing
    sim.apply(Command::TakeOff);
    sim.step();
    sim.apply(Command::Land);
    sim.run_for(0.1);
    sim.apply(Command::Land);
    run_until(&mut sim, 5.0, |s| s.flight_state == FlightState::Ready).unwrap();
    let c = sim.snapshot().counts;
    println!("counts after one flight: {c:?}");
    assert_eq!((c.takeoffs, c.landings, c.accidents), (1, 1, 0));
    // 2.2 s TakeOff + 2 s + 1.5 s Landing (motors stop at touchdown, ~1.1 s)
    assert!(
        c.flight_time > 5.0 && c.flight_time < 6.0,
        "{}",
        c.flight_time
    );
    take_off(&mut sim, 0.5);
    assert_eq!(sim.snapshot().counts.takeoffs, 2);
}

#[test]
fn landing_resends_do_not_restart_the_landing() {
    let mut a = ideal();
    let mut b = ideal();
    for sim in [&mut a, &mut b] {
        take_off(sim, 2.0);
        sim.apply(Command::Land);
        sim.run_for(0.3);
    }
    for _ in 0..500 {
        b.apply(Command::Land);
        b.step();
        a.step();
    }
    let ta = run_until(&mut a, 5.0, |s| s.flight_state == FlightState::Ready).unwrap();
    let tb = run_until(&mut b, 5.0, |s| s.flight_state == FlightState::Ready).unwrap();
    assert_eq!(ta, tb);
}

#[test]
fn the_led_keeps_what_it_was_told() {
    let mut sim = ideal();
    assert_eq!(sim.snapshot().led, None);
    let led = Led {
        mode: 0x22,
        color: [255, 10, 0],
        interval: 100,
    };
    sim.apply(Command::SetLed(led));
    sim.step();
    assert_eq!(sim.snapshot().led, Some(led));
}

// ---------------------------------------------------------------- telemetry frame

#[test]
fn the_telemetry_frame_is_zeroed_at_takeoff_and_kept_at_landing() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    sim.apply(Command::PositionMove(PositionMove {
        x: 1.0,
        speed: 1.0,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(&mut sim, 10.0, |s| {
        s.movement_state == MovementState::Hovering
    })
    .unwrap();
    sim.apply(Command::Land);
    run_until(&mut sim, 5.0, |s| s.flight_state == FlightState::Ready).unwrap();
    let landed = sim.snapshot().telemetry_position();
    assert!(
        (landed.x - 1.0).abs() < 0.05 && landed.z.abs() < 0.01,
        "{landed:?}"
    );
    take_off(&mut sim, 1.0);
    let p = sim.snapshot().telemetry_position();
    assert!(p.x.abs() < 0.02 && p.y.abs() < 0.02, "{p:?}");
    assert!((p.z - profile().firmware.takeoff_height).abs() < 0.05);
}

#[test]
fn telemetry_position_turns_with_the_takeoff_heading() {
    let mut sim = ideal();
    take_off(&mut sim, 1.0);
    turn_left_90(&mut sim);
    sim.apply(Command::Land);
    run_until(&mut sim, 5.0, |s| s.flight_state == FlightState::Ready).unwrap();
    take_off(&mut sim, 1.0);
    // facing world +y now, so forward is world +y and telemetry +x
    sim.apply(Command::PositionMove(PositionMove {
        x: 0.5,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    run_until(&mut sim, 10.0, |s| {
        s.movement_state == MovementState::Hovering
    })
    .unwrap();
    let s = sim.snapshot();
    let p = s.telemetry_position();
    assert!((s.truth.position.y - 0.5).abs() < 0.05);
    assert!((p.x - 0.5).abs() < 0.05 && p.y.abs() < 0.05, "{p:?}");
    assert!(s.telemetry_yaw().abs() < 0.05);
}

// ---------------------------------------------------------------- walls and front range

#[test]
fn the_front_range_sees_a_wall_ahead_and_nothing_else() {
    let mut sim = ideal();
    assert_eq!(sim.snapshot().front_range, None);
    sim.add_wall_ahead(0.8);
    sim.step();
    let r = sim.snapshot().front_range.expect("sees the wall");
    assert!((r - 0.8).abs() < 1e-6, "{r}");
    take_off(&mut sim, 1.0);
    turn_left_90(&mut sim);
    assert_eq!(sim.snapshot().front_range, None, "wall is beside it now");
    sim.clear_walls();
    sim.step();
    assert_eq!(sim.snapshot().front_range, None);
}

#[test]
fn walls_survive_a_reset_of_the_drone_state() {
    let mut sim = ideal();
    sim.add_wall_ahead(1.2);
    let walls = sim.walls().to_vec();
    let mut fresh = Sim::new(&profile(), sim_core::Environment::ideal(), 1);
    for w in walls {
        fresh.add_wall(w);
    }
    fresh.step();
    assert!((fresh.snapshot().front_range.unwrap() - 1.2).abs() < 1e-6);
}

#[test]
fn setting_the_battery_sets_the_reported_percent() {
    let mut sim = ideal();
    sim.set_battery_charge(0.3);
    sim.step();
    let pct = sim.snapshot().battery.percent;
    assert!((pct - 30.0).abs() < 0.5, "{pct}");
}

// ---------------------------------------------------------------- direct motors

/// the library's set_motor_speed / sendMotor / sendMotorSingle (0..1000 per motor)
#[test]
fn motor_packets_drive_the_motors_on_the_ground() {
    let p = profile();
    let mut sim = ideal();
    sim.apply(Command::SetMotors([120, 120, 120, 120]));
    sim.run_for(0.3);
    let s = sim.snapshot();
    let want = 120.0 / p.firmware.direct_motor_max;
    assert!(
        s.motor_duty.iter().all(|d| (d - want).abs() < 1e-12),
        "{:?}",
        s.motor_duty
    );
    assert!(s.motor_speeds.iter().all(|w| *w > 0.0));
    assert!(
        s.truth.position.z < 0.05,
        "low motor values must not lift it"
    );
    assert_eq!(s.flight_state, FlightState::Ready);

    sim.apply(Command::SetMotors([0, 0, 0, 0]));
    sim.run_for(0.3);
    assert!(sim.snapshot().motor_duty.iter().all(|d| *d == 0.0));
}

#[test]
fn a_single_motor_packet_spins_only_that_motor() {
    let mut sim = ideal();
    sim.apply(Command::SetMotorSingle {
        motor: 0,
        value: 150,
    });
    sim.run_for(0.3);
    let d = sim.snapshot().motor_duty;
    assert!(d[0] > 0.0 && d[1..].iter().all(|v| *v == 0.0), "{d:?}");
    // out of range indexes and values are clamped or ignored, never a panic
    sim.apply(Command::SetMotorSingle {
        motor: 9,
        value: 500,
    });
    sim.apply(Command::SetMotors([-50, 5000, 0, 0]));
    sim.run_for(0.01);
    let d = sim.snapshot().motor_duty;
    assert_eq!(d[0], 0.0);
    assert_eq!(d[1], 1.0);
}

#[test]
fn stop_and_takeoff_end_direct_motor_control() {
    let mut sim = ideal();
    sim.apply(Command::SetMotors([200, 200, 200, 200]));
    sim.run_for(0.1);
    sim.apply(Command::EmergencyStop);
    sim.run_for(0.01);
    assert!(sim.snapshot().motor_duty.iter().all(|d| *d == 0.0));

    sim.apply(Command::SetMotors([200, 200, 200, 200]));
    sim.run_for(0.1);
    sim.apply(Command::TakeOff);
    sim.run_for(4.0);
    assert_eq!(sim.snapshot().flight_state, FlightState::Flight);
}

#[test]
fn motor_packets_are_ignored_while_flying() {
    let mut sim = ideal();
    take_off(&mut sim, 2.0);
    notices(&mut sim);
    sim.apply(Command::SetMotors([0, 0, 0, 0]));
    sim.run_for(1.0);
    let s = sim.snapshot();
    assert_eq!(s.flight_state, FlightState::Flight);
    assert!((s.height - 0.75).abs() < 0.05);
    assert!(notices(&mut sim).iter().any(|n| matches!(
        n,
        Notice::Ignored {
            command: "motor",
            ..
        }
    )));
}
