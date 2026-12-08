//! flying sim-core over tcp the way the library does: takeoff and landing
//! (with the library's resends), position moves, flips, reset_gyro's
//! calibration flag, trim, and a client leaving and coming back.

mod common;

use cde_protocol::enums::{CommandType, FlightEvent, ModeFlight, ModeMovement, error_sensor};
use cde_protocol::packets::{ControlPosition, Trim};
use cde_protocol::{DataType, Packet};
use common::*;
use std::time::{Duration, Instant};

const READY: u8 = 0x10;
const TAKE_OFF: u8 = 0x12;
const FLIGHT: u8 = 0x13;
const LANDING: u8 = 0x14;

fn take_off(pc: &mut Pc) {
    pc.flight_event(FlightEvent::TakeOff);
    wait_flight(pc, FLIGHT, Duration::from_secs(6)).expect("reaches Flight");
}

#[test]
fn takeoff_and_landing_progress_through_the_states() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    assert_eq!(pc.state().mode_flight, READY);
    pause_ms(10);
    let t0 = Instant::now();
    pc.flight_event(FlightEvent::TakeOff);
    let to = wait_flight(&mut pc, TAKE_OFF, Duration::from_secs(2)).expect("TakeOff shows");
    let fl = wait_flight(&mut pc, FLIGHT, Duration::from_secs(6)).expect("then Flight");
    println!(
        "TakeOff after {:.2} s, Flight after {:.2} s",
        to.as_secs_f64(),
        t0.elapsed().as_secs_f64()
    );
    assert!(fl > Duration::from_millis(500));
    pause_ms(500);
    let t1 = Instant::now();
    pc.flight_event(FlightEvent::Landing);
    wait_flight(&mut pc, LANDING, Duration::from_secs(1)).expect("Landing shows");
    wait_flight(&mut pc, READY, Duration::from_secs(5)).expect("back to Ready");
    println!(
        "Ready {:.2} s after the land command",
        t1.elapsed().as_secs_f64()
    );
    pause_ms(10);
    match pc.ask(DRONE, DataType::Count) {
        Some((Packet::Count(c), _)) => {
            assert_eq!((c.count_take_off, c.count_landing), (1, 1));
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn takeoff_resends_like_the_library_does_dont_restart_it() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    // takeoff(): resend TakeOff while polling State until TakeOff is seen
    let mut sends = 0;
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs(4) {
        if pc.state().mode_flight == TAKE_OFF {
            break;
        }
        pause_ms(10);
        pc.flight_event(FlightEvent::TakeOff);
        sends += 1;
        pause_ms(10);
    }
    let to_seen = t0.elapsed();
    // keep resending through the climb, as a library that missed the state would
    for _ in 0..30 {
        pc.flight_event(FlightEvent::TakeOff);
        pause_ms(50);
    }
    let fl = wait_flight(&mut pc, FLIGHT, Duration::from_secs(4)).expect("Flight");
    println!(
        "{sends} TakeOff sends before TakeOff showed at {:.2} s, Flight {:.2} s later",
        to_seen.as_secs_f64(),
        fl.as_secs_f64()
    );
    let mut ctl = Ctl::connect(emu.control_port());
    assert_eq!(ctl.snapshot()["counts"]["takeoffs"], 1);
}

#[test]
fn a_position_move_reports_moving_promptly_then_hovers() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    take_off(&mut pc);
    pause_ms(1000);
    pc.send(
        DRONE,
        Packet::ControlPosition(ControlPosition {
            position_x: 0.3,
            velocity: 0.5,
            ..ControlPosition::default()
        }),
    );
    // move_forward() polls 0.1 s later
    pause_ms(100);
    assert_eq!(pc.state().mode_movement, ModeMovement::Moving.raw());
    let t0 = Instant::now();
    while pc.state().mode_movement == ModeMovement::Moving.raw() {
        assert!(t0.elapsed() < Duration::from_secs(4), "move never ends");
        pause_ms(50);
    }
    pause_ms(500);
    let x = match pc.ask(DRONE, DataType::Position) {
        Some((Packet::Position(p), _)) => p.x,
        other => panic!("{other:?}"),
    };
    println!("moved to x = {x:.3} m");
    assert!((x - 0.3).abs() < 0.08, "{x}");
}

#[test]
fn the_library_land_sequence_lands_the_drone() {
    // _land_desktop: 3 zero Controls 3 ms apart, then a zero Control and
    // Landing 3 ms later, resent the same way until Landing shows
    use cde_protocol::packets::ControlQuad8;
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    take_off(&mut pc);
    pause_ms(300);
    let zero = || Packet::ControlQuad8(ControlQuad8::default());
    for _ in 0..3 {
        pc.send(DRONE, zero());
        pause_ms(3);
    }
    let t0 = Instant::now();
    let mut sends = 0;
    loop {
        pc.send(DRONE, zero());
        pause_ms(3);
        pc.flight_event(FlightEvent::Landing);
        sends += 1;
        pause_ms(10);
        if pc.state().mode_flight == LANDING {
            break;
        }
        assert!(
            t0.elapsed() < Duration::from_secs(4),
            "Landing never showed"
        );
    }
    println!("Landing showed after {sends} land sends");
    assert!(sends <= 2, "{sends}");
}

#[test]
fn a_flip_shows_the_flip_state_then_flies_on() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    take_off(&mut pc);
    pause_ms(1500);
    pc.flight_event(FlightEvent::FlipFront);
    pause_ms(100);
    assert_eq!(pc.state().mode_flight, ModeFlight::Flip.raw());
    wait_flight(&mut pc, FLIGHT, Duration::from_secs(3)).expect("back to Flight");
}

#[test]
fn reset_gyro_sets_the_calibrating_flag_for_a_while() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    pc.command(DRONE, CommandType::ClearBias, 0);
    pause_ms(200);
    let calibrating = |pc: &mut Pc| loop {
        if let Some((Packet::Error(e), _)) = pc.ask(DRONE, DataType::Error) {
            return e.error_flags_for_sensor & error_sensor::MOTION_CALIBRATING != 0;
        }
    };
    assert!(calibrating(&mut pc));
    let t0 = Instant::now();
    while calibrating(&mut pc) {
        assert!(t0.elapsed() < Duration::from_secs(3), "never clears");
        pause_ms(100);
    }
    println!(
        "calibrating cleared {:.2} s after the first check",
        t0.elapsed().as_secs_f64() + 0.2
    );
}

#[test]
fn trim_is_stored_and_read_back() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let trim = Trim {
        roll: 10,
        pitch: -20,
        yaw: 3,
        throttle: 0,
    };
    pc.send(DRONE, Packet::Trim(trim));
    pause_ms(20);
    match pc.ask(DRONE, DataType::Trim) {
        Some((Packet::Trim(t), _)) => assert_eq!(t, trim),
        other => panic!("{other:?}"),
    }
    pause_ms(10);
    pc.command(DRONE, CommandType::ClearTrim, 0);
    pause_ms(20);
    match pc.ask(DRONE, DataType::Trim) {
        Some((Packet::Trim(t), _)) => assert_eq!(t, Trim::default()),
        other => panic!("{other:?}"),
    }
}

#[test]
fn the_drone_keeps_flying_when_the_client_reconnects() {
    let emu = start();
    let port = emu.drone_ports()[0];
    let mut pc = Pc::connect(port);
    take_off(&mut pc);
    pc.close();
    pause_ms(300);
    let mut pc = Pc::connect(port);
    pause_ms(50);
    assert_eq!(pc.state().mode_flight, FLIGHT);
}

#[test]
fn a_second_client_is_turned_away_while_one_is_connected() {
    let emu = start();
    let port = emu.drone_ports()[0];
    let mut first = Pc::connect(port);
    pause_ms(50);
    let mut second = Pc::connect(port);
    pause_ms(50);
    second.request(CONTROLLER, DataType::Information);
    assert!(second.recv(Duration::from_millis(100)).is_none());
    assert!(first.ask(CONTROLLER, DataType::Information).is_some());
}
