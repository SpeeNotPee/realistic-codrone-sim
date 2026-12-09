//! the pilot path end to end: PilotInput -> the emulated controller firmware
//! -> the radio link -> sim-core, plus the runtime api the desktop app uses
//! (environment, time scale, battery, reset, screen, sounds, link stats,
//! discovery file).

mod common;

use cde_protocol::enums::{ButtonEvent, CommandType, DisplayPixel, ModeController};
use cde_protocol::packets::{Buzzer, DisplayDrawPoint};
use cde_protocol::{DataType, Packet};
use common::*;
use controller_io::{InputSource, PilotInput, RawSticks, buttons};
use device_emulator::{Config, Emulator, PilotSender};
use sim_core::{Environment, FlightState, Realism};
use std::time::{Duration, Instant};

/// a device sending the same sample every 20 ms for `for_ms`
fn feed(tx: &PilotSender, sticks: RawSticks, held: u16, for_ms: u64) {
    let end = Instant::now() + Duration::from_millis(for_ms);
    while Instant::now() < end {
        tx.send(PilotInput::now(InputSource::Keyboard, sticks, held));
        pause_ms(20);
    }
}

fn sticks(lx: i8, ly: i8, rx: i8, ry: i8) -> RawSticks {
    RawSticks {
        left_x: lx,
        left_y: ly,
        right_x: rx,
        right_y: ry,
    }
}

fn wait_state(emu: &Emulator, want: FlightState, timeout_ms: u64) -> bool {
    let end = Instant::now() + Duration::from_millis(timeout_ms);
    while Instant::now() < end {
        if emu.snapshot(0).unwrap().flight_state == want {
            return true;
        }
        pause_ms(10);
    }
    false
}

#[test]
fn l1_hold_takes_off_sticks_fly_and_l1_plus_left_stick_down_stops() {
    let emu = start();
    let tx = emu.pilot_sender(0).unwrap();
    assert!(emu.pilot_sender(1).is_none());
    // L1 held 3 s: takeoff (user manual p.15)
    feed(&tx, RawSticks::CENTRE, buttons::L1, 2700);
    assert_eq!(emu.snapshot(0).unwrap().flight_state, FlightState::Ready);
    feed(&tx, RawSticks::CENTRE, buttons::L1, 500);
    feed(&tx, RawSticks::CENTRE, 0, 100);
    let st = emu.pilot_status(0).unwrap();
    assert_eq!(st.last_action.as_deref(), Some("takeoff (L1 hold)"));
    assert_eq!(st.source, Some(InputSource::Keyboard));
    assert!(st.inputs_per_s > 20.0, "{}", st.inputs_per_s);
    assert!(
        wait_state(&emu, FlightState::Flight, 6000),
        "reached Flight"
    );

    // right stick forward: the drone flies forward through the radio link
    let x0 = emu.snapshot(0).unwrap().truth.position.x;
    feed(&tx, sticks(0, 0, 0, 80), 0, 1000);
    let x1 = emu.snapshot(0).unwrap().truth.position.x;
    assert!(x1 - x0 > 0.2, "moved {} m", x1 - x0);
    let st = emu.pilot_status(0).unwrap();
    assert!(st.transmitting);
    assert!(
        st.input_to_radio_ms.is_some_and(|ms| ms < 25.0),
        "{:?}",
        st.input_to_radio_ms
    );
    let link = emu.link_stats(0).unwrap();
    assert!(link.pilot_packets > 40, "{link:?}");
    assert!(link.packets >= link.pilot_packets);

    // emergency stop (manual p.16): L1 held and the left stick pulled down
    feed(&tx, RawSticks::CENTRE, buttons::L1, 100);
    feed(&tx, sticks(0, -100, 0, 0), buttons::L1, 100);
    let s = emu.snapshot(0).unwrap();
    assert!(
        s.motor_duty.iter().all(|d| *d == 0.0),
        "motors off after the e-stop: {:?} {:?}",
        s.flight_state,
        s.motor_duty
    );
    assert_eq!(
        emu.pilot_status(0).unwrap().last_action.as_deref(),
        Some("emergency stop (L1 + left stick down)")
    );
    emu.shutdown();
}

#[test]
fn in_link_mode_the_pilot_only_feeds_the_script() {
    let emu = start();
    let tx = emu.pilot_sender(0).unwrap();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    assert!(emu.script_connected(0));
    pc.command(
        CONTROLLER,
        CommandType::ModeController,
        ModeController::Link.raw(),
    );
    pc.recv_type(DataType::Ack, Duration::from_millis(200))
        .expect("LINK acked");
    feed(&tx, sticks(55, 0, 0, 0), buttons::R1, 200);
    feed(&tx, sticks(55, 0, 0, 0), 0, 100);
    let frames = pc.collect(Duration::from_millis(150));
    let joy = frames
        .iter()
        .rev()
        .find_map(|(f, _)| match f.packet() {
            Ok(Packet::Joystick(j)) => Some(j),
            _ => None,
        })
        .expect("joystick pushes");
    assert_eq!(joy.left.x, 55, "the script sees the pilot's real sticks");
    let st = emu.pilot_status(0).unwrap();
    assert!(st.link_mode);
    // nothing went to the drone for the pilot in LINK
    assert_eq!(emu.link_stats(0).unwrap().pilot_packets, 0);
    assert_eq!(emu.snapshot(0).unwrap().flight_state, FlightState::Ready);
    pc.close();
    pause_ms(150);
    assert!(!emu.script_connected(0));
    emu.shutdown();
}

#[test]
fn button_presses_reach_a_linked_script_as_button_events() {
    let emu = start();
    let tx = emu.pilot_sender(0).unwrap();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    pc.command(
        CONTROLLER,
        CommandType::ModeController,
        ModeController::Link.raw(),
    );
    pc.recv_type(DataType::Ack, Duration::from_millis(200))
        .unwrap();
    tx.send(PilotInput::now(
        InputSource::Keyboard,
        RawSticks::CENTRE,
        buttons::L1,
    ));
    pause_ms(150);
    tx.send(PilotInput::now(InputSource::Keyboard, RawSticks::CENTRE, 0));
    let events: Vec<(u16, u8)> = pc
        .collect(Duration::from_millis(150))
        .iter()
        .filter_map(|(f, _)| match f.packet() {
            Ok(Packet::Button(b)) => Some((b.button, b.event)),
            _ => None,
        })
        .collect();
    assert_eq!(
        events.first(),
        Some(&(buttons::L1, ButtonEvent::Down.raw()))
    );
    assert!(events.contains(&(buttons::L1, ButtonEvent::Press.raw())));
    assert_eq!(events.last(), Some(&(buttons::L1, ButtonEvent::Up.raw())));
    emu.shutdown();
}

#[test]
fn a_lost_pilot_device_centres_the_sticks() {
    let emu = start();
    let tx = emu.pilot_sender(0).unwrap();
    feed(&tx, sticks(0, 60, 0, 0), 0, 60);
    tx.send(PilotInput::disconnected(InputSource::Keyboard));
    let st = emu.pilot_status(0).unwrap();
    assert!(st.lost_signal);
    assert!(st.sticks.is_centred());
    feed(&tx, RawSticks::CENTRE, 0, 20);
    assert!(!emu.pilot_status(0).unwrap().lost_signal);
    emu.shutdown();
}

#[test]
fn runtime_controls_environment_time_scale_battery_and_reset() {
    let emu = start();
    assert_eq!(emu.environment().realism, Realism::Ideal);
    let thin = Environment::isa(2000.0);
    emu.set_environment(thin);
    assert_eq!(emu.environment(), thin);
    pause_ms(30);
    let s = emu.snapshot(0).unwrap();
    assert!((s.air_density - thin.air_density()).abs() < 1e-9);
    assert_eq!(emu.link_stats(0).unwrap().realism, Realism::Realistic);

    emu.set_time_scale(0.0);
    assert_eq!(emu.time_scale(), 0.0);
    pause_ms(20);
    let t0 = emu.snapshot(0).unwrap().tick;
    pause_ms(100);
    assert_eq!(emu.snapshot(0).unwrap().tick, t0, "paused");
    emu.set_battery(0, 50.0);
    pause_ms(30);
    let pct = emu.snapshot(0).unwrap().battery.percent;
    assert!((pct - 50.0).abs() < 1.5, "{pct}");
    emu.set_time_scale(0.25);
    pause_ms(200);
    let t1 = emu.snapshot(0).unwrap().tick;
    assert!(t1 > t0 && t1 - t0 < 100, "quarter speed: {} ticks", t1 - t0);
    emu.set_time_scale(1.0);
    assert!(
        emu.physics_step_time()
            .is_some_and(|d| d < Duration::from_millis(2))
    );
    emu.reset(0);
    pause_ms(30);
    let s = emu.snapshot(0).unwrap();
    assert!(s.tick < 100, "reset starts over: {}", s.tick);
    assert!(s.battery.percent > 95.0);
    emu.shutdown();
}

#[test]
fn screen_sounds_and_the_discovery_file() {
    let path = std::env::temp_dir()
        .join(format!("codrone-sim-pilot-test-{}", std::process::id()))
        .join("running.json");
    let emu = Emulator::start(Config {
        discovery_file: Some(path.clone()),
        ..Config::local()
    })
    .unwrap();
    let screen = emu.controller_screen(0).unwrap();
    assert_eq!((screen.width, screen.height), (128, 64));
    assert_eq!(screen.pixels.len(), 128 * 64);
    assert!(!screen.drawn_by_script);
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    pc.send(
        CONTROLLER,
        Packet::DisplayDrawPoint(DisplayDrawPoint {
            x: 5,
            y: 2,
            pixel: DisplayPixel::Black.raw(),
        }),
    );
    pc.send(
        CONTROLLER,
        Packet::Buzzer(Buzzer {
            mode: 2,
            value: 440,
            time: 100,
        }),
    );
    pause_ms(80);
    let s = emu.controller_screen(0).unwrap();
    assert!(s.drawn_by_script);
    assert!(s.revision > screen.revision);
    assert_eq!(s.pixels[2 * 128 + 5], 1);
    let sounds = emu.drain_sounds(0);
    assert_eq!(sounds.len(), 1);
    assert_eq!(sounds[0].kind, "buzzer");
    assert!(emu.drain_sounds(0).is_empty(), "drained");

    let file = emu.discovery().unwrap().expect("a path was configured");
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("\"event\":\"ready\""), "{text}");
    drop(file);
    assert!(!path.exists());
    let _ = std::fs::remove_dir_all(path.parent().unwrap());
    emu.shutdown();
}
