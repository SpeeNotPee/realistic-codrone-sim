//! the virtual controller over tcp: the lcd canvas, LINK mode's ack and
//! joystick stream, button events, sounds, leds, and unknown packets being
//! counted instead of dropped.

mod common;

use cde_protocol::enums::{ButtonEvent, CommandType, DisplayLine, DisplayPixel};
use cde_protocol::packets::{
    Buzzer, Color, DisplayClearAll, DisplayDrawLine, DisplayDrawPoint, DisplayDrawRect, LightMode,
    LightModeColor, Vibrator,
};
use cde_protocol::{DataType, DeviceType, Frame, Packet};
use common::*;
use serde_json::json;
use std::time::Duration;

fn dark(rows: &serde_json::Value) -> usize {
    rows.as_array()
        .unwrap()
        .iter()
        .map(|r| r.as_str().unwrap().matches('1').count())
        .sum()
}

#[test]
fn drawing_packets_show_on_the_screen() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut ctl = Ctl::connect(emu.control_port());
    let black = DisplayPixel::Black.raw();
    pc.send(
        CONTROLLER,
        Packet::DisplayClearAll(DisplayClearAll {
            pixel: DisplayPixel::White.raw(),
        }),
    );
    pc.send(
        CONTROLLER,
        Packet::DisplayDrawPoint(DisplayDrawPoint {
            x: 3,
            y: 2,
            pixel: black,
        }),
    );
    pc.send(
        CONTROLLER,
        Packet::DisplayDrawLine(DisplayDrawLine {
            x1: 10,
            y1: 40,
            x2: 29,
            y2: 40,
            pixel: black,
            line: DisplayLine::Solid.raw(),
        }),
    );
    pc.send(
        CONTROLLER,
        Packet::DisplayDrawRect(DisplayDrawRect {
            x: 60,
            y: 10,
            width: 8,
            height: 4,
            pixel: black,
            flag_fill: 1,
            line: 0,
        }),
    );
    pause_ms(30);
    let s = ctl.ok(json!({"cmd": "screen", "drone": 1}));
    assert_eq!(
        (s["width"].as_u64(), s["height"].as_u64()),
        (Some(128), Some(64))
    );
    let rows = &s["rows"];
    assert_eq!(rows.as_array().unwrap().len(), 64);
    let row = |y: usize| rows[y].as_str().unwrap().to_string();
    assert_eq!(&row(2)[..5], "00010");
    assert_eq!(&row(40)[9..31], "0111111111111111111110");
    assert_eq!(&row(12)[59..69], "0111111110");
    assert_eq!(dark(rows), 1 + 20 + 32);
    pc.send(
        CONTROLLER,
        Packet::DisplayClearAll(DisplayClearAll {
            pixel: DisplayPixel::White.raw(),
        }),
    );
    pause_ms(30);
    assert_eq!(dark(&ctl.ok(json!({"cmd": "screen"}))["rows"]), 0);
}

#[test]
fn link_mode_is_acked_and_starts_the_joystick_stream() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    assert!(
        pc.collect(Duration::from_millis(200)).is_empty(),
        "silent before LINK"
    );
    let t0 = pc.command(CONTROLLER, CommandType::ModeController, 0x80);
    let (ack, t1) = pc
        .recv_type(DataType::Ack, Duration::from_millis(50))
        .expect("acked");
    assert_eq!(ack.from, DeviceType::Controller.raw());
    match ack.packet().unwrap() {
        Packet::Ack(a) => assert_eq!(a.data_type, DataType::Command.raw()),
        p => panic!("{p:?}"),
    }
    println!("LINK ack after {:.3} ms", ms(t1 - t0));
    let got = pc.collect(Duration::from_millis(1000));
    let pushes = got
        .iter()
        .filter(|(f, _)| f.data_type == DataType::Joystick.raw())
        .count();
    println!("{pushes} joystick pushes in 1 s");
    assert!((22..=27).contains(&pushes), "about 25 Hz, got {pushes}");
    // back to remote control mode stops it
    pc.command(CONTROLLER, CommandType::ModeController, 0x10);
    pause_ms(100);
    pc.collect(Duration::from_millis(50));
    assert!(
        pc.collect(Duration::from_millis(200))
            .iter()
            .all(|(f, _)| f.data_type != DataType::Joystick.raw())
    );
}

#[test]
fn sticks_from_the_control_port_show_in_joystick_replies() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut ctl = Ctl::connect(emu.control_port());
    ctl.ok(json!({"cmd": "set_sticks", "drone": 1, "lx": -100, "ly": 60, "rx": 0, "ry": 100}));
    match pc.ask(DRONE, DataType::Joystick) {
        Some((Packet::Joystick(j), _)) => {
            assert_eq!(
                (j.left.x, j.left.y, j.right.x, j.right.y),
                (-100, 60, 0, 100)
            );
            assert_eq!(j.left.direction, 0x11);
            assert_eq!(j.right.direction, 0x12);
        }
        other => panic!("{other:?}"),
    }
    let bad = ctl.cmd(json!({"cmd": "set_sticks", "lx": 101}));
    assert_eq!(bad["ok"], false);
}

fn button_events(frames: &[(Frame, std::time::Instant)]) -> Vec<(u16, u8, f64)> {
    let t0 = frames.first().map(|f| f.1);
    frames
        .iter()
        .filter_map(|(f, t)| match f.packet() {
            Ok(Packet::Button(b)) => Some((b.button, b.event, ms(*t - t0.unwrap()))),
            _ => None,
        })
        .collect()
}

#[test]
fn a_button_tap_sends_down_press_up() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut ctl = Ctl::connect(emu.control_port());
    pause_ms(50);
    ctl.ok(json!({"cmd": "button", "drone": 1, "code": 1, "event": "press"}));
    let ev = button_events(&pc.collect(Duration::from_millis(300)));
    println!("tap: {ev:?}");
    let kinds: Vec<u8> = ev.iter().map(|e| e.1).collect();
    assert_eq!(
        kinds,
        vec![
            ButtonEvent::Down.raw(),
            ButtonEvent::Press.raw(),
            ButtonEvent::Up.raw()
        ]
    );
    assert!(ev.iter().all(|e| e.0 == 1));
    assert!((ev[2].2 - 100.0).abs() < 10.0);
}

#[test]
fn holding_a_button_repeats_press_every_80_ms() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut ctl = Ctl::connect(emu.control_port());
    pause_ms(50);
    ctl.ok(json!({"cmd": "button", "code": 16, "event": "hold", "hold_s": 0.5}));
    let ev = button_events(&pc.collect(Duration::from_millis(700)));
    let presses = ev
        .iter()
        .filter(|e| e.1 == ButtonEvent::Press.raw())
        .count();
    println!(
        "0.5 s hold: {presses} presses, up at {:.1} ms",
        ev.last().unwrap().2
    );
    assert_eq!(presses, 6); // 40, 120, ..., 440 ms
    assert_eq!(ev.last().unwrap().1, ButtonEvent::Up.raw());

    // down ... up from two commands
    ctl.ok(json!({"cmd": "button", "code": 2, "event": "down"}));
    pause_ms(300);
    ctl.ok(json!({"cmd": "button", "code": 2, "event": "up"}));
    let ev = button_events(&pc.collect(Duration::from_millis(200)));
    let presses = ev
        .iter()
        .filter(|e| e.1 == ButtonEvent::Press.raw())
        .count();
    assert!((3..=5).contains(&presses), "{ev:?}");
    assert_eq!(ev.first().unwrap().1, ButtonEvent::Down.raw());
    assert_eq!(ev.last().unwrap().1, ButtonEvent::Up.raw());
}

#[test]
fn sounds_and_leds_are_recorded() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut ctl = Ctl::connect(emu.control_port());
    pc.send(
        CONTROLLER,
        Packet::Buzzer(Buzzer {
            mode: 5,
            value: 440,
            time: 200,
        }),
    );
    pc.send(
        CONTROLLER,
        Packet::Vibrator(Vibrator {
            mode: 1,
            on: 100,
            off: 50,
            total: 300,
        }),
    );
    pause_ms(10);
    pc.send_frame(
        &Packet::Buzzer(Buzzer {
            mode: 3,
            value: 12,
            time: 100,
        })
        .to_frame(DeviceType::Tester, DRONE),
    );
    pause_ms(10);
    let led = LightModeColor {
        mode: LightMode {
            mode: 0x22,
            interval: 200,
        },
        color: Color {
            r: 255,
            g: 0,
            b: 40,
        },
    };
    pc.send(DRONE, Packet::LightDefaultColor(led));
    pc.send(CONTROLLER, Packet::LightDefaultColor(led));
    pause_ms(30);
    let s = ctl.ok(json!({"cmd": "sounds", "drone": 1}));
    let ev = s["events"].as_array().unwrap();
    assert_eq!(ev.len(), 3, "{s}");
    assert_eq!(ev[0]["kind"], "buzzer");
    assert_eq!(ev[0]["value"], 440);
    assert_eq!(ev[1]["kind"], "vibrator");
    assert_eq!(ev[1]["total_ms"], 300);
    assert_eq!(ev[2]["device"], "drone");
    let snap = ctl.snapshot();
    assert_eq!(snap["leds"]["drone"]["color"], json!([255, 0, 40]));
    assert_eq!(snap["leds"]["drone"]["mode"], 0x22);
    assert_eq!(snap["leds"]["controller"]["color"], json!([255, 0, 40]));
}

#[test]
fn unknown_and_unsupported_packets_are_counted_not_dropped() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut ctl = Ctl::connect(emu.control_port());
    // a data type no layout knows and a Ping (not emulated) are counted; a MotorSingle is obeyed
    pc.send_frame(&Frame {
        data_type: 0xEE,
        from: 0x70,
        to: 0x10,
        payload: vec![1, 2, 3],
    });
    pause_ms(10);
    pc.send_frame(&Frame {
        data_type: DataType::Ping.raw(),
        from: 0x70,
        to: 0x10,
        payload: vec![0; 8],
    });
    pause_ms(10);
    pc.send_frame(&Frame {
        data_type: DataType::MotorSingle.raw(),
        from: 0x70,
        to: 0x10,
        payload: vec![0, 100, 0],
    });
    pause_ms(10);
    pc.send_frame(&Frame {
        data_type: 0xEE,
        from: 0x70,
        to: 0x10,
        payload: vec![1, 2, 3],
    });
    pause_ms(30);
    let snap = ctl.snapshot();
    let unknown = snap["unknown_packets"].as_array().unwrap();
    let stats = ctl.ok(json!({"cmd": "stats"}));
    assert_eq!(unknown.len(), 3, "{unknown:?} {stats}");
    assert_eq!(unknown[0]["data_type"], 0xEE);
    assert_eq!(snap["motors"]["last_motor_single"], json!([0, 100]));
    // motor 0 at 100/1000 while landed (firmware.direct_motor_max)
    let duty = snap["motors"]["duty"].as_array().unwrap();
    assert!((duty[0].as_f64().unwrap() - 0.1).abs() < 1e-9, "{duty:?}");
    assert!(
        duty[1..].iter().all(|d| d.as_f64() == Some(0.0)),
        "{duty:?}"
    );
    let stats = ctl.ok(json!({"cmd": "stats"}));
    let counts = stats["drones"][0]["unknown"].as_object().unwrap();
    let total: u64 = counts.values().map(|v| v.as_u64().unwrap()).sum();
    assert_eq!(total, 3);
    assert!(
        counts.iter().any(|(k, v)| k.starts_with("0xEE") && v == 2),
        "{counts:?}"
    );
    assert_eq!(stats["drones"][0]["rx"]["Ping"]["Drone"], 1);
}
