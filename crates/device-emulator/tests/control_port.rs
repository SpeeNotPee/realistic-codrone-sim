//! each control port command, and the ready line / headless binary.

mod common;

use cde_protocol::{DataType, Packet};
use common::*;
use device_emulator::Config;
use serde_json::{Value, json};
use std::io::{BufRead, BufReader};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

#[test]
fn bad_requests_get_an_error_line() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    for bad in [
        "not json",
        r#"{"nocmd":1}"#,
        r#"{"cmd":"fly_to_the_moon"}"#,
        r#"{"cmd":"snapshot","drone":3}"#,
    ] {
        let r = ctl.raw(bad);
        assert_eq!(r["ok"], false, "{bad}");
        assert!(r["error"].as_str().is_some_and(|e| !e.is_empty()));
    }
    // still serving after errors
    assert_eq!(ctl.snapshot()["ok"], true);
}

#[test]
fn snapshot_has_every_documented_field() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    // on a busy ci runner the physics thread may not have ticked yet
    let mut s = ctl.snapshot();
    for _ in 0..100 {
        if s["tick"].as_u64().is_some_and(|t| t > 0) {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
        s = ctl.snapshot();
    }
    for key in [
        "truth",
        "estimate",
        "flight_state",
        "movement_state",
        "control_mode",
        "speed_level",
        "headless",
        "battery_pct",
        "battery_v",
        "motors",
        "trim",
        "counts",
        "tick",
        "sim_time_s",
        "leds",
        "unknown_packets",
    ] {
        assert!(s.get(key).is_some(), "missing {key}: {s}");
    }
    for part in ["truth", "estimate"] {
        for key in ["pos", "vel", "attitude", "rates"] {
            assert_eq!(
                s[part][key].as_array().map(Vec::len),
                Some(3),
                "{part}.{key}"
            );
        }
    }
    assert_eq!(s["flight_state"], "Ready");
    assert_eq!(s["control_mode"], "Position");
    assert!((s["battery_pct"].as_f64().unwrap() - 100.0).abs() < 0.5);
    assert!(s["tick"].as_u64().unwrap() > 0);
    // the sensor readings: landed, the bottom range reads exactly 0 and the
    // colour sensors are on
    let sensors = &s["sensors"];
    assert_eq!(sensors["bottom_range_m"].as_f64(), Some(0.0), "{sensors}");
    assert!(
        sensors["colors"]["class"]
            .as_array()
            .is_some_and(|c| c.len() == 2),
        "{sensors}"
    );
    assert!(
        sensors["pressure_pa"]
            .as_f64()
            .is_some_and(|p| p > 80_000.0)
    );
}

#[test]
fn set_battery_and_reset() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    ctl.ok(json!({"cmd": "set_battery", "drone": 1, "pct": 30}));
    pause_ms(20);
    let pct = ctl.snapshot()["battery_pct"].as_f64().unwrap();
    assert!((pct - 30.0).abs() < 1.0, "{pct}");
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    assert_eq!(pc.state().battery, 30);
    assert_eq!(
        ctl.cmd(json!({"cmd": "set_battery", "pct": 130}))["ok"],
        false
    );
    ctl.ok(json!({"cmd": "reset", "drone": 1}));
    pause_ms(20);
    let s = ctl.snapshot();
    assert!((s["battery_pct"].as_f64().unwrap() - 100.0).abs() < 0.5);
    assert!(s["tick"].as_u64().unwrap() < 200);
    assert_eq!(s["flight_state"], "Ready");
}

#[test]
fn walls_show_on_the_front_range_sensor() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    // landed, the range cone sees the floor 10-25 cm ahead (the real drone's
    // ground reading, hardware-notes.md), so only a closer wall shows
    let r = ctl.ok(json!({"cmd": "add_wall", "drone": 1, "distance_m": 0.1}));
    assert!(r["wall"]["normal"].is_array());
    // the range sensors sample at 30 Hz (sensors.range_rate)
    pause_ms(60);
    match pc.ask(DRONE, DataType::Range) {
        Some((Packet::Range(r), _)) => assert_eq!(r.front, 100),
        other => panic!("{other:?}"),
    }
    assert_eq!(
        ctl.cmd(json!({"cmd": "add_wall", "distance_m": -1}))["ok"],
        false
    );
    ctl.ok(json!({"cmd": "clear_walls"}));
    pause_ms(60);
    match pc.ask(DRONE, DataType::Range) {
        Some((Packet::Range(r), _)) => assert!((101..=250).contains(&r.front), "{}", r.front),
        other => panic!("{other:?}"),
    }
}

#[test]
fn the_floor_colour_shows_while_landed() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    ctl.ok(json!({"cmd": "set_floor_color", "drone": 1, "color": "red"}));
    // the colour sensors sample at 20 Hz (sensors.color_rate)
    pause_ms(80);
    match pc.ask(DRONE, DataType::CardColor) {
        Some((Packet::CardColor(c), _)) => assert_eq!(c.color, [2, 2]),
        other => panic!("{other:?}"),
    }
    let bad = ctl.cmd(json!({"cmd": "set_floor_color", "color": "plaid"}));
    assert_eq!(bad["ok"], false);
    assert!(bad["error"].as_str().unwrap().contains("light_blue"));
    assert_eq!(ctl.snapshot()["floor_color"], "red");
}

#[test]
fn stats_count_packets_by_type_and_direction() {
    let emu = start();
    let mut ctl = Ctl::connect(emu.control_port());
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    pc.ask(DRONE, DataType::State).unwrap();
    pause_ms(10);
    pc.ask(CONTROLLER, DataType::Information).unwrap();
    let s = ctl.ok(json!({"cmd": "stats"}));
    let d = &s["drones"][0];
    assert_eq!(d["id"], 1);
    assert_eq!(d["rx"]["Request"]["Drone"], 1);
    assert_eq!(d["rx"]["Request"]["Controller"], 1);
    assert_eq!(d["tx"]["State"]["Drone"], 1);
    assert_eq!(d["tx"]["Information"]["Controller"], 1);
    assert!(d["drops"]["radio_gap"].is_u64());
    assert!(s["physics"]["ticks"].as_u64().unwrap() > 0);
}

#[test]
fn two_drones_get_their_own_ports_and_state() {
    let emu = start_with(Config {
        drones: 2,
        ..Config::local()
    });
    let ports = emu.drone_ports();
    assert_eq!(ports.len(), 2);
    assert_ne!(ports[0], ports[1]);
    let mut ctl = Ctl::connect(emu.control_port());
    ctl.ok(json!({"cmd": "set_battery", "drone": 2, "pct": 55}));
    pause_ms(20);
    let mut a = Pc::connect(ports[0]);
    let mut b = Pc::connect(ports[1]);
    assert_eq!(a.state().battery, 100);
    assert_eq!(b.state().battery, 55);
}

fn binary() -> Command {
    Command::new(env!("CARGO_BIN_EXE_codrone-sim-headless"))
}

fn read_ready(child: &mut std::process::Child) -> Value {
    let mut line = String::new();
    BufReader::new(child.stdout.as_mut().unwrap())
        .read_line(&mut line)
        .unwrap();
    serde_json::from_str(&line).unwrap_or_else(|e| panic!("ready line {line:?}: {e}"))
}

fn wait_exit(child: &mut std::process::Child) -> std::process::ExitStatus {
    let t0 = Instant::now();
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            return status;
        }
        assert!(t0.elapsed() < Duration::from_secs(5), "didn't exit");
        pause_ms(20);
    }
}

#[test]
fn the_binary_prints_the_ready_line_writes_discovery_and_exits_on_shutdown() {
    let dir = std::env::temp_dir().join(format!("codrone-sim-bin-test-{}", std::process::id()));
    let file = dir.join("running.json");
    let mut child = binary()
        .args(["--drones", "2", "--seed", "7", "--discovery-file"])
        .arg(&file)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let ready = read_ready(&mut child);
    println!("ready line: {ready}");
    assert_eq!(ready["event"], "ready");
    assert_eq!(ready["version"], env!("CARGO_PKG_VERSION"));
    assert_eq!(ready["pid"], child.id());
    assert_eq!(ready["realism"], "ideal");
    assert_eq!(ready["capture"], true);
    assert_eq!(ready["drones"][1]["id"], 2);
    let on_disk: Value = serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
    assert_eq!(on_disk, ready);

    let port = ready["drones"][0]["port"].as_u64().unwrap() as u16;
    let mut pc = Pc::connect(port);
    assert_eq!(pc.state().mode_flight, 0x10);

    let mut ctl = Ctl::connect(ready["control_port"].as_u64().unwrap() as u16);
    assert_eq!(ctl.ok(json!({"cmd": "shutdown"}))["ok"], true);
    assert!(wait_exit(&mut child).success());
    assert!(!file.exists(), "discovery file removed");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_binary_exits_when_stdin_closes() {
    let mut child = binary()
        .args(["--no-discovery", "--realism", "realistic"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let ready = read_ready(&mut child);
    assert_eq!(ready["realism"], "realistic");
    drop(child.stdin.take());
    assert!(wait_exit(&mut child).success());
}

#[test]
fn the_binary_refuses_bad_options() {
    let out = binary().args(["--drones", "5"]).output().unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(
        out.stdout.is_empty(),
        "nothing on stdout but the ready line"
    );
}
