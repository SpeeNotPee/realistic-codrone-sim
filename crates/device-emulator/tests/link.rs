//! the radio link over real tcp: reply latency for the drone and the
//! controller, the close packet drop rule, and realistic mode losses.

mod common;

use cde_protocol::DataType;
use common::*;
use device_emulator::Config;
use sim_core::Realism;
use std::time::Duration;

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

#[test]
fn drone_requests_take_at_least_the_measured_round_trip() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut lat = Vec::new();
    for _ in 0..40 {
        let (_, rt) = pc
            .ask(DRONE, DataType::State)
            .expect("ideal mode answers every request");
        lat.push(ms(rt));
        pause_ms(10);
    }
    let (lo, hi) = (
        lat.iter().cloned().fold(f64::MAX, f64::min),
        lat.iter().cloned().fold(0.0, f64::max),
    );
    println!(
        "drone State over tcp: min {lo:.3} ms, median {:.3} ms, max {hi:.3} ms",
        median(lat.clone())
    );
    assert!(lo >= 6.5, "never faster than the real drone: {lo} ms");
    assert!(median(lat) < 8.0, "close to 6.5 ms");
}

#[test]
fn controller_requests_come_back_in_about_a_third_of_a_millisecond() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut lat = Vec::new();
    for dt in [DataType::Information, DataType::Joystick].repeat(20) {
        let (_, rt) = pc
            .ask(CONTROLLER, dt)
            .expect("the controller always answers");
        lat.push(ms(rt));
        pause_ms(2);
    }
    let lo = lat.iter().cloned().fold(f64::MAX, f64::min);
    let med = median(lat);
    println!("controller over tcp: min {lo:.3} ms, median {med:.3} ms");
    assert!(lo >= 0.3, "{lo}");
    assert!(med < 1.5, "{med}");
}

#[test]
fn controller_packets_close_together_all_get_answers() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    for _ in 0..10 {
        pc.request(CONTROLLER, DataType::Information);
    }
    let got = pc.collect(Duration::from_millis(50));
    assert_eq!(got.len(), 10);
}

#[test]
fn drone_packets_too_close_to_the_last_accepted_one_are_lost() {
    let _serial = timing_lock();
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    pause_ms(10);
    // six back to back: only the first crosses the radio
    for _ in 0..6 {
        pc.request(DRONE, DataType::Attitude);
    }
    let got = pc.collect(Duration::from_millis(40));
    assert_eq!(got.len(), 1, "back to back requests");

    // a 1 ms gap: the 2nd falls inside the gap of the 1st
    pause_ms(10);
    for _ in 0..2 {
        pc.request(DRONE, DataType::Attitude);
        pause_ms(1);
    }
    let got = pc.collect(Duration::from_millis(40));
    assert_eq!(got.len(), 1, "1 ms gap");

    // 6 ms gaps all get through
    pause_ms(10);
    for _ in 0..5 {
        pc.request(DRONE, DataType::Attitude);
        pause_ms(6);
    }
    let got = pc.collect(Duration::from_millis(40));
    assert_eq!(got.len(), 5, "6 ms gap");

    let mut ctl = Ctl::connect(emu.control_port());
    let stats = ctl.ok(serde_json::json!({"cmd": "stats"}));
    let drops = &stats["drones"][0]["drops"];
    println!("stats drops: {drops}");
    assert_eq!(drops["radio_gap"], 6);
}

#[test]
fn a_control_packet_makes_the_next_request_wait() {
    let _serial = timing_lock();
    // the hardware case: a request 0-2 ms after a Control is never answered
    use cde_protocol::Packet;
    use cde_protocol::packets::ControlQuad8;
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let mut answered = 0;
    for _ in 0..10 {
        pc.send(DRONE, Packet::ControlQuad8(ControlQuad8::default()));
        pc.request(DRONE, DataType::State);
        answered += pc.collect(Duration::from_millis(15)).len();
    }
    assert_eq!(answered, 0);
}

#[test]
fn realistic_mode_loses_some_requests_but_never_answers_early() {
    let _serial = timing_lock();
    let emu = start_with(Config {
        realism: Realism::Realistic,
        seed: 5,
        ..Config::local()
    });
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let n = 160;
    let mut lat = Vec::new();
    for _ in 0..n {
        if let Some((_, rt)) = pc.ask(DRONE, DataType::State) {
            lat.push(ms(rt));
        }
        pause_ms(5);
    }
    let lost = n - lat.len();
    let lo = lat.iter().cloned().fold(f64::MAX, f64::min);
    println!(
        "realistic: {lost}/{n} lost, min {lo:.3} ms, median {:.3} ms",
        median(lat.clone())
    );
    assert!((8..=36).contains(&lost), "about 1 in 8 lost, got {lost}");
    assert!(lo >= 6.0, "{lo}");
}
