//! the radio conditions and the drone's lost-signal behaviour at the device
//! level, on a virtual clock: what reaches the firmware and when.

use cde_protocol::packets::{self as pkt, LostConnection};
use cde_protocol::{DataType, DeviceType, Frame, Packet};
use device_emulator::Edition;
use device_emulator::device::{Action, Device, DeviceSetup};
use sim_core::environment::RadioConditions;
use sim_core::{Command, Environment, Profile, Realism, Sim, Snapshot, Sticks};
use std::time::Duration;

const TICK_MS: f64 = 20.0;

fn ms(v: f64) -> Duration {
    Duration::from_secs_f64(v / 1000.0)
}

fn device(realism: Realism, radio: RadioConditions) -> Device {
    let env = Environment {
        realism,
        radio,
        ..Environment::standard()
    };
    Device::new(&DeviceSetup {
        drone_id: 1,
        profile: Profile::cde_default(),
        env,
        realism,
        edition: Edition::Standard,
        seed: 11,
    })
}

fn snap() -> Snapshot {
    Sim::new(&Profile::cde_default(), Environment::standard(), 1).snapshot()
}

fn radio(extra: f64, jitter: f64, loss: f64) -> RadioConditions {
    RadioConditions {
        enabled: true,
        extra_latency_ms: extra,
        jitter_ms: jitter,
        loss,
        bursts_per_minute: 0.0,
        burst_length_ms: 0.0,
    }
}

fn control() -> Frame {
    Packet::ControlQuad8(pkt::ControlQuad8 {
        roll: 0,
        pitch: 20,
        yaw: 0,
        throttle: 0,
    })
    .to_frame(DeviceType::Base, DeviceType::Drone)
}

/// the firmware commands the pilot clock's ticks produce over `seconds`
fn tick_commands(d: &mut Device, seconds: f64) -> Vec<(Duration, Command)> {
    let s = snap();
    let mut out = Vec::new();
    let n = (seconds * 1000.0 / TICK_MS) as u32;
    for i in 0..=n {
        let now = ms(f64::from(i) * TICK_MS);
        for a in d.pilot_tick(now, &s) {
            if let Action::Firmware { at, command } = a {
                out.push((at, command));
            }
        }
    }
    out
}

#[test]
fn a_dead_link_centres_the_sticks_then_lands_then_stops_at_the_lostconnection_times() {
    let mut d = device(Realism::Realistic, radio(0.0, 0.0, 1.0));
    let got = tick_commands(&mut d, 8.0);
    assert_eq!(
        got,
        vec![
            (ms(1000.0), Command::Control(Sticks::CENTRE)),
            (ms(3000.0), Command::Land),
            (ms(6000.0), Command::Stop),
        ]
    );
    let c = d.link().counters();
    assert_eq!((c.lost_signal, c.lost_signal_landings), (1, 1));
}

#[test]
fn a_script_can_change_the_lostconnection_times_and_switch_stages_off() {
    let mut d = device(Realism::Realistic, radio(0.0, 0.0, 1.0));
    // the script's LostConnection crosses the radio before the link dies
    let mut d_alive = device(Realism::Realistic, radio(0.0, 0.0, 0.0));
    let lc = Packet::LostConnection(LostConnection {
        time_neutral: 500,
        time_landing: 0,
        time_stop: 0,
    })
    .to_frame(DeviceType::Base, DeviceType::Drone);
    let s = snap();
    d_alive.on_frame(ms(0.0), &lc, &s);
    assert_eq!(d_alive.drone.lost_connection.time_neutral, 500);
    d.drone.lost_connection = d_alive.drone.lost_connection;
    let got = tick_commands(&mut d, 8.0);
    assert_eq!(got, vec![(ms(500.0), Command::Control(Sticks::CENTRE))]);
}

#[test]
fn ideal_mode_and_a_disabled_group_keep_the_measured_link() {
    for (realism, enabled) in [(Realism::Ideal, true), (Realism::Realistic, false)] {
        let mut d = device(
            realism,
            RadioConditions {
                enabled,
                ..radio(100.0, 20.0, 1.0)
            },
        );
        assert!(tick_commands(&mut d, 8.0).is_empty());
        let s = snap();
        let a = d.on_frame(ms(100.0), &control(), &s);
        assert_eq!(
            a,
            vec![Action::Firmware {
                at: ms(103.25),
                command: Command::Control(Sticks {
                    roll: 0.0,
                    pitch: 20.0,
                    yaw: 0.0,
                    throttle: 0.0
                }),
            }],
            "{realism:?}"
        );
        assert_eq!(d.link().counters().air_lost, 0);
    }
}

#[test]
fn script_commands_wait_out_the_extra_latency_and_a_dead_link_loses_them() {
    let s = snap();
    let mut d = device(Realism::Realistic, radio(40.0, 10.0, 0.0));
    for i in 0..200 {
        let now = ms(f64::from(i) * 10.0);
        let a = d.on_frame(now, &control(), &s);
        let Some(Action::Firmware { at, .. }) = a.first() else {
            panic!("{a:?}");
        };
        let delay = (*at - now).as_secs_f64() * 1000.0;
        assert!((33.25 - 1e-9..=53.25 + 1e-9).contains(&delay), "{delay}");
    }
    let mut d = device(Realism::Realistic, radio(0.0, 0.0, 1.0));
    assert!(d.on_frame(ms(100.0), &control(), &s).is_empty());
    // requests too, and the replies counter says so
    let req = Packet::Request(pkt::Request {
        data_type: DataType::State.raw(),
    })
    .to_frame(DeviceType::Base, DeviceType::Drone);
    assert!(d.on_frame(ms(200.0), &req, &s).is_empty());
    let c = d.link().counters();
    assert_eq!(c.air_lost, 2);
    // the close packet counter only counts the close packet rule
    assert_eq!(d.stats.radio_gap_drops, 0);
}

#[test]
fn link_stats_show_a_starved_link_on_a_running_emulator() {
    let emu = device_emulator::Emulator::start(device_emulator::Config::local()).expect("starts");
    let before = emu.link_stats(0).unwrap();
    assert_eq!(
        (before.air_lost, before.lost_signal, before.link_lost),
        (0, 0, false)
    );
    let dead = Environment {
        radio: radio(10.0, 0.0, 1.0),
        ..Environment::standard()
    };
    emu.set_environment(dead);
    std::thread::sleep(Duration::from_millis(1300));
    let l = emu.link_stats(0).unwrap();
    assert!(
        l.link_lost && l.lost_signal == 1 && l.lost_signal_landings == 0,
        "{l:?}"
    );
    assert!((l.command_delay_ms - 13.25).abs() < 1e-9, "{l:?}");
    emu.set_environment(Environment::standard());
    std::thread::sleep(Duration::from_millis(100));
    let l = emu.link_stats(0).unwrap();
    assert!(!l.link_lost && l.lost_signal == 1, "{l:?}");
    emu.shutdown();
}

#[test]
fn pilot_packets_cross_the_same_air() {
    // a pilot's sticks during a dead link never reach the drone: the only
    // firmware commands are the lost-signal ones
    let mut d = device(Realism::Realistic, radio(0.0, 0.0, 1.0));
    let s = snap();
    let input = device_emulator::PilotInput::now(
        device_emulator::InputSource::Keyboard,
        device_emulator::RawSticks {
            left_x: 0,
            left_y: 0,
            right_x: 0,
            right_y: 80,
        },
        0,
    );
    let mut firmware = 0;
    for i in 0..=50 {
        let now = ms(f64::from(i) * TICK_MS);
        let mut a = d.pilot_input(now, &input, 0.0, &s);
        a.extend(d.pilot_tick(now, &s));
        firmware += a
            .iter()
            .filter(|a| matches!(a, Action::Firmware { .. }))
            .count();
    }
    // the pilot firmware sent its sticks, the air lost every one, and the
    // link had only been quiet for a second: one lost-signal command
    assert!(d.stats.pilot_packets > 10, "{}", d.stats.pilot_packets);
    assert_eq!(d.link().counters().air_lost, d.link().counters().accepted);
    assert_eq!(firmware, 1);
}
