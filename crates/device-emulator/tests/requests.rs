//! every request the library makes is answered with the payload size its
//! parser expects (a wrong size is silently ignored by the library) and
//! with enum values it knows.

mod common;

use cde_protocol::enums::{
    CardColorIndex, Headless, JoystickDirection, JoystickEvent, ModeControlFlight, ModeFlight,
    ModeMovement, ModeSystem, ModeUpdate, SensorOrientation, model_number,
};
use cde_protocol::{DataType, DeviceType, Packet};
use common::*;
use device_emulator::{Config, Edition};

/// (who it's sent to, data type, payload size the library parses)
const LIBRARY_REQUESTS: &[(DeviceType, DataType, usize)] = &[
    (DRONE, DataType::State, 8),
    (DRONE, DataType::Attitude, 6),
    (DRONE, DataType::Position, 12),
    (DRONE, DataType::Altitude, 16),
    (DRONE, DataType::Motion, 18),
    (DRONE, DataType::RawMotion, 12),
    (DRONE, DataType::RawFlow, 8),
    (DRONE, DataType::Range, 12),
    (DRONE, DataType::CardColor, 19),
    (DRONE, DataType::Joystick, 8),
    (DRONE, DataType::Trim, 8),
    (DRONE, DataType::Count, 14),
    (DRONE, DataType::Error, 16),
    (DRONE, DataType::Ack, 11),
    (DRONE, DataType::Information, 13),
    (DRONE, DataType::Address, 16),
    (DRONE, DataType::CpuId, 12),
    (DRONE, DataType::Bias, 12),
    (CONTROLLER, DataType::Information, 13),
    (CONTROLLER, DataType::Address, 16),
    (CONTROLLER, DataType::CpuId, 12),
    (CONTROLLER, DataType::LostConnection, 8),
    (CONTROLLER, DataType::Joystick, 8),
    (CONTROLLER, DataType::Ack, 11),
];

fn ask_retry(pc: &mut Pc, to: DeviceType, dt: DataType) -> (cde_protocol::Frame, Packet) {
    for _ in 0..5 {
        let t0 = pc.request(to, dt);
        if let Some((f, t1)) = pc.recv_type(dt, std::time::Duration::from_millis(60)) {
            assert!(t1 > t0);
            let p = f.packet().unwrap_or_else(|e| panic!("{dt:?}: {e}"));
            return (f, p);
        }
        pause_ms(10);
    }
    panic!("no reply to {dt:?} from {to:?}");
}

#[test]
fn every_library_request_gets_the_right_size_from_the_right_device() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    for &(to, dt, size) in LIBRARY_REQUESTS {
        let (f, _) = ask_retry(&mut pc, to, dt);
        assert_eq!(f.payload.len(), size, "{dt:?} from {to:?}");
        assert_eq!(f.from, to.raw(), "{dt:?} reply comes from who was asked");
        assert_eq!(f.to, DeviceType::Base.raw());
        pause_ms(10);
    }
}

#[test]
fn replies_only_carry_enum_values_the_library_knows() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    let s = pc.state();
    assert!(ModeSystem::from_raw(s.mode_system).is_some());
    assert_eq!(ModeFlight::from_raw(s.mode_flight), Some(ModeFlight::Ready));
    assert_eq!(
        ModeControlFlight::from_raw(s.mode_control_flight),
        Some(ModeControlFlight::Position)
    );
    assert!(ModeMovement::from_raw(s.mode_movement).is_some());
    assert!(Headless::from_raw(s.headless).is_some());
    assert!(SensorOrientation::from_raw(s.sensor_orientation).is_some());
    pause_ms(10);
    for to in [DRONE, CONTROLLER] {
        if let (_, Packet::Information(i)) = ask_retry(&mut pc, to, DataType::Information) {
            assert_eq!(
                ModeUpdate::from_raw(i.mode_update),
                Some(ModeUpdate::RunApplication)
            );
            let want = if to == DRONE {
                model_number::DRONE_8_DRONE_P3
            } else {
                model_number::DRONE_4_CONTROLLER_P3
            };
            assert_eq!(i.model_number, want);
            assert_eq!(
                (i.version.major, i.version.minor, i.version.build),
                (25, 2, 1)
            );
        } else {
            panic!("Information");
        }
        pause_ms(10);
    }
    if let (_, Packet::Joystick(j)) = ask_retry(&mut pc, DRONE, DataType::Joystick) {
        for b in [j.left, j.right] {
            assert!(JoystickDirection::from_raw(b.direction).is_some());
            assert!(JoystickEvent::from_raw(b.event).is_some());
        }
    }
    pause_ms(10);
    if let (_, Packet::CardColor(c)) = ask_retry(&mut pc, DRONE, DataType::CardColor) {
        assert!(
            c.color
                .iter()
                .all(|&v| CardColorIndex::from_raw(v).is_some())
        );
    }
}

#[test]
fn landed_ranges_read_zero_below_and_the_floor_ahead() {
    let emu = start();
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    match ask_retry(&mut pc, DRONE, DataType::Range).1 {
        // the real drone reads 10-25 cm ahead on the ground (hardware-notes.md):
        // the range cone's lower edge meets the floor
        Packet::Range(r) => {
            assert_eq!(r.bottom, 0);
            assert!((100..=250).contains(&r.front), "front {}", r.front);
        }
        p => panic!("{p:?}"),
    }
}

#[test]
fn the_jrotc_edition_reports_its_models_and_short_addresses() {
    let emu = start_with(Config {
        edition: Edition::Jrotc,
        ..Config::local()
    });
    let mut pc = Pc::connect(emu.drone_ports()[0]);
    match ask_retry(&mut pc, DRONE, DataType::Information).1 {
        Packet::Information(i) => assert_eq!(i.model_number, model_number::DRONE_12_DRONE_P3),
        p => panic!("{p:?}"),
    }
    pause_ms(10);
    let (f, _) = ask_retry(&mut pc, DRONE, DataType::Address);
    assert_eq!(f.payload.len(), 5);
}

#[test]
fn addresses_and_cpu_ids_follow_the_seed() {
    let read = |seed| {
        let emu = start_with(Config {
            seed,
            ..Config::local()
        });
        let mut pc = Pc::connect(emu.drone_ports()[0]);
        let a = ask_retry(&mut pc, DRONE, DataType::Address).0.payload;
        pause_ms(10);
        let c = ask_retry(&mut pc, DRONE, DataType::CpuId).0.payload;
        (a, c)
    };
    assert_eq!(read(3), read(3));
    assert_ne!(read(3), read(4));
}
