//! typed payloads: layout picked by data type + length, round trips, raw
//! fallback for unknown data types, errors for payloads that fit nothing.
//! the byte strings come from codrone_edu 2.11's own toArray().

mod common;

use cde_protocol::enums::{CommandType, FlightEvent, ModeFlight, ModeMovement};
use cde_protocol::packets::*;
use cde_protocol::{DataType, DecodeError, DeviceType, FieldValue, LAYOUTS, Packet};
use common::{Rng, hex};

fn decode(dt: DataType, payload: &str) -> Packet {
    Packet::decode(dt.raw(), &hex(payload)).unwrap()
}

#[test]
fn state_from_the_library_decodes_and_encodes_back() {
    let bytes = "12 13 11 03 02 02 01 57";
    let packet = decode(DataType::State, bytes);
    let Packet::State(state) = &packet else {
        panic!("wanted State, got {packet:?}")
    };
    assert_eq!(state.mode_flight, ModeFlight::Flight.raw());
    assert_eq!(state.mode_movement, ModeMovement::Moving.raw());
    assert_eq!(state.control_speed, 2);
    assert_eq!(state.battery, 87);
    assert_eq!(packet.encode(), hex(bytes));
}

#[test]
fn motion_keeps_signed_values() {
    let packet = decode(
        DataType::Motion,
        "f4 ff 03 00 62 00 30 f8 d0 07 00 00 4c ff 2d 00 b3 00",
    );
    let Packet::Motion(m) = packet else {
        panic!("wanted Motion")
    };
    assert_eq!((m.accel_x, m.accel_z), (-12, 98));
    assert_eq!((m.gyro_roll, m.gyro_pitch), (-2000, 2000));
    assert_eq!((m.angle_roll, m.angle_yaw), (-180, 179));
}

#[test]
fn control_position_floats_are_exact() {
    // sendControlPosition(0.5, -0.25, 0, 0.5, 90, 30)
    let packet = decode(
        DataType::Control,
        "00 00 00 3f 00 00 80 be 00 00 00 00 00 00 00 3f 5a 00 1e 00",
    );
    assert_eq!(
        packet,
        Packet::ControlPosition(ControlPosition {
            position_x: 0.5,
            position_y: -0.25,
            position_z: 0.0,
            velocity: 0.5,
            heading: 90,
            rotational_velocity: 30,
        })
    );
}

#[test]
fn control_layout_is_picked_by_length() {
    let names: Vec<_> = [4, 5, 12, 20]
        .iter()
        .map(|&n| Packet::decode(0x10, &vec![0; n]).unwrap().name())
        .collect();
    assert_eq!(
        names,
        [
            "ControlQuad8",
            "ControlQuad8AndRequestData",
            "ControlPosition16",
            "ControlPosition"
        ]
    );
}

#[test]
fn command_layout_is_picked_by_length() {
    let names: Vec<_> = [2, 6, 7, 9]
        .iter()
        .map(|&n| Packet::decode(0x11, &vec![0; n]).unwrap().name())
        .collect();
    assert_eq!(
        names,
        [
            "Command",
            "CommandLightEvent",
            "CommandLightEventColors",
            "CommandLightEventColor"
        ]
    );
}

#[test]
fn light_and_display_layouts_are_picked_by_length() {
    let name = |dt: DataType, n: usize| Packet::decode(dt.raw(), &vec![0; n]).unwrap().name();
    assert_eq!(name(DataType::LightMode, 3), "LightMode");
    assert_eq!(name(DataType::LightMode, 4), "LightModeColors");
    assert_eq!(name(DataType::LightMode, 6), "LightModeColor");
    assert_eq!(name(DataType::LightEvent, 4), "LightEvent");
    assert_eq!(name(DataType::LightEvent, 5), "LightEventColors");
    assert_eq!(name(DataType::LightEvent, 7), "LightEventColor");
    assert_eq!(name(DataType::LightDefault, 6), "LightDefaultColor");
    assert_eq!(name(DataType::DisplayClear, 1), "DisplayClearAll");
    assert_eq!(name(DataType::DisplayClear, 9), "DisplayClear");
    assert_eq!(name(DataType::Pairing, 11), "Pairing");
    assert_eq!(name(DataType::Pairing, 14), "PairingCdep");
    assert_eq!(name(DataType::Address, 16), "Address");
    assert_eq!(name(DataType::Address, 5), "Address");
}

#[test]
fn set_drone_led_is_light_default_with_brightness_in_interval() {
    // set_drone_LED(255, 0, 0, 100)
    let packet = decode(DataType::LightDefault, "22 64 00 ff 00 00");
    assert_eq!(
        packet,
        Packet::LightDefaultColor(LightModeColor {
            mode: LightMode {
                mode: 0x22,
                interval: 100
            },
            color: Color { r: 255, g: 0, b: 0 },
        })
    );
    assert_eq!(packet.data_type(), DataType::LightDefault.raw());
}

#[test]
fn draw_string_keeps_the_text() {
    // sendDisplayDrawString(1, 2, "Hi")
    let packet = decode(DataType::DisplayDrawString, "01 00 02 00 00 00 48 69");
    assert_eq!(
        packet,
        Packet::DisplayDrawString(DisplayDrawString {
            x: 1,
            y: 2,
            font: 0,
            pixel: 0,
            message: b"Hi".to_vec(),
        })
    );
}

#[test]
fn card_list_and_monitor_variable_layouts() {
    let cards = decode(
        DataType::CardList,
        "01 03 02 11 22 33 00 00 00 00 00 00 00 00 00",
    );
    let Packet::CardList(list) = &cards else {
        panic!("wanted CardList")
    };
    assert_eq!(list.card.len(), 12);
    assert_eq!(&list.card[..3], &[0x11, 0x22, 0x33]);

    let monitor = decode(
        DataType::Monitor,
        "02 d2 04 00 00 00 00 00 00 08 04 00 00 c0 3f",
    );
    assert_eq!(
        monitor,
        Packet::Monitor(Monitor {
            header_type: 2,
            system_time: 1234,
            monitor_data_type: 8,
            index: 4,
            data: 1.5f32.to_le_bytes().to_vec(),
        })
    );
}

#[test]
fn wrong_length_for_a_known_type_is_an_error() {
    assert_eq!(
        Packet::decode(0x40, &[0; 7]),
        Err(DecodeError::BadPayload {
            data_type: DataType::State,
            length: 7
        })
    );
    assert!(Packet::decode(0x10, &[0; 3]).is_err());
    assert!(Packet::decode(0x06, &[0; 6]).is_err(), "address is 5 or 16");
    assert!(
        Packet::decode(0x94, &[0; 3]).is_err(),
        "card list needs a card"
    );
    assert!(
        Packet::decode(0x94, &[0; 16]).is_err(),
        "card list max 12 cards"
    );
    assert!(
        Packet::decode(0x0F, &[7, 0, 0]).is_err(),
        "bad monitor header type"
    );
}

#[test]
fn controller_state_from_hardware_is_a_bad_payload_not_a_panic() {
    // 23 byte State reply a real controller sent (docs/hardware-notes.md,
    // 2026-12-08). the library has no layout for it either
    let payload = hex("128009309c0a7c10000000000059771000030000001932");
    assert_eq!(
        Packet::decode(DataType::State.raw(), &payload),
        Err(DecodeError::BadPayload {
            data_type: DataType::State,
            length: 23
        })
    );
}

#[test]
fn unknown_data_type_is_raw_and_keeps_its_bytes() {
    let packet = Packet::decode(0xEE, &[1, 2, 3]).unwrap();
    assert_eq!(
        packet,
        Packet::Raw {
            data_type: 0xEE,
            payload: vec![1, 2, 3]
        }
    );
    assert_eq!(packet.data_type(), 0xEE);
    assert_eq!(packet.encode(), vec![1, 2, 3]);
}

#[test]
fn known_type_without_a_layout_is_raw() {
    for dt in [
        DataType::Battery,
        DataType::Battle,
        DataType::NavigationTarget,
    ] {
        assert!(!Packet::has_layout(dt));
        let packet = Packet::decode(dt.raw(), &[9; 4]).unwrap();
        assert!(matches!(packet, Packet::Raw { .. }), "{dt:?}");
    }
    assert!(Packet::has_layout(DataType::State));
}

#[test]
fn to_frame_sets_ids_and_payload() {
    let packet = Packet::Command(Command {
        command_type: CommandType::FlightEvent.raw(),
        option: FlightEvent::TakeOff.raw(),
    });
    let frame = packet.to_frame(DeviceType::Base, DeviceType::Drone);
    // sendTakeOff()
    assert_eq!(
        frame.encode().unwrap(),
        hex("0a 55 11 02 70 10 07 11 36 81")
    );
    assert_eq!(frame.packet().unwrap(), packet);
}

#[test]
fn fields_follow_wire_order_with_library_names() {
    let packet = Packet::Buzzer(Buzzer {
        mode: 5,
        value: 440,
        time: 10,
    });
    assert_eq!(
        packet.fields(),
        vec![
            ("mode", FieldValue::Int(5)),
            ("value", FieldValue::Int(440)),
            ("time", FieldValue::Int(10)),
        ]
    );
}

#[test]
fn layout_sizes_match_the_library_get_size() {
    let size = |name: &str| {
        let l = LAYOUTS.iter().find(|l| l.name == name).unwrap();
        (l.min_len, l.max_len)
    };
    assert_eq!(size("State"), (8, 8));
    assert_eq!(size("ControlPosition"), (20, 20));
    assert_eq!(size("Information"), (13, 13));
    assert_eq!(size("Count"), (14, 14));
    assert_eq!(size("CardClassify"), (39, 39));
    assert_eq!(size("CardColor"), (19, 19));
    assert_eq!(size("LightIndividual"), (17, 17));
    assert_eq!(size("InformationAssembledForController"), (18, 18));
    assert_eq!(size("DisplayDrawString").0, 6);
    assert_eq!(size("DisplayDrawStringAlign").0, 9);
    assert_eq!(size("CardList"), (4, 15));
}

#[test]
fn every_layout_round_trips_random_payloads() {
    let mut rng = Rng::new(0x5EED);
    for layout in LAYOUTS {
        let mut decoded = 0;
        for _ in 0..50 {
            let max = layout.max_len.min(cde_protocol::MAX_PAYLOAD);
            let len = layout.min_len + rng.below(max - layout.min_len + 1);
            let payload = rng.bytes(len);
            if let Some(packet) = (layout.decode)(&payload) {
                decoded += 1;
                assert_eq!(packet.encode(), payload, "{layout:?}");
                assert_eq!(packet.data_type(), layout.data_type.raw());
                // compare bytes, random floats can be NaN and NaN != NaN
                let again = Packet::decode(packet.data_type(), &payload).unwrap();
                assert_eq!(again.name(), packet.name());
                assert_eq!(again.encode(), payload);
            }
        }
        assert!(decoded > 0, "{layout:?} never decoded");
    }
}

#[test]
fn each_data_type_has_no_overlapping_layouts() {
    for a in LAYOUTS {
        for b in LAYOUTS {
            if a.name != b.name && a.data_type == b.data_type {
                let overlap = a.min_len <= b.max_len && b.min_len <= a.max_len;
                assert!(!overlap, "{a:?} overlaps {b:?}");
            }
        }
    }
}
