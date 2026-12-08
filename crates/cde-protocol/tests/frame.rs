//! frame encoding and the id tables, checked against bytes the real
//! codrone_edu 2.11 library wrote (Drone.send* with a fake serial port).

use cde_protocol::{DataType, DeviceType, EncodeError, Frame, MAX_PAYLOAD};

fn hex(s: &str) -> Vec<u8> {
    s.split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect()
}

#[test]
fn encodes_control_like_the_library() {
    // sendControl(1, -2, 3, -100)
    let frame = Frame::new(
        DataType::Control,
        DeviceType::Base,
        DeviceType::Drone,
        vec![0x01, 0xFE, 0x03, 0x9C],
    );
    assert_eq!(
        frame.encode().unwrap(),
        hex("0a 55 10 04 70 10 01 fe 03 9c 35 24")
    );
}

#[test]
fn encodes_tester_buzzer_like_the_library() {
    // start_drone_buzzer(Note.C4): from Tester, mode Scale, value 0x24, time 65535
    let frame = Frame::new(
        DataType::Buzzer,
        DeviceType::Tester,
        DeviceType::Drone,
        hex("03 24 00 ff ff"),
    );
    assert_eq!(
        frame.encode().unwrap(),
        hex("0a 55 62 05 a0 10 03 24 00 ff ff 15 a7")
    );
}

#[test]
fn empty_payload_is_just_header_and_crc() {
    let frame = Frame::new(DataType::Ping, DeviceType::Base, DeviceType::Drone, vec![]);
    let bytes = frame.encode().unwrap();
    assert_eq!(bytes.len(), 8);
    assert_eq!(&bytes[..6], &[0x0A, 0x55, 0x01, 0x00, 0x70, 0x10]);
}

#[test]
fn header_carries_the_payload_length() {
    let frame = Frame::new(
        DataType::State,
        DeviceType::Drone,
        DeviceType::Base,
        vec![0; 8],
    );
    assert_eq!(frame.header(), [0x40, 8, 0x10, 0x70]);
}

#[test]
fn max_payload_encodes_one_more_does_not() {
    let ok = Frame::new(
        DataType::Message,
        DeviceType::Base,
        DeviceType::Controller,
        vec![b'a'; MAX_PAYLOAD],
    );
    assert_eq!(ok.encode().unwrap().len(), MAX_PAYLOAD + 8);

    let too_long = Frame {
        payload: vec![b'a'; MAX_PAYLOAD + 1],
        ..ok
    };
    assert_eq!(
        too_long.encode(),
        Err(EncodeError::TooLong {
            length: MAX_PAYLOAD + 1
        })
    );
}

#[test]
fn raw_ids_map_back_to_known_types() {
    let frame = Frame {
        data_type: 0x40,
        from: 0x10,
        to: 0x70,
        payload: vec![],
    };
    assert_eq!(frame.data_type(), Some(DataType::State));
    assert_eq!(frame.from_device(), Some(DeviceType::Drone));
    assert_eq!(frame.to_device(), Some(DeviceType::Base));
}

#[test]
fn unknown_ids_are_none_not_a_panic() {
    let frame = Frame {
        data_type: 0xEE,
        from: 0x99,
        to: 0x01,
        payload: vec![],
    };
    assert_eq!(frame.data_type(), None);
    assert_eq!(frame.from_device(), None);
    assert_eq!(frame.to_device(), None);
}

#[test]
fn data_type_table_has_all_85_library_values() {
    assert_eq!(DataType::ALL.len(), 85);
    for &dt in DataType::ALL {
        assert_eq!(DataType::from_raw(dt.raw()), Some(dt));
    }
    assert_eq!(DataType::from_raw(0x18), None);
    assert_eq!(DataType::CpuId.raw(), 0x1E);
    assert_eq!(DataType::LedIndividual.raw(), 0x27);
    assert_eq!(DataType::EndOfType.raw(), 0xDC);
}

#[test]
fn device_ids_match_system_py() {
    assert_eq!(DeviceType::ALL.len(), 18);
    assert_eq!(DeviceType::Drone.raw(), 0x10);
    assert_eq!(DeviceType::Controller.raw(), 0x20);
    assert_eq!(DeviceType::Base.raw(), 0x70);
    assert_eq!(DeviceType::Tester.raw(), 0xA0);
    assert_eq!(DeviceType::from_raw(0xFF), Some(DeviceType::Broadcasting));
    assert_eq!(DeviceType::Drone.name(), "Drone");
}
