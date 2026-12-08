//! crc16 checks: the standard check value plus frames captured from the real
//! codrone_edu 2.11 library (Drone.send* with a fake serial port).

use cde_protocol::{crc16, crc16_update};

fn hex(s: &str) -> Vec<u8> {
    s.split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect()
}

#[test]
fn check_value_matches_crc16_xmodem() {
    assert_eq!(crc16(b"123456789"), 0x31C3);
}

#[test]
fn empty_input_is_zero() {
    assert_eq!(crc16(&[]), 0);
}

#[test]
fn update_in_pieces_equals_one_shot() {
    let data = b"codrone edu header and payload";
    let (a, b) = data.split_at(7);
    assert_eq!(crc16_update(crc16(a), b), crc16(data));
}

// each frame: 0a 55 | header(4) payload | crc lo hi
fn assert_library_frame(frame: &str) {
    let bytes = hex(frame);
    let body = &bytes[2..bytes.len() - 2];
    let crc = u16::from_le_bytes([bytes[bytes.len() - 2], bytes[bytes.len() - 1]]);
    assert_eq!(crc16(body), crc, "frame {frame}");
}

#[test]
fn matches_frames_built_by_the_library() {
    // sendControl(1, -2, 3, -100)
    assert_library_frame("0a 55 10 04 70 10 01 fe 03 9c 35 24");
    // sendCommand(CommandType.ModeController, 0x80)
    assert_library_frame("0a 55 11 02 70 10 0a 80 f2 64");
    // sendControlPosition(0.5, -0.25, 0, 0.5, 90, 30)
    assert_library_frame(
        "0a 55 10 14 70 10 00 00 00 3f 00 00 80 be 00 00 00 00 00 00 00 3f 5a 00 1e 00 21 a6",
    );
    // sendDisplayDrawString(1, 2, "Hi")
    assert_library_frame("0a 55 86 08 70 20 01 00 02 00 00 00 48 69 15 ce");
    // set_drone_LED(255, 0, 0, 100)
    assert_library_frame("0a 55 23 06 70 10 22 64 00 ff 00 00 cc b4");
    // start_drone_buzzer(Note.C4), sent from Tester (0xa0)
    assert_library_frame("0a 55 62 05 a0 10 03 24 00 ff ff 15 a7");
}
