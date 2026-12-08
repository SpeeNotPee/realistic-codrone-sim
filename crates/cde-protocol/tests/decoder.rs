//! decoder robustness: chunk splits, garbage, corruption, truncation and the
//! 600 ms frame timeout, following codrone_edu's receiver.py.

mod common;

use std::time::Duration;

use cde_protocol::{DataType, DecodeEvent, Decoder, DeviceType, Frame, FrameError};
use common::{accounted_bytes, errors, frames, state_frame, wire};

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn two_frames() -> (Vec<Frame>, Vec<u8>) {
    let a = state_frame(0x11);
    let b = Frame::new(
        DataType::Control,
        DeviceType::Base,
        DeviceType::Drone,
        vec![1, 2, 3, 4],
    );
    let mut bytes = wire(&a);
    bytes.extend(wire(&b));
    (vec![a, b], bytes)
}

#[test]
fn decodes_a_single_frame() {
    let frame = state_frame(7);
    let events = Decoder::new().push(&wire(&frame));
    assert_eq!(events, vec![DecodeEvent::Frame(frame)]);
}

#[test]
fn decodes_back_to_back_frames() {
    let (expected, bytes) = two_frames();
    let events = Decoder::new().push(&bytes);
    assert_eq!(frames(&events), expected);
    assert!(errors(&events).is_empty());
}

#[test]
fn every_split_point_gives_the_same_frames() {
    let (expected, bytes) = two_frames();
    for cut in 0..=bytes.len() {
        let mut d = Decoder::new();
        let mut events = d.push(&bytes[..cut]);
        events.extend(d.push(&bytes[cut..]));
        assert_eq!(frames(&events), expected, "cut at {cut}");
    }
}

#[test]
fn byte_at_a_time_gives_the_same_frames() {
    let (expected, bytes) = two_frames();
    let mut d = Decoder::new();
    let events: Vec<_> = bytes.iter().flat_map(|b| d.push(&[*b])).collect();
    assert_eq!(frames(&events), expected);
}

#[test]
fn zero_length_payload_is_a_frame() {
    let frame = Frame::new(DataType::Ping, DeviceType::Base, DeviceType::Drone, vec![]);
    assert_eq!(
        Decoder::new().push(&wire(&frame)),
        vec![DecodeEvent::Frame(frame)]
    );
}

#[test]
fn leading_garbage_is_reported_then_the_frame_decodes() {
    let frame = state_frame(1);
    let mut bytes = vec![0x00, 0xFF, 0x55, 0x13];
    bytes.extend(wire(&frame));
    let events = Decoder::new().push(&bytes);
    assert_eq!(
        events,
        vec![
            DecodeEvent::Error(FrameError::Skipped { count: 4 }),
            DecodeEvent::Frame(frame),
        ]
    );
}

#[test]
fn trailing_garbage_is_reported_by_finish() {
    let mut d = Decoder::new();
    let events = d.push(&[0x01, 0x02, 0x03]);
    assert!(events.is_empty());
    assert_eq!(
        d.finish(),
        vec![DecodeEvent::Error(FrameError::Skipped { count: 3 })]
    );
    assert!(d.finish().is_empty(), "finish resets");
}

#[test]
fn bad_crc_is_reported_and_the_next_frame_still_decodes() {
    let good = state_frame(2);
    let mut bad = wire(&state_frame(3));
    let last = bad.len() - 1;
    bad[last] ^= 0x01;
    let mut bytes = bad.clone();
    bytes.extend(wire(&good));

    let events = Decoder::new().push(&bytes);
    let errs = errors(&events);
    assert_eq!(errs.len(), 1);
    match &errs[0] {
        FrameError::BadCrc {
            data_type,
            length,
            received,
            calculated,
            ..
        } => {
            assert_eq!(*data_type, 0x40);
            assert_eq!(*length, 8);
            assert_ne!(received, calculated);
        }
        other => panic!("wanted BadCrc, got {other:?}"),
    }
    assert_eq!(frames(&events), vec![good]);
}

#[test]
fn corrupt_payload_byte_is_a_crc_error() {
    let mut bytes = wire(&state_frame(4));
    bytes[8] ^= 0x80;
    let events = Decoder::new().push(&bytes);
    assert!(frames(&events).is_empty());
    assert!(matches!(errors(&events)[..], [FrameError::BadCrc { .. }]));
}

#[test]
fn length_over_128_is_dropped_at_the_length_byte() {
    // like receiver.py, the from/to bytes after a bad length get hunted again
    let good = state_frame(5);
    let mut bytes = vec![0x0A, 0x55, 0x05, 129, 0x70, 0x20];
    bytes.extend(wire(&good));
    let events = Decoder::new().push(&bytes);
    assert_eq!(
        events,
        vec![
            DecodeEvent::Error(FrameError::TooLong {
                data_type: 0x05,
                length: 129
            }),
            DecodeEvent::Error(FrameError::Skipped { count: 2 }),
            DecodeEvent::Frame(good),
        ]
    );
}

#[test]
fn length_128_is_accepted() {
    let frame = Frame::new(
        DataType::Message,
        DeviceType::Base,
        DeviceType::Controller,
        vec![b'x'; 128],
    );
    assert_eq!(
        Decoder::new().push(&wire(&frame)),
        vec![DecodeEvent::Frame(frame)]
    );
}

#[test]
fn broken_sync_byte_is_tried_again_as_a_start() {
    // receiver.py would lose this frame (it eats the second 0x0A), we keep it
    let frame = state_frame(6);
    let mut bytes = vec![0x0A];
    bytes.extend(wire(&frame));
    let events = Decoder::new().push(&bytes);
    assert_eq!(
        events,
        vec![
            DecodeEvent::Error(FrameError::Skipped { count: 1 }),
            DecodeEvent::Frame(frame),
        ]
    );
}

#[test]
fn unknown_data_type_and_devices_still_come_out_as_frames() {
    let frame = Frame {
        data_type: 0xEE,
        from: 0x99,
        to: 0x01,
        payload: vec![9, 9],
    };
    assert_eq!(
        Decoder::new().push(&wire(&frame)),
        vec![DecodeEvent::Frame(frame)]
    );
}

#[test]
fn truncated_frame_at_end_is_reported_by_finish() {
    let bytes = wire(&state_frame(8));
    let mut d = Decoder::new();
    assert!(d.push(&bytes[..9]).is_empty());
    assert_eq!(
        d.finish(),
        vec![DecodeEvent::Error(FrameError::Truncated { received: 9 })]
    );
}

#[test]
fn frame_finished_within_600ms_is_fine() {
    let frame = state_frame(9);
    let bytes = wire(&frame);
    let mut d = Decoder::new();
    let mut events = d.push_at(ms(1000), &bytes[..5]);
    events.extend(d.push_at(ms(1600), &bytes[5..]));
    assert_eq!(events, vec![DecodeEvent::Frame(frame)]);
}

#[test]
fn stalled_frame_times_out_and_the_next_frame_decodes() {
    let stalled = wire(&state_frame(10));
    let next = state_frame(11);
    let mut d = Decoder::new();
    assert!(d.push_at(ms(0), &stalled[..7]).is_empty());
    let events = d.push_at(ms(601), &wire(&next));
    assert_eq!(
        events,
        vec![
            DecodeEvent::Error(FrameError::Timeout { received: 7 }),
            DecodeEvent::Frame(next),
        ]
    );
}

#[test]
fn push_without_a_clock_never_times_out() {
    let frame = state_frame(12);
    let bytes = wire(&frame);
    let mut d = Decoder::new();
    let mut events = d.push(&bytes[..3]);
    events.extend(d.push(&bytes[3..]));
    assert_eq!(events, vec![DecodeEvent::Frame(frame)]);
}

#[test]
fn truncated_frame_swallows_following_bytes_until_crc_fails() {
    // same as receiver.py: a short frame eats what comes next as payload
    let short = &wire(&state_frame(13))[..6];
    let mut bytes = short.to_vec();
    bytes.extend(vec![0x00; 10]);
    bytes.extend(wire(&state_frame(14)));
    let events = Decoder::new().push(&bytes);
    assert!(matches!(errors(&events)[0], FrameError::BadCrc { .. }));
    assert_eq!(frames(&events), vec![state_frame(14)]);
}

#[test]
fn every_byte_is_accounted_for() {
    let (_, good) = two_frames();
    let mut bytes = vec![0x42, 0x0A, 0x0A];
    bytes.extend(&good[..5]);
    bytes.extend(&good);
    bytes.extend([0x0A, 0x55, 0x40, 200, 1, 2]);
    let mut d = Decoder::new();
    let mut events = d.push(&bytes);
    events.extend(d.finish());
    assert_eq!(accounted_bytes(&events), bytes.len());
}
