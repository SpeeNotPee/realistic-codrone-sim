//! fuzz style tests with a seeded xorshift prng (std only, no proptest or
//! cargo-fuzz): random bytes never panic and never vanish silently, random
//! valid packets round trip, single bit corruption is always caught.

mod common;

use std::time::Duration;

use cde_protocol::{DecodeEvent, Decoder, Frame, FrameError, LAYOUTS, MAX_PAYLOAD, Packet};
use common::{Rng, accounted_bytes, frames};

/// a random payload that fits one of the layouts
fn random_packet(rng: &mut Rng) -> Packet {
    loop {
        let layout = &LAYOUTS[rng.below(LAYOUTS.len())];
        let max = layout.max_len.min(MAX_PAYLOAD);
        let len = layout.min_len + rng.below(max - layout.min_len + 1);
        if let Some(packet) = (layout.decode)(&rng.bytes(len)) {
            return packet;
        }
    }
}

fn random_frame(rng: &mut Rng) -> Frame {
    let packet = random_packet(rng);
    Frame {
        data_type: packet.data_type(),
        from: rng.byte(),
        to: rng.byte(),
        payload: packet.encode(),
    }
}

/// feeds `bytes` in random sized chunks, then finishes the stream
fn decode_chunked(rng: &mut Rng, bytes: &[u8]) -> Vec<DecodeEvent> {
    let mut d = Decoder::new();
    let mut events = Vec::new();
    let mut rest = bytes;
    while !rest.is_empty() {
        let n = 1 + rng.below(rest.len().min(40));
        events.extend(d.push(&rest[..n]));
        rest = &rest[n..];
    }
    events.extend(d.finish());
    events
}

/// random bytes, heavy on the sync bytes so the start logic gets exercised
fn noisy_bytes(rng: &mut Rng, n: usize) -> Vec<u8> {
    (0..n)
        .map(|_| match rng.below(4) {
            0 => 0x0A,
            1 => 0x55,
            _ => rng.byte(),
        })
        .collect()
}

#[test]
fn random_bytes_never_panic_and_every_byte_is_accounted() {
    let mut rng = Rng::new(1);
    for _ in 0..2000 {
        let n = rng.below(600);
        let bytes = if rng.below(2) == 0 {
            rng.bytes(n)
        } else {
            noisy_bytes(&mut rng, n)
        };
        let events = decode_chunked(&mut rng, &bytes);
        assert_eq!(accounted_bytes(&events), bytes.len());
    }
}

#[test]
fn random_bytes_with_a_clock_never_panic() {
    let mut rng = Rng::new(2);
    for _ in 0..500 {
        let bytes = noisy_bytes(&mut rng, 400);
        let mut d = Decoder::new();
        let mut now = Duration::ZERO;
        let mut events = Vec::new();
        for chunk in bytes.chunks(1 + rng.below(20)) {
            now += Duration::from_millis(rng.below(400) as u64);
            events.extend(d.push_at(now, chunk));
        }
        events.extend(d.finish());
        assert_eq!(accounted_bytes(&events), bytes.len());
    }
}

#[test]
fn random_payloads_never_panic_packet_decode() {
    let mut rng = Rng::new(3);
    for data_type in 0..=255u8 {
        for _ in 0..40 {
            let len = rng.below(MAX_PAYLOAD + 12);
            let payload = rng.bytes(len);
            // anything that decodes must encode back to the same bytes
            if let Ok(packet) = Packet::decode(data_type, &payload) {
                assert_eq!(packet.encode(), payload, "data type {data_type:#04x}");
                assert_eq!(packet.data_type(), data_type);
            }
        }
    }
}

#[test]
fn random_valid_frames_round_trip_through_encoder_and_decoder() {
    let mut rng = Rng::new(4);
    for _ in 0..200 {
        let sent: Vec<Frame> = (0..1 + rng.below(12))
            .map(|_| random_frame(&mut rng))
            .collect();
        let wire: Vec<u8> = sent.iter().flat_map(|f| f.encode().unwrap()).collect();
        let events = decode_chunked(&mut rng, &wire);
        assert_eq!(frames(&events), sent);
        for frame in &sent {
            let packet = frame.packet().unwrap();
            assert_eq!(packet.encode(), frame.payload);
        }
    }
}

#[test]
fn single_bit_corruption_is_always_detected() {
    let mut rng = Rng::new(5);
    let mut crc_caught = 0;
    for _ in 0..150 {
        let wire = random_frame(&mut rng).encode().unwrap();
        for bit in 0..wire.len() * 8 {
            let mut bad = wire.clone();
            bad[bit / 8] ^= 1 << (bit % 8);
            let mut d = Decoder::new();
            let mut events = d.push(&bad);
            events.extend(d.finish());
            assert!(frames(&events).is_empty(), "bit {bit} slipped through");
            assert_eq!(accounted_bytes(&events), bad.len());

            // outside the start and length bytes the crc itself must catch it
            let byte = bit / 8;
            if byte >= 2 && byte != 3 {
                let caught = events
                    .iter()
                    .any(|e| matches!(e, DecodeEvent::Error(FrameError::BadCrc { .. })));
                assert!(caught, "bit {bit} not a crc error: {events:?}");
                crc_caught += 1;
            }
        }
    }
    assert!(crc_caught > 10_000);
}
