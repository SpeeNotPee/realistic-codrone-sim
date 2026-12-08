//! helpers shared by the integration tests: hex, frame builders, a seeded
//! xorshift prng (std only, no proptest) and a tiny json reader for fixtures.

#![allow(dead_code)]

use cde_protocol::{DataType, DecodeEvent, DeviceType, Frame, FrameError};

pub mod json;

/// "0a 55 10" or "0a5510" into bytes
pub fn hex(s: &str) -> Vec<u8> {
    let clean: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    (0..clean.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&clean[i..i + 2], 16).unwrap())
        .collect()
}

pub fn to_hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// a state frame from the drone, payload filled with `fill`
pub fn state_frame(fill: u8) -> Frame {
    Frame::new(
        DataType::State,
        DeviceType::Drone,
        DeviceType::Base,
        vec![fill; 8],
    )
}

pub fn wire(frame: &Frame) -> Vec<u8> {
    frame.encode().unwrap()
}

pub fn frames(events: &[DecodeEvent]) -> Vec<Frame> {
    events
        .iter()
        .filter_map(|e| match e {
            DecodeEvent::Frame(f) => Some(f.clone()),
            DecodeEvent::Error(_) => None,
        })
        .collect()
}

pub fn errors(events: &[DecodeEvent]) -> Vec<FrameError> {
    events
        .iter()
        .filter_map(|e| match e {
            DecodeEvent::Error(err) => Some(err.clone()),
            DecodeEvent::Frame(_) => None,
        })
        .collect()
}

/// every input byte ends up in a frame or in an error, nothing vanishes
pub fn accounted_bytes(events: &[DecodeEvent]) -> usize {
    events
        .iter()
        .map(|e| match e {
            DecodeEvent::Frame(f) => f.payload.len() + 8,
            DecodeEvent::Error(err) => err.bytes_dropped(),
        })
        .sum()
}

/// xorshift64*, plenty for fuzz style tests and fully reproducible
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.max(1))
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    pub fn byte(&mut self) -> u8 {
        (self.next_u64() >> 56) as u8
    }

    /// 0..n
    pub fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }

    pub fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.byte()).collect()
    }
}
