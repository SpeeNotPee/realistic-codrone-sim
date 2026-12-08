//! streaming frame decoder. feed it byte chunks of any size as they come off
//! the serial port or socket; it hands back whole frames and reports every
//! dropped byte as an error event, never silently.
//!
//! follows codrone_edu's receiver.py: hunt for 0x0A 0x55, read the 4 byte
//! header, reject a length over 128 right at the length byte, read the
//! payload, check the crc, and give up on a frame that takes longer than
//! 600 ms from its first byte. on purpose it differs in three places
//! (docs/protocol.md has the details):
//! - unknown data types and device ids are kept, so the emulator can log them
//! - a byte that breaks the sync (0x0A then not 0x55) is looked at again as a
//!   possible start, receiver.py throws it away
//! - same for the byte that trips the 600 ms timeout

use std::fmt;
use std::time::Duration;

use crate::crc::crc16_update;
use crate::frame::{Frame, HEADER_LEN, MAX_PAYLOAD, OVERHEAD, START};

/// receiver.py gives a frame this long from its first byte
pub const FRAME_TIMEOUT: Duration = Duration::from_millis(600);

/// what came out of the byte stream
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodeEvent {
    Frame(Frame),
    Error(FrameError),
}

/// bytes that didn't make it into a frame, and why
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    /// bytes thrown away while looking for the 0x0A 0x55 start
    Skipped { count: usize },
    /// length byte over MAX_PAYLOAD, dropped at the length byte like receiver.py
    TooLong { data_type: u8, length: u8 },
    /// crc mismatch, the whole frame is dropped
    BadCrc {
        data_type: u8,
        from: u8,
        to: u8,
        length: u8,
        received: u16,
        calculated: u16,
    },
    /// a frame started but wasn't finished within FRAME_TIMEOUT
    Timeout { received: usize },
    /// the stream ended in the middle of a frame (only from finish())
    Truncated { received: usize },
}

impl FrameError {
    /// how many input bytes this error threw away
    pub fn bytes_dropped(&self) -> usize {
        match self {
            FrameError::Skipped { count } => *count,
            // 0x0A 0x55 data_type length
            FrameError::TooLong { .. } => 4,
            FrameError::BadCrc { length, .. } => OVERHEAD + *length as usize,
            FrameError::Timeout { received } | FrameError::Truncated { received } => *received,
        }
    }
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for FrameError {}

// where we are inside a frame
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Stage {
    /// looking for 0x0A
    #[default]
    Hunt,
    /// got 0x0A, want 0x55
    Sync,
    /// reading the 4 header bytes
    Header,
    Payload,
    /// reading the 2 crc bytes
    Crc,
}

/// byte at a time state machine, see the module comment
#[derive(Debug, Default)]
pub struct Decoder {
    stage: Stage,
    /// garbage bytes not reported yet
    skipped: usize,
    header: Vec<u8>,
    payload: Vec<u8>,
    crc: Vec<u8>,
    /// when the 0x0A of the current frame arrived
    started: Duration,
    /// latest time we were given, push() reuses it
    now: Duration,
}

impl Decoder {
    pub fn new() -> Decoder {
        Decoder::default()
    }

    /// feeds bytes without a clock, so frames never time out
    pub fn push(&mut self, bytes: &[u8]) -> Vec<DecodeEvent> {
        self.push_at(self.now, bytes)
    }

    /// feeds bytes that arrived at `now` (any monotonic clock, real or sim)
    pub fn push_at(&mut self, now: Duration, bytes: &[u8]) -> Vec<DecodeEvent> {
        self.now = now;
        let mut out = Vec::new();
        for &byte in bytes {
            self.step(byte, &mut out);
        }
        out
    }

    /// end of stream: reports skipped bytes still pending and a half read frame
    pub fn finish(&mut self) -> Vec<DecodeEvent> {
        let mut out = Vec::new();
        self.flush_skipped(&mut out);
        if self.stage != Stage::Hunt {
            let received = self.received();
            self.reset();
            out.push(DecodeEvent::Error(FrameError::Truncated { received }));
        }
        out
    }

    fn step(&mut self, byte: u8, out: &mut Vec<DecodeEvent>) {
        if self.stage != Stage::Hunt && self.now.saturating_sub(self.started) > FRAME_TIMEOUT {
            let received = self.received();
            self.reset();
            out.push(DecodeEvent::Error(FrameError::Timeout { received }));
        }
        match self.stage {
            Stage::Hunt => self.hunt(byte, out),
            Stage::Sync => self.sync(byte, out),
            Stage::Header => self.header_byte(byte, out),
            Stage::Payload => self.payload_byte(byte),
            Stage::Crc => self.crc_byte(byte, out),
        }
    }

    fn hunt(&mut self, byte: u8, out: &mut Vec<DecodeEvent>) {
        if byte == START[0] {
            self.flush_skipped(out);
            self.stage = Stage::Sync;
            self.started = self.now;
        } else {
            self.skipped += 1;
        }
    }

    fn sync(&mut self, byte: u8, out: &mut Vec<DecodeEvent>) {
        if byte == START[1] {
            self.stage = Stage::Header;
        } else {
            // the 0x0A was garbage, but this byte might start a real frame
            self.reset();
            self.skipped += 1;
            self.hunt(byte, out);
        }
    }

    fn header_byte(&mut self, byte: u8, out: &mut Vec<DecodeEvent>) {
        self.header.push(byte);
        if self.header.len() == 2 && self.length() > MAX_PAYLOAD {
            let err = FrameError::TooLong {
                data_type: self.header[0],
                length: self.header[1],
            };
            self.reset();
            out.push(DecodeEvent::Error(err));
        } else if self.header.len() == HEADER_LEN {
            self.stage = if self.length() == 0 {
                Stage::Crc
            } else {
                Stage::Payload
            };
        }
    }

    fn payload_byte(&mut self, byte: u8) {
        self.payload.push(byte);
        if self.payload.len() == self.length() {
            self.stage = Stage::Crc;
        }
    }

    fn crc_byte(&mut self, byte: u8, out: &mut Vec<DecodeEvent>) {
        self.crc.push(byte);
        if self.crc.len() < 2 {
            return;
        }
        let received = u16::from_le_bytes([self.crc[0], self.crc[1]]);
        let calculated = crc16_update(crc16_update(0, &self.header), &self.payload);
        let [data_type, length, from, to] = [
            self.header[0],
            self.header[1],
            self.header[2],
            self.header[3],
        ];
        let payload = std::mem::take(&mut self.payload);
        self.reset();
        let event = if received == calculated {
            DecodeEvent::Frame(Frame {
                data_type,
                from,
                to,
                payload,
            })
        } else {
            DecodeEvent::Error(FrameError::BadCrc {
                data_type,
                from,
                to,
                length,
                received,
                calculated,
            })
        };
        out.push(event);
    }

    fn length(&self) -> usize {
        self.header.get(1).copied().unwrap_or(0) as usize
    }

    // bytes of the current partial frame, start bytes included
    fn received(&self) -> usize {
        let start = match self.stage {
            Stage::Hunt => 0,
            Stage::Sync => 1,
            _ => 2,
        };
        start + self.header.len() + self.payload.len() + self.crc.len()
    }

    fn flush_skipped(&mut self, out: &mut Vec<DecodeEvent>) {
        if self.skipped > 0 {
            out.push(DecodeEvent::Error(FrameError::Skipped {
                count: self.skipped,
            }));
            self.skipped = 0;
        }
    }

    // back to hunting, keeps the skipped counter and the clock
    fn reset(&mut self) {
        self.stage = Stage::Hunt;
        self.header.clear();
        self.payload.clear();
        self.crc.clear();
    }
}
