//! one codrone frame on the wire, all numbers little endian:
//!
//!   +------+------+-----------+--------+------+----+-----------+--------+--------+
//!   | 0x0A | 0x55 | data_type | length | from | to | payload.. | crc lo | crc hi |
//!   +------+------+-----------+--------+------+----+-----------+--------+--------+
//!
//! the crc16 covers the 4 header bytes and the payload, not the start bytes.

use std::fmt;

use crate::crc::crc16_update;
use crate::ids::{DataType, DeviceType};

/// the two sync bytes every frame starts with
pub const START: [u8; 2] = [0x0A, 0x55];
/// data_type, length, from, to
pub const HEADER_LEN: usize = 4;
/// receiver.py drops frames whose length byte is above this
pub const MAX_PAYLOAD: usize = 128;
/// start + header + crc
pub const OVERHEAD: usize = START.len() + HEADER_LEN + 2;

/// a frame with raw ids, so unknown data types and devices survive for logging
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub data_type: u8,
    pub from: u8,
    pub to: u8,
    pub payload: Vec<u8>,
}

/// why a frame couldn't be encoded
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EncodeError {
    /// payload longer than MAX_PAYLOAD, the library would throw it away
    TooLong { length: usize },
}

impl fmt::Display for EncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EncodeError::TooLong { length } => {
                write!(f, "payload is {length} bytes, max is {MAX_PAYLOAD}")
            }
        }
    }
}

impl std::error::Error for EncodeError {}

impl Frame {
    /// frame with known ids
    pub fn new(data_type: DataType, from: DeviceType, to: DeviceType, payload: Vec<u8>) -> Frame {
        Frame {
            data_type: data_type.raw(),
            from: from.raw(),
            to: to.raw(),
            payload,
        }
    }

    /// full wire bytes: start, header, payload, crc
    pub fn encode(&self) -> Result<Vec<u8>, EncodeError> {
        if self.payload.len() > MAX_PAYLOAD {
            return Err(EncodeError::TooLong {
                length: self.payload.len(),
            });
        }
        let header = self.header();
        let crc = crc16_update(crc16_update(0, &header), &self.payload);

        let mut out = Vec::with_capacity(OVERHEAD + self.payload.len());
        out.extend_from_slice(&START);
        out.extend_from_slice(&header);
        out.extend_from_slice(&self.payload);
        out.extend_from_slice(&crc.to_le_bytes());
        Ok(out)
    }

    /// the header bytes as sent (length included). only meaningful for
    /// payloads up to 255 bytes, encode() refuses anything over MAX_PAYLOAD
    pub fn header(&self) -> [u8; HEADER_LEN] {
        let length = self.payload.len().min(u8::MAX as usize) as u8;
        [self.data_type, length, self.from, self.to]
    }

    /// data type if it's one the library knows
    pub fn data_type(&self) -> Option<DataType> {
        DataType::from_raw(self.data_type)
    }

    /// sender if it's a known device id
    pub fn from_device(&self) -> Option<DeviceType> {
        DeviceType::from_raw(self.from)
    }

    /// receiver if it's a known device id
    pub fn to_device(&self) -> Option<DeviceType> {
        DeviceType::from_raw(self.to)
    }
}
