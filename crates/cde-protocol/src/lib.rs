//! codrone packet framing, crc16 and the packet types `codrone_edu` uses.
//! has to stay byte exact with the real library, see docs/protocol.md.
//!
//! layers, bottom up:
//! - `crc`: the crc16 at the end of every frame
//! - `frame`: start bytes, header, payload, crc
//! - `decoder`: byte stream in, frames and error events out
//! - `packets` + `packet`: typed payloads and the `Packet` enum
//! - `ids` + `enums`: data types, device ids and the protocol enums

#[macro_use]
mod macros;

pub mod crc;
pub mod decoder;
pub mod enums;
pub mod frame;
pub mod ids;
pub mod packet;
pub mod packets;
pub mod wire;

pub use crc::{crc16, crc16_update};
pub use decoder::{DecodeEvent, Decoder, FrameError};
pub use frame::{EncodeError, Frame, MAX_PAYLOAD};
pub use ids::{DataType, DeviceType};
pub use packet::{DecodeError, LAYOUTS, Layout, Packet};
pub use wire::{FieldValue, Payload};
