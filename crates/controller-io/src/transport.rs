//! the byte pipe to a physical controller, behind a small trait so the
//! protocol code runs the same against the real serial port and the strict
//! fake controller in the tests. writes only happen through `SafeWriter`,
//! which takes `SafePacket`s and checks every finished frame again.

use crate::safe::{self, Refused, SafePacket};
use std::io;
use std::time::Duration;

/// a raw byte pipe (serial port, fake)
pub trait Transport: Send {
    /// write every byte or fail
    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()>;
    /// read what's there, waiting at most `timeout`. Ok(0) = nothing came
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

/// why a send failed
#[derive(Debug)]
pub enum SendError {
    Refused(Refused),
    Io(io::Error),
}

impl std::fmt::Display for SendError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SendError::Refused(r) => r.fmt(f),
            SendError::Io(e) => write!(f, "write failed: {e}"),
        }
    }
}

impl std::error::Error for SendError {}

/// the only writer the controller code gets: allowlisted packets only
pub struct SafeWriter<T: Transport> {
    transport: T,
    sent: u64,
}

impl<T: Transport> SafeWriter<T> {
    pub fn new(transport: T) -> SafeWriter<T> {
        SafeWriter { transport, sent: 0 }
    }

    /// encode, check, write
    pub fn send(&mut self, p: &SafePacket) -> Result<(), SendError> {
        let frame = safe::encode(p).map_err(SendError::Refused)?;
        safe::check(&frame).map_err(SendError::Refused)?;
        let bytes = frame
            .encode()
            .map_err(|e| SendError::Refused(Refused(e.to_string())))?;
        self.transport.write_all(&bytes).map_err(SendError::Io)?;
        self.sent += 1;
        Ok(())
    }

    pub fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.transport.read(buf, timeout)
    }

    /// packets written so far
    pub fn sent(&self) -> u64 {
        self.sent
    }
}
