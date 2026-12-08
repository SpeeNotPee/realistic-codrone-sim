//! helpers for the device-emulator integration tests: start an emulator on
//! free ports, talk to a drone port as a fake pc (Base 0x70) with
//! cde-protocol frames, and to the json control port.

#![allow(dead_code)]

use cde_protocol::enums::{CommandType, FlightEvent};
use cde_protocol::packets::{Command, Request};
use cde_protocol::{DataType, DecodeEvent, Decoder, DeviceType, Frame, Packet};
use device_emulator::{Config, Emulator};
use serde_json::Value;
use std::io::{BufRead, BufReader, ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::time::{Duration, Instant};

pub const DRONE: DeviceType = DeviceType::Drone;
const CONNECT_SETTLE_MS: u64 = 60;

static TIMING: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// tests that measure latency or packet gaps run one at a time, so the other
/// tests' threads don't stretch the gaps they send
pub fn timing_lock() -> std::sync::MutexGuard<'static, ()> {
    TIMING
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}
pub const CONTROLLER: DeviceType = DeviceType::Controller;

/// one drone, ideal, seed 1, bundled profile, no discovery file
pub fn start() -> Emulator {
    start_with(Config::local())
}

pub fn start_with(config: Config) -> Emulator {
    Emulator::start(config).expect("emulator starts")
}

pub fn addr(port: u16) -> SocketAddr {
    SocketAddr::from(([127, 0, 0, 1], port))
}

/// a fake pc on a drone port
pub struct Pc {
    stream: TcpStream,
    decoder: Decoder,
    pending: Vec<(Frame, Instant)>,
}

impl Pc {
    /// connect and give the emulator a moment to start serving: frames that
    /// pile up before its reader runs arrive in one read, and the radio gap
    /// rule then (rightly) drops all but the first
    pub fn connect(port: u16) -> Pc {
        let stream = TcpStream::connect(addr(port)).expect("connects");
        stream.set_nodelay(true).unwrap();
        pause_ms(CONNECT_SETTLE_MS);
        Pc {
            stream,
            decoder: Decoder::new(),
            pending: Vec::new(),
        }
    }

    pub fn send_frame(&mut self, frame: &Frame) -> Instant {
        let bytes = frame.encode().unwrap();
        let t = Instant::now();
        if let Err(e) = self.stream.write_all(&bytes) {
            // writing to a connection the emulator already closed (a turned away client)
            assert!(closed_by_peer(&e), "write failed: {e}");
        }
        t
    }

    pub fn send(&mut self, to: DeviceType, p: Packet) -> Instant {
        self.send_frame(&p.to_frame(DeviceType::Base, to))
    }

    pub fn request(&mut self, to: DeviceType, dt: DataType) -> Instant {
        self.send(
            to,
            Packet::Request(Request {
                data_type: dt.raw(),
            }),
        )
    }

    pub fn command(&mut self, to: DeviceType, ty: CommandType, option: u8) -> Instant {
        self.send(
            to,
            Packet::Command(Command {
                command_type: ty.raw(),
                option,
            }),
        )
    }

    pub fn flight_event(&mut self, ev: FlightEvent) -> Instant {
        self.command(DRONE, CommandType::FlightEvent, ev.raw())
    }

    /// next frame within `timeout`, with the time it was read
    pub fn recv(&mut self, timeout: Duration) -> Option<(Frame, Instant)> {
        let deadline = Instant::now() + timeout;
        loop {
            if !self.pending.is_empty() {
                return Some(self.pending.remove(0));
            }
            let left = deadline.checked_duration_since(Instant::now())?;
            self.stream
                .set_read_timeout(Some(left.max(Duration::from_micros(100))))
                .unwrap();
            let mut buf = [0u8; 1024];
            match self.stream.read(&mut buf) {
                Ok(0) => return None,
                Ok(n) => {
                    let t = Instant::now();
                    for ev in self.decoder.push(&buf[..n]) {
                        match ev {
                            DecodeEvent::Frame(f) => self.pending.push((f, t)),
                            DecodeEvent::Error(e) => panic!("bad bytes from the emulator: {e}"),
                        }
                    }
                }
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                    if Instant::now() >= deadline {
                        return None;
                    }
                }
                // linux reports a closed connection as Ok(0), windows often as an abort/reset
                Err(e) if closed_by_peer(&e) => return None,
                Err(e) => panic!("read failed: {e}"),
            }
        }
    }

    /// next frame of this data type, skipping others (joystick pushes etc.)
    pub fn recv_type(&mut self, dt: DataType, timeout: Duration) -> Option<(Frame, Instant)> {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.checked_duration_since(Instant::now())?;
            let (f, t) = self.recv(left)?;
            if f.data_type == dt.raw() {
                return Some((f, t));
            }
        }
    }

    /// every frame that arrives within `window`
    pub fn collect(&mut self, window: Duration) -> Vec<(Frame, Instant)> {
        let deadline = Instant::now() + window;
        let mut out = Vec::new();
        while let Some(left) = deadline.checked_duration_since(Instant::now()) {
            match self.recv(left) {
                Some(f) => out.push(f),
                None => break,
            }
        }
        out
    }

    /// request and wait for the reply (None if it never comes)
    pub fn ask(&mut self, to: DeviceType, dt: DataType) -> Option<(Packet, Duration)> {
        let t0 = self.request(to, dt);
        let (f, t1) = self.recv_type(dt, Duration::from_millis(60))?;
        Some((f.packet().unwrap(), t1 - t0))
    }

    /// the drone's State, retried (the radio may drop one)
    pub fn state(&mut self) -> cde_protocol::packets::State {
        for _ in 0..5 {
            if let Some((Packet::State(s), _)) = self.ask(DRONE, DataType::State) {
                return s;
            }
            pause_ms(10);
        }
        panic!("no State reply");
    }

    pub fn close(self) {
        let _ = self.stream.shutdown(std::net::Shutdown::Both);
    }
}

/// a client of the json control port
pub struct Ctl {
    reader: BufReader<TcpStream>,
    writer: TcpStream,
}

impl Ctl {
    pub fn connect(port: u16) -> Ctl {
        let writer = TcpStream::connect(addr(port)).expect("control port connects");
        writer
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let reader = BufReader::new(writer.try_clone().unwrap());
        Ctl { reader, writer }
    }

    pub fn raw(&mut self, line: &str) -> Value {
        self.writer.write_all(line.as_bytes()).unwrap();
        self.writer.write_all(b"\n").unwrap();
        let mut out = String::new();
        self.reader.read_line(&mut out).unwrap();
        serde_json::from_str(&out).unwrap_or_else(|e| panic!("bad json {out:?}: {e}"))
    }

    pub fn cmd(&mut self, v: Value) -> Value {
        self.raw(&v.to_string())
    }

    /// a command that must succeed
    pub fn ok(&mut self, v: Value) -> Value {
        let r = self.cmd(v.clone());
        assert_eq!(r["ok"], Value::Bool(true), "{v} -> {r}");
        r
    }

    pub fn snapshot(&mut self) -> Value {
        self.ok(serde_json::json!({"cmd": "snapshot", "drone": 1}))
    }
}

pub fn pause_ms(ms: u64) {
    std::thread::sleep(Duration::from_millis(ms));
}

pub fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.0
}

/// poll the State until mode_flight is `want` (true) or `timeout` passes
pub fn wait_flight(pc: &mut Pc, want: u8, timeout: Duration) -> Option<Duration> {
    let t0 = Instant::now();
    while t0.elapsed() < timeout {
        if pc.state().mode_flight == want {
            return Some(t0.elapsed());
        }
        pause_ms(20);
    }
    None
}

/// the emulator closed this connection (windows says aborted or reset, linux mostly eof)
fn closed_by_peer(e: &std::io::Error) -> bool {
    matches!(
        e.kind(),
        ErrorKind::ConnectionAborted
            | ErrorKind::ConnectionReset
            | ErrorKind::BrokenPipe
            | ErrorKind::UnexpectedEof
    )
}
