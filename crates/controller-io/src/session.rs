//! the real controller's usb protocol, as measured with tools/hw_spike.py
//! (docs/hardware-notes.md), in two layers:
//!
//! - `Session`: a pure state machine on injected times. `step(now)` says
//!   what to send (always `SafePacket`s) and `on_bytes(now, ..)` turns what
//!   came back into `PilotInput`s
//! - `drive`: the loop that runs a session over any `Transport` until it's
//!   told to stop or the controller goes away, and puts the controller back
//!   into remote control mode (0x10) on the way out, also when unwinding
//!   from a panic
//!
//! what the controller does (drone off, fw 25.2.1):
//! - silent until LINK: `ModeController 0x80` gets an Ack, then it pushes
//!   Joystick to the pc about every 40 ms, unrequested
//! - Joystick requests to the controller are answered in about 0.3 ms in
//!   both modes; 2 ms gaps lose nothing on the usb hop
//! - Button events (Down, Press after 40 ms, Press every 80 ms, Up) reach the
//!   pc ONLY in LINK
//! - a press of the Mode button goes back to the remote control state and
//!   the push stream stops: then LINK is requested again
//! - a frame from the drone (0x10) means a real drone is on

use crate::hub::DeviceStatus;
use crate::params::SerialParams;
use crate::safe::SafePacket;
use crate::transport::{SafeWriter, SendError, Transport};
use crate::{InputSource, PilotInput, RawSticks};
use cde_protocol::enums::ButtonEvent;
use cde_protocol::{DataType, DecodeEvent, Decoder, DeviceType, Packet};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// how often the driver hands a fresh status to the hub
const REPORT_EVERY: Duration = Duration::from_millis(50);
const READ_BUFFER: usize = 512;

/// what to do now
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Step {
    pub send: Vec<SafePacket>,
    pub inputs: Vec<PilotInput>,
}

/// one controller connection's state
#[derive(Debug)]
pub struct Session {
    p: SerialParams,
    source: InputSource,
    decoder: Decoder,
    start: Instant,
    link_mode: Option<bool>,
    link_sent_at: Option<Instant>,
    /// ModeLink was sent at least once (so 0x10 has to be restored)
    switched: bool,
    /// the last frame that only comes in LINK (pushed Joystick, Button)
    last_link_evidence: Option<Instant>,
    firmware: Option<String>,
    info_sent_at: Option<Instant>,
    probe_sent_at: Option<Instant>,
    drone_detected: bool,
    next_poll: Instant,
    pending: Option<Instant>,
    sticks: RawSticks,
    held: u16,
    last_press: [Option<Instant>; 16],
    samples: VecDeque<Instant>,
    round_trips: VecDeque<(Instant, Duration)>,
    requests: u64,
    unanswered: u64,
    last: Option<PilotInput>,
    last_error: Option<String>,
    connected: bool,
}

impl Session {
    pub fn new(port: &str, p: SerialParams, now: Instant) -> Session {
        Session {
            p,
            source: InputSource::Controller {
                port: port.to_string(),
            },
            decoder: Decoder::new(),
            start: now,
            link_mode: None,
            link_sent_at: None,
            switched: false,
            last_link_evidence: None,
            firmware: None,
            info_sent_at: None,
            probe_sent_at: None,
            drone_detected: false,
            next_poll: now,
            pending: None,
            sticks: RawSticks::CENTRE,
            held: 0,
            last_press: [None; 16],
            samples: VecDeque::new(),
            round_trips: VecDeque::new(),
            requests: 0,
            unanswered: 0,
            last: None,
            last_error: None,
            connected: true,
        }
    }

    pub fn source(&self) -> &InputSource {
        &self.source
    }

    /// ModeLink went out at least once: remote control mode must be restored
    pub fn switched_to_link(&self) -> bool {
        self.switched
    }

    pub fn link_mode(&self) -> Option<bool> {
        self.link_mode
    }

    pub fn drone_detected(&self) -> bool {
        self.drone_detected
    }

    pub fn held(&self) -> u16 {
        self.held
    }

    /// joystick requests sent and left unanswered
    pub fn request_counts(&self) -> (u64, u64) {
        (self.requests, self.unanswered)
    }

    pub fn params(&self) -> &SerialParams {
        &self.p
    }

    /// what has to go out at `now`, and buttons released for going stale
    pub fn step(&mut self, now: Instant) -> Step {
        let mut out = Step::default();
        // LINK: until acked or the push stream shows up, and again when the
        // push stream stops (Mode button)
        if self.link_mode == Some(true)
            && self
                .last_link_evidence
                .or(self.link_sent_at)
                .is_none_or(|t| now.saturating_duration_since(t) > self.p.push_timeout)
        {
            self.link_mode = Some(false);
            self.last_error =
                Some("the controller left LINK (Mode button?), switching it back".into());
            self.link_sent_at = None;
        }
        if self.link_mode != Some(true)
            && self
                .link_sent_at
                .is_none_or(|t| now.saturating_duration_since(t) >= self.p.link_retry_interval)
        {
            out.send.push(SafePacket::ModeLink);
            self.link_sent_at = Some(now);
            self.switched = true;
        }
        if self.firmware.is_none()
            && self
                .info_sent_at
                .is_none_or(|t| now.saturating_duration_since(t) >= self.p.info_retry_interval)
        {
            out.send.push(SafePacket::Request(DataType::Information));
            self.info_sent_at = Some(now);
        }
        if self
            .probe_sent_at
            .is_none_or(|t| now.saturating_duration_since(t) >= self.p.drone_probe_interval)
        {
            out.send.push(SafePacket::DroneProbe);
            self.probe_sent_at = Some(now);
        }
        if let Some(sent) = self.pending
            && now.saturating_duration_since(sent) > self.p.reply_timeout
        {
            self.pending = None;
            self.unanswered += 1;
        }
        if now >= self.next_poll && self.pending.is_none() {
            out.send.push(SafePacket::Request(DataType::Joystick));
            self.pending = Some(now);
            self.requests += 1;
            self.next_poll = now + self.p.poll_interval;
        }
        // a held button with no Press for a while lost its Up
        let mut released = 0u16;
        for (bit, last) in self.last_press.iter_mut().enumerate() {
            let mask = 1u16 << bit;
            if self.held & mask != 0
                && last.is_some_and(|t| now.saturating_duration_since(t) > self.p.button_stale)
            {
                released |= mask;
                *last = None;
            }
        }
        if released != 0 {
            self.held &= !released;
            out.inputs.push(self.sample(now));
        }
        out
    }

    /// when `step` next has something to do
    pub fn next_deadline(&self) -> Instant {
        self.next_poll
    }

    fn sample(&mut self, at: Instant) -> PilotInput {
        let input = PilotInput {
            at,
            source: self.source.clone(),
            sticks: self.sticks,
            buttons: self.held,
            connected: true,
        };
        self.samples.push_back(at);
        self.last = Some(input.clone());
        input
    }

    /// bytes read at `now`
    pub fn on_bytes(&mut self, now: Instant, bytes: &[u8]) -> Vec<PilotInput> {
        let since_start = now.saturating_duration_since(self.start);
        let mut out = Vec::new();
        for ev in self.decoder.push_at(since_start, bytes) {
            let DecodeEvent::Frame(frame) = ev else {
                continue;
            };
            if frame.from == DeviceType::Drone.raw() {
                self.drone_detected = true;
            }
            if frame.from != DeviceType::Controller.raw() {
                continue;
            }
            let Ok(packet) = frame.packet() else {
                continue;
            };
            match packet {
                Packet::Joystick(j) => {
                    match self.pending.take() {
                        Some(sent) => {
                            self.round_trips
                                .push_back((now, now.saturating_duration_since(sent)));
                        }
                        None => {
                            // unrequested: the LINK push stream
                            self.last_link_evidence = Some(now);
                            self.link_mode = Some(true);
                        }
                    }
                    self.sticks = RawSticks {
                        left_x: j.left.x,
                        left_y: j.left.y,
                        right_x: j.right.x,
                        right_y: j.right.y,
                    }
                    .clamped();
                    out.push(self.sample(now));
                }
                Packet::Button(b) => {
                    self.last_link_evidence = Some(now);
                    self.link_mode = Some(true);
                    let bits = b.button & crate::buttons::ALL;
                    match ButtonEvent::from_raw(b.event) {
                        Some(ButtonEvent::Down | ButtonEvent::Press) => {
                            self.held |= bits;
                            for (bit, last) in self.last_press.iter_mut().enumerate() {
                                if bits & (1 << bit) != 0 {
                                    *last = Some(now);
                                }
                            }
                        }
                        Some(ButtonEvent::Up | ButtonEvent::EndContinuePress) => {
                            self.held &= !bits;
                        }
                        _ => continue,
                    }
                    out.push(self.sample(now));
                }
                Packet::Ack(a) => {
                    if a.data_type == DataType::Command.raw() && self.link_sent_at.is_some() {
                        self.link_mode = Some(true);
                        self.last_link_evidence = Some(now);
                        self.last_error = None;
                    }
                }
                Packet::Information(i) => {
                    let kind = ((i.model_number >> 8) & 0xFF) as u8;
                    if kind == DeviceType::Drone.raw() {
                        self.drone_detected = true;
                    } else {
                        let v = i.version;
                        self.firmware = Some(format!("{}.{}.{}", v.major, v.minor, v.build));
                    }
                }
                _ => {}
            }
        }
        out
    }

    /// the controller went away: the one neutral sample to send
    pub fn disconnect(&mut self, now: Instant, why: &str) -> PilotInput {
        self.connected = false;
        self.held = 0;
        self.sticks = RawSticks::CENTRE;
        self.link_mode = None;
        self.last_error = Some(why.to_string());
        let input = PilotInput {
            at: now,
            source: self.source.clone(),
            sticks: RawSticks::CENTRE,
            buttons: 0,
            connected: false,
        };
        self.last = Some(input.clone());
        input
    }

    pub fn set_error(&mut self, e: impl Into<String>) {
        self.last_error = Some(e.into());
    }

    /// what the controller panel shows
    pub fn status(&mut self, now: Instant) -> DeviceStatus {
        let window = self.p.stats_window;
        while self
            .samples
            .front()
            .is_some_and(|t| now.saturating_duration_since(*t) > window)
        {
            self.samples.pop_front();
        }
        while self
            .round_trips
            .front()
            .is_some_and(|(t, _)| now.saturating_duration_since(*t) > window)
        {
            self.round_trips.pop_front();
        }
        let mut rts: Vec<Duration> = self.round_trips.iter().map(|(_, d)| *d).collect();
        rts.sort();
        let median = rts.get(rts.len() / 2).map(|d| d.as_secs_f64() * 1000.0);
        DeviceStatus {
            source: self.source.clone(),
            connected: self.connected,
            link_mode: self.link_mode,
            drone_detected: self.drone_detected,
            firmware: self.firmware.clone(),
            samples_per_s: self.samples.len() as f64 / window.as_secs_f64(),
            round_trip_ms: median,
            last: self.last.clone(),
            last_error: self.last_error.clone(),
        }
    }
}

/// why `drive` returned
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DriveEnd {
    Stopped,
    Unplugged(String),
}

/// the writer, plus "put the controller back into remote control mode" when
/// it's dropped: on a normal stop, on an error return and while unwinding
/// from a panic (in the sink, say)
pub struct Restoring<T: Transport> {
    writer: SafeWriter<T>,
    armed: bool,
    repeats: u32,
    gap: Duration,
}

impl<T: Transport> Restoring<T> {
    pub fn new(transport: T, p: &SerialParams) -> Restoring<T> {
        Restoring {
            writer: SafeWriter::new(transport),
            armed: false,
            repeats: p.restore_repeats,
            gap: p.restore_gap,
        }
    }

    pub fn send(&mut self, packet: &SafePacket) -> Result<(), SendError> {
        if *packet == SafePacket::ModeLink {
            self.armed = true;
        }
        self.writer.send(packet)
    }

    pub fn read(&mut self, buf: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
        self.writer.read(buf, timeout)
    }

    /// send the restore now (once); errors are ignored, the port may be gone
    pub fn restore(&mut self) {
        if !self.armed {
            return;
        }
        self.armed = false;
        for i in 0..self.repeats {
            if i > 0 {
                std::thread::sleep(self.gap);
            }
            if self.writer.send(&SafePacket::ModeRemoteControl).is_err() {
                break;
            }
        }
    }

    /// the port is gone, don't try
    pub fn disarm(&mut self) {
        self.armed = false;
    }
}

impl<T: Transport> Drop for Restoring<T> {
    fn drop(&mut self) {
        self.restore();
    }
}

/// run `session` over `transport` until `stop` is set or the controller
/// goes away. every sample goes to `emit` on this thread; `report` gets the
/// status every 50 ms and at the end. remote control mode is restored on the
/// way out (also when `emit` panics)
pub fn drive<T: Transport>(
    transport: T,
    session: &mut Session,
    stop: &AtomicBool,
    emit: &dyn Fn(PilotInput),
    report: &dyn Fn(DeviceStatus),
) -> DriveEnd {
    let p = session.params().clone();
    let mut io = Restoring::new(transport, &p);
    let mut buf = [0u8; READ_BUFFER];
    let mut errors = 0u32;
    let mut last_report: Option<Instant> = None;
    let end = loop {
        if stop.load(Ordering::Relaxed) {
            break DriveEnd::Stopped;
        }
        let now = Instant::now();
        let step = session.step(now);
        for input in step.inputs {
            emit(input);
        }
        for packet in &step.send {
            match io.send(packet) {
                Ok(()) => errors = 0,
                Err(SendError::Refused(r)) => session.set_error(r.to_string()),
                Err(SendError::Io(e)) => {
                    errors += 1;
                    session.set_error(format!("write: {e}"));
                }
            }
        }
        if errors >= p.unplug_errors {
            break DriveEnd::Unplugged("the controller stopped taking writes".into());
        }
        let wait = session
            .next_deadline()
            .saturating_duration_since(Instant::now())
            .clamp(Duration::from_micros(100), p.read_timeout);
        match io.read(&mut buf, wait) {
            Ok(0) => {}
            Ok(n) => {
                errors = 0;
                for input in session.on_bytes(Instant::now(), &buf[..n]) {
                    emit(input);
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut
                        | std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::Interrupted
                ) => {}
            Err(e) => {
                errors += 1;
                session.set_error(format!("read: {e}"));
                if errors >= p.unplug_errors {
                    break DriveEnd::Unplugged(format!("read failed: {e}"));
                }
            }
        }
        if last_report.is_none_or(|t| t.elapsed() >= REPORT_EVERY) {
            report(session.status(Instant::now()));
            last_report = Some(Instant::now());
        }
    };
    match &end {
        DriveEnd::Stopped => io.restore(),
        DriveEnd::Unplugged(why) => {
            io.disarm();
            let input = session.disconnect(Instant::now(), why);
            emit(input);
        }
    }
    report(session.status(Instant::now()));
    end
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::InputParams;
    use cde_protocol::packets as pkt;

    fn params() -> SerialParams {
        InputParams::bundled().serial
    }

    fn frame(p: Packet) -> Vec<u8> {
        p.to_frame(DeviceType::Controller, DeviceType::Base)
            .encode()
            .unwrap()
    }

    fn button(code: u16, ev: ButtonEvent) -> Vec<u8> {
        frame(Packet::Button(pkt::Button {
            button: code,
            event: ev.raw(),
        }))
    }

    fn joystick(lx: i8, ly: i8, rx: i8, ry: i8) -> Vec<u8> {
        let b = |x, y| pkt::JoystickBlock {
            x,
            y,
            direction: 0x22,
            event: 2,
        };
        frame(Packet::Joystick(pkt::Joystick {
            left: b(lx, ly),
            right: b(rx, ry),
        }))
    }

    fn ms(t0: Instant, v: u64) -> Instant {
        t0 + Duration::from_millis(v)
    }

    #[test]
    fn the_first_step_asks_for_link_firmware_the_drone_probe_and_sticks() {
        let t0 = Instant::now();
        let mut s = Session::new("/dev/ttyACM0", params(), t0);
        let st = s.step(t0);
        assert_eq!(
            st.send,
            vec![
                SafePacket::ModeLink,
                SafePacket::Request(DataType::Information),
                SafePacket::DroneProbe,
                SafePacket::Request(DataType::Joystick),
            ]
        );
        assert!(s.switched_to_link());
        // nothing answered: the joystick request times out, LINK again after the retry interval
        let st = s.step(ms(t0, 1));
        assert!(st.send.is_empty(), "{st:?}");
        let st = s.step(ms(t0, 25));
        assert_eq!(st.send, vec![SafePacket::Request(DataType::Joystick)]);
        assert_eq!(s.request_counts(), (2, 1));
        let st = s.step(ms(t0, 500));
        assert!(st.send.contains(&SafePacket::ModeLink));
    }

    #[test]
    fn replies_become_samples_with_round_trips_and_pushes_prove_link() {
        let t0 = Instant::now();
        let mut s = Session::new("p", params(), t0);
        s.step(t0);
        let ack = frame(Packet::Ack(pkt::Ack {
            system_time: 0,
            data_type: DataType::Command.raw(),
            crc16: 0,
        }));
        assert!(s.on_bytes(ms(t0, 0), &ack).is_empty());
        assert_eq!(s.link_mode(), Some(true));
        // the reply to the pending request, 0.3 ms later
        let at = t0 + Duration::from_micros(300);
        let inputs = s.on_bytes(at, &joystick(10, -20, 30, 100));
        assert_eq!(inputs.len(), 1);
        assert_eq!(
            inputs[0].sticks,
            RawSticks {
                left_x: 10,
                left_y: -20,
                right_x: 30,
                right_y: 100
            }
        );
        let st = s.status(at);
        assert!((st.round_trip_ms.unwrap() - 0.3).abs() < 1e-6);
        assert_eq!(st.link_mode, Some(true));
        // an unrequested one is the push stream
        let inputs = s.on_bytes(ms(t0, 10), &joystick(0, 0, 0, 0));
        assert_eq!(inputs.len(), 1);
        let info = frame(Packet::Information(pkt::Information {
            mode_update: 0,
            model_number: 0x0004_2003,
            version: pkt::Version {
                build: 1,
                minor: 2,
                major: 25,
            },
            year: 2025,
            month: 1,
            day: 1,
        }));
        s.on_bytes(ms(t0, 11), &info);
        assert_eq!(s.status(ms(t0, 11)).firmware.as_deref(), Some("25.2.1"));
    }

    #[test]
    fn buttons_are_held_from_down_to_up_and_a_tap_shows_once() {
        let t0 = Instant::now();
        let mut s = Session::new("p", params(), t0);
        let a = s.on_bytes(ms(t0, 0), &button(crate::buttons::L1, ButtonEvent::Down));
        assert_eq!(a[0].buttons, crate::buttons::L1);
        let a = s.on_bytes(ms(t0, 40), &button(crate::buttons::L1, ButtonEvent::Press));
        assert_eq!(a[0].buttons, crate::buttons::L1);
        let mut both = button(crate::buttons::UP, ButtonEvent::Down);
        both.extend(button(crate::buttons::L1, ButtonEvent::Up));
        let a = s.on_bytes(ms(t0, 100), &both);
        assert_eq!(a.len(), 2);
        assert_eq!(a[0].buttons, crate::buttons::L1 | crate::buttons::UP);
        assert_eq!(a[1].buttons, crate::buttons::UP);
        // the d-pad Up is never released: it goes stale after button_stale
        let st = s.step(ms(t0, 350));
        assert!(st.inputs.is_empty());
        let st = s.step(ms(t0, 450));
        assert_eq!(st.inputs.len(), 1);
        assert_eq!(st.inputs[0].buttons, 0);
        // buttons only come in LINK, so they prove it
        assert_eq!(s.link_mode(), Some(true));
    }

    #[test]
    fn a_silent_link_is_noticed_and_requested_again() {
        let t0 = Instant::now();
        let mut s = Session::new("p", params(), t0);
        s.step(t0);
        s.on_bytes(ms(t0, 1), &button(crate::buttons::L1, ButtonEvent::Down));
        assert_eq!(s.link_mode(), Some(true));
        // no push or button for longer than push_timeout
        let st = s.step(ms(t0, 600));
        assert_eq!(s.link_mode(), Some(false));
        assert!(st.send.contains(&SafePacket::ModeLink));
        assert!(
            s.status(ms(t0, 600))
                .last_error
                .unwrap()
                .contains("Mode button")
        );
    }

    #[test]
    fn a_frame_from_the_drone_raises_the_danger_flag() {
        let t0 = Instant::now();
        let mut s = Session::new("p", params(), t0);
        assert!(!s.drone_detected());
        let f = Packet::Request(pkt::Request { data_type: 0x07 })
            .to_frame(DeviceType::Drone, DeviceType::Base)
            .encode()
            .unwrap();
        s.on_bytes(ms(t0, 1), &f);
        assert!(s.drone_detected());
        assert!(s.status(ms(t0, 1)).drone_detected);
    }

    #[test]
    fn disconnect_gives_one_neutral_sample() {
        let t0 = Instant::now();
        let mut s = Session::new("p", params(), t0);
        s.on_bytes(ms(t0, 0), &joystick(50, 50, 50, 50));
        let d = s.disconnect(ms(t0, 5), "unplugged");
        assert!(!d.connected);
        assert!(d.sticks.is_centred());
        let st = s.status(ms(t0, 5));
        assert!(!st.connected);
        assert_eq!(st.last_error.as_deref(), Some("unplugged"));
    }
}
