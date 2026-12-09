//! a strict fake of the real controller for tests, as measured (drone off,
//! fw 25.2.1, docs/hardware-notes.md): silent until LINK, Joystick and
//! Information requests to the controller answered at once in either mode,
//! the Joystick push stream and Button events ONLY in LINK, nothing answers
//! requests addressed to the drone unless `drone_on`. every frame written to
//! it is decoded and checked against the safety allowlist.

use crate::safe;
use crate::transport::Transport;
use cde_protocol::enums::{ButtonEvent, CommandType, ModeController};
use cde_protocol::packets as pkt;
use cde_protocol::{DataType, DecodeEvent, Decoder, DeviceType, Frame, Packet};
use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

const PUSH_EVERY: Duration = Duration::from_millis(40);
const FIRST_PRESS: Duration = Duration::from_millis(40);
const REPEAT: Duration = Duration::from_millis(80);

#[derive(Debug)]
pub struct FakeState {
    pub link: bool,
    pub drone_on: bool,
    pub unplugged: bool,
    pub sticks: [i8; 4],
    /// every frame the code under test wrote
    pub written: Vec<Frame>,
    /// frames that failed safe::check (must stay empty)
    pub violations: Vec<Frame>,
    outbox: VecDeque<u8>,
    next_push: Option<Instant>,
    buttons: VecDeque<(Instant, u16, ButtonEvent)>,
    decoder: Decoder,
}

/// cheap to clone: the test keeps one handle, the driver owns another
#[derive(Clone, Debug)]
pub struct FakeController {
    state: Arc<Mutex<FakeState>>,
}

fn reply(p: Packet, from: DeviceType) -> Vec<u8> {
    p.to_frame(from, DeviceType::Base)
        .encode()
        .unwrap_or_default()
}

impl FakeController {
    pub fn new() -> FakeController {
        FakeController {
            state: Arc::new(Mutex::new(FakeState {
                link: false,
                drone_on: false,
                unplugged: false,
                sticks: [0; 4],
                written: Vec::new(),
                violations: Vec::new(),
                outbox: VecDeque::new(),
                next_push: None,
                buttons: VecDeque::new(),
                decoder: Decoder::new(),
            })),
        }
    }

    pub fn state(&self) -> MutexGuard<'_, FakeState> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn set_sticks(&self, s: [i8; 4]) {
        self.state().sticks = s;
    }

    /// a press held for `hold`: Down, Press after 40 ms, every 80 ms, Up
    pub fn press(&self, code: u16, hold: Duration) {
        let now = Instant::now();
        let mut st = self.state();
        st.buttons.push_back((now, code, ButtonEvent::Down));
        let mut t = FIRST_PRESS;
        while t < hold {
            st.buttons.push_back((now + t, code, ButtonEvent::Press));
            t += REPEAT;
        }
        st.buttons.push_back((now + hold, code, ButtonEvent::Up));
        st.buttons.make_contiguous().sort_by_key(|b| b.0);
    }

    /// the Mode button by hand: back to remote control, the push stream stops
    pub fn mode_button(&self) {
        let mut st = self.state();
        st.link = false;
        st.next_push = None;
    }

    pub fn unplug(&self) {
        self.state().unplugged = true;
    }

    /// the controller modes the code under test asked for, in order
    pub fn mode_requests(&self) -> Vec<u8> {
        self.state()
            .written
            .iter()
            .filter_map(|f| match f.packet() {
                Ok(Packet::Command(c)) if c.command_type == CommandType::ModeController.raw() => {
                    Some(c.option)
                }
                _ => None,
            })
            .collect()
    }

    fn handle(st: &mut FakeState, frame: Frame) {
        if safe::check(&frame).is_err() {
            st.violations.push(frame.clone());
        }
        st.written.push(frame.clone());
        let Ok(packet) = frame.packet() else {
            return;
        };
        let to_drone = frame.to == DeviceType::Drone.raw();
        match packet {
            Packet::Command(c) if c.command_type == CommandType::ModeController.raw() => {
                if c.option == ModeController::Link.raw() {
                    if !st.link {
                        st.next_push = Some(Instant::now() + PUSH_EVERY);
                    }
                    st.link = true;
                } else if c.option == ModeController::Control.raw() {
                    st.link = false;
                    st.next_push = None;
                }
                let ack = reply(
                    Packet::Ack(pkt::Ack {
                        system_time: 0,
                        data_type: DataType::Command.raw(),
                        crc16: 0,
                    }),
                    DeviceType::Controller,
                );
                st.outbox.extend(ack);
            }
            Packet::Request(r) if to_drone => {
                if st.drone_on && r.data_type == DataType::Information.raw() {
                    let info = reply(
                        Packet::Information(pkt::Information {
                            mode_update: 1,
                            model_number: 0x0004_1003,
                            version: pkt::Version {
                                build: 1,
                                minor: 2,
                                major: 25,
                            },
                            year: 2025,
                            month: 1,
                            day: 1,
                        }),
                        DeviceType::Drone,
                    );
                    st.outbox.extend(info);
                }
            }
            Packet::Request(r) => {
                let bytes = match DataType::from_raw(r.data_type) {
                    Some(DataType::Joystick) => reply(Self::joystick(st), DeviceType::Controller),
                    Some(DataType::Information) => reply(
                        Packet::Information(pkt::Information {
                            mode_update: 1,
                            model_number: 0x0004_2003,
                            version: pkt::Version {
                                build: 1,
                                minor: 2,
                                major: 25,
                            },
                            year: 2025,
                            month: 1,
                            day: 1,
                        }),
                        DeviceType::Controller,
                    ),
                    _ => Vec::new(),
                };
                st.outbox.extend(bytes);
            }
            _ => {}
        }
    }

    fn joystick(st: &FakeState) -> Packet {
        let b = |x, y| pkt::JoystickBlock {
            x,
            y,
            direction: 0x22,
            event: 2,
        };
        Packet::Joystick(pkt::Joystick {
            left: b(st.sticks[0], st.sticks[1]),
            right: b(st.sticks[2], st.sticks[3]),
        })
    }

    /// pushes and button events that are due now
    fn due(st: &mut FakeState, now: Instant) {
        while let Some(at) = st.next_push
            && at <= now
            && st.link
        {
            let j = reply(Self::joystick(st), DeviceType::Controller);
            st.outbox.extend(j);
            st.next_push = Some(at + PUSH_EVERY);
        }
        while st.buttons.front().is_some_and(|b| b.0 <= now) {
            let Some((_, code, ev)) = st.buttons.pop_front() else {
                break;
            };
            // the real controller only reports buttons in LINK
            if st.link {
                let f = reply(
                    Packet::Button(pkt::Button {
                        button: code,
                        event: ev.raw(),
                    }),
                    DeviceType::Controller,
                );
                st.outbox.extend(f);
            }
        }
    }
}

impl Transport for FakeController {
    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        let mut st = self.state();
        if st.unplugged {
            return Err(io::Error::new(io::ErrorKind::BrokenPipe, "unplugged"));
        }
        let events = st.decoder.push(bytes);
        for ev in events {
            if let DecodeEvent::Frame(f) = ev {
                Self::handle(&mut st, f);
            }
        }
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let deadline = Instant::now() + timeout;
        loop {
            {
                let mut st = self.state();
                if st.unplugged {
                    return Err(io::Error::new(io::ErrorKind::BrokenPipe, "unplugged"));
                }
                Self::due(&mut st, Instant::now());
                if !st.outbox.is_empty() {
                    let n = buf.len().min(st.outbox.len());
                    for b in buf.iter_mut().take(n) {
                        *b = st.outbox.pop_front().unwrap_or(0);
                    }
                    return Ok(n);
                }
            }
            if Instant::now() >= deadline {
                return Ok(0);
            }
            std::thread::sleep(Duration::from_micros(100));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::buttons;
    use crate::params::InputParams;
    use crate::session::{DriveEnd, Session, drive};
    use crate::{DeviceStatus, PilotInput};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::thread::JoinHandle;

    struct Run {
        stop: Arc<AtomicBool>,
        inputs: Arc<Mutex<Vec<PilotInput>>>,
        status: Arc<Mutex<Option<DeviceStatus>>>,
        thread: JoinHandle<DriveEnd>,
    }

    fn start(fake: &FakeController) -> Run {
        start_with(fake, |_| {})
    }

    fn start_with(fake: &FakeController, hook: fn(&PilotInput)) -> Run {
        let stop = Arc::new(AtomicBool::new(false));
        let inputs = Arc::new(Mutex::new(Vec::new()));
        let status = Arc::new(Mutex::new(None));
        let (f, s, i, st) = (fake.clone(), stop.clone(), inputs.clone(), status.clone());
        let thread = std::thread::spawn(move || {
            let mut session = Session::new("fake", InputParams::bundled().serial, Instant::now());
            drive(
                f,
                &mut session,
                &s,
                &|input| {
                    hook(&input);
                    i.lock().unwrap().push(input);
                },
                &|status| *st.lock().unwrap() = Some(status),
            )
        });
        Run {
            stop,
            inputs,
            status,
            thread,
        }
    }

    impl Run {
        fn finish(self) -> (DriveEnd, Vec<PilotInput>, DeviceStatus) {
            self.stop.store(true, Ordering::Relaxed);
            let end = self.thread.join().unwrap();
            let inputs = self.inputs.lock().unwrap().clone();
            let status = self.status.lock().unwrap().clone().unwrap();
            (end, inputs, status)
        }

        fn status(&self) -> DeviceStatus {
            self.status.lock().unwrap().clone().unwrap()
        }
    }

    fn sleep(ms: u64) {
        std::thread::sleep(Duration::from_millis(ms));
    }

    #[test]
    fn link_firmware_live_sticks_and_restore_on_stop() {
        let fake = FakeController::new();
        fake.set_sticks([10, 20, -30, 100]);
        let run = start(&fake);
        sleep(300);
        let st = run.status();
        assert_eq!(st.link_mode, Some(true));
        assert_eq!(st.firmware.as_deref(), Some("25.2.1"));
        assert!(st.samples_per_s > 100.0, "{}", st.samples_per_s);
        assert!(
            st.round_trip_ms.is_some_and(|r| r < 5.0),
            "{:?}",
            st.round_trip_ms
        );
        assert!(!st.drone_detected);
        let (end, inputs, _) = run.finish();
        assert_eq!(end, DriveEnd::Stopped);
        let last = inputs.last().unwrap();
        assert_eq!(
            (
                last.sticks.left_x,
                last.sticks.left_y,
                last.sticks.right_x,
                last.sticks.right_y
            ),
            (10, 20, -30, 100)
        );
        // LINK first, remote control (0x10) restored at the end, 3 times
        let modes = fake.mode_requests();
        assert_eq!(modes.first(), Some(&0x80));
        assert_eq!(&modes[modes.len() - 3..], &[0x10, 0x10, 0x10]);
        assert!(!fake.state().link);
        assert!(fake.state().violations.is_empty());
    }

    #[test]
    fn every_frame_that_reaches_the_controller_is_on_the_allowlist() {
        let fake = FakeController::new();
        fake.state().drone_on = true;
        let run = start(&fake);
        fake.press(buttons::L1, Duration::from_millis(150));
        sleep(400);
        fake.mode_button();
        sleep(800);
        let (_, _, st) = run.finish();
        assert!(st.drone_detected);
        let state = fake.state();
        assert!(state.violations.is_empty(), "{:?}", state.violations);
        assert!(state.written.len() > 100);
        for f in &state.written {
            let ok = match f.packet().unwrap() {
                Packet::Command(c) => {
                    c.command_type == CommandType::ModeController.raw()
                        && (c.option == 0x80 || c.option == 0x10)
                }
                Packet::Request(r) => {
                    (f.to == 0x20 && (r.data_type == 0x71 || r.data_type == 0x07))
                        || (f.to == 0x10 && r.data_type == 0x07)
                }
                _ => false,
            };
            assert!(ok, "unexpected frame {f:?}");
        }
    }

    #[test]
    fn button_presses_arrive_only_in_link_and_a_tap_is_seen() {
        let fake = FakeController::new();
        let run = start(&fake);
        sleep(100);
        fake.press(buttons::R1, Duration::from_millis(100));
        sleep(50);
        fake.press(buttons::L1, Duration::from_millis(400));
        sleep(600);
        let (_, inputs, _) = run.finish();
        assert!(
            inputs.iter().any(|i| i.buttons & buttons::R1 != 0),
            "tap seen"
        );
        let l1: Vec<&PilotInput> = inputs
            .iter()
            .filter(|i| i.buttons & buttons::L1 != 0)
            .collect();
        assert!(l1.len() > 10, "held for 400 ms: {}", l1.len());
        assert_eq!(inputs.last().unwrap().buttons, 0);

        // the strict fake: no LINK, no buttons (the real controller sends none)
        let silent = FakeController::new();
        let mut st = silent.clone();
        st.write_all(&safe::encode_bytes(&safe::SafePacket::ModeRemoteControl).unwrap())
            .unwrap();
        silent.press(buttons::L1, Duration::from_millis(50));
        sleep(100);
        let mut buf = [0u8; 256];
        let n = st.read(&mut buf, Duration::from_millis(5)).unwrap();
        // only the Ack for the mode command, no Button frame
        let frames: Vec<Frame> = Decoder::new()
            .push(&buf[..n])
            .into_iter()
            .filter_map(|e| match e {
                DecodeEvent::Frame(f) => Some(f),
                _ => None,
            })
            .collect();
        assert!(frames.iter().all(|f| f.data_type != DataType::Button.raw()));
    }

    #[test]
    fn a_manual_mode_toggle_is_noticed_and_link_comes_back() {
        let fake = FakeController::new();
        let run = start(&fake);
        sleep(200);
        assert_eq!(run.status().link_mode, Some(true));
        let before = fake.mode_requests().len();
        fake.mode_button();
        sleep(1200);
        let (_, _, st) = run.finish();
        // asked for LINK again once the push stream stopped
        let modes = fake.mode_requests();
        assert!(modes[before..].contains(&0x80), "{modes:?}");
        assert_eq!(st.link_mode, Some(true));
    }

    #[test]
    fn unplugging_ends_the_run_with_one_disconnected_sample() {
        let fake = FakeController::new();
        let run = start(&fake);
        sleep(150);
        fake.unplug();
        let end = run.thread.join().unwrap();
        assert!(matches!(end, DriveEnd::Unplugged(_)), "{end:?}");
        let inputs = run.inputs.lock().unwrap().clone();
        let gone: Vec<&PilotInput> = inputs.iter().filter(|i| !i.connected).collect();
        assert_eq!(gone.len(), 1);
        assert!(inputs.last().is_some_and(|i| !i.connected));
        let st = run.status.lock().unwrap().clone().unwrap();
        assert!(!st.connected);
    }

    #[test]
    fn a_panic_in_the_sink_still_restores_remote_control_mode() {
        let fake = FakeController::new();
        fake.set_sticks([0, 50, 0, 0]);
        let run = start_with(&fake, |i| {
            if i.sticks.left_y == 50 {
                panic!("sink blew up (test)");
            }
        });
        let result = run.thread.join();
        assert!(result.is_err(), "the panic went through");
        let modes = fake.mode_requests();
        assert_eq!(modes.first(), Some(&0x80));
        assert_eq!(modes.last(), Some(&0x10), "{modes:?}");
    }
}
