//! one localhost tcp port per drone. the stream carries exactly the raw
//! serial bytes the controller's usb port would: codrone frames both ways.
//!
//! ```text
//!   accept thread --spawns--> reader thread (one client at a time)
//!                               | decode, Device::on_frame
//!                               v
//!                             scheduler thread (timed jobs)
//!                               |-- replies / pushes --> client
//!                               '-- firmware commands --> physics channel
//! ```
//!
//! a second client while one is connected is closed at once (logged). when
//! the client leaves the drone and controller keep their state, and replies
//! still in flight for it are dropped.

use crate::device::{Action, Device};
use crate::inputs::{ButtonAction, button_events};
use crate::physics::{PhysicsMsg, PhysicsShared};
use cde_protocol::enums::ButtonEvent;
use cde_protocol::{DataType, DecodeEvent, Decoder, Frame};
use sim_core::{Command, Snapshot};
use std::cmp::Ordering as CmpOrdering;
use std::collections::BinaryHeap;
use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// how often blocked readers look at the stop flag
const POLL: Duration = Duration::from_millis(100);
// timed condvar/channel waits round up to the os timer tick on windows (about 15.6 ms),
// which made 6.5 ms replies come back after 10+ ms. so only wait on the condvar until
// COARSE before a job is due, then finish with short thread::sleeps (high resolution
// timer on windows, precise on linux). new jobs still wake the condvar at once
const COARSE: Duration = Duration::from_millis(20);
const FINE: Duration = Duration::from_micros(200);
const READ_BUFFER: usize = 4096;

/// time since the emulator started
#[derive(Clone, Copy, Debug)]
pub struct Clock {
    start: Instant,
}

impl Clock {
    pub fn new() -> Clock {
        Clock {
            start: Instant::now(),
        }
    }

    pub fn now(&self) -> Duration {
        self.start.elapsed()
    }
}

impl Default for Clock {
    fn default() -> Clock {
        Clock::new()
    }
}

/// a timed job for the scheduler
#[derive(Clone, Debug)]
pub enum Job {
    /// a reply for the client on connection `conn`
    Send {
        conn: u64,
        frame: Frame,
    },
    /// the drone builds its reply now, it reaches the pc at `send_at`
    BuildReply {
        conn: u64,
        data_type: DataType,
        send_at: Duration,
    },
    Firmware(Command),
    /// the LINK mode joystick stream, while its generation is current
    JoystickPush {
        generation: u64,
    },
    /// a Button event for whoever is connected
    Button {
        code: u16,
        event: ButtonEvent,
    },
    /// the next Press of a held button, while that hold is current
    ButtonRepeat {
        code: u16,
        generation: u64,
    },
    /// the emulated controller firmware's clock (pilot Control packets)
    PilotTick,
}

struct Timed {
    at: Duration,
    seq: u64,
    job: Job,
}

impl PartialEq for Timed {
    fn eq(&self, o: &Timed) -> bool {
        (self.at, self.seq) == (o.at, o.seq)
    }
}
impl Eq for Timed {}
impl PartialOrd for Timed {
    fn partial_cmp(&self, o: &Timed) -> Option<CmpOrdering> {
        Some(self.cmp(o))
    }
}
impl Ord for Timed {
    // reversed: the heap pops the earliest job first
    fn cmp(&self, o: &Timed) -> CmpOrdering {
        (o.at, o.seq).cmp(&(self.at, self.seq))
    }
}

#[derive(Default)]
struct Queue {
    heap: BinaryHeap<Timed>,
    seq: u64,
}

/// everything the threads of one drone share
pub struct DroneShared {
    pub index: usize,
    pub clock: Clock,
    pub device: Mutex<Device>,
    pub physics: Arc<PhysicsShared>,
    pub physics_tx: Mutex<Sender<PhysicsMsg>>,
    client: Mutex<Option<(u64, TcpStream)>>,
    next_conn: AtomicU64,
    queue: Mutex<Queue>,
    wake: Condvar,
    pub stop: Arc<AtomicBool>,
    pub port: u16,
}

/// lock, ignoring poisoning (a panicked thread already logged it)
pub fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

impl DroneShared {
    pub fn new(
        index: usize,
        clock: Clock,
        device: Device,
        physics: Arc<PhysicsShared>,
        physics_tx: Sender<PhysicsMsg>,
        stop: Arc<AtomicBool>,
        port: u16,
    ) -> DroneShared {
        DroneShared {
            index,
            clock,
            device: Mutex::new(device),
            physics,
            physics_tx: Mutex::new(physics_tx),
            client: Mutex::new(None),
            next_conn: AtomicU64::new(1),
            queue: Mutex::new(Queue::default()),
            wake: Condvar::new(),
            stop,
            port,
        }
    }

    pub fn id(&self) -> usize {
        self.index + 1
    }

    pub fn snapshot(&self) -> Snapshot {
        *lock(&self.physics.snapshots[self.index])
    }

    pub fn send_physics(&self, msg: PhysicsMsg) {
        let _ = lock(&self.physics_tx).send(msg);
    }

    pub fn schedule(&self, at: Duration, job: Job) {
        let mut q = lock(&self.queue);
        q.seq += 1;
        let seq = q.seq;
        q.heap.push(Timed { at, seq, job });
        drop(q);
        self.wake.notify_one();
    }

    /// carry out the actions of one frame from connection `conn`
    pub fn carry_out(&self, now: Duration, conn: u64, actions: Vec<Action>) {
        for a in actions {
            match a {
                Action::Send { at, frame } => self.schedule(at, Job::Send { conn, frame }),
                Action::DroneReply {
                    build_at,
                    send_at,
                    data_type,
                } => self.schedule(
                    build_at,
                    Job::BuildReply {
                        conn,
                        data_type,
                        send_at,
                    },
                ),
                Action::Firmware { at, command } => self.schedule(at, Job::Firmware(command)),
                Action::StartJoystickPush => {
                    let (generation, every) = {
                        let d = lock(&self.device);
                        (
                            d.controller.push_generation,
                            d.profile().controller.joystick_push_interval,
                        )
                    };
                    let at = now + Duration::from_secs_f64(every);
                    self.schedule(at, Job::JoystickPush { generation });
                }
            }
        }
    }

    /// one sample from the pilot's device, on the caller's (device) thread:
    /// the controller firmware runs at once and its packets go through the
    /// radio link like a script's. in LINK mode the button presses are passed
    /// to the script as Button events (only there, like the real controller)
    pub fn pilot_input(&self, input: &controller_io::PilotInput) {
        let now = self.clock.now();
        let age_ms = input.at.elapsed().as_micros() as f64 / 1000.0;
        let snap = self.snapshot();
        let (actions, before, after, link) = {
            let mut d = lock(&self.device);
            let before = d.pilot.held();
            let actions = d.pilot_input(now, input, age_ms, &snap);
            (actions, before, d.pilot.held(), d.controller.in_link_mode())
        };
        self.carry_out(now, 0, actions);
        if link {
            for (bit, _) in controller_io::buttons::NAMES {
                if after & bit != 0 && before & bit == 0 {
                    self.button(bit, ButtonAction::Down);
                } else if before & bit != 0 && after & bit == 0 {
                    self.button(bit, ButtonAction::Up);
                }
            }
        }
    }

    /// start the controller firmware's clock
    pub fn start_pilot_clock(&self) {
        let every = lock(&self.device).profile().pilot.control_interval;
        let at = self.clock.now() + Duration::from_secs_f64(every);
        self.schedule(at, Job::PilotTick);
    }

    /// queue a button action from the control port
    pub fn button(&self, code: u16, action: ButtonAction) {
        let now = self.clock.now();
        let (events, generation) = {
            let mut d = lock(&self.device);
            let p = d.profile().controller.clone();
            let generation = match action {
                ButtonAction::Down => {
                    let g = d.controller.new_generation();
                    d.controller.held.insert(code, g);
                    Some((g, p.button_first_press))
                }
                _ => {
                    d.controller.held.remove(&code);
                    None
                }
            };
            (button_events(action, &p), generation)
        };
        for (t, event) in events {
            let at = now + Duration::from_secs_f64(t);
            if action == ButtonAction::Down && event == ButtonEvent::Press {
                continue;
            }
            self.schedule(at, Job::Button { code, event });
        }
        if let Some((generation, first)) = generation {
            let at = now + Duration::from_secs_f64(first);
            self.schedule(at, Job::ButtonRepeat { code, generation });
        }
    }

    /// write a frame to the client, if it's still `conn` (None = whoever is on)
    fn write(&self, conn: Option<u64>, frame: &Frame) {
        let Ok(bytes) = frame.encode() else {
            eprintln!(
                "[device-emulator] drone {}: reply too long, not sent: {frame:?}",
                self.id()
            );
            return;
        };
        let mut client = lock(&self.client);
        let Some((current, stream)) = client.as_mut() else {
            return;
        };
        if conn.is_some_and(|c| c != *current) {
            return;
        }
        if stream.write_all(&bytes).is_ok() {
            lock(&self.device).stats.count_tx(frame);
        }
    }

    fn run_job(&self, now: Duration, job: Job) {
        match job {
            Job::Send { conn, frame } => self.write(Some(conn), &frame),
            Job::BuildReply {
                conn,
                data_type,
                send_at,
            } => {
                let snap = self.snapshot();
                let frame = lock(&self.device).drone_reply(data_type, &snap, now);
                if let Some(frame) = frame {
                    self.schedule(send_at, Job::Send { conn, frame });
                }
            }
            Job::Firmware(command) => self.send_physics(PhysicsMsg::Command {
                drone: self.index,
                command,
            }),
            Job::JoystickPush { generation } => self.joystick_push(now, generation),
            Job::Button { code, event } => self.write(None, &Device::button_frame(code, event)),
            Job::ButtonRepeat { code, generation } => {
                let (held, every) = {
                    let d = lock(&self.device);
                    (
                        d.controller.held.get(&code) == Some(&generation),
                        d.profile().controller.button_repeat,
                    )
                };
                if held {
                    self.write(None, &Device::button_frame(code, ButtonEvent::Press));
                    let at = now + Duration::from_secs_f64(every);
                    self.schedule(at, Job::ButtonRepeat { code, generation });
                }
            }
            Job::PilotTick => {
                let snap = self.snapshot();
                let (actions, every) = {
                    let mut d = lock(&self.device);
                    (d.pilot_tick(now, &snap), d.profile().pilot.control_interval)
                };
                self.carry_out(now, 0, actions);
                self.schedule(now + Duration::from_secs_f64(every), Job::PilotTick);
            }
        }
    }

    fn joystick_push(&self, now: Duration, generation: u64) {
        let (frame, every) = {
            let mut d = lock(&self.device);
            if d.controller.push_generation != generation {
                return;
            }
            (
                d.joystick_push(),
                d.profile().controller.joystick_push_interval,
            )
        };
        let Some(frame) = frame else {
            return;
        };
        self.write(None, &frame);
        let at = now + Duration::from_secs_f64(every);
        self.schedule(at, Job::JoystickPush { generation });
    }

    /// run due jobs until stopped
    fn scheduler_loop(&self) {
        let mut q = lock(&self.queue);
        while !self.stop.load(Ordering::Relaxed) {
            let now = self.clock.now();
            match q.heap.peek().map(|t| t.at) {
                Some(at) if at <= now => {
                    let job = q.heap.pop().map(|t| t.job);
                    drop(q);
                    if let Some(job) = job {
                        self.run_job(now, job);
                    }
                    q = lock(&self.queue);
                }
                Some(at) if at - now > COARSE => {
                    q = self
                        .wake
                        .wait_timeout(q, (at - now - COARSE).min(POLL))
                        .unwrap_or_else(std::sync::PoisonError::into_inner)
                        .0;
                }
                Some(at) => {
                    drop(q);
                    std::thread::sleep((at - now).min(FINE));
                    q = lock(&self.queue);
                }
                None => {
                    q = self
                        .wake
                        .wait_timeout(q, POLL)
                        .unwrap_or_else(std::sync::PoisonError::into_inner)
                        .0;
                }
            }
        }
    }

    /// serve one client until it leaves
    fn serve(&self, stream: TcpStream, peer: SocketAddr) {
        let conn = self.next_conn.fetch_add(1, Ordering::Relaxed);
        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(POLL));
        let Ok(writer) = stream.try_clone() else {
            return;
        };
        *lock(&self.client) = Some((conn, writer));
        eprintln!(
            "[device-emulator] drone {}: client {peer} connected",
            self.id()
        );
        self.read_loop(stream, conn);
        *lock(&self.client) = None;
        eprintln!(
            "[device-emulator] drone {}: client {peer} left, state kept",
            self.id()
        );
    }

    fn read_loop(&self, mut stream: TcpStream, conn: u64) {
        let mut decoder = Decoder::new();
        let mut buf = [0u8; READ_BUFFER];
        while !self.stop.load(Ordering::Relaxed) {
            let n = match stream.read(&mut buf) {
                Ok(0) => return,
                Ok(n) => n,
                Err(e)
                    if matches!(
                        e.kind(),
                        ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                    ) =>
                {
                    continue;
                }
                Err(_) => return,
            };
            let now = self.clock.now();
            for event in decoder.push_at(now, &buf[..n]) {
                self.on_event(now, conn, event);
            }
        }
    }

    fn on_event(&self, now: Duration, conn: u64, event: DecodeEvent) {
        match event {
            DecodeEvent::Frame(frame) => {
                let snap = self.snapshot();
                let actions = lock(&self.device).on_frame(now, &frame, &snap);
                self.carry_out(now, conn, actions);
            }
            DecodeEvent::Error(e) => {
                let kind = format!("{e:?}");
                let kind = kind.split([' ', '{']).next().unwrap_or("error").to_string();
                lock(&self.device).stream_error(&kind, e.bytes_dropped());
            }
        }
    }

    /// a script (tcp client) is connected to this drone's port
    pub fn client_connected(&self) -> bool {
        lock(&self.client).is_some()
    }
}

/// accept clients on `listener` until stopped; one at a time
fn accept_loop(shared: &Arc<DroneShared>, listener: &TcpListener) {
    for incoming in listener.incoming() {
        if shared.stop.load(Ordering::Relaxed) {
            return;
        }
        let Ok(stream) = incoming else {
            continue;
        };
        let peer = stream
            .peer_addr()
            .unwrap_or_else(|_| SocketAddr::from(([127, 0, 0, 1], 0)));
        if shared.client_connected() {
            eprintln!(
                "[device-emulator] drone {}: refused {peer}, a client is already connected",
                shared.id()
            );
            let _ = stream.shutdown(std::net::Shutdown::Both);
            continue;
        }
        let s = shared.clone();
        // claim the slot before the next accept so two quick clients can't both get in
        *lock(&s.client) = stream.try_clone().ok().map(|w| (0, w));
        let spawned = std::thread::Builder::new()
            .name(format!("drone{}-client", s.id()))
            .spawn(move || s.serve(stream, peer));
        if spawned.is_err() {
            *lock(&shared.client) = None;
        }
    }
}

/// start the accept and scheduler threads for one drone
pub fn spawn(
    shared: &Arc<DroneShared>,
    listener: TcpListener,
) -> std::io::Result<Vec<JoinHandle<()>>> {
    let a = shared.clone();
    let accept = std::thread::Builder::new()
        .name(format!("drone{}-accept", shared.id()))
        .spawn(move || accept_loop(&a, &listener))?;
    let s = shared.clone();
    let scheduler = std::thread::Builder::new()
        .name(format!("drone{}-scheduler", shared.id()))
        .spawn(move || s.scheduler_loop())?;
    Ok(vec![accept, scheduler])
}

/// unblock a listener's accept() so its thread sees the stop flag
pub fn wake_listener(port: u16) {
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    let _ = TcpStream::connect_timeout(&addr, POLL);
}

/// wake the scheduler so it sees the stop flag
pub fn wake_scheduler(shared: &DroneShared) {
    shared.wake.notify_all();
}
