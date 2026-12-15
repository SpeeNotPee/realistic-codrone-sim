//! what the emulated controller (0x20) and, behind the radio, the drone
//! (0x10) do with each frame from the pc (Base 0x70, or Tester 0xA0 for a few
//! library helpers). the decisions are pure: `on_frame` returns timed actions
//! (frames to send, replies to build, commands for the firmware) and the
//! server carries them out. docs/emulator.md has the full packet table.
//!
//! times are durations since the emulator started.

use crate::args::Edition;
use crate::colors::{DEFAULT_SURFACE, SurfaceTable, card_color};
use crate::inputs::{JoystickReporter, StickPositions};
use crate::link::{LostSignal, RadioLink};
use crate::pilot::{PilotAction, PilotContext, PilotFirmware, PilotStatus};
use crate::replies;
use crate::screen::Screen;
use cde_protocol::enums::{
    BuzzerMode, CommandType, DisplayAlign, DisplayFont, DisplayLine, DisplayPixel, FlightEvent,
    ModeController, VibratorMode, model_number,
};
use cde_protocol::packets::{self as pkt, Ack, Address, Button, CpuId, LostConnection};
use cde_protocol::{DataType, DeviceType, Frame, Packet, crc16_update};
use sim_core::rng::Rng;
use sim_core::{
    Command, Environment, FlipDirection, Led, PositionMove, Profile, Realism, Snapshot, Sticks,
    Trim,
};
use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

/// how many recent unknown packets, sounds and light events are kept
const RECENT_LIMIT: usize = 64;
/// sounds kept for the app between two drain_sounds calls
const APP_SOUND_LIMIT: usize = 256;
/// the controller's measured 23 byte State reply (hw spike 2026-12-08). the
/// library has no layout for it and ignores it; byte 1 is the controller mode
const CONTROLLER_STATE: [u8; 23] = [
    0x12, 0x80, 0x09, 0x30, 0x9c, 0x0a, 0x7c, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x59, 0x77, 0x10,
    0x00, 0x03, 0x00, 0x00, 0x00, 0x19, 0x32,
];
const CONTROLLER_STATE_MODE_BYTE: usize = 1;
/// the JROTC edition reports 5 byte addresses, the standard one 16
const ADDRESS_LEN_STANDARD: usize = 16;
const ADDRESS_LEN_JROTC: usize = 5;
/// LightModeDrone BodyManual, what a LightManual packet leaves the led in
const LIGHT_MODE_BODY_MANUAL: u8 = 0x21;
/// LightManual drone flag bits for the body led colours
const LIGHT_FLAG_RED: u16 = 0x02;
const LIGHT_FLAG_GREEN: u16 = 0x04;
const LIGHT_FLAG_BLUE: u16 = 0x08;

/// independent random streams derived from the run seed
#[derive(Clone, Copy, Debug)]
pub enum Stream {
    Physics,
    Link,
    Identity,
}

/// a seed for one drone and one purpose, so streams never overlap
pub fn stream_seed(seed: u64, drone_id: u8, stream: Stream) -> u64 {
    let s = match stream {
        Stream::Physics => 0,
        Stream::Link => 1,
        Stream::Identity => 2,
    };
    let mut r = Rng::new(seed ^ (u64::from(drone_id) << 32) ^ (s << 48));
    r.next_u64()
}

/// something to do because of a frame
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    /// write this frame to the pc at `at`
    Send { at: Duration, frame: Frame },
    /// build the drone's reply from the state at `build_at`, send at `send_at`
    DroneReply {
        build_at: Duration,
        send_at: Duration,
        data_type: DataType,
    },
    /// the drone's firmware gets this at `at`
    Firmware { at: Duration, command: Command },
    /// the controller just went into LINK mode: start the joystick stream
    StartJoystickPush,
}

/// an led as a light packet left it
#[derive(Clone, Debug, PartialEq)]
pub struct LedRecord {
    pub packet: &'static str,
    pub mode: u8,
    pub color: [u8; 3],
    pub interval: u16,
    /// a Colors palette index, if the packet named one instead of rgb
    pub palette: Option<u8>,
}

/// a buzzer or vibrator command, as received
#[derive(Clone, Debug, PartialEq)]
pub struct SoundEvent {
    pub t: f64,
    pub device: &'static str,
    pub kind: &'static str,
    pub mode: String,
    /// buzzer: hz or note index, time ms. vibrator: on, off, total ms
    pub values: Vec<u32>,
}

/// a packet the emulator couldn't act on
#[derive(Clone, Debug, PartialEq)]
pub struct UnknownPacket {
    pub t: f64,
    pub key: String,
    pub data_type: u8,
    pub from: u8,
    pub to: u8,
    pub len: usize,
    pub reason: String,
}

/// unknown and unsupported packets: logged once per kind, counted, the last
/// few kept for the control port's snapshot
#[derive(Clone, Debug, Default)]
pub struct UnknownLog {
    pub counts: BTreeMap<String, u64>,
    pub recent: VecDeque<UnknownPacket>,
}

/// packet counters
#[derive(Clone, Debug, Default)]
pub struct Stats {
    /// data type -> target device -> frames from the pc
    pub rx: BTreeMap<String, BTreeMap<String, u64>>,
    /// data type -> source device -> frames to the pc
    pub tx: BTreeMap<String, BTreeMap<String, u64>>,
    /// drone packets lost for coming too soon after the last accepted one
    pub radio_gap_drops: u64,
    /// drone requests whose reply was lost (Realistic mode)
    pub radio_lost_replies: u64,
    /// packets the emulated controller firmware sent the drone for the pilot
    pub pilot_packets: u64,
    /// byte stream problems: skipped bytes, crc errors, timeouts
    pub stream_errors: BTreeMap<String, u64>,
}

impl Stats {
    pub fn count_tx(&mut self, frame: &Frame) {
        *self
            .tx
            .entry(type_name(frame.data_type))
            .or_default()
            .entry(device_name(frame.from))
            .or_default() += 1;
    }

    fn count_rx(&mut self, frame: &Frame) {
        *self
            .rx
            .entry(type_name(frame.data_type))
            .or_default()
            .entry(device_name(frame.to))
            .or_default() += 1;
    }
}

pub fn type_name(raw: u8) -> String {
    DataType::from_raw(raw).map_or_else(|| format!("0x{raw:02X}"), |d| d.name().to_string())
}

pub fn device_name(raw: u8) -> String {
    DeviceType::from_raw(raw).map_or_else(|| format!("0x{raw:02X}"), |d| d.name().to_string())
}

/// the virtual physical controller
#[derive(Clone, Debug)]
pub struct Controller {
    pub mode: ModeController,
    pub sticks: StickPositions,
    reporter: JoystickReporter,
    pub screen: Screen,
    pub led: Option<LedRecord>,
    pub backlight: bool,
    /// goes up on every Display packet drawn
    pub screen_revision: u64,
    /// a script drew on the screen since the start
    pub drawn_by_script: bool,
    /// buttons held down by the control port, with the hold's generation
    pub held: BTreeMap<u16, u64>,
    /// generation of the running LINK joystick stream
    pub push_generation: u64,
    next_generation: u64,
}

impl Default for Controller {
    fn default() -> Controller {
        Controller {
            mode: ModeController::Control,
            sticks: StickPositions::default(),
            reporter: JoystickReporter::default(),
            screen: Screen::default(),
            led: None,
            backlight: true,
            screen_revision: 0,
            drawn_by_script: false,
            held: BTreeMap::new(),
            push_generation: 0,
            next_generation: 1,
        }
    }
}

impl Controller {
    pub fn new_generation(&mut self) -> u64 {
        self.next_generation += 1;
        self.next_generation
    }

    pub fn in_link_mode(&self) -> bool {
        self.mode == ModeController::Link
    }
}

/// drone side state the firmware model doesn't care about
#[derive(Clone, Debug)]
pub struct DroneExtras {
    pub lost_connection: LostConnection,
    pub weight: Option<f32>,
    pub motors: Option<[i16; 4]>,
    pub motor_single: Option<(u8, i16)>,
    pub last_ack: Ack,
    pub light_events: VecDeque<LedRecord>,
    pub controller_ack: Ack,
}

/// fake but stable addresses and cpu ids from the seed
#[derive(Clone, Debug)]
struct Identities {
    drone_address: Vec<u8>,
    controller_address: Vec<u8>,
    drone_cpu: [u8; 12],
    controller_cpu: [u8; 12],
}

impl Identities {
    fn new(seed: u64, edition: Edition) -> Identities {
        let mut r = Rng::new(seed);
        let mut bytes = |n: usize| (0..n).map(|_| r.next_u64() as u8).collect::<Vec<u8>>();
        let len = match edition {
            Edition::Standard => ADDRESS_LEN_STANDARD,
            Edition::Jrotc => ADDRESS_LEN_JROTC,
        };
        let drone_address = bytes(len);
        let controller_address = bytes(len);
        let mut cpu = || {
            let mut out = [0u8; 12];
            out.copy_from_slice(&bytes(12));
            out
        };
        let drone_cpu = cpu();
        let controller_cpu = cpu();
        Identities {
            drone_address,
            controller_address,
            drone_cpu,
            controller_cpu,
        }
    }
}

/// how one emulated drone + controller pair is set up
#[derive(Clone, Debug)]
pub struct DeviceSetup {
    pub drone_id: u8,
    pub profile: Profile,
    pub env: Environment,
    pub realism: Realism,
    pub edition: Edition,
    pub seed: u64,
}

/// one controller + drone pair
#[derive(Clone, Debug)]
pub struct Device {
    pub id: u8,
    profile: Profile,
    env: Environment,
    edition: Edition,
    link: RadioLink,
    pub controller: Controller,
    pub drone: DroneExtras,
    /// the controller firmware for the pilot's sticks and buttons
    pub pilot: PilotFirmware,
    pub sounds: VecDeque<SoundEvent>,
    /// sounds the app hasn't drained yet
    pub app_sounds: VecDeque<SoundEvent>,
    /// pilot firmware notices per kind
    pub pilot_notices: BTreeMap<String, u64>,
    pub stats: Stats,
    pub unknown: UnknownLog,
    surfaces: SurfaceTable,
    surface: String,
    ids: Identities,
}

/// the outcome of handling one packet
type Handled = Result<Vec<Action>, String>;

impl Device {
    pub fn new(s: &DeviceSetup) -> Device {
        let lost = s.profile.firmware.lost_connection_times;
        let ms = |v: f64| v.max(0.0).round();
        Device {
            id: s.drone_id,
            profile: s.profile.clone(),
            env: s.env,
            edition: s.edition,
            link: {
                let mut link = RadioLink::new(
                    &s.profile.link,
                    s.realism,
                    stream_seed(s.seed, s.drone_id, Stream::Link),
                );
                link.set_radio(s.env.radio);
                link
            },
            controller: Controller::default(),
            drone: DroneExtras {
                lost_connection: LostConnection {
                    time_neutral: ms(lost[0]).min(f64::from(u16::MAX)) as u16,
                    time_landing: ms(lost[1]).min(f64::from(u16::MAX)) as u16,
                    time_stop: ms(lost[2]).min(f64::from(u32::MAX)) as u32,
                },
                weight: None,
                motors: None,
                motor_single: None,
                last_ack: Ack::default(),
                light_events: VecDeque::new(),
                controller_ack: Ack::default(),
            },
            pilot: PilotFirmware::new(
                s.profile.pilot.clone(),
                s.profile.controller.stick_edge_limit,
                s.profile.firmware.trim_range,
            ),
            sounds: VecDeque::new(),
            app_sounds: VecDeque::new(),
            pilot_notices: BTreeMap::new(),
            stats: Stats::default(),
            unknown: UnknownLog::default(),
            surfaces: SurfaceTable::bundled(),
            surface: DEFAULT_SURFACE.into(),
            ids: Identities::new(stream_seed(s.seed, s.drone_id, Stream::Identity), s.edition),
        }
    }

    pub fn profile(&self) -> &Profile {
        &self.profile
    }

    pub fn surface(&self) -> &str {
        &self.surface
    }

    /// change the surface under the colour sensors; false if it isn't known
    pub fn set_surface(&mut self, name: &str) -> bool {
        match self.surfaces.get(name) {
            Some(s) => {
                self.surface = s.name.clone();
                true
            }
            None => false,
        }
    }

    pub fn surface_names(&self) -> Vec<String> {
        self.surfaces.names()
    }

    pub fn link(&self) -> &RadioLink {
        &self.link
    }

    /// the environment the replies and the link work with
    pub fn environment(&self) -> Environment {
        self.env
    }

    /// a new environment mid run: altitude replies and the link's realism follow
    pub fn set_environment(&mut self, env: Environment) {
        self.env = env;
        self.link.set_realism(env.realism);
        self.link.set_radio(env.radio);
    }

    // ------------------------------------------------------------ pilot

    pub fn pilot_context(&self, snap: &Snapshot) -> PilotContext {
        PilotContext {
            flight_state: snap.flight_state,
            speed_level: snap.speed_level,
            trim: snap.trim,
            link_mode: self.controller.in_link_mode(),
        }
    }

    /// one sample of the pilot's device at `now` (`age_ms` old already). the
    /// virtual controller's sticks follow it, so a script reading Joystick
    /// sees the pilot's real sticks
    pub fn pilot_input(
        &mut self,
        now: Duration,
        input: &controller_io::PilotInput,
        age_ms: f64,
        snap: &Snapshot,
    ) -> Vec<Action> {
        let s = input.sticks.clamped();
        self.controller.sticks = StickPositions {
            lx: s.left_x,
            ly: s.left_y,
            rx: s.right_x,
            ry: s.right_y,
        };
        if !input.connected {
            self.controller.sticks = StickPositions::default();
        }
        let ctx = self.pilot_context(snap);
        let actions = self.pilot.input(now, input, age_ms, &ctx);
        self.pilot_actions(now, actions, snap)
    }

    /// the controller firmware's clock tick
    pub fn pilot_tick(&mut self, now: Duration, snap: &Snapshot) -> Vec<Action> {
        let mut out = self.lost_signal(now);
        let ctx = self.pilot_context(snap);
        let actions = self.pilot.tick(now, &ctx);
        out.extend(self.pilot_actions(now, actions, snap));
        out
    }

    /// the controller's keep-alive on the pilot clock: when the radio
    /// conditions starve the link past the drone's LostConnection times, the
    /// drone centres its sticks, lands, then stops (link.rs, assumed until
    /// hardware check 10)
    fn lost_signal(&mut self, now: Duration) -> Vec<Action> {
        let l = self.drone.lost_connection;
        let times = [
            f64::from(l.time_neutral),
            f64::from(l.time_landing),
            f64::from(l.time_stop),
        ];
        let command = match self.link.keep_alive(now, times) {
            Some(LostSignal::Neutral) => Command::Control(Sticks::CENTRE),
            Some(LostSignal::Landing) => Command::Land,
            Some(LostSignal::Stopped) => Command::Stop,
            Some(LostSignal::Connected) | None => return Vec::new(),
        };
        vec![Action::Firmware { at: now, command }]
    }

    pub fn pilot_status(&self, now: Duration, snap: &Snapshot) -> PilotStatus {
        self.pilot.status(now, &self.pilot_context(snap))
    }

    fn pilot_actions(
        &mut self,
        now: Duration,
        actions: Vec<PilotAction>,
        snap: &Snapshot,
    ) -> Vec<Action> {
        let mut out = Vec::new();
        for a in actions {
            match a {
                PilotAction::Radio(p) => {
                    self.stats.pilot_packets += 1;
                    let frame = p.to_frame(DeviceType::Controller, DeviceType::Drone);
                    out.extend(self.for_drone(now, &frame, snap));
                }
                PilotAction::Backlight(on) => self.controller.backlight = on,
                PilotAction::Notice(text) => {
                    let n = self.pilot_notices.entry(text.clone()).or_default();
                    *n += 1;
                    if *n == 1 {
                        eprintln!(
                            "[device-emulator] drone {} controller: {text} (logged once, counted)",
                            self.id
                        );
                    }
                }
            }
        }
        out
    }

    /// handle one frame from the pc that arrived at `now`
    pub fn on_frame(&mut self, now: Duration, frame: &Frame, snap: &Snapshot) -> Vec<Action> {
        self.stats.count_rx(frame);
        let from_pc = matches!(
            frame.from_device(),
            Some(DeviceType::Base | DeviceType::Tester)
        );
        let result = if !from_pc {
            Err(format!(
                "from {} (only Base and Tester talk to the controller)",
                device_name(frame.from)
            ))
        } else {
            match frame.to_device() {
                Some(DeviceType::Controller) => self.for_controller(now, frame),
                Some(DeviceType::Drone) => Ok(self.for_drone(now, frame, snap)),
                _ => Err(format!("addressed to {}", device_name(frame.to))),
            }
        };
        result.unwrap_or_else(|reason| {
            self.log_unknown(now, frame, &reason);
            Vec::new()
        })
    }

    /// a byte stream problem from the decoder
    pub fn stream_error(&mut self, kind: &str, bytes: usize) {
        *self.stats.stream_errors.entry(kind.into()).or_default() += 1;
        eprintln!(
            "[device-emulator] drone {}: dropped {bytes} byte(s) from the pc: {kind}",
            self.id
        );
    }

    fn log_unknown(&mut self, now: Duration, frame: &Frame, reason: &str) {
        let key = format!(
            "{} {}>{}: {reason}",
            type_name(frame.data_type),
            device_name(frame.from),
            device_name(frame.to)
        );
        let n = self.unknown.counts.entry(key.clone()).or_default();
        *n += 1;
        if *n == 1 {
            eprintln!(
                "[device-emulator] drone {}: unsupported packet {key} (logged once, counted)",
                self.id
            );
        }
        if self.unknown.recent.len() == RECENT_LIMIT {
            self.unknown.recent.pop_front();
        }
        self.unknown.recent.push_back(UnknownPacket {
            t: now.as_secs_f64(),
            key,
            data_type: frame.data_type,
            from: frame.from,
            to: frame.to,
            len: frame.payload.len(),
            reason: reason.to_string(),
        });
    }

    // ------------------------------------------------------------ controller

    fn for_controller(&mut self, now: Duration, frame: &Frame) -> Handled {
        let reply_at = now + self.link.controller_reply_time();
        let packet = frame.packet().map_err(|e| e.to_string())?;
        match packet {
            Packet::Request(r) => self.controller_request(r.data_type, reply_at),
            Packet::RequestOption(r) => self.controller_request(r.data_type, reply_at),
            Packet::Command(c) => self.controller_command(now, frame, &c),
            Packet::Buzzer(b) => {
                self.record_buzzer(now, "controller", &b);
                Ok(Vec::new())
            }
            Packet::Vibrator(v) => {
                self.record_vibrator(now, &v);
                Ok(Vec::new())
            }
            Packet::Joystick(_) | Packet::Button(_) => {
                Err("the pc can't send controller input".into())
            }
            p if self.draw(&p)? => {
                self.controller.screen_revision += 1;
                self.controller.drawn_by_script = true;
                Ok(Vec::new())
            }
            p => match light_record(&p) {
                Some(rec) => {
                    self.controller.led = Some(rec);
                    Ok(Vec::new())
                }
                None => Err("not emulated for the controller".into()),
            },
        }
    }

    fn controller_request(&mut self, data_type: u8, at: Duration) -> Handled {
        let dt = DataType::from_raw(data_type).ok_or("request for an unknown data type")?;
        let frame = match dt {
            DataType::State => {
                let mut payload = CONTROLLER_STATE.to_vec();
                payload[CONTROLLER_STATE_MODE_BYTE] = self.controller.mode.raw();
                Frame::new(
                    DataType::State,
                    DeviceType::Controller,
                    DeviceType::Base,
                    payload,
                )
            }
            _ => self
                .controller_reply(dt)
                .ok_or_else(|| format!("controller doesn't answer {} requests", dt.name()))?
                .to_frame(DeviceType::Controller, DeviceType::Base),
        };
        Ok(vec![Action::Send { at, frame }])
    }

    fn controller_reply(&mut self, dt: DataType) -> Option<Packet> {
        Some(match dt {
            DataType::Information => Packet::Information(replies::information(
                self.controller_model(),
                &self.profile.identity,
            )),
            DataType::Address => Packet::Address(Address {
                address: self.ids.controller_address.clone(),
            }),
            DataType::CpuId => Packet::CpuId(CpuId {
                cpu_id: self.ids.controller_cpu,
            }),
            DataType::LostConnection => Packet::LostConnection(self.drone.lost_connection),
            DataType::Joystick => Packet::Joystick(self.joystick()),
            DataType::Ack => Packet::Ack(self.drone.controller_ack),
            _ => return None,
        })
    }

    fn controller_command(&mut self, now: Duration, frame: &Frame, c: &pkt::Command) -> Handled {
        match CommandType::from_raw(c.command_type) {
            Some(CommandType::ModeController) => self.mode_controller(now, frame, c.option),
            Some(CommandType::Backlight) => {
                self.controller.backlight = c.option != 0;
                Ok(Vec::new())
            }
            _ => Err(format!(
                "command type 0x{:02X} not emulated for the controller",
                c.command_type
            )),
        }
    }

    /// LINK (0x80) or Control (0x10), acked like the real controller did
    fn mode_controller(&mut self, now: Duration, frame: &Frame, option: u8) -> Handled {
        let mode = match ModeController::from_raw(option) {
            Some(m @ (ModeController::Link | ModeController::Control)) => m,
            _ => return Err(format!("ModeController option 0x{option:02X} not emulated")),
        };
        let ack = ack_for(now, frame);
        self.drone.controller_ack = ack;
        let was_link = self.controller.in_link_mode();
        self.controller.mode = mode;
        self.controller.push_generation = self.controller.new_generation();
        let mut out = vec![Action::Send {
            at: now + self.link.controller_reply_time(),
            frame: Packet::Ack(ack).to_frame(DeviceType::Controller, DeviceType::Base),
        }];
        if mode == ModeController::Link && !was_link {
            out.push(Action::StartJoystickPush);
        }
        Ok(out)
    }

    fn controller_model(&self) -> u32 {
        match self.edition {
            Edition::Standard => model_number::DRONE_4_CONTROLLER_P3,
            Edition::Jrotc => model_number::DRONE_12_CONTROLLER_P1,
        }
    }

    fn drone_model(&self) -> u32 {
        match self.edition {
            Edition::Standard => model_number::DRONE_8_DRONE_P3,
            Edition::Jrotc => model_number::DRONE_12_DRONE_P3,
        }
    }

    /// the sticks as a Joystick packet (direction and event like the real one)
    pub fn joystick(&mut self) -> pkt::Joystick {
        let p = self.profile.controller.clone();
        self.controller.reporter.report(self.controller.sticks, &p)
    }

    /// the unrequested joystick packet of LINK mode, None outside LINK
    pub fn joystick_push(&mut self) -> Option<Frame> {
        self.controller.in_link_mode().then(|| {
            Packet::Joystick(self.joystick()).to_frame(DeviceType::Controller, DeviceType::Base)
        })
    }

    /// a Button frame from the controller
    pub fn button_frame(code: u16, event: cde_protocol::enums::ButtonEvent) -> Frame {
        Packet::Button(Button {
            button: code,
            event: event.raw(),
        })
        .to_frame(DeviceType::Controller, DeviceType::Base)
    }

    /// Display packets onto the screen. Ok(false) if it isn't a display packet
    fn draw(&mut self, p: &Packet) -> Result<bool, String> {
        let s = &mut self.controller.screen;
        let pixel = |v: u8| DisplayPixel::from_raw(v).ok_or(format!("unknown DisplayPixel {v}"));
        let line = |v: u8| DisplayLine::from_raw(v).ok_or(format!("unknown DisplayLine {v}"));
        let font = |v: u8| DisplayFont::from_raw(v).ok_or(format!("unknown DisplayFont {v}"));
        let (i, text) = (i32::from, |b: &[u8]| {
            String::from_utf8_lossy(b).into_owned()
        });
        match p {
            Packet::DisplayClearAll(c) => s.clear_all(pixel(c.pixel)?),
            Packet::DisplayClear(c) => {
                s.clear(i(c.x), i(c.y), i(c.width), i(c.height), pixel(c.pixel)?)
            }
            Packet::DisplayInvert(c) => s.invert(i(c.x), i(c.y), i(c.width), i(c.height)),
            Packet::DisplayDrawPoint(d) => s.point(i(d.x), i(d.y), pixel(d.pixel)?),
            Packet::DisplayDrawLine(d) => s.line(
                (i(d.x1), i(d.y1)),
                (i(d.x2), i(d.y2)),
                pixel(d.pixel)?,
                line(d.line)?,
            ),
            Packet::DisplayDrawRect(d) => s.rect(
                (i(d.x), i(d.y), i(d.width), i(d.height)),
                pixel(d.pixel)?,
                d.flag_fill != 0,
                line(d.line)?,
            ),
            Packet::DisplayDrawCircle(d) => s.circle(
                i(d.x),
                i(d.y),
                i(d.radius),
                pixel(d.pixel)?,
                d.flag_fill != 0,
            ),
            Packet::DisplayDrawString(d) => s.string(
                (i(d.x), i(d.y)),
                font(d.font)?,
                pixel(d.pixel)?,
                &text(&d.message),
            ),
            Packet::DisplayDrawStringAlign(d) => {
                let align = DisplayAlign::from_raw(d.align)
                    .ok_or(format!("unknown DisplayAlign {}", d.align))?;
                s.string_align(
                    (i(d.x_start), i(d.x_end), i(d.y)),
                    align,
                    font(d.font)?,
                    pixel(d.pixel)?,
                    &text(&d.message),
                )
            }
            Packet::DisplayImage(_) => {
                return Err("DisplayDrawImage not emulated (the library never sends it)".into());
            }
            _ => return Ok(false),
        }
        Ok(true)
    }

    // ------------------------------------------------------------ drone

    fn for_drone(&mut self, now: Duration, frame: &Frame, snap: &Snapshot) -> Vec<Action> {
        match self.link.offer_packet(now) {
            Ok(()) => {}
            Err(gap) => {
                // the air's losses (radio conditions) count in the link
                if gap {
                    self.stats.radio_gap_drops += 1;
                }
                return Vec::new();
            }
        }
        match self.drone_packet(now, frame, snap) {
            Ok(actions) => actions,
            Err(reason) => {
                self.log_unknown(now, frame, &reason);
                Vec::new()
            }
        }
    }

    fn drone_packet(&mut self, now: Duration, frame: &Frame, snap: &Snapshot) -> Handled {
        let packet = frame.packet().map_err(|e| e.to_string())?;
        let at = self.link.command_arrival(now);
        let fw = |command| Ok(vec![Action::Firmware { at, command }]);
        match packet {
            Packet::Request(r) => self.drone_request(now, r.data_type),
            Packet::RequestOption(r) => self.drone_request(now, r.data_type),
            Packet::ControlQuad8(c) => {
                fw(Command::Control(sticks(c.roll, c.pitch, c.yaw, c.throttle)))
            }
            Packet::ControlQuad8AndRequestData(c) => {
                let mut out = self.drone_request(now, c.data_type)?;
                out.push(Action::Firmware {
                    at,
                    command: Command::Control(sticks(c.roll, c.pitch, c.yaw, c.throttle)),
                });
                Ok(out)
            }
            Packet::ControlPosition(c) => fw(Command::PositionMove(position_move(&c))),
            Packet::Command(c) => {
                self.command_ack(now, frame);
                fw(drone_command(&c)?)
            }
            Packet::CommandLightEvent(c) => {
                self.record_light_event(light_event_record(&Packet::CommandLightEvent(c)));
                self.command_ack(now, frame);
                fw(drone_command(&c.command)?)
            }
            Packet::CommandLightEventColor(c) => {
                self.record_light_event(light_event_record(&Packet::CommandLightEventColor(c)));
                self.command_ack(now, frame);
                fw(drone_command(&c.command)?)
            }
            Packet::CommandLightEventColors(c) => {
                self.record_light_event(light_event_record(&Packet::CommandLightEventColors(c)));
                self.command_ack(now, frame);
                fw(drone_command(&c.command)?)
            }
            Packet::Trim(t) => fw(Command::SetTrim(trim_of(&t))),
            Packet::Buzzer(b) => {
                self.record_buzzer(now, "drone", &b);
                Ok(Vec::new())
            }
            Packet::Motor(m) => {
                let values = m.motor.map(|b| b.value);
                self.drone.motors = Some(values);
                fw(Command::SetMotors(values))
            }
            Packet::MotorSingle(m) => {
                self.drone.motor_single = Some((m.target, m.value));
                fw(Command::SetMotorSingle {
                    motor: m.target,
                    value: m.value,
                })
            }
            Packet::LostConnection(l) => {
                self.drone.lost_connection = l;
                Ok(Vec::new())
            }
            Packet::Weight(w) => {
                self.drone.weight = Some(w.weight);
                Err("Weight stored, payload weight is not emulated".into())
            }
            p => {
                if let Some(rec) = light_record(&p) {
                    let led = to_led(&rec, snap.led);
                    return fw(Command::SetLed(led));
                }
                if let Some(rec) = light_event_record(&p) {
                    self.record_light_event(Some(rec));
                    return Ok(Vec::new());
                }
                Err("not emulated for the drone".into())
            }
        }
    }

    fn drone_request(&mut self, now: Duration, data_type: u8) -> Handled {
        let dt = DataType::from_raw(data_type).ok_or("request for an unknown data type")?;
        if !drone_answers(dt) {
            return Err(format!(
                "drone doesn't answer {} requests (not emulated)",
                dt.name()
            ));
        }
        let Some(rt) = self.link.request_round_trip(now) else {
            self.stats.radio_lost_replies += 1;
            return Ok(Vec::new());
        };
        Ok(vec![Action::DroneReply {
            build_at: now + rt / 2,
            send_at: now + rt,
            data_type: dt,
        }])
    }

    /// the drone's reply to a request, built from `snap` at `now`
    pub fn drone_reply(&mut self, dt: DataType, snap: &Snapshot, now: Duration) -> Option<Frame> {
        let sensors = &self.profile.sensors;
        let p = match dt {
            DataType::State => Packet::State(replies::state(snap)),
            DataType::Attitude => Packet::Attitude(replies::attitude(snap)),
            DataType::Position => Packet::Position(replies::position(snap)),
            DataType::Altitude => Packet::Altitude(replies::altitude(snap, sensors)),
            DataType::Motion => Packet::Motion(replies::motion(snap)),
            DataType::RawMotion => Packet::RawMotion(replies::raw_motion(snap, sensors)),
            DataType::RawFlow => Packet::RawFlow(replies::raw_flow(snap)),
            DataType::Range => Packet::Range(replies::range(snap, sensors)),
            DataType::CardColor => Packet::CardColor(card_color(snap.sensors.colors)),
            DataType::Trim => Packet::Trim(replies::trim(snap)),
            DataType::Count => Packet::Count(replies::count(snap, now)),
            DataType::Error => Packet::Error(replies::error(snap, now)),
            DataType::Bias => Packet::Bias(replies::bias()),
            DataType::Information => Packet::Information(replies::information(
                self.drone_model(),
                &self.profile.identity,
            )),
            DataType::Address => Packet::Address(Address {
                address: self.ids.drone_address.clone(),
            }),
            DataType::CpuId => Packet::CpuId(CpuId {
                cpu_id: self.ids.drone_cpu,
            }),
            DataType::LostConnection => Packet::LostConnection(self.drone.lost_connection),
            DataType::Joystick => Packet::Joystick(self.joystick()),
            DataType::Ack => Packet::Ack(self.drone.last_ack),
            _ => return None,
        };
        Some(p.to_frame(DeviceType::Drone, DeviceType::Base))
    }

    /// what get_ack_data reads back: the last Command the drone took. the real
    /// drone's acks are unmeasured, so none is pushed (assumed)
    fn command_ack(&mut self, now: Duration, frame: &Frame) {
        self.drone.last_ack = ack_for(now, frame);
    }

    fn record_buzzer(&mut self, now: Duration, device: &'static str, b: &pkt::Buzzer) {
        let mode = BuzzerMode::from_raw(b.mode)
            .map_or_else(|| format!("0x{:02X}", b.mode), |m| m.name().into());
        self.push_sound(SoundEvent {
            t: now.as_secs_f64(),
            device,
            kind: "buzzer",
            mode,
            values: vec![u32::from(b.value), u32::from(b.time)],
        });
    }

    fn record_vibrator(&mut self, now: Duration, v: &pkt::Vibrator) {
        let mode = VibratorMode::from_raw(v.mode)
            .map_or_else(|| format!("0x{:02X}", v.mode), |m| m.name().into());
        self.push_sound(SoundEvent {
            t: now.as_secs_f64(),
            device: "controller",
            kind: "vibrator",
            mode,
            values: vec![u32::from(v.on), u32::from(v.off), u32::from(v.total)],
        });
    }

    fn push_sound(&mut self, e: SoundEvent) {
        if self.app_sounds.len() == APP_SOUND_LIMIT {
            self.app_sounds.pop_front();
        }
        self.app_sounds.push_back(e.clone());
        if self.sounds.len() == RECENT_LIMIT {
            self.sounds.pop_front();
        }
        self.sounds.push_back(e);
    }

    /// sounds since the last call (the app plays them)
    pub fn drain_app_sounds(&mut self) -> Vec<SoundEvent> {
        self.app_sounds.drain(..).collect()
    }

    fn record_light_event(&mut self, rec: Option<LedRecord>) {
        if let Some(rec) = rec {
            if self.drone.light_events.len() == RECENT_LIMIT {
                self.drone.light_events.pop_front();
            }
            self.drone.light_events.push_back(rec);
        }
    }
}

/// an Ack for a frame: its data type and the crc16 it carried
fn ack_for(now: Duration, frame: &Frame) -> Ack {
    Ack {
        system_time: replies::millis(now),
        data_type: DataType::from_raw(frame.data_type).map_or(0, DataType::raw),
        crc16: crc16_update(crc16_update(0, &frame.header()), &frame.payload),
    }
}

/// request types the emulated drone answers
fn drone_answers(dt: DataType) -> bool {
    use DataType as D;
    matches!(
        dt,
        D::State
            | D::Attitude
            | D::Position
            | D::Altitude
            | D::Motion
            | D::RawMotion
            | D::RawFlow
            | D::Range
            | D::CardColor
            | D::Trim
            | D::Count
            | D::Error
            | D::Bias
            | D::Information
            | D::Address
            | D::CpuId
            | D::LostConnection
            | D::Joystick
            | D::Ack
    )
}

fn sticks(roll: i8, pitch: i8, yaw: i8, throttle: i8) -> Sticks {
    Sticks {
        roll: f64::from(roll),
        pitch: f64::from(pitch),
        yaw: f64::from(yaw),
        throttle: f64::from(throttle),
    }
}

fn position_move(c: &pkt::ControlPosition) -> PositionMove {
    PositionMove {
        x: f64::from(c.position_x),
        y: f64::from(c.position_y),
        z: f64::from(c.position_z),
        speed: f64::from(c.velocity),
        heading_deg: f64::from(c.heading),
        rotation_speed_deg: f64::from(c.rotational_velocity),
    }
}

fn trim_of(t: &pkt::Trim) -> Trim {
    Trim {
        roll: t.roll,
        pitch: t.pitch,
        yaw: t.yaw,
        throttle: t.throttle,
    }
}

/// the firmware command a drone-addressed packet carries, the same mapping
/// the live radio path uses. for replaying a recorded session through
/// sim-core (calibration, M6). None = the packet doesn't command the flight
/// (requests, lights, buzzer, ...); Err = a command packet the firmware
/// model doesn't emulate
pub fn flight_command(packet: &Packet) -> Option<Result<Command, String>> {
    let cmd = match packet {
        Packet::ControlQuad8(c) => Command::Control(sticks(c.roll, c.pitch, c.yaw, c.throttle)),
        Packet::ControlQuad8AndRequestData(c) => {
            Command::Control(sticks(c.roll, c.pitch, c.yaw, c.throttle))
        }
        Packet::ControlPosition(c) => Command::PositionMove(position_move(c)),
        Packet::Command(c) => return Some(drone_command(c)),
        Packet::CommandLightEvent(c) => return Some(drone_command(&c.command)),
        Packet::CommandLightEventColor(c) => return Some(drone_command(&c.command)),
        Packet::CommandLightEventColors(c) => return Some(drone_command(&c.command)),
        Packet::Trim(t) => Command::SetTrim(trim_of(t)),
        Packet::Motor(m) => Command::SetMotors(m.motor.map(|b| b.value)),
        Packet::MotorSingle(m) => Command::SetMotorSingle {
            motor: m.target,
            value: m.value,
        },
        _ => return None,
    };
    Some(Ok(cmd))
}

/// a Command packet for the drone as a firmware command
pub fn drone_command(c: &pkt::Command) -> Result<Command, String> {
    let opt = c.option;
    let ty = CommandType::from_raw(c.command_type)
        .ok_or_else(|| format!("unknown command type 0x{:02X}", c.command_type))?;
    match ty {
        CommandType::Stop => Ok(Command::EmergencyStop),
        CommandType::ModeControlFlight => replies::control_mode_from(opt)
            .map(Command::SetControlMode)
            .ok_or_else(|| {
                format!("ModeControlFlight 0x{opt:02X} is not a ModeControlFlight value")
            }),
        CommandType::Headless => match opt {
            0x01 => Ok(Command::SetHeadless(true)),
            0x02 => Ok(Command::SetHeadless(false)),
            _ => Err(format!("Headless 0x{opt:02X} is not Headless or Normal")),
        },
        CommandType::ControlSpeed => Ok(Command::SetSpeedLevel(opt)),
        CommandType::ClearBias => Ok(Command::ClearBias),
        CommandType::ClearTrim => Ok(Command::ClearTrim),
        CommandType::FlightEvent => flight_event(opt),
        CommandType::ModeController => Err(
            "ModeController sent to the drone (sendCommand's address quirk), not emulated".into(),
        ),
        other => Err(format!("command {} not emulated", other.name())),
    }
}

fn flight_event(opt: u8) -> Result<Command, String> {
    let ev =
        FlightEvent::from_raw(opt).ok_or_else(|| format!("unknown flight event 0x{opt:02X}"))?;
    Ok(match ev {
        FlightEvent::Stop => Command::Stop,
        FlightEvent::TakeOff => Command::TakeOff,
        FlightEvent::Landing => Command::Land,
        FlightEvent::Reverse => Command::Reverse,
        FlightEvent::FlipFront => Command::Flip(FlipDirection::Front),
        FlightEvent::FlipRear => Command::Flip(FlipDirection::Rear),
        FlightEvent::FlipLeft => Command::Flip(FlipDirection::Left),
        FlightEvent::FlipRight => Command::Flip(FlipDirection::Right),
        FlightEvent::Return => Command::ReturnHome,
        FlightEvent::ResetHeading => Command::ResetHeading,
        other => return Err(format!("flight event {} not emulated", other.name())),
    })
}

/// a light packet that sets an led's lasting state
fn light_record(p: &Packet) -> Option<LedRecord> {
    let rec = |packet, mode: &pkt::LightMode, color: Option<&pkt::Color>, palette| LedRecord {
        packet,
        mode: mode.mode,
        color: color.map_or([0; 3], |c| [c.r, c.g, c.b]),
        interval: mode.interval,
        palette,
    };
    Some(match p {
        Packet::LightDefaultColor(m) => rec("LightDefault", &m.mode, Some(&m.color), None),
        Packet::LightModeColor(m) => rec("LightMode", &m.mode, Some(&m.color), None),
        Packet::LightModeColors(m) => rec("LightMode", &m.mode, None, Some(m.colors)),
        Packet::LightMode(m) => rec("LightMode", m, None, None),
        Packet::LightManual(m) => {
            let on = |bit: u16| if m.flags & bit != 0 { m.brightness } else { 0 };
            LedRecord {
                packet: "LightManual",
                mode: LIGHT_MODE_BODY_MANUAL,
                color: [
                    on(LIGHT_FLAG_RED),
                    on(LIGHT_FLAG_GREEN),
                    on(LIGHT_FLAG_BLUE),
                ],
                interval: 0,
                palette: None,
            }
        }
        _ => return None,
    })
}

/// a light event (a temporary effect) as a record for the log
fn light_event_record(p: &Packet) -> Option<LedRecord> {
    let rec = |e: &pkt::LightEvent, color: Option<&pkt::Color>, palette| LedRecord {
        packet: "LightEvent",
        mode: e.event,
        color: color.map_or([0; 3], |c| [c.r, c.g, c.b]),
        interval: e.interval,
        palette,
    };
    Some(match p {
        Packet::LightEvent(e) => rec(e, None, None),
        Packet::LightEventColor(e) => rec(&e.event, Some(&e.color), None),
        Packet::LightEventColors(e) => rec(&e.event, None, Some(e.colors)),
        Packet::CommandLightEvent(e) => rec(&e.event, None, None),
        Packet::CommandLightEventColor(e) => rec(&e.event, Some(&e.color), None),
        Packet::CommandLightEventColors(e) => rec(&e.event, None, Some(e.colors)),
        _ => return None,
    })
}

/// the firmware's led from a record; a mode only change keeps the old colour
fn to_led(rec: &LedRecord, old: Option<Led>) -> Led {
    let keep_colour = rec.packet == "LightMode" && rec.color == [0; 3] && rec.palette.is_none();
    Led {
        mode: rec.mode,
        color: if keep_colour {
            old.map_or([0; 3], |l| l.color)
        } else {
            rec.color
        },
        interval: rec.interval,
    }
}
