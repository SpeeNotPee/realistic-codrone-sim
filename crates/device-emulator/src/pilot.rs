//! the emulated controller's own FIRMWARE in the remote control state: the
//! pilot's raw sticks and buttons (`controller_io::PilotInput`) in, the
//! packets the real controller sends the drone out. the device then puts
//! those packets through the same radio link as script packets.
//!
//! ```text
//!   PilotInput --input()--> gestures, held buttons ----.
//!   scheduler  --tick()---> Control at control_interval +--> PilotAction::Radio(packet)
//!                           event repeats, hold timers -'      -> link (gap rule, delay) -> sim-core
//! ```
//!
//! mapping (CoDrone EDU user manual v3.0, printed pages; the rest assumed and
//! listed in docs/hw-check-5.md, values in profile [pilot]):
//! - sticks, Mode 2 (p.10-11, p.16): left y throttle, left x yaw (sign flipped,
//!   pilot.yaw_sign), right y pitch, right x roll
//! - L1 press: speed S1 -> S2 -> S3 -> S1 (p.10-11, p.17), on release before hold_time
//! - L1 hold 3 s: take off when landed, land when flying (p.15)
//! - L1 held + left stick pulled down: emergency stop (p.16)
//! - both sticks down and toward the middle, then left stick up: quick takeoff (p.16)
//! - d-pad: trim, press opposite the drift (p.17): up = pitch +, down = pitch -,
//!   left = roll -, right = roll +, pilot.trim_step per press
//! - R1 press: next led colour (p.10-11, p.15); R1 hold then right stick: flip
//!   that way (p.10-11). right stick pitch/roll are held at 0 while armed (assumed)
//! - H press: backlight (p.10-11, p.22-23); H hold in flight: return home (p.10-11)
//! - S press / hold, P press / hold 3 s: screens, settings, pairing (p.10-11,
//!   p.14): notices only, the controller's own screens are not emulated
//! - L2, R2: no function in the manual, nothing happens (hardware check 5)
//! - LINK state: the controller doesn't fly the drone (p.22-23: in LINK the
//!   drone doesn't respond to the buttons or joysticks); sticks and buttons
//!   only go to the script
//! - lost signal (the input device went away): neutral sticks, held buttons
//!   released, `lost_signal` until the next connected input (assumed; the
//!   real drone's behaviour is hardware check 10)
//!
//! times are durations since the emulator started.

use cde_protocol::Packet;
use cde_protocol::enums::{CommandType, FlightEvent};
use cde_protocol::packets::{self as pkt, Color, LightMode, LightModeColor};
use controller_io::{InputSource, PilotInput, RawSticks, buttons};
use sim_core::profile::PilotParams;
use sim_core::{FlightState, Trim};
use std::collections::VecDeque;
use std::time::Duration;

/// inputs per second are counted over this window
const RATE_WINDOW: Duration = Duration::from_secs(1);
const SPEED_LEVELS: u8 = 3;

/// what the firmware needs to know about the drone and the controller
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PilotContext {
    pub flight_state: FlightState,
    pub speed_level: u8,
    pub trim: Trim,
    /// the emulated controller is in LINK (a script switched it)
    pub link_mode: bool,
}

/// something the controller firmware does
#[derive(Clone, Debug, PartialEq)]
pub enum PilotAction {
    /// a packet for the drone, over the radio
    Radio(Packet),
    /// the controller's lcd backlight
    Backlight(bool),
    /// something the real controller does that isn't emulated (logged once per kind)
    Notice(String),
}

/// what the HUD and controller panel show about the pilot path
#[derive(Clone, Debug, PartialEq)]
pub struct PilotStatus {
    /// S1..S3 as the controller screen shows it (the drone's speed level)
    pub speed_level: u8,
    /// the drone's roll and pitch trim
    pub trim: (i16, i16),
    /// a gesture in progress, e.g. "L1 held 1.2 / 3.0 s"
    pub gesture: Option<String>,
    /// e.g. "takeoff (L1 hold)"
    pub last_action: Option<String>,
    /// which device fed the last input
    pub source: Option<InputSource>,
    pub inputs_per_s: f64,
    /// the pilot device went away (or sent connected = false)
    pub lost_signal: bool,
    /// the latest sticks and held buttons
    pub sticks: RawSticks,
    pub buttons: u16,
    /// the emulated controller is in LINK: the pilot doesn't fly, a script does
    pub link_mode: bool,
    /// the controller is sending Control packets right now
    pub transmitting: bool,
    /// PilotInput.at to the first packet it caused leaving for the radio, ms
    pub input_to_radio_ms: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Flip {
    Front,
    Rear,
    Left,
    Right,
}

/// one held button's hold
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Hold {
    since: Option<Duration>,
    /// the hold action already fired (or was cancelled) for this hold
    used: bool,
}

impl Hold {
    fn start(&mut self, now: Duration) {
        *self = Hold {
            since: Some(now),
            used: false,
        };
    }

    fn held_for(&self, now: Duration) -> Option<Duration> {
        self.since.map(|s| now.saturating_sub(s))
    }
}

/// the controller firmware state
#[derive(Clone, Debug)]
pub struct PilotFirmware {
    p: PilotParams,
    /// stick value from which an axis counts as pushed (the direction byte's edge)
    edge: i8,
    trim_range: i16,
    sticks: RawSticks,
    held: u16,
    l1: Hold,
    r1: Hold,
    h: Hold,
    s: Hold,
    p_button: Hold,
    quick_pose_at: Option<Duration>,
    led_index: usize,
    backlight: bool,
    /// event packets still to repeat on the next ticks
    pending: VecDeque<(Packet, u32)>,
    neutral_left: u32,
    last_sent: Option<Duration>,
    lost_signal: bool,
    source: Option<InputSource>,
    inputs: VecDeque<Duration>,
    last_action: Option<String>,
    /// when the newest input arrived and its PilotInput.at age at arrival
    unsent_input: Option<(Duration, f64)>,
    input_to_radio_ms: Option<f64>,
}

fn control(s: &RawSticks, yaw_sign: f64, hold_right: bool) -> Packet {
    let (roll, pitch) = if hold_right {
        (0, 0)
    } else {
        (s.right_x, s.right_y)
    };
    let yaw = (f64::from(s.left_x) * yaw_sign).clamp(-100.0, 100.0) as i8;
    Packet::ControlQuad8(pkt::ControlQuad8 {
        roll,
        pitch,
        yaw,
        throttle: s.left_y,
    })
}

fn command(t: CommandType, option: u8) -> Packet {
    Packet::Command(pkt::Command {
        command_type: t.raw(),
        option,
    })
}

fn event(e: FlightEvent) -> Packet {
    command(CommandType::FlightEvent, e.raw())
}

/// flying in the sense of "L1 hold lands it"
fn airborne(state: FlightState) -> bool {
    !matches!(state, FlightState::Ready | FlightState::Stop)
}

impl PilotFirmware {
    /// `edge`: controller.stick_edge_limit, `trim_range`: firmware.trim_range
    pub fn new(p: PilotParams, edge: f64, trim_range: f64) -> PilotFirmware {
        PilotFirmware {
            p,
            edge: edge.clamp(1.0, 100.0).round() as i8,
            trim_range: trim_range.clamp(0.0, f64::from(i16::MAX)) as i16,
            sticks: RawSticks::CENTRE,
            held: 0,
            l1: Hold::default(),
            r1: Hold::default(),
            h: Hold::default(),
            s: Hold::default(),
            p_button: Hold::default(),
            quick_pose_at: None,
            led_index: 0,
            backlight: true,
            pending: VecDeque::new(),
            neutral_left: 0,
            last_sent: None,
            lost_signal: false,
            source: None,
            inputs: VecDeque::new(),
            last_action: None,
            unsent_input: None,
            input_to_radio_ms: None,
        }
    }

    pub fn params(&self) -> &PilotParams {
        &self.p
    }

    /// back to power on (drone reset): gestures, repeats and the led index go
    pub fn reset(&mut self) {
        let p = self.p.clone();
        let (edge, range) = (f64::from(self.edge), f64::from(self.trim_range));
        let source = self.source.take();
        *self = PilotFirmware::new(p, edge, range);
        self.source = source;
    }

    pub fn sticks(&self) -> RawSticks {
        self.sticks
    }

    pub fn held(&self) -> u16 {
        self.held
    }

    pub fn backlight(&self) -> bool {
        self.backlight
    }

    /// one sample from the pilot's device at `now`; `age_ms` is how old the
    /// sample already was (PilotInput.at to now)
    pub fn input(
        &mut self,
        now: Duration,
        input: &PilotInput,
        age_ms: f64,
        ctx: &PilotContext,
    ) -> Vec<PilotAction> {
        self.inputs.push_back(now);
        while self
            .inputs
            .front()
            .is_some_and(|t| now.saturating_sub(*t) > RATE_WINDOW)
        {
            self.inputs.pop_front();
        }
        self.source = Some(input.source.clone());
        let mut out = Vec::new();
        let was_active = !self.sticks.is_centred();
        let (sticks, held) = if input.connected {
            self.lost_signal = false;
            (input.sticks.clamped(), input.buttons)
        } else {
            self.lost_signal = true;
            self.last_action = Some("lost signal: sticks centred".into());
            (RawSticks::CENTRE, 0)
        };
        let pressed = held & !self.held;
        let released = self.held & !held;
        self.sticks = sticks;
        self.held = held;
        if sticks != RawSticks::CENTRE || was_active {
            self.unsent_input.get_or_insert((now, age_ms));
        }
        if was_active && sticks.is_centred() {
            self.neutral_left = self.p.neutral_repeats;
        }
        if !input.connected {
            self.cancel_gestures();
            if was_active {
                self.neutral_left = self.p.neutral_repeats;
            }
            return out;
        }
        if ctx.link_mode {
            // the controller hands everything to the pc in LINK
            self.cancel_gestures();
            self.neutral_left = 0;
            return out;
        }
        self.buttons_changed(now, pressed, released, ctx, &mut out);
        self.stick_gestures(now, ctx, &mut out);
        self.hold_timers(now, ctx, &mut out);
        // events go out at once, with their repeats left for the ticks
        if out.iter().any(|a| matches!(a, PilotAction::Radio(_))) {
            self.sent(now);
        }
        out
    }

    /// the controller's own clock tick, every control_interval
    pub fn tick(&mut self, now: Duration, ctx: &PilotContext) -> Vec<PilotAction> {
        let mut out = Vec::new();
        if ctx.link_mode {
            self.pending.clear();
            return out;
        }
        self.hold_timers(now, ctx, &mut out);
        // at most one radio packet per tick, an event repeat first, and none
        // right after an event that went out between ticks
        if out.iter().any(|a| matches!(a, PilotAction::Radio(_))) {
            self.sent(now);
            return out;
        }
        let half = Duration::from_secs_f64(self.p.control_interval / 2.0);
        if self.last_sent.is_some_and(|t| now.saturating_sub(t) < half) {
            return out;
        }
        if let Some((packet, left)) = self.pending.pop_front() {
            if left > 1 {
                self.pending.push_front((packet.clone(), left - 1));
            }
            out.push(PilotAction::Radio(packet));
            self.sent(now);
            return out;
        }
        let hold_right = self.r1_held_long(now);
        if !self.sticks.is_centred() {
            out.push(PilotAction::Radio(control(
                &self.sticks,
                self.p.yaw_sign,
                hold_right,
            )));
            self.sent(now);
        } else if self.neutral_left > 0 {
            self.neutral_left -= 1;
            out.push(PilotAction::Radio(control(
                &RawSticks::CENTRE,
                self.p.yaw_sign,
                false,
            )));
            self.sent(now);
        }
        out
    }

    /// a packet left for the radio at `now`
    fn sent(&mut self, now: Duration) {
        self.last_sent = Some(now);
        if let Some((at, age)) = self.unsent_input.take() {
            let wait = now.saturating_sub(at).as_micros() as f64 / 1000.0;
            self.input_to_radio_ms = Some(age + wait);
        }
    }

    /// R1 held past hold_time: the right stick picks a flip direction, so
    /// its pitch and roll are not flown (assumed)
    fn r1_held_long(&self, now: Duration) -> bool {
        self.r1
            .held_for(now)
            .is_some_and(|d| d.as_secs_f64() >= self.p.hold_time)
    }

    fn cancel_gestures(&mut self) {
        for h in [
            &mut self.l1,
            &mut self.r1,
            &mut self.h,
            &mut self.s,
            &mut self.p_button,
        ] {
            *h = Hold::default();
        }
        self.quick_pose_at = None;
    }

    /// send an event: once now, the rest of event_repeats on the next ticks
    fn send_event(&mut self, packet: Packet, what: &str, out: &mut Vec<PilotAction>) {
        self.last_action = Some(what.to_string());
        if self.p.event_repeats > 1 {
            self.pending
                .push_back((packet.clone(), self.p.event_repeats - 1));
        }
        out.push(PilotAction::Radio(packet));
    }

    fn buttons_changed(
        &mut self,
        now: Duration,
        pressed: u16,
        released: u16,
        ctx: &PilotContext,
        out: &mut Vec<PilotAction>,
    ) {
        let hold = self.p.hold_time;
        let short = |h: &Hold| h.held_for(now).is_some_and(|d| d.as_secs_f64() < hold) && !h.used;
        // releases first: a press that ends now is a "press"
        if released & buttons::L1 != 0 {
            if short(&self.l1) {
                let next = ctx.speed_level.clamp(1, SPEED_LEVELS) % SPEED_LEVELS + 1;
                self.send_event(
                    command(CommandType::ControlSpeed, next),
                    &format!("speed S{next} (L1 press)"),
                    out,
                );
            }
            self.l1 = Hold::default();
        }
        if released & buttons::R1 != 0 {
            if short(&self.r1) {
                self.next_led(out);
            }
            self.r1 = Hold::default();
        }
        if released & buttons::H != 0 {
            if short(&self.h) {
                self.backlight = !self.backlight;
                self.last_action = Some(format!(
                    "backlight {} (H press)",
                    if self.backlight { "on" } else { "off" }
                ));
                out.push(PilotAction::Backlight(self.backlight));
            }
            self.h = Hold::default();
        }
        if released & buttons::S != 0 {
            if short(&self.s) {
                self.last_action = Some("previous screen (S press)".into());
                out.push(PilotAction::Notice(
                    "S press: previous controller screen (controller screens are not emulated)"
                        .into(),
                ));
            }
            self.s = Hold::default();
        }
        if released & buttons::P != 0 {
            if short(&self.p_button) {
                self.last_action = Some("next screen (P press)".into());
                out.push(PilotAction::Notice(
                    "P press: next controller screen (controller screens are not emulated)".into(),
                ));
            }
            self.p_button = Hold::default();
        }
        for (bit, hold) in [
            (buttons::L1, &mut self.l1),
            (buttons::R1, &mut self.r1),
            (buttons::H, &mut self.h),
            (buttons::S, &mut self.s),
            (buttons::P, &mut self.p_button),
        ] {
            if pressed & bit != 0 {
                hold.start(now);
            }
        }
        if pressed & (buttons::L2 | buttons::R2) != 0 {
            out.push(PilotAction::Notice(
                "L2/R2: no function in the user manual, nothing sent (hardware check 5)".into(),
            ));
        }
        // trim, one step per press
        let step = self.p.trim_step;
        let range = self.trim_range;
        let mut trim = ctx.trim;
        let mut what = Vec::new();
        for (bit, dpitch, droll, name) in [
            (buttons::UP, step, 0, "up"),
            (buttons::DOWN, -step, 0, "down"),
            (buttons::LEFT, 0, -step, "left"),
            (buttons::RIGHT, 0, step, "right"),
        ] {
            if pressed & bit != 0 {
                trim.pitch = (trim.pitch + dpitch).clamp(-range, range);
                trim.roll = (trim.roll + droll).clamp(-range, range);
                what.push(name);
            }
        }
        if !what.is_empty() {
            self.send_event(
                Packet::Trim(pkt::Trim {
                    roll: trim.roll,
                    pitch: trim.pitch,
                    yaw: trim.yaw,
                    throttle: trim.throttle,
                }),
                &format!(
                    "trim roll {} pitch {} (d-pad {})",
                    trim.roll,
                    trim.pitch,
                    what.join("+")
                ),
                out,
            );
        }
    }

    fn next_led(&mut self, out: &mut Vec<PilotAction>) {
        if self.p.led_colors.is_empty() {
            return;
        }
        self.led_index = (self.led_index + 1) % self.p.led_colors.len();
        let [r, g, b] = self.p.led_colors[self.led_index];
        self.send_event(
            Packet::LightModeColor(LightModeColor {
                mode: LightMode {
                    mode: self.p.led_mode,
                    interval: 0,
                },
                color: Color { r, g, b },
            }),
            &format!("led colour {r},{g},{b} (R1 press)"),
            out,
        );
    }

    fn flip_armed(&self, now: Duration) -> bool {
        !self.r1.used
            && self
                .r1
                .held_for(now)
                .is_some_and(|d| d.as_secs_f64() >= self.p.hold_time)
    }

    fn stick_gestures(&mut self, now: Duration, ctx: &PilotContext, out: &mut Vec<PilotAction>) {
        let e = self.edge;
        let s = self.sticks;
        // emergency stop: L1 held and the left stick pulled down
        if self.held & buttons::L1 != 0 && !self.l1.used && s.left_y <= -e {
            self.l1.used = true;
            self.send_event(
                command(CommandType::Stop, 0),
                "emergency stop (L1 + left stick down)",
                out,
            );
            return;
        }
        // flip: R1 held past hold_time, then the right stick
        if self.flip_armed(now) {
            let dir = if s.right_y.unsigned_abs() >= s.right_x.unsigned_abs() {
                if s.right_y >= e {
                    Some(Flip::Front)
                } else if s.right_y <= -e {
                    Some(Flip::Rear)
                } else {
                    None
                }
            } else if s.right_x >= e {
                Some(Flip::Right)
            } else if s.right_x <= -e {
                Some(Flip::Left)
            } else {
                None
            };
            if let Some(d) = dir {
                self.r1.used = true;
                let (ev, name) = match d {
                    Flip::Front => (FlightEvent::FlipFront, "front"),
                    Flip::Rear => (FlightEvent::FlipRear, "back"),
                    Flip::Left => (FlightEvent::FlipLeft, "left"),
                    Flip::Right => (FlightEvent::FlipRight, "right"),
                };
                self.send_event(
                    event(ev),
                    &format!("flip {name} (R1 hold + right stick)"),
                    out,
                );
                return;
            }
        }
        // quick takeoff: left stick down + right (inward), right stick down + left (inward)
        let pose = s.left_y <= -e && s.left_x >= e && s.right_y <= -e && s.right_x <= -e;
        if pose && !airborne(ctx.flight_state) {
            if self.quick_pose_at.is_none() {
                out.push(PilotAction::Notice(
                    "quick takeoff pose: the real drone starts its motors here, the sim waits for left stick up"
                        .into(),
                ));
            }
            self.quick_pose_at = Some(now);
        } else if let Some(at) = self.quick_pose_at {
            let late = now.saturating_sub(at).as_secs_f64() > self.p.quick_takeoff_window;
            if late || airborne(ctx.flight_state) {
                self.quick_pose_at = None;
            } else if s.left_y >= e {
                self.quick_pose_at = None;
                self.send_event(
                    event(FlightEvent::TakeOff),
                    "takeoff (quick takeoff sticks)",
                    out,
                );
            }
        }
    }

    fn hold_timers(&mut self, now: Duration, ctx: &PilotContext, out: &mut Vec<PilotAction>) {
        if let Some(d) = self.l1.held_for(now)
            && !self.l1.used
            && d.as_secs_f64() >= self.p.l1_hold_time
        {
            self.l1.used = true;
            if airborne(ctx.flight_state) {
                self.send_event(event(FlightEvent::Landing), "land (L1 hold)", out);
            } else {
                self.send_event(event(FlightEvent::TakeOff), "takeoff (L1 hold)", out);
            }
        }
        if let Some(d) = self.h.held_for(now)
            && !self.h.used
            && d.as_secs_f64() >= self.p.hold_time
        {
            self.h.used = true;
            if airborne(ctx.flight_state) {
                self.send_event(event(FlightEvent::Return), "return home (H hold)", out);
            }
        }
        if let Some(d) = self.s.held_for(now)
            && !self.s.used
            && d.as_secs_f64() >= self.p.hold_time
        {
            self.s.used = true;
            self.last_action = Some("settings menu (S hold)".into());
            out.push(PilotAction::Notice(
                "S hold: controller settings menu (not emulated)".into(),
            ));
        }
        if let Some(d) = self.p_button.held_for(now)
            && !self.p_button.used
            && d.as_secs_f64() >= self.p.pair_hold_time
        {
            self.p_button.used = true;
            self.last_action = Some("pairing (P hold)".into());
            out.push(PilotAction::Notice(
                "P hold: pairing (not emulated, the sim drone is always paired)".into(),
            ));
        }
    }

    /// the gesture in progress, for the HUD
    fn gesture(&self, now: Duration) -> Option<String> {
        if let Some(d) = self.l1.held_for(now)
            && !self.l1.used
        {
            return Some(format!(
                "L1 held {:.1} / {:.1} s (pull the left stick down = emergency stop)",
                d.as_secs_f64(),
                self.p.l1_hold_time
            ));
        }
        if self.flip_armed(now) {
            return Some("flip ready: push the right stick".into());
        }
        if let Some(d) = self.r1.held_for(now)
            && !self.r1.used
        {
            return Some(format!(
                "R1 held {:.1} / {:.1} s (flip)",
                d.as_secs_f64(),
                self.p.hold_time
            ));
        }
        if let Some(d) = self.h.held_for(now)
            && !self.h.used
        {
            return Some(format!(
                "H held {:.1} / {:.1} s (return home)",
                d.as_secs_f64(),
                self.p.hold_time
            ));
        }
        if self.quick_pose_at.is_some() {
            return Some("quick takeoff: push the left stick up".into());
        }
        None
    }

    pub fn status(&self, now: Duration, ctx: &PilotContext) -> PilotStatus {
        let recent = self
            .inputs
            .iter()
            .filter(|t| now.saturating_sub(**t) <= RATE_WINDOW)
            .count();
        PilotStatus {
            speed_level: ctx.speed_level,
            trim: (ctx.trim.roll, ctx.trim.pitch),
            gesture: if ctx.link_mode {
                Some("controller in LINK: the script flies, sticks go to the script".into())
            } else {
                self.gesture(now)
            },
            last_action: self.last_action.clone(),
            source: self.source.clone(),
            inputs_per_s: recent as f64 / RATE_WINDOW.as_secs_f64(),
            lost_signal: self.lost_signal,
            sticks: self.sticks,
            buttons: self.held,
            link_mode: ctx.link_mode,
            transmitting: !ctx.link_mode && (!self.sticks.is_centred() || self.neutral_left > 0),
            input_to_radio_ms: self.input_to_radio_ms,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Profile;
    use std::time::Instant;

    fn fw() -> PilotFirmware {
        let p = Profile::cde_default();
        PilotFirmware::new(
            p.pilot.clone(),
            p.controller.stick_edge_limit,
            p.firmware.trim_range,
        )
    }

    fn ctx(state: FlightState) -> PilotContext {
        PilotContext {
            flight_state: state,
            speed_level: 2,
            trim: Trim::default(),
            link_mode: false,
        }
    }

    fn input(sticks: RawSticks, buttons: u16) -> PilotInput {
        PilotInput {
            at: Instant::now(),
            source: InputSource::Keyboard,
            sticks,
            buttons,
            connected: true,
        }
    }

    fn ms(v: u64) -> Duration {
        Duration::from_millis(v)
    }

    fn radio(actions: &[PilotAction]) -> Vec<Packet> {
        actions
            .iter()
            .filter_map(|a| match a {
                PilotAction::Radio(p) => Some(p.clone()),
                _ => None,
            })
            .collect()
    }

    fn flight_events(actions: &[PilotAction]) -> Vec<u8> {
        radio(actions)
            .into_iter()
            .filter_map(|p| match p {
                Packet::Command(c) if c.command_type == CommandType::FlightEvent.raw() => {
                    Some(c.option)
                }
                _ => None,
            })
            .collect()
    }

    /// run the firmware: inputs at the given times, ticks every 20 ms in between
    fn run(
        f: &mut PilotFirmware,
        c: &PilotContext,
        script: &[(u64, RawSticks, u16)],
        until_ms: u64,
    ) -> Vec<(u64, PilotAction)> {
        let mut out = Vec::new();
        let mut next = 0;
        let mut t = 0;
        while t <= until_ms {
            while next < script.len() && script[next].0 <= t {
                let (_, s, b) = script[next];
                for a in f.input(ms(t), &input(s, b), 0.0, c) {
                    out.push((t, a));
                }
                next += 1;
            }
            if t % 20 == 0 {
                for a in f.tick(ms(t), c) {
                    out.push((t, a));
                }
            }
            t += 1;
        }
        out
    }

    fn sticks(lx: i8, ly: i8, rx: i8, ry: i8) -> RawSticks {
        RawSticks {
            left_x: lx,
            left_y: ly,
            right_x: rx,
            right_y: ry,
        }
    }

    #[test]
    fn sticks_become_mode_2_control_packets_at_the_controller_rate() {
        let mut f = fw();
        let c = ctx(FlightState::Flight);
        let out = run(&mut f, &c, &[(5, sticks(40, 60, -30, 70), 0)], 105);
        let ctl: Vec<(u64, pkt::ControlQuad8)> = out
            .iter()
            .filter_map(|(t, a)| match a {
                PilotAction::Radio(Packet::ControlQuad8(q)) => Some((*t, *q)),
                _ => None,
            })
            .collect();
        // ticks at 20, 40, 60, 80, 100
        assert_eq!(
            ctl.iter().map(|(t, _)| *t).collect::<Vec<_>>(),
            vec![20, 40, 60, 80, 100]
        );
        let q = ctl[0].1;
        // throttle = left y, yaw = -left x (pilot.yaw_sign), roll = right x, pitch = right y
        assert_eq!((q.throttle, q.yaw, q.roll, q.pitch), (60, -40, -30, 70));
        assert!(f.status(ms(105), &c).transmitting);
        assert_eq!(f.status(ms(105), &c).input_to_radio_ms, Some(15.0));
    }

    #[test]
    fn centred_sticks_send_a_few_neutral_packets_then_go_quiet() {
        let mut f = fw();
        let c = ctx(FlightState::Flight);
        let out = run(
            &mut f,
            &c,
            &[(5, sticks(0, 50, 0, 0), 0), (45, RawSticks::CENTRE, 0)],
            300,
        );
        let ctl: Vec<(u64, i8)> = out
            .iter()
            .filter_map(|(t, a)| match a {
                PilotAction::Radio(Packet::ControlQuad8(q)) => Some((*t, q.throttle)),
                _ => None,
            })
            .collect();
        assert_eq!(ctl, vec![(20, 50), (40, 50), (60, 0), (80, 0), (100, 0)]);
        assert!(!f.status(ms(300), &c).transmitting);
        // never anything with no input at all
        let mut idle = fw();
        assert!(run(&mut idle, &c, &[], 500).is_empty());
    }

    #[test]
    fn l1_press_cycles_the_speed_and_hold_takes_off_or_lands() {
        let mut f = fw();
        let c = ctx(FlightState::Ready);
        let out = run(
            &mut f,
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::L1),
                (100, RawSticks::CENTRE, 0),
            ],
            200,
        );
        let speed: Vec<u8> = radio(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>())
            .into_iter()
            .filter_map(|p| match p {
                Packet::Command(c) if c.command_type == CommandType::ControlSpeed.raw() => {
                    Some(c.option)
                }
                _ => None,
            })
            .collect();
        // S2 -> S3, sent event_repeats (3) times
        assert_eq!(speed, vec![3, 3, 3]);
        let mut wrap = fw();
        let c3 = PilotContext {
            speed_level: 3,
            ..c
        };
        wrap.input(ms(0), &input(RawSticks::CENTRE, buttons::L1), 0.0, &c3);
        let a = wrap.input(ms(90), &input(RawSticks::CENTRE, 0), 0.0, &c3);
        assert!(
            matches!(&radio(&a)[0], Packet::Command(c) if c.option == 1),
            "S3 wraps to S1"
        );

        // hold 3 s on the ground: takeoff once, at 3 s, no speed change on release
        let mut f = fw();
        let out = run(
            &mut f,
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::L1),
                (3500, RawSticks::CENTRE, 0),
            ],
            3700,
        );
        let ev: Vec<(u64, u8)> = out
            .iter()
            .filter_map(|(t, a)| {
                flight_events(std::slice::from_ref(a))
                    .first()
                    .map(|e| (*t, *e))
            })
            .collect();
        assert_eq!(ev.len(), 3);
        assert_eq!(ev[0], (3000, FlightEvent::TakeOff.raw()));
        assert!(out.iter().all(|(_, a)| !matches!(a,
            PilotAction::Radio(Packet::Command(c)) if c.command_type == CommandType::ControlSpeed.raw())));
        // in flight the same hold lands
        let mut f = fw();
        let out = run(
            &mut f,
            &ctx(FlightState::Flight),
            &[(0, RawSticks::CENTRE, buttons::L1)],
            3100,
        );
        let ev = flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>());
        assert_eq!(ev[0], FlightEvent::Landing.raw());
        // a hold released between hold_time and 3 s does nothing
        let mut f = fw();
        let out = run(
            &mut f,
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::L1),
                (2000, RawSticks::CENTRE, 0),
            ],
            3500,
        );
        assert!(radio(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
    }

    #[test]
    fn l1_held_with_the_left_stick_down_is_an_emergency_stop() {
        let mut f = fw();
        let c = ctx(FlightState::Flight);
        let out = run(
            &mut f,
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::L1),
                (300, sticks(0, -100, 0, 0), buttons::L1),
                (4000, sticks(0, -100, 0, 0), 0),
            ],
            4100,
        );
        let stops: Vec<u64> = out
            .iter()
            .filter_map(|(t, a)| match a {
                PilotAction::Radio(Packet::Command(c))
                    if c.command_type == CommandType::Stop.raw() =>
                {
                    Some(*t)
                }
                _ => None,
            })
            .collect();
        assert_eq!(stops[0], 300, "at once");
        assert_eq!(stops.len(), 3);
        // no landing at 3 s and no speed change on release after an e-stop
        assert!(flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
        assert_eq!(
            f.status(ms(4100), &c).last_action.as_deref(),
            Some("emergency stop (L1 + left stick down)")
        );
    }

    #[test]
    fn quick_takeoff_needs_the_pose_then_left_stick_up_in_time() {
        let pose = sticks(100, -100, -100, -100);
        let up = sticks(0, 100, 0, 0);
        let c = ctx(FlightState::Ready);
        let mut f = fw();
        let out = run(
            &mut f,
            &c,
            &[(0, pose, 0), (200, RawSticks::CENTRE, 0), (600, up, 0)],
            700,
        );
        let ev = flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>());
        assert_eq!(ev.first(), Some(&FlightEvent::TakeOff.raw()));
        // too late
        let mut f = fw();
        let out = run(
            &mut f,
            &c,
            &[(0, pose, 0), (100, RawSticks::CENTRE, 0), (2500, up, 0)],
            2600,
        );
        assert!(flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
        // left stick up without the pose is just throttle
        let mut f = fw();
        let out = run(&mut f, &c, &[(0, up, 0)], 100);
        assert!(flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
    }

    #[test]
    fn dpad_trims_opposite_the_drift_from_the_drones_trim() {
        let mut f = fw();
        let c = PilotContext {
            trim: Trim {
                roll: 5,
                pitch: -2,
                yaw: 1,
                throttle: 0,
            },
            ..ctx(FlightState::Flight)
        };
        let a = f.input(ms(0), &input(RawSticks::CENTRE, buttons::UP), 0.0, &c);
        assert_eq!(
            radio(&a),
            vec![Packet::Trim(pkt::Trim {
                roll: 5,
                pitch: -1,
                yaw: 1,
                throttle: 0
            })]
        );
        f.input(ms(100), &input(RawSticks::CENTRE, 0), 0.0, &c);
        let a = f.input(ms(200), &input(RawSticks::CENTRE, buttons::LEFT), 0.0, &c);
        assert!(matches!(&radio(&a)[0], Packet::Trim(t) if t.roll == 4 && t.pitch == -2));
        // holding doesn't repeat: one step per press
        let a = f.input(ms(300), &input(RawSticks::CENTRE, buttons::LEFT), 0.0, &c);
        assert!(radio(&a).is_empty());
        // clamped to the trim range
        let edge = PilotContext {
            trim: Trim {
                roll: 100,
                ..Trim::default()
            },
            ..c
        };
        let mut g = fw();
        let a = g.input(ms(0), &input(RawSticks::CENTRE, buttons::RIGHT), 0.0, &edge);
        assert!(matches!(&radio(&a)[0], Packet::Trim(t) if t.roll == 100));
    }

    #[test]
    fn r1_press_changes_the_led_and_hold_then_right_stick_flips() {
        let c = ctx(FlightState::Flight);
        let mut f = fw();
        f.input(ms(0), &input(RawSticks::CENTRE, buttons::R1), 0.0, &c);
        let a = f.input(ms(100), &input(RawSticks::CENTRE, 0), 0.0, &c);
        assert!(matches!(&radio(&a)[0], Packet::LightModeColor(l) if l.mode.mode == 0x22));
        // hold past hold_time, then push right: flip right, and pitch/roll held at 0 meanwhile
        let mut f = fw();
        let out = run(
            &mut f,
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::R1),
                (1100, sticks(0, 0, 100, 0), buttons::R1),
                (1300, RawSticks::CENTRE, 0),
            ],
            1400,
        );
        let ev = flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>());
        assert_eq!(ev, vec![FlightEvent::FlipRight.raw(); 3]);
        assert!(out.iter().all(|(_, a)| !matches!(a,
            PilotAction::Radio(Packet::ControlQuad8(q)) if q.roll != 0)));
        assert!(
            out.iter()
                .all(|(_, a)| !matches!(a, PilotAction::Radio(Packet::LightModeColor(_))))
        );
        // pushed before the hold time: no flip
        let mut f = fw();
        let out = run(
            &mut f,
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::R1),
                (300, sticks(0, 100, 0, 0), buttons::R1),
                (600, RawSticks::CENTRE, 0),
            ],
            700,
        );
        assert!(flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
    }

    #[test]
    fn h_press_toggles_the_backlight_and_hold_returns_home_in_flight() {
        let c = ctx(FlightState::Flight);
        let mut f = fw();
        f.input(ms(0), &input(RawSticks::CENTRE, buttons::H), 0.0, &c);
        let a = f.input(ms(100), &input(RawSticks::CENTRE, 0), 0.0, &c);
        assert_eq!(a, vec![PilotAction::Backlight(false)]);
        let out = run(&mut fw(), &c, &[(0, RawSticks::CENTRE, buttons::H)], 1100);
        let ev = flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>());
        assert_eq!(ev[0], FlightEvent::Return.raw());
        // on the ground the hold does nothing
        let out = run(
            &mut fw(),
            &ctx(FlightState::Ready),
            &[(0, RawSticks::CENTRE, buttons::H)],
            1100,
        );
        assert!(radio(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
    }

    #[test]
    fn screens_pairing_and_l2_r2_only_give_notices() {
        let c = ctx(FlightState::Flight);
        let out = run(
            &mut fw(),
            &c,
            &[
                (0, RawSticks::CENTRE, buttons::S),
                (100, RawSticks::CENTRE, 0),
                (200, RawSticks::CENTRE, buttons::P),
                (3300, RawSticks::CENTRE, 0),
                (3400, RawSticks::CENTRE, buttons::L2 | buttons::R2),
            ],
            3500,
        );
        assert!(radio(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
        let notices = out
            .iter()
            .filter(|(_, a)| matches!(a, PilotAction::Notice(_)))
            .count();
        assert_eq!(notices, 3, "{out:?}");
    }

    #[test]
    fn link_mode_flies_nothing_and_lost_signal_centres_the_sticks() {
        let mut c = ctx(FlightState::Flight);
        c.link_mode = true;
        let out = run(
            &mut fw(),
            &c,
            &[(0, sticks(0, 80, 0, 0), buttons::L1)],
            3500,
        );
        assert!(out.is_empty(), "{out:?}");
        let c = ctx(FlightState::Flight);
        let mut f = fw();
        f.input(ms(0), &input(sticks(0, 80, 0, 0), buttons::L1), 0.0, &c);
        f.tick(ms(20), &c);
        let gone = PilotInput::disconnected(InputSource::Keyboard);
        f.input(ms(30), &gone, 0.0, &c);
        let st = f.status(ms(30), &c);
        assert!(st.lost_signal);
        assert!(st.sticks.is_centred());
        assert_eq!(st.buttons, 0);
        let a = f.tick(ms(40), &c);
        assert!(matches!(&radio(&a)[0], Packet::ControlQuad8(q) if q.throttle == 0));
        // no takeoff/land from the L1 hold that was cut off
        let out = run(&mut f, &c, &[], 4000);
        assert!(flight_events(&out.iter().map(|x| x.1.clone()).collect::<Vec<_>>()).is_empty());
        f.input(ms(4100), &input(RawSticks::CENTRE, 0), 0.0, &c);
        assert!(!f.status(ms(4100), &c).lost_signal);
    }

    #[test]
    fn status_counts_inputs_and_shows_the_l1_gesture() {
        let c = ctx(FlightState::Ready);
        let mut f = fw();
        for i in 0..50 {
            f.input(ms(i * 10), &input(RawSticks::CENTRE, buttons::L1), 0.0, &c);
        }
        let st = f.status(ms(1200), &c);
        assert!((st.inputs_per_s - 30.0).abs() < 1.5, "{}", st.inputs_per_s);
        assert!(st.gesture.unwrap().starts_with("L1 held 1.2 / 3.0 s"));
        assert_eq!(st.source, Some(InputSource::Keyboard));
        assert_eq!(st.speed_level, 2);
    }
}
