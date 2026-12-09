//! input devices: the real codrone edu controller over usb serial, gamepads
//! and the keyboard. all of it ends up as one timestamped `PilotInput` stream.
//!
//! ```text
//!   controller (usb serial, LINK mode) --serial thread--.
//!   gamepads (gilrs)                   --gilrs thread---+--> sink(PilotInput)
//!   keyboard (the app, KeyboardFlight) -----------------'
//! ```
//!
//! - always there (pure, no os deps): `buttons`, `RawSticks`, `PilotInput`,
//!   `keyboard`, `gamepad_map`, `safe` (the one allowlisted encoder for the
//!   physical controller), `session` (the controller protocol as a state
//!   machine), `transport`, `params` (data/inputs.toml) and `hub`
//! - feature `serial`: the serialport transport and port discovery
//! - feature `gamepad`: the gilrs thread
//!
//! docs/controller.md describes the behaviour, the probe and the safety rules.

pub mod gamepad_map;
pub mod hub;
pub mod keyboard;
pub mod params;
pub mod safe;
pub mod session;
pub mod transport;

#[cfg(test)]
mod fake;
#[cfg(feature = "gamepad")]
mod gamepad;
#[cfg(feature = "serial")]
pub mod serial;

pub use hub::{DeviceStatus, HubConfig, InputHub};
pub use keyboard::{KeyboardFlight, KeyboardParams, KeyboardState};
pub use params::InputParams;

use std::time::Instant;

/// the controller's buttons as the u16 bitmask of its Button packet
/// (measured in LINK mode, docs/hardware-notes.md)
pub mod buttons {
    pub const L1: u16 = 0x0001;
    pub const L2: u16 = 0x0002;
    pub const R1: u16 = 0x0004;
    pub const R2: u16 = 0x0008;
    pub const H: u16 = 0x0010;
    // 0x0020 was never seen (power/mode? that button sent nothing)
    pub const UP: u16 = 0x0040;
    pub const LEFT: u16 = 0x0080;
    pub const RIGHT: u16 = 0x0100;
    pub const DOWN: u16 = 0x0200;
    pub const S: u16 = 0x0400;
    pub const P: u16 = 0x0800;
    /// every known bit
    pub const ALL: u16 = L1 | L2 | R1 | R2 | H | UP | LEFT | RIGHT | DOWN | S | P;
    /// the d-pad
    pub const DPAD: u16 = UP | LEFT | RIGHT | DOWN;

    /// short names for logs and the controller panel, in bit order
    pub const NAMES: [(u16, &str); 11] = [
        (L1, "L1"),
        (L2, "L2"),
        (R1, "R1"),
        (R2, "R2"),
        (H, "H"),
        (UP, "Up"),
        (LEFT, "Left"),
        (RIGHT, "Right"),
        (DOWN, "Down"),
        (S, "S"),
        (P, "P"),
    ];

    /// "L1+Up" for a mask, "-" for none
    pub fn describe(mask: u16) -> String {
        let names: Vec<&str> = NAMES
            .iter()
            .filter(|(bit, _)| mask & bit != 0)
            .map(|(_, n)| *n)
            .collect();
        if names.is_empty() {
            "-".into()
        } else {
            names.join("+")
        }
    }
}

/// full stick deflection, the controller reports -100..=100
pub const STICK_MAX: i8 = 100;

/// the four sticks, each -100..=100 with the Joystick packet's signs:
/// x positive right, y positive up. Mode 2: left = throttle (y) and yaw (x),
/// right = pitch (y) and roll (x)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct RawSticks {
    pub left_x: i8,
    pub left_y: i8,
    pub right_x: i8,
    pub right_y: i8,
}

impl RawSticks {
    pub const CENTRE: RawSticks = RawSticks {
        left_x: 0,
        left_y: 0,
        right_x: 0,
        right_y: 0,
    };

    /// every axis clamped to -100..=100 (the packet can carry -128)
    pub fn clamped(self) -> RawSticks {
        let c = |v: i8| v.clamp(-STICK_MAX, STICK_MAX);
        RawSticks {
            left_x: c(self.left_x),
            left_y: c(self.left_y),
            right_x: c(self.right_x),
            right_y: c(self.right_y),
        }
    }

    pub fn is_centred(&self) -> bool {
        *self == RawSticks::CENTRE
    }
}

/// which device a sample came from
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum InputSource {
    Controller { port: String },
    Gamepad { id: usize, name: String },
    Keyboard,
}

impl InputSource {
    /// "controller /dev/ttyACM0", "gamepad 0 (Xbox Controller)", "keyboard"
    pub fn label(&self) -> String {
        match self {
            InputSource::Controller { port } => format!("controller {port}"),
            InputSource::Gamepad { id, name } => format!("gamepad {id} ({name})"),
            InputSource::Keyboard => "keyboard".into(),
        }
    }
}

/// one sample from one device
#[derive(Clone, Debug, PartialEq)]
pub struct PilotInput {
    /// when the sample was read (serial read / gilrs event / keyboard frame)
    pub at: Instant,
    pub source: InputSource,
    pub sticks: RawSticks,
    /// buttons held right now. a press that starts and ends between two
    /// samples still gives at least one sample with its bit set
    pub buttons: u16,
    /// false = the device just went away (unplug); sticks and buttons neutral
    pub connected: bool,
}

impl PilotInput {
    /// a live sample taken now
    pub fn now(source: InputSource, sticks: RawSticks, buttons: u16) -> PilotInput {
        PilotInput {
            at: Instant::now(),
            source,
            sticks,
            buttons,
            connected: true,
        }
    }

    /// the one sample sent when a device goes away
    pub fn disconnected(source: InputSource) -> PilotInput {
        PilotInput {
            at: Instant::now(),
            source,
            sticks: RawSticks::CENTRE,
            buttons: 0,
            connected: false,
        }
    }
}

/// where devices deliver their samples; called on the device's own thread
pub type Sink = Box<dyn Fn(PilotInput) + Send + Sync>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn button_bits_match_the_hardware_capture() {
        use buttons::*;
        assert_eq!(
            [L1, L2, R1, R2, H, UP, LEFT, RIGHT, DOWN, S, P],
            [
                0x0001, 0x0002, 0x0004, 0x0008, 0x0010, 0x0040, 0x0080, 0x0100, 0x0200, 0x0400,
                0x0800
            ]
        );
        assert_eq!(ALL & 0x0020, 0, "0x0020 was never seen");
        assert_eq!(describe(L1 | UP), "L1+Up");
        assert_eq!(describe(0), "-");
    }

    #[test]
    fn sticks_clamp_to_the_controller_range() {
        let s = RawSticks {
            left_x: -128,
            left_y: 127,
            right_x: 5,
            right_y: -100,
        }
        .clamped();
        assert_eq!(
            (s.left_x, s.left_y, s.right_x, s.right_y),
            (-100, 100, 5, -100)
        );
        assert!(RawSticks::default().is_centred());
    }

    #[test]
    fn a_disconnect_sample_is_neutral() {
        let p = PilotInput::disconnected(InputSource::Keyboard);
        assert!(!p.connected);
        assert!(p.sticks.is_centred());
        assert_eq!(p.buttons, 0);
    }
}
