//! gamepad layout and stick processing (pure, the gilrs thread uses it).
//! the default layout mirrors the real controller in Mode 2: left stick
//! throttle and yaw, right stick pitch and roll, shoulders L1/R1, triggers
//! L2/R2, d-pad trim, Back/Select = H, Start = P, North (Y / triangle) = S.
//! everything is remappable through `GamepadMapping` (serde, with defaults).
//!
//! sticks become -100..100 integers like the controller's raw report:
//! linear, no expo or smoothing. the one difference is a small deadzone
//! (data/inputs.toml gamepad.deadzone, a SIMULATOR ADDITION) because gamepad
//! sticks rest a little off centre while the real controller reads exactly 0.

use crate::{RawSticks, STICK_MAX, buttons};
use serde::{Deserialize, Serialize};

/// gamepad axes by gilrs' names
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PadAxis {
    LeftStickX,
    LeftStickY,
    RightStickX,
    RightStickY,
}

impl PadAxis {
    pub const ALL: [PadAxis; 4] = [
        PadAxis::LeftStickX,
        PadAxis::LeftStickY,
        PadAxis::RightStickX,
        PadAxis::RightStickY,
    ];

    fn index(self) -> usize {
        match self {
            PadAxis::LeftStickX => 0,
            PadAxis::LeftStickY => 1,
            PadAxis::RightStickX => 2,
            PadAxis::RightStickY => 3,
        }
    }
}

/// gamepad buttons by gilrs' names (South = A / cross, LeftTrigger = LB / L1,
/// LeftTrigger2 = LT / L2)
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PadButton {
    South,
    East,
    North,
    West,
    LeftTrigger,
    LeftTrigger2,
    RightTrigger,
    RightTrigger2,
    Select,
    Start,
    Mode,
    LeftThumb,
    RightThumb,
    DPadUp,
    DPadDown,
    DPadLeft,
    DPadRight,
}

impl PadButton {
    pub const ALL: [PadButton; 17] = [
        PadButton::South,
        PadButton::East,
        PadButton::North,
        PadButton::West,
        PadButton::LeftTrigger,
        PadButton::LeftTrigger2,
        PadButton::RightTrigger,
        PadButton::RightTrigger2,
        PadButton::Select,
        PadButton::Start,
        PadButton::Mode,
        PadButton::LeftThumb,
        PadButton::RightThumb,
        PadButton::DPadUp,
        PadButton::DPadDown,
        PadButton::DPadLeft,
        PadButton::DPadRight,
    ];

    fn index(self) -> usize {
        PadButton::ALL.iter().position(|b| *b == self).unwrap_or(0)
    }
}

/// the real controller's buttons, for the mapping file
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ControllerButton {
    L1,
    L2,
    R1,
    R2,
    H,
    S,
    P,
    Up,
    Down,
    Left,
    Right,
}

impl ControllerButton {
    pub fn bit(self) -> u16 {
        match self {
            ControllerButton::L1 => buttons::L1,
            ControllerButton::L2 => buttons::L2,
            ControllerButton::R1 => buttons::R1,
            ControllerButton::R2 => buttons::R2,
            ControllerButton::H => buttons::H,
            ControllerButton::S => buttons::S,
            ControllerButton::P => buttons::P,
            ControllerButton::Up => buttons::UP,
            ControllerButton::Down => buttons::DOWN,
            ControllerButton::Left => buttons::LEFT,
            ControllerButton::Right => buttons::RIGHT,
        }
    }
}

/// which gamepad axis drives one controller stick axis
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AxisBinding {
    pub axis: PadAxis,
    /// flip the sign (gilrs reports stick y positive up, like the controller)
    #[serde(default)]
    pub invert: bool,
}

/// one gamepad button -> one controller button
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ButtonBinding {
    pub pad: PadButton,
    pub button: ControllerButton,
}

/// the whole layout. missing fields take the Mode 2 defaults
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GamepadMapping {
    /// yaw
    pub left_x: AxisBinding,
    /// throttle
    pub left_y: AxisBinding,
    /// roll
    pub right_x: AxisBinding,
    /// pitch
    pub right_y: AxisBinding,
    pub buttons: Vec<ButtonBinding>,
    /// None = data/inputs.toml gamepad.deadzone
    pub deadzone: Option<f64>,
}

impl Default for GamepadMapping {
    fn default() -> GamepadMapping {
        let bind = |pad, button| ButtonBinding { pad, button };
        let axis = |axis| AxisBinding {
            axis,
            invert: false,
        };
        use ControllerButton as C;
        use PadButton as G;
        GamepadMapping {
            left_x: axis(PadAxis::LeftStickX),
            left_y: axis(PadAxis::LeftStickY),
            right_x: axis(PadAxis::RightStickX),
            right_y: axis(PadAxis::RightStickY),
            buttons: vec![
                bind(G::LeftTrigger, C::L1),
                bind(G::RightTrigger, C::R1),
                bind(G::LeftTrigger2, C::L2),
                bind(G::RightTrigger2, C::R2),
                bind(G::DPadUp, C::Up),
                bind(G::DPadDown, C::Down),
                bind(G::DPadLeft, C::Left),
                bind(G::DPadRight, C::Right),
                bind(G::Select, C::H),
                bind(G::Start, C::P),
                bind(G::North, C::S),
            ],
            deadzone: None,
        }
    }
}

/// one gamepad axis (-1..1) as a controller stick value (-100..100): values
/// inside the deadzone read 0, the rest is rescaled so full travel is still 100
pub fn axis_to_stick(value: f64, deadzone: f64) -> i8 {
    if !value.is_finite() {
        return 0;
    }
    let d = deadzone.clamp(0.0, 0.95);
    let v = value.clamp(-1.0, 1.0);
    if v.abs() <= d {
        return 0;
    }
    let scaled = (v.abs() - d) / (1.0 - d) * f64::from(STICK_MAX);
    (scaled.round() * v.signum()) as i8
}

/// what one gamepad looks like right now
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PadState {
    axes: [f64; 4],
    pressed: [bool; PadButton::ALL.len()],
}

impl PadState {
    pub fn set_axis(&mut self, axis: PadAxis, value: f64) {
        self.axes[axis.index()] = value;
    }

    pub fn set_button(&mut self, button: PadButton, pressed: bool) {
        self.pressed[button.index()] = pressed;
    }

    pub fn pressed(&self, button: PadButton) -> bool {
        self.pressed[button.index()]
    }

    /// sticks and held controller buttons under `mapping`
    pub fn sample(&self, mapping: &GamepadMapping, default_deadzone: f64) -> (RawSticks, u16) {
        let dz = mapping.deadzone.unwrap_or(default_deadzone);
        let read = |b: &AxisBinding| {
            let v = self.axes[b.axis.index()];
            axis_to_stick(if b.invert { -v } else { v }, dz)
        };
        let sticks = RawSticks {
            left_x: read(&mapping.left_x),
            left_y: read(&mapping.left_y),
            right_x: read(&mapping.right_x),
            right_y: read(&mapping.right_y),
        };
        let held = mapping
            .buttons
            .iter()
            .filter(|b| self.pressed(b.pad))
            .fold(0u16, |acc, b| acc | b.button.bit());
        (sticks, held)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axes_scale_to_the_controller_range_with_the_deadzone_removed() {
        assert_eq!(axis_to_stick(0.0, 0.08), 0);
        assert_eq!(axis_to_stick(0.05, 0.08), 0);
        assert_eq!(axis_to_stick(-0.08, 0.08), 0);
        assert_eq!(axis_to_stick(1.0, 0.08), 100);
        assert_eq!(axis_to_stick(-1.0, 0.08), -100);
        assert_eq!(axis_to_stick(0.54, 0.08), 50);
        assert_eq!(axis_to_stick(1.7, 0.08), 100);
        assert_eq!(axis_to_stick(f64::NAN, 0.08), 0);
        // no deadzone = plain linear, like the controller's raw report
        assert_eq!(axis_to_stick(0.25, 0.0), 25);
    }

    #[test]
    fn the_default_layout_is_mode_2() {
        let m = GamepadMapping::default();
        let mut pad = PadState::default();
        pad.set_axis(PadAxis::LeftStickY, 1.0);
        pad.set_axis(PadAxis::LeftStickX, -1.0);
        pad.set_axis(PadAxis::RightStickY, -1.0);
        pad.set_axis(PadAxis::RightStickX, 1.0);
        pad.set_button(PadButton::LeftTrigger, true);
        pad.set_button(PadButton::DPadUp, true);
        let (s, b) = pad.sample(&m, 0.08);
        assert_eq!(
            (s.left_x, s.left_y, s.right_x, s.right_y),
            (-100, 100, 100, -100)
        );
        assert_eq!(b, buttons::L1 | buttons::UP);
        // every controller button is reachable from the default layout
        let all = m.buttons.iter().fold(0, |a, b| a | b.button.bit());
        assert_eq!(all, buttons::ALL);
    }

    #[test]
    fn mappings_round_trip_through_toml_and_missing_fields_default() {
        let m = GamepadMapping {
            left_y: AxisBinding {
                axis: PadAxis::RightStickY,
                invert: true,
            },
            deadzone: Some(0.1),
            ..GamepadMapping::default()
        };
        let text = toml::to_string(&m).unwrap();
        let back: GamepadMapping = toml::from_str(&text).unwrap();
        assert_eq!(back, m);
        let partial: GamepadMapping = toml::from_str("deadzone = 0.2").unwrap();
        assert_eq!(partial.buttons, GamepadMapping::default().buttons);
        assert_eq!(partial.deadzone, Some(0.2));
    }

    #[test]
    fn inverted_axes_flip() {
        let mut m = GamepadMapping::default();
        m.left_y.invert = true;
        let mut pad = PadState::default();
        pad.set_axis(PadAxis::LeftStickY, 0.5);
        let (s, _) = pad.sample(&m, 0.0);
        assert_eq!(s.left_y, -50);
    }
}
