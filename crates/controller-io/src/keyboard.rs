//! keyboard flight, the last resort (spec: ramped inputs). pure: the app
//! maps its remappable keys onto `KeyboardState` every frame and gets Mode 2
//! sticks back. a held key moves its axis toward full deflection at
//! `ramp_rate`; released (or reversing) it springs back at `return_rate`,
//! both from data/inputs.toml.

use crate::RawSticks;

/// ramp rates in stick units (full = 100) per second
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyboardParams {
    pub ramp_rate: f64,
    pub return_rate: f64,
    pub max_deflection: f64,
}

impl Default for KeyboardParams {
    /// the bundled data/inputs.toml values
    fn default() -> KeyboardParams {
        crate::InputParams::bundled().keyboard
    }
}

/// which flight keys are down this frame, plus controller buttons the app
/// maps onto keys (L1 for takeoff and so on)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct KeyboardState {
    pub throttle_up: bool,
    pub throttle_down: bool,
    pub yaw_left: bool,
    pub yaw_right: bool,
    pub pitch_forward: bool,
    pub pitch_back: bool,
    pub roll_left: bool,
    pub roll_right: bool,
    pub buttons: u16,
}

/// the ramp state of the four axes
#[derive(Clone, Debug, PartialEq)]
pub struct KeyboardFlight {
    params: KeyboardParams,
    /// left x, left y, right x, right y as floats so slow frames still ramp
    axes: [f64; 4],
}

/// -1, 0 or +1 from a pair of opposite keys (both = 0)
fn direction(negative: bool, positive: bool) -> f64 {
    f64::from(i8::from(positive) - i8::from(negative))
}

impl KeyboardFlight {
    pub fn new(params: KeyboardParams) -> KeyboardFlight {
        KeyboardFlight {
            params,
            axes: [0.0; 4],
        }
    }

    pub fn params(&self) -> KeyboardParams {
        self.params
    }

    /// every axis back to 0 at once (focus lost, menu opened)
    pub fn release(&mut self) {
        self.axes = [0.0; 4];
    }

    /// advance the ramps by `dt_s` and return the sticks and buttons
    pub fn update(&mut self, keys: &KeyboardState, dt_s: f64) -> (RawSticks, u16) {
        let dt = if dt_s.is_finite() { dt_s.max(0.0) } else { 0.0 };
        let targets = [
            direction(keys.yaw_left, keys.yaw_right),
            direction(keys.throttle_down, keys.throttle_up),
            direction(keys.roll_left, keys.roll_right),
            direction(keys.pitch_back, keys.pitch_forward),
        ];
        let p = self.params;
        let max = p.max_deflection.clamp(0.0, 100.0);
        for (axis, dir) in self.axes.iter_mut().zip(targets) {
            let target = dir * max;
            // moving away from 0 in the key's direction ramps, anything else springs back
            let ramping = dir != 0.0 && (*axis * dir >= 0.0);
            let rate = if ramping { p.ramp_rate } else { p.return_rate };
            let step = rate * dt;
            let goal = if ramping { target } else { 0.0 };
            *axis = if (goal - *axis).abs() <= step {
                goal
            } else {
                *axis + step * (goal - *axis).signum()
            };
        }
        let round = |v: f64| v.round().clamp(-100.0, 100.0) as i8;
        (
            RawSticks {
                left_x: round(self.axes[0]),
                left_y: round(self.axes[1]),
                right_x: round(self.axes[2]),
                right_y: round(self.axes[3]),
            },
            keys.buttons,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> KeyboardParams {
        KeyboardParams {
            ramp_rate: 250.0,
            return_rate: 500.0,
            max_deflection: 100.0,
        }
    }

    #[test]
    fn a_held_key_ramps_to_full_stick_at_the_data_rate() {
        let mut k = KeyboardFlight::new(params());
        let up = KeyboardState {
            throttle_up: true,
            ..KeyboardState::default()
        };
        let (s, _) = k.update(&up, 0.1);
        assert_eq!(s.left_y, 25);
        let (s, _) = k.update(&up, 0.1);
        assert_eq!(s.left_y, 50);
        let (s, _) = k.update(&up, 1.0);
        assert_eq!(s.left_y, 100, "capped at max deflection");
        assert_eq!((s.left_x, s.right_x, s.right_y), (0, 0, 0));
    }

    #[test]
    fn released_keys_spring_back_faster_and_reversing_passes_through_zero() {
        let mut k = KeyboardFlight::new(params());
        let fwd = KeyboardState {
            pitch_forward: true,
            ..KeyboardState::default()
        };
        k.update(&fwd, 1.0);
        let (s, _) = k.update(&KeyboardState::default(), 0.1);
        assert_eq!(s.right_y, 50);
        let back = KeyboardState {
            pitch_back: true,
            ..KeyboardState::default()
        };
        // 50 -> 0 at the return rate takes 0.1 s
        let (s, _) = k.update(&back, 0.1);
        assert_eq!(s.right_y, 0);
        let (s, _) = k.update(&back, 0.1);
        assert_eq!(s.right_y, -25);
    }

    #[test]
    fn mode_2_axes_and_signs_follow_the_joystick_packet() {
        let mut k = KeyboardFlight::new(params());
        let keys = KeyboardState {
            yaw_right: true,
            throttle_down: true,
            roll_left: true,
            pitch_forward: true,
            buttons: crate::buttons::L1,
            ..KeyboardState::default()
        };
        let (s, b) = k.update(&keys, 1.0);
        assert_eq!(
            (s.left_x, s.left_y, s.right_x, s.right_y),
            (100, -100, -100, 100)
        );
        assert_eq!(b, crate::buttons::L1);
    }

    #[test]
    fn opposite_keys_cancel_and_bad_dt_is_ignored() {
        let mut k = KeyboardFlight::new(params());
        let both = KeyboardState {
            roll_left: true,
            roll_right: true,
            ..KeyboardState::default()
        };
        assert_eq!(k.update(&both, 1.0).0.right_x, 0);
        let roll = KeyboardState {
            roll_right: true,
            ..KeyboardState::default()
        };
        assert_eq!(k.update(&roll, f64::NAN).0.right_x, 0);
        assert_eq!(k.update(&roll, -1.0).0.right_x, 0);
        k.update(&roll, 0.2);
        k.release();
        assert!(k.update(&KeyboardState::default(), 0.0).0.is_centred());
    }

    #[test]
    fn default_params_come_from_the_data_file() {
        let p = KeyboardParams::default();
        assert_eq!(p, crate::InputParams::bundled().keyboard);
    }
}
