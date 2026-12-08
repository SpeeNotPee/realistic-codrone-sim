//! the virtual controller's inputs as the pc sees them: the Joystick packet
//! (sticks plus the direction byte and event the real controller adds) and
//! the Button event stream a press or hold produces. both follow the hardware
//! spike captures (docs/hardware-notes.md, profile section [controller]).

use cde_protocol::enums::{ButtonEvent, JoystickDirection, JoystickEvent};
use cde_protocol::packets::{Joystick, JoystickBlock};
use sim_core::profile::ControllerParams;

/// the four sticks, each -100..100: left x (yaw), left y (throttle),
/// right x (roll), right y (pitch)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StickPositions {
    pub lx: i8,
    pub ly: i8,
    pub rx: i8,
    pub ry: i8,
}

/// one axis: -1 low edge, 0 middle, 1 high edge, None in the dead band
fn zone(v: i8, p: &ControllerParams) -> Option<i8> {
    let a = f64::from(v).abs();
    if a <= p.stick_middle_limit {
        Some(0)
    } else if a >= p.stick_edge_limit {
        Some(v.signum())
    } else {
        None
    }
}

/// JoystickDirection for one stick: vertical bits (top 0x10, middle 0x20,
/// bottom 0x40) or'd with horizontal bits (left 0x01, middle 0x02, right
/// 0x04). either axis in its dead band gives None (0), like the capture
pub fn direction(x: i8, y: i8, p: &ControllerParams) -> JoystickDirection {
    let (Some(h), Some(v)) = (zone(x, p), zone(y, p)) else {
        return JoystickDirection::None;
    };
    let horizontal = match h {
        -1 => 0x01,
        0 => 0x02,
        _ => 0x04,
    };
    let vertical = match v {
        1 => 0x10,
        0 => 0x20,
        _ => 0x40,
    };
    JoystickDirection::from_raw(vertical | horizontal).unwrap_or(JoystickDirection::None)
}

/// JoystickEvent from the previous and current direction: In when it moves
/// into a new direction, Stay while it stays, Out on leaving for the dead
/// band, None while in the dead band
pub fn event(previous: JoystickDirection, now: JoystickDirection) -> JoystickEvent {
    match (previous == now, now == JoystickDirection::None) {
        (true, true) => JoystickEvent::None,
        (true, false) => JoystickEvent::Stay,
        (false, true) => JoystickEvent::Out,
        (false, false) => JoystickEvent::In,
    }
}

/// builds Joystick packets and remembers the last reported direction per stick
#[derive(Clone, Copy, Debug)]
pub struct JoystickReporter {
    last: [JoystickDirection; 2],
}

impl Default for JoystickReporter {
    fn default() -> JoystickReporter {
        JoystickReporter {
            last: [JoystickDirection::CN; 2],
        }
    }
}

impl JoystickReporter {
    pub fn report(&mut self, s: StickPositions, p: &ControllerParams) -> Joystick {
        let left = self.block(0, s.lx, s.ly, p);
        let right = self.block(1, s.rx, s.ry, p);
        Joystick { left, right }
    }

    fn block(&mut self, i: usize, x: i8, y: i8, p: &ControllerParams) -> JoystickBlock {
        let d = direction(x, y, p);
        let e = event(self.last[i], d);
        self.last[i] = d;
        JoystickBlock {
            x,
            y,
            direction: d.raw(),
            event: e.raw(),
        }
    }
}

/// what the control port asks a button to do
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ButtonAction {
    /// quick tap: Down, one Press, Up
    Tap,
    /// Down, then Press repeats until an Up comes
    Down,
    Up,
    /// Down, Press repeats, Up after this many seconds
    Hold(f64),
}

/// the events a real controller sends for an action, as (seconds from now,
/// event). Down only lists the first Press; the repeats are open ended
pub fn button_events(action: ButtonAction, p: &ControllerParams) -> Vec<(f64, ButtonEvent)> {
    match action {
        ButtonAction::Tap => vec![
            (0.0, ButtonEvent::Down),
            (p.button_first_press, ButtonEvent::Press),
            (p.button_tap, ButtonEvent::Up),
        ],
        ButtonAction::Down => vec![
            (0.0, ButtonEvent::Down),
            (p.button_first_press, ButtonEvent::Press),
        ],
        ButtonAction::Up => vec![(0.0, ButtonEvent::Up)],
        ButtonAction::Hold(seconds) => hold_events(seconds.max(0.0), p),
    }
}

fn hold_events(seconds: f64, p: &ControllerParams) -> Vec<(f64, ButtonEvent)> {
    let mut out = vec![(0.0, ButtonEvent::Down)];
    let presses = (0..)
        .map(|k| p.button_first_press + f64::from(k) * p.button_repeat)
        .take_while(|t| *t < seconds);
    out.extend(presses.map(|t| (t, ButtonEvent::Press)));
    out.push((seconds, ButtonEvent::Up));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Profile;

    fn params() -> ControllerParams {
        Profile::cde_default().controller
    }

    #[test]
    fn directions_match_the_hardware_capture() {
        let p = params();
        let d = |x, y| direction(x, y, &p).raw();
        assert_eq!(d(0, 0), 0x22);
        assert_eq!(d(0, 17), 0x22);
        assert_eq!(d(-100, 100), 0x11);
        assert_eq!(d(29, 100), 0x12);
        assert_eq!(d(100, 51), 0x14);
        assert_eq!(d(-100, 0), 0x21);
        assert_eq!(d(100, -28), 0x24);
        assert_eq!(d(-51, -100), 0x41);
        assert_eq!(d(0, -100), 0x42);
        assert_eq!(d(100, -100), 0x44);
        // either axis between 30 and 50 reads as no direction
        assert_eq!(d(0, 34), 0x00);
        assert_eq!(d(-40, 100), 0x00);
        assert_eq!(d(100, 49), 0x00);
    }

    #[test]
    fn events_follow_direction_changes() {
        use JoystickDirection as D;
        assert_eq!(event(D::CN, D::CN), JoystickEvent::Stay);
        assert_eq!(event(D::CN, D::TM), JoystickEvent::In);
        assert_eq!(event(D::TM, D::None), JoystickEvent::Out);
        assert_eq!(event(D::None, D::None), JoystickEvent::None);
    }

    #[test]
    fn a_centred_controller_reports_centre_and_stay() {
        let p = params();
        let mut r = JoystickReporter::default();
        let j = r.report(StickPositions::default(), &p);
        // the captured packet with both sticks centred: 00 00 22 02 00 00 22 02
        assert_eq!(
            cde_protocol::wire::Payload::encode(&j),
            vec![0, 0, 0x22, 2, 0, 0, 0x22, 2]
        );
        let j = r.report(
            StickPositions {
                ry: 100,
                ..StickPositions::default()
            },
            &p,
        );
        assert_eq!((j.right.direction, j.right.event), (0x12, 1));
        assert_eq!((j.right.x, j.right.y), (0, 100));
    }

    #[test]
    fn a_tap_and_a_hold_send_the_measured_events() {
        let p = params();
        use ButtonEvent::*;
        assert_eq!(
            button_events(ButtonAction::Tap, &p),
            vec![(0.0, Down), (0.04, Press), (0.1, Up)]
        );
        // the measured 4.16 s L1 hold gave 52 Press events
        let hold = button_events(ButtonAction::Hold(4.161), &p);
        let presses = hold.iter().filter(|(_, e)| *e == Press).count();
        assert_eq!(presses, 52);
        assert_eq!(hold.first(), Some(&(0.0, Down)));
        assert_eq!(hold.last(), Some(&(4.161, Up)));
        let gaps: Vec<f64> = hold
            .windows(2)
            .filter(|w| w[0].1 == Press && w[1].1 == Press)
            .map(|w| w[1].0 - w[0].0)
            .collect();
        assert!(gaps.iter().all(|g| (g - 0.08).abs() < 1e-9));
        assert_eq!(button_events(ButtonAction::Up, &p), vec![(0.0, Up)]);
    }
}
