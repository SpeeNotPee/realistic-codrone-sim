//! what the outside world can tell the drone (the same things the radio link
//! carries: sticks, flight events, speed level, position moves) and the notices
//! the firmware gives back when it ignores something or can't emulate it yet.

use crate::firmware::FlightState;

/// full stick deflection in the Control packet (sticks run -100..100)
pub const STICK_MAX: f64 = 100.0;

/// stick positions, each -100..100 like the Control packet. see `frames` for signs
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sticks {
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    pub throttle: f64,
}

impl Sticks {
    pub const CENTRE: Sticks = Sticks {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        throttle: 0.0,
    };

    /// clamped to -100..100, anything not a number reads as centred
    pub fn clamped(self) -> Sticks {
        let c = |v: f64| {
            if v.is_finite() {
                v.clamp(-STICK_MAX, STICK_MAX)
            } else {
                0.0
            }
        };
        Sticks {
            roll: c(self.roll),
            pitch: c(self.pitch),
            yaw: c(self.yaw),
            throttle: c(self.throttle),
        }
    }

    pub fn is_centred(&self) -> bool {
        *self == Sticks::CENTRE
    }
}

/// a relative move flown closed loop on the estimated position, like the
/// library's sendControlPosition. x forward, y left, z up, relative to where the
/// drone is and the way it faces when the move starts (assumed frame)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PositionMove {
    /// m, each clamped to the profile's +-move_max_distance
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// m/s, clamped to firmware.move_speed_range
    pub speed: f64,
    /// heading change, degrees, left positive
    pub heading_deg: f64,
    /// deg/s, clamped to firmware.move_rotation_range
    pub rotation_speed_deg: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlipDirection {
    Front,
    Rear,
    Left,
    Right,
}

/// everything the sim accepts. each one is queued and takes effect on the next tick
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    TakeOff,
    Land,
    /// FlightEvent Stop: motors off at once
    Stop,
    /// the library's emergency_stop / stop_motors (Command Stop): motors off at once
    EmergencyStop,
    Control(Sticks),
    /// 1..3, clamped like the library does
    SetSpeedLevel(u8),
    PositionMove(PositionMove),
    /// not emulated yet (gives a notice)
    Flip(FlipDirection),
    /// not emulated yet (gives a notice)
    Reverse,
    /// not emulated yet (gives a notice)
    ReturnHome,
}

/// something the firmware wants the outside world to know (the emulator logs these)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Notice {
    /// the real drone does this but the sim doesn't yet
    NotEmulated(&'static str),
    /// the command makes no sense in this flight state, so nothing happened
    Ignored {
        command: &'static str,
        state: FlightState,
    },
}
