//! what the outside world can tell the drone (the same things the radio link
//! carries: sticks, flight events, speed level, position moves, modes, trim,
//! leds) and the notices the firmware gives back when it ignores something or
//! can't emulate it yet.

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

/// codrone_edu's ModeControlFlight. Position and Attitude are emulated, the
/// others are kept and reported but fly like Position (with a notice)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlMode {
    Attitude,
    Position,
    Manual,
    Rate,
    Function,
    BirdWing,
    FixedWing,
}

/// trim stored on the drone, the Trim packet's four values
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trim {
    pub roll: i16,
    pub pitch: i16,
    pub yaw: i16,
    pub throttle: i16,
}

/// the drone's body led as the last light packet left it (mode is a
/// LightModeDrone value, interval is ms or brightness depending on the mode)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Led {
    pub mode: u8,
    pub color: [u8; 3],
    pub interval: u16,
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
    /// refused unless flying high enough
    Flip(FlipDirection),
    /// not emulated yet (gives a notice)
    Reverse,
    /// not emulated yet (gives a notice)
    ReturnHome,
    SetControlMode(ControlMode),
    /// true = headless (sticks in the takeoff frame), false = normal
    SetHeadless(bool),
    /// FlightEvent ResetHeading: the current heading becomes the new 0
    ResetHeading,
    /// Command ClearBias (reset_gyro): recalibrate the gyro, heading back to 0
    ClearBias,
    SetTrim(Trim),
    ClearTrim,
    SetLed(Led),
    /// Motor packet (set_motor_speed / sendMotor): raw value per motor, order fr, rr, rl, fl.
    /// only obeyed on the ground (assumed), 0..firmware.direct_motor_max
    SetMotors([i16; 4]),
    /// MotorSingle packet (sendMotorSingle): one motor, the others keep their value
    SetMotorSingle {
        motor: u8,
        value: i16,
    },
    /// not for the drone: a visual observer puts a ball from this loading
    /// station's supply on its loading zone (game pieces, M5). logged like
    /// every command so a replay loads it on the same tick
    LoadBall {
        station: u8,
    },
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
