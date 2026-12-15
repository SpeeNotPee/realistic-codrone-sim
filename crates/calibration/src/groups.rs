//! the parameter groups the fit tunes, in the order it tunes them (spec
//! "Calibration against the real drone", fitting). each group says which
//! profile keys it moves, their bounds, and which segments explain them.
//!
//! owner: fitting engine (M6 agent F). GroupId is pinned by the groundwork
//! (the app and the report name groups by it).

use serde::{Deserialize, Serialize};

/// a parameter group, in fitting order
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GroupId {
    /// motor lag and thrust: takeoffs, throttle steps
    MotorThrust,
    /// velocity response and limits per speed level: pitch and roll steps
    Velocity,
    /// yaw response: yaw steps and turns
    Yaw,
    /// drag: coasting after the sticks centre
    Drag,
    /// hover drift and flow error: hover and moves against measured truth
    Drift,
    /// battery model: reported % over time
    Battery,
    /// sensor noise: stationary segments
    SensorNoise,
}

impl GroupId {
    /// every group in fitting order
    pub const ALL: [GroupId; 7] = [
        GroupId::MotorThrust,
        GroupId::Velocity,
        GroupId::Yaw,
        GroupId::Drag,
        GroupId::Drift,
        GroupId::Battery,
        GroupId::SensorNoise,
    ];

    /// for the screen and the report
    pub fn title(self) -> &'static str {
        match self {
            GroupId::MotorThrust => "Motor lag and thrust",
            GroupId::Velocity => "Velocity response per speed level",
            GroupId::Yaw => "Yaw response",
            GroupId::Drag => "Drag (coasting)",
            GroupId::Drift => "Hover drift and flow error",
            GroupId::Battery => "Battery",
            GroupId::SensorNoise => "Sensor noise",
        }
    }

    /// snake_case id, as in json and on the command line
    pub fn id(self) -> &'static str {
        match self {
            GroupId::MotorThrust => "motor_thrust",
            GroupId::Velocity => "velocity",
            GroupId::Yaw => "yaw",
            GroupId::Drag => "drag",
            GroupId::Drift => "drift",
            GroupId::Battery => "battery",
            GroupId::SensorNoise => "sensor_noise",
        }
    }

    pub fn from_id(id: &str) -> Option<GroupId> {
        GroupId::ALL.into_iter().find(|g| g.id() == id)
    }
}
