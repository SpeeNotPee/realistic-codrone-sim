//! flips (FlightEvent FlipFront/Rear/Left/Right). a simple scripted flip:
//!
//! ```text
//!   boost       full collective, level, for flip_boost_time (gains height)
//!   roll over   body rate command about the flip axis until it has turned
//!               past the handover angle, collective at flip_rotate_thrust
//!   recover     normal cascade: level, hold the height, spot and heading it
//!               had when the flip started, until flip_time is over
//! ```
//!
//! the Flip state lasts flip_time whatever happens inside it. the shape of a
//! real CoDrone EDU flip has never been logged, so all of this is assumed.

use crate::command::FlipDirection;
use crate::estimator::Estimate;
use crate::math::Vec3;
use crate::profile::FirmwareParams;
use std::f64::consts::TAU;

/// which part of the flip runs this tick
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlipPhase {
    Boost,
    RollOver,
    Recover,
}

/// a flip in progress
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlipPlan {
    /// body axis the drone turns about (right hand rule, positive turn)
    pub axis: Vec3,
    pub start_tick: u64,
    /// where it was when the flip started: (x, y) spot and estimated height
    pub spot: Vec3,
    pub height: f64,
    pub heading: f64,
    /// how far it has turned about the axis so far, rad
    pub turned: f64,
    phase: FlipPhase,
}

impl FlipPlan {
    pub fn new(direction: FlipDirection, est: &Estimate, tick: u64) -> FlipPlan {
        FlipPlan {
            axis: flip_axis(direction),
            start_tick: tick,
            spot: est.position.horizontal(),
            height: est.height,
            heading: est.heading,
            turned: 0.0,
            phase: FlipPhase::Boost,
        }
    }

    pub fn phase(&self) -> FlipPhase {
        self.phase
    }

    /// advance the phase from the elapsed time and the measured body rate
    pub fn update(&mut self, p: &FirmwareParams, elapsed: f64, body_rates: Vec3, dt: f64) {
        match self.phase {
            FlipPhase::Boost if elapsed >= p.flip_boost_time => {
                self.phase = FlipPhase::RollOver;
            }
            FlipPhase::RollOver => {
                self.turned += body_rates.dot(self.axis) * dt;
                if self.turned >= p.flip_handover_angle {
                    self.phase = FlipPhase::Recover;
                }
            }
            _ => {}
        }
    }

    /// body rate setpoint while rolling over, rad/s
    pub fn roll_rate(&self, p: &FirmwareParams) -> Vec3 {
        self.axis * (TAU / p.flip_rotate_time)
    }
}

/// front: nose down (+y), rear: nose up (-y), right: right side down (+x),
/// left: left side down (-x). see `frames` for the signs
pub fn flip_axis(direction: FlipDirection) -> Vec3 {
    match direction {
        FlipDirection::Front => Vec3::Y,
        FlipDirection::Rear => -Vec3::Y,
        FlipDirection::Right => Vec3::X,
        FlipDirection::Left => -Vec3::X,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use crate::profile::Profile;

    fn estimate() -> Estimate {
        Estimate {
            position: Vec3::new(1.0, 2.0, 0.8),
            velocity: Vec3::ZERO,
            attitude: Quat::IDENTITY,
            body_rates: Vec3::ZERO,
            height: 0.78,
            heading: 0.3,
            battery_voltage: 3.9,
        }
    }

    #[test]
    fn phases_follow_time_then_the_turned_angle() {
        let p = Profile::cde_default().firmware;
        let mut f = FlipPlan::new(FlipDirection::Front, &estimate(), 10);
        assert_eq!(f.spot, Vec3::new(1.0, 2.0, 0.0));
        assert_eq!((f.height, f.heading), (0.78, 0.3));
        f.update(&p, p.flip_boost_time * 0.5, Vec3::ZERO, 0.001);
        assert_eq!(f.phase(), FlipPhase::Boost);
        f.update(&p, p.flip_boost_time, Vec3::ZERO, 0.001);
        assert_eq!(f.phase(), FlipPhase::RollOver);
        // turning the wrong way never finishes the roll over
        f.update(&p, 0.5, Vec3::new(0.0, -10.0, 0.0), 0.1);
        assert_eq!(f.phase(), FlipPhase::RollOver);
        for _ in 0..100 {
            f.update(&p, 0.5, Vec3::new(0.0, 20.0, 0.0), 0.01);
        }
        assert_eq!(f.phase(), FlipPhase::Recover);
        assert!(f.turned >= p.flip_handover_angle);
    }

    #[test]
    fn the_roll_rate_turns_once_in_the_rotate_time() {
        let p = Profile::cde_default().firmware;
        let f = FlipPlan::new(FlipDirection::Left, &estimate(), 0);
        let w = f.roll_rate(&p);
        assert!((w.x + TAU / p.flip_rotate_time).abs() < 1e-12);
        assert_eq!((w.y, w.z), (0.0, 0.0));
    }
}
