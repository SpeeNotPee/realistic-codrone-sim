//! the firmware's view of the drone. the firmware may only ever read an
//! `Estimate`, never the truth, so M4 can replace this with sensor based
//! estimators (flow, range, imu, baro, all with noise and drift) without
//! touching the controllers. in M1 the sensors are ideal: the estimate is the
//! truth, and the rng is never drawn from.

use crate::body::RigidBody;
use crate::frames;
use crate::math::{Quat, Vec3};
use crate::profile::Profile;
use crate::rng::Rng;

/// what the firmware believes, in the frames of `frames`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    /// centre of mass, world, m
    pub position: Vec3,
    /// world, m/s
    pub velocity: Vec3,
    pub attitude: Quat,
    /// body frame, rad/s
    pub body_rates: Vec3,
    /// feet (bottom range sensor) above the floor, m
    pub height: f64,
    /// heading, rad, positive left
    pub heading: f64,
    /// measured battery voltage, V
    pub battery_voltage: f64,
}

/// turns the true state (later: sensor readings) into an estimate
#[derive(Clone, Debug, PartialEq)]
pub struct Estimator {
    /// the bottom range sensor's spot, body frame
    bottom: Vec3,
}

impl Estimator {
    pub fn new(p: &Profile) -> Estimator {
        Estimator {
            bottom: Vec3::new(0.0, 0.0, -p.airframe.cg_height),
        }
    }

    /// ideal sensors: returns the truth. `rng` is where M4's noise will come from
    pub fn update(&mut self, truth: &RigidBody, battery_voltage: f64, rng: &mut Rng) -> Estimate {
        // M4: sensor models draw their noise from `rng` here. Ideal draws nothing
        let _ = rng;
        Estimate {
            position: truth.position,
            velocity: truth.velocity,
            attitude: truth.attitude,
            body_rates: truth.body_rates,
            height: truth.position.z + truth.attitude.rotate(self.bottom).z,
            heading: frames::heading(truth.attitude),
            battery_voltage,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ideal_estimate_is_the_truth() {
        let p = Profile::cde_default();
        let mut e = Estimator::new(&p);
        let mut rng = Rng::new(3);
        let before = rng.clone();
        let mut truth = RigidBody::at_rest(Vec3::new(1.0, 2.0, 0.8));
        truth.velocity = Vec3::new(0.1, 0.2, -0.3);
        truth.attitude = Quat::from_euler(0.0, 0.0, 0.7);
        truth.body_rates = Vec3::new(0.01, 0.02, 0.03);
        let est = e.update(&truth, 3.9, &mut rng);
        assert_eq!(est.position, truth.position);
        assert_eq!(est.velocity, truth.velocity);
        assert_eq!(est.attitude, truth.attitude);
        assert_eq!(est.body_rates, truth.body_rates);
        assert!((est.height - (0.8 - p.airframe.cg_height)).abs() < 1e-15);
        assert!((est.heading - 0.7).abs() < 1e-12);
        assert_eq!(est.battery_voltage, 3.9);
        assert_eq!(rng, before, "ideal sensors draw no noise");
    }
}
