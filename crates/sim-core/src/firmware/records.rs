//! things the firmware keeps besides the flight state: the telemetry frame
//! (zeroed at takeoff), the lifetime counters, trim limits, and the gyro
//! calibration timer that reset_gyro() waits on.

use crate::clock;
use crate::command::Trim;
use crate::estimator::Estimate;
use crate::frames;
use crate::math::{Vec3, wrap_angle};

/// the frame telemetry is reported in: position and yaw are zeroed and the x
/// axis aligned to the heading at takeoff (hardware-notes.md), not at landing.
/// ResetHeading and ClearBias zero the heading again (assumed)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TelemetryFrame {
    /// world (x, y) of the origin, z unused
    pub origin: Vec3,
    /// world heading that reads as yaw 0, rad
    pub heading: f64,
}

impl TelemetryFrame {
    /// zeroed where the estimate is now
    pub fn here(est: &Estimate) -> TelemetryFrame {
        TelemetryFrame {
            origin: est.position.horizontal(),
            heading: est.heading,
        }
    }

    /// (x forward, y left) in this frame and the estimated height as z, m
    pub fn position(&self, est: &Estimate) -> Vec3 {
        let p = frames::world_to_heading(est.position.horizontal() - self.origin, self.heading);
        Vec3::new(p.x, p.y, est.height)
    }

    /// yaw in this frame, rad, -pi..pi, positive left
    pub fn yaw(&self, heading: f64) -> f64 {
        wrap_angle(heading - self.heading)
    }
}

/// the Count packet's counters
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Counts {
    pub takeoffs: u32,
    pub landings: u32,
    /// stays 0 until crash detection exists
    pub accidents: u32,
    /// s spent flying (TakeOff, Flight, Flip and Landing until touchdown)
    pub flight_time: f64,
}

/// counters as the firmware advances them (flight time kept in whole ticks)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Counters {
    pub takeoffs: u32,
    pub landings: u32,
    pub flight_ticks: u64,
}

impl Counters {
    pub fn counts(&self) -> Counts {
        Counts {
            takeoffs: self.takeoffs,
            landings: self.landings,
            accidents: 0,
            flight_time: clock::seconds(self.flight_ticks),
        }
    }
}

/// trim clamped to +-range
pub fn clamp_trim(t: Trim, range: f64) -> Trim {
    let r = range.clamp(0.0, f64::from(i16::MAX)) as i16;
    let c = |v: i16| v.clamp(-r, r);
    Trim {
        roll: c(t.roll),
        pitch: c(t.pitch),
        yaw: c(t.yaw),
        throttle: c(t.throttle),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::FRAC_PI_2;

    fn est(x: f64, y: f64, heading: f64) -> Estimate {
        Estimate {
            position: Vec3::new(x, y, 0.8),
            velocity: Vec3::ZERO,
            attitude: Quat::from_euler(0.0, 0.0, heading),
            body_rates: Vec3::ZERO,
            height: 0.78,
            heading,
            battery_voltage: 3.9,
        }
    }

    #[test]
    fn the_frame_is_aligned_to_the_heading_it_was_zeroed_at() {
        let f = TelemetryFrame::here(&est(1.0, 1.0, FRAC_PI_2));
        // world +y is straight ahead of a drone that took off facing +y
        let p = f.position(&est(1.0, 3.0, 0.0));
        assert!((p - Vec3::new(2.0, 0.0, 0.78)).norm() < 1e-12, "{p:?}");
        assert!((f.yaw(0.0) + FRAC_PI_2).abs() < 1e-12);
        assert!((f.yaw(FRAC_PI_2)).abs() < 1e-12);
    }

    #[test]
    fn counters_report_flight_time_in_seconds() {
        let c = Counters {
            takeoffs: 2,
            landings: 1,
            flight_ticks: 4321,
        };
        let n = c.counts();
        assert_eq!((n.takeoffs, n.landings, n.accidents), (2, 1, 0));
        assert_eq!(n.flight_time, 4.321);
    }

    #[test]
    fn trim_is_clamped_per_axis() {
        let t = clamp_trim(
            Trim {
                roll: 300,
                pitch: -300,
                yaw: 7,
                throttle: -100,
            },
            100.0,
        );
        assert_eq!(
            t,
            Trim {
                roll: 100,
                pitch: -100,
                yaw: 7,
                throttle: -100
            }
        );
    }
}
