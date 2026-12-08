//! position moves (sendControlPosition): a straight line from where the drone
//! is to the target, flown on a trapezoid speed profile (accelerate, cruise at
//! the asked speed, brake), with the heading turning at the asked rate. the
//! firmware tracks this reference closed loop on its estimated position.
//!
//! positions here are (x, y, height): world x and y, and the estimated height
//! above the floor, which is what the height hold works on.

use crate::command::PositionMove;
use crate::frames;
use crate::math::{Vec3, wrap_angle};
use crate::profile::FirmwareParams;

/// distance along a path vs time for an accelerate / cruise / brake profile
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trapezoid {
    distance: f64,
    accel: f64,
    /// top speed actually reached (lower than asked on short moves)
    peak: f64,
    t_accel: f64,
    t_cruise: f64,
}

impl Trapezoid {
    pub fn new(distance: f64, cruise: f64, accel: f64) -> Trapezoid {
        let distance = distance.max(0.0);
        // distance needed to reach cruise speed and brake again
        let ramps = cruise * cruise / accel;
        let peak = if distance >= ramps {
            cruise
        } else {
            (accel * distance).sqrt()
        };
        let t_cruise = if distance >= ramps {
            (distance - ramps) / cruise
        } else {
            0.0
        };
        Trapezoid {
            distance,
            accel,
            peak,
            t_accel: peak / accel,
            t_cruise,
        }
    }

    pub fn duration(&self) -> f64 {
        2.0 * self.t_accel + self.t_cruise
    }

    /// acceleration along the path at time t (+accel, 0, -accel)
    pub fn accel_at(&self, t: f64) -> f64 {
        if t < 0.0 || t >= self.duration() {
            0.0
        } else if t < self.t_accel {
            self.accel
        } else if t < self.t_accel + self.t_cruise {
            0.0
        } else {
            -self.accel
        }
    }

    /// (distance done, speed) at time t since the start
    pub fn at(&self, t: f64) -> (f64, f64) {
        let t = t.clamp(0.0, self.duration());
        let a = self.accel;
        if t < self.t_accel {
            (0.5 * a * t * t, a * t)
        } else if t < self.t_accel + self.t_cruise {
            let ramp = 0.5 * a * self.t_accel * self.t_accel;
            (ramp + self.peak * (t - self.t_accel), self.peak)
        } else {
            let left = self.duration() - t;
            (self.distance - 0.5 * a * left * left, a * left)
        }
    }
}

/// where the move wants the drone to be right now
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoveRef {
    /// (x, y, height)
    pub position: Vec3,
    pub velocity: Vec3,
    /// feed forward for the velocity loop
    pub accel: Vec3,
    pub heading: f64,
    pub heading_rate: f64,
    /// the reference has reached the target (the drone may still be settling)
    pub finished: bool,
}

/// a move in progress
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MovePlan {
    start: Vec3,
    target: Vec3,
    direction: Vec3,
    path: Trapezoid,
    start_heading: f64,
    heading_change: f64,
    heading_rate: f64,
    start_tick: u64,
}

impl MovePlan {
    /// plan from (x, y, height) `start` facing `start_heading`, after clamping
    /// the request to the profile's limits
    pub fn new(
        m: &PositionMove,
        p: &FirmwareParams,
        start: Vec3,
        start_heading: f64,
        start_tick: u64,
    ) -> MovePlan {
        let reach = |v: f64| finite(v).clamp(-p.move_max_distance, p.move_max_distance);
        let local = Vec3::new(reach(m.x), reach(m.y), reach(m.z));
        let delta = frames::heading_to_world(local, start_heading);
        let distance = delta.norm();
        let direction = if distance > 0.0 {
            delta / distance
        } else {
            Vec3::ZERO
        };
        let [slow, fast] = p.move_speed_range;
        let speed = finite(m.speed).clamp(slow, fast);
        let [slow_turn, fast_turn] = p.move_rotation_range;
        let heading_rate = finite(m.rotation_speed_deg)
            .to_radians()
            .clamp(slow_turn, fast_turn);
        MovePlan {
            start,
            target: start + delta,
            direction,
            path: Trapezoid::new(distance, speed, p.move_accel),
            start_heading,
            heading_change: finite(m.heading_deg).to_radians(),
            heading_rate,
            start_tick,
        }
    }

    pub fn target(&self) -> Vec3 {
        self.target
    }

    pub fn target_heading(&self) -> f64 {
        wrap_angle(self.start_heading + self.heading_change)
    }

    /// the reference at a tick (dt = seconds per tick)
    pub fn reference(&self, tick: u64, dt: f64) -> MoveRef {
        let t = tick.saturating_sub(self.start_tick) as f64 * dt;
        let (s, v) = self.path.at(t);
        let line_done = t >= self.path.duration();
        let turn_time = self.heading_change.abs() / self.heading_rate;
        let turn_done = t >= turn_time;
        let turn_rate = self.heading_rate * self.heading_change.signum();
        let (turned, heading_rate) = if turn_done {
            (self.heading_change, 0.0)
        } else {
            (turn_rate * t, turn_rate)
        };
        MoveRef {
            position: if line_done {
                self.target
            } else {
                self.start + self.direction * s
            },
            velocity: self.direction * v,
            accel: self.direction * self.path.accel_at(t),
            heading: wrap_angle(self.start_heading + turned),
            heading_rate,
            finished: line_done && turn_done,
        }
    }
}

/// packets can carry nan or inf; treat those as 0 rather than flying them
fn finite(v: f64) -> f64 {
    if v.is_finite() { v } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Profile;
    use std::f64::consts::FRAC_PI_2;

    const DT: f64 = 0.001;

    fn params() -> FirmwareParams {
        Profile::cde_default().firmware
    }

    #[test]
    fn trapezoid_accelerates_cruises_and_brakes() {
        let t = Trapezoid::new(1.0, 0.5, 1.0);
        assert!((t.duration() - 2.5).abs() < 1e-12);
        assert_eq!(
            [
                t.accel_at(0.2),
                t.accel_at(1.0),
                t.accel_at(2.2),
                t.accel_at(3.0)
            ],
            [1.0, 0.0, -1.0, 0.0]
        );
        assert_eq!(t.at(0.0), (0.0, 0.0));
        let (s, v) = t.at(0.5);
        assert!((s - 0.125).abs() < 1e-12 && (v - 0.5).abs() < 1e-12);
        let (s, v) = t.at(1.25);
        assert!((s - 0.5).abs() < 1e-12 && (v - 0.5).abs() < 1e-12);
        let (s, v) = t.at(2.5);
        assert!((s - 1.0).abs() < 1e-12 && v.abs() < 1e-12);
        assert_eq!(t.at(9.0), (1.0, 0.0));
        let mut last = 0.0;
        for i in 0..=2500 {
            let (s, v) = t.at(i as f64 * DT);
            assert!(s >= last - 1e-15 && v <= 0.5 + 1e-12);
            last = s;
        }
    }

    #[test]
    fn short_moves_never_reach_cruise() {
        let t = Trapezoid::new(0.1, 2.0, 1.0);
        let peak = 0.1f64.sqrt();
        assert!((t.duration() - 2.0 * peak).abs() < 1e-12);
        assert!((t.at(peak).1 - peak).abs() < 1e-12);
        assert!((t.at(t.duration()).0 - 0.1).abs() < 1e-12);
        let zero = Trapezoid::new(0.0, 1.0, 1.0);
        assert_eq!(zero.duration(), 0.0);
        assert_eq!(zero.at(0.3), (0.0, 0.0));
    }

    #[test]
    fn moves_are_relative_to_the_heading_at_the_start() {
        let p = params();
        let m = PositionMove {
            x: 1.0,
            y: 0.0,
            z: 0.2,
            speed: 0.5,
            heading_deg: 90.0,
            rotation_speed_deg: 45.0,
        };
        let start = Vec3::new(0.5, 0.0, 0.75);
        let plan = MovePlan::new(&m, &p, start, FRAC_PI_2, 100);
        // facing left (+y), forward 1 m means +1 in world y
        assert!((plan.target() - Vec3::new(0.5, 1.0, 0.95)).norm() < 1e-12);
        assert!((plan.target_heading() - std::f64::consts::PI).abs() < 1e-12);
        let r = plan.reference(100, DT);
        assert_eq!(r.position, start);
        assert!(!r.finished);
        // the heading turns at 45 deg/s
        let r = plan.reference(1100, DT);
        assert!((r.heading - (FRAC_PI_2 + 45f64.to_radians())).abs() < 1e-9);
        assert!((r.heading_rate - 45f64.to_radians()).abs() < 1e-12);
        // the line takes longer than the turn here (1.02 m at 0.5 m/s)
        let r = plan.reference(100 + 4000, DT);
        assert!(r.finished && (r.position - plan.target()).norm() < 1e-12);
        assert_eq!(r.velocity, Vec3::ZERO);
        assert_eq!(r.heading_rate, 0.0);
    }

    #[test]
    fn requests_are_clamped_to_the_published_limits() {
        let p = params();
        let m = PositionMove {
            x: 25.0,
            y: 0.0,
            z: 0.0,
            speed: 3.0,
            heading_deg: -10.0,
            rotation_speed_deg: 1.0,
        };
        let plan = MovePlan::new(&m, &p, Vec3::ZERO, 0.0, 0);
        assert!((plan.target().x - p.move_max_distance).abs() < 1e-12);
        // slowest rotation is 10 deg/s, turning right (negative)
        let r = plan.reference(500, DT);
        assert!((r.heading_rate + p.move_rotation_range[0]).abs() < 1e-12);
        // top speed clamped to 2 m/s
        let r = plan.reference(5000, DT);
        assert!((r.velocity.norm() - p.move_speed_range[1]).abs() < 1e-9);
    }
}
