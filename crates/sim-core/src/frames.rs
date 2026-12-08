//! frames, units and sign conventions, all in one place.
//!
//! units: SI everywhere inside sim-core (m, s, kg, rad, N, V, A). converting to
//! cm, degrees or the drone's telemetry integers happens at the edges (the
//! device emulator), never in here.
//!
//! world frame: right handed, X forward (the takeoff heading), Y left, Z up,
//! origin on the floor. heading (yaw) is positive to the left (counter
//! clockwise seen from above). this matches codrone_edu.
//!
//! body frame: x forward (nose), y left, z up (FLU), origin at the centre of
//! mass. `attitude` rotates body vectors into the world frame.
//!
//! euler angles: z-y-x (yaw, then pitch, then roll), right handed about the body
//! axes. in FLU that lines up with the drone's own telemetry signs directly:
//! - positive roll tilts right (right side down), so thrust pushes right (-y)
//! - positive pitch tilts forward (nose down), so thrust pushes forward (+x)
//! - positive yaw turns left (nose swings toward +y)
//!
//! telemetry conventions the emulator needs (SPEC "Sensors"):
//! - accelerometer: the specific force in the body frame (what an ideal
//!   accelerometer reads, gravity included), in m/s2 x 10, so about +98 on z at
//!   rest. `Snapshot::specific_force` is the m/s2 value
//! - angles in degrees, -180..180, with the signs above
//! - gyro: body rates, deg/s, up to +-2000, positive about x/y/z by the right
//!   hand rule in FLU (same signs as the angles). not checked on hardware yet
//! - position: cm, x forward and y left in a frame zeroed and aligned at
//!   takeoff (hardware-notes.md); sim-core reports world metres and the
//!   emulator subtracts the takeoff pose
//! - height: the bottom range height, the drone's feet above the floor
//!
//! stick inputs (-100..100): positive pitch flies forward, positive roll flies
//! right. positive yaw turning left and positive throttle climbing are ASSUMED
//! and have never been checked on hardware (hardware-notes.md); their signs
//! live in the profile (firmware.yaw_stick_sign, firmware.throttle_stick_sign).
//!
//! motor order: 0 front right, 1 rear right, 2 rear left, 3 front left, the
//! order of the protocol's Motor packet.
//!
//! bevy (M3) is y up, -z forward. `world_to_y_up` is the one conversion.

use crate::math::{Quat, Vec3};

/// telemetry reports acceleration in m/s2 times this
pub const ACCEL_TELEMETRY_SCALE: f64 = 10.0;

/// (roll, pitch, yaw) in rad with the drone's signs (see above)
pub fn euler(attitude: Quat) -> (f64, f64, f64) {
    attitude.to_euler()
}

/// heading (yaw), rad, positive left, -pi..pi
pub fn heading(attitude: Quat) -> f64 {
    attitude.to_euler().2
}

/// a vector from the heading frame (x along the nose, level) to the world
pub fn heading_to_world(v: Vec3, heading: f64) -> Vec3 {
    let (s, c) = heading.sin_cos();
    Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
}

/// a world vector into the heading frame
pub fn world_to_heading(v: Vec3, heading: f64) -> Vec3 {
    heading_to_world(v, -heading)
}

/// world (x forward, y left, z up) to a y-up, -z-forward frame like bevy's
pub fn world_to_y_up(v: Vec3) -> [f64; 3] {
    // forward -> -z, left -> -x, up -> +y
    [-v.y, v.z, -v.x]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).norm() < 1e-12
    }

    #[test]
    fn positive_pitch_tilts_forward() {
        let q = Quat::from_euler(0.0, 0.2, 0.0);
        let (_, pitch, _) = euler(q);
        assert!((pitch - 0.2).abs() < 1e-12);
        let thrust = q.rotate(Vec3::Z);
        assert!(thrust.x > 0.0, "thrust leans forward");
        assert!(q.rotate(Vec3::X).z < 0.0, "nose goes down");
    }

    #[test]
    fn positive_roll_tilts_right() {
        let q = Quat::from_euler(0.2, 0.0, 0.0);
        let (roll, _, _) = euler(q);
        assert!((roll - 0.2).abs() < 1e-12);
        assert!(q.rotate(Vec3::Z).y < 0.0, "thrust leans right (-y)");
        assert!(q.rotate(Vec3::Y).z > 0.0, "left side goes up");
    }

    #[test]
    fn positive_yaw_turns_left() {
        let q = Quat::from_euler(0.0, 0.0, 0.3);
        assert!((heading(q) - 0.3).abs() < 1e-12);
        assert!(q.rotate(Vec3::X).y > 0.0, "nose swings left");
    }

    #[test]
    fn heading_frame_round_trip() {
        let v = Vec3::new(1.0, 0.0, 0.5);
        let w = heading_to_world(v, FRAC_PI_2);
        assert!(close(w, Vec3::new(0.0, 1.0, 0.5)));
        assert!(close(world_to_heading(w, FRAC_PI_2), v));
    }

    #[test]
    fn y_up_conversion() {
        assert_eq!(world_to_y_up(Vec3::X), [-0.0, 0.0, -1.0]);
        assert_eq!(world_to_y_up(Vec3::Y), [-1.0, 0.0, -0.0]);
        assert_eq!(world_to_y_up(Vec3::Z), [-0.0, 1.0, -0.0]);
    }
}
