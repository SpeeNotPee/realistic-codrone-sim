//! the only place that converts between sim-core's frame (x forward, y left,
//! z up, like codrone_edu) and bevy's (y up, right handed). sim x -> bevy -z,
//! sim y -> bevy -x, sim z -> bevy y. owner: core (B1)
//!
//! the map is a proper rotation M (det +1), so an attitude R (body -> world in
//! the sim) becomes M R M^-1 in bevy, which for a quaternion just maps its
//! vector part through M. models are built in bevy's local frame with the same
//! M applied to body axes: nose along local -z, left along local -x, up +y.

use bevy::prelude::*;

/// a sim-core position (m, f64) as a bevy translation (f32)
pub fn position(v: sim_core::Vec3) -> Vec3 {
    Vec3::new(-v.y as f32, v.z as f32, -v.x as f32)
}

/// the inverse of `position`
#[cfg(test)]
pub fn to_sim(v: Vec3) -> sim_core::Vec3 {
    sim_core::Vec3::new(-f64::from(v.z), -f64::from(v.x), f64::from(v.y))
}

/// a sim-core attitude (body -> world) as a bevy rotation of a model built
/// with the body axes mapped by `position`
pub fn rotation(q: sim_core::Quat) -> Quat {
    let q = q.normalized();
    Quat::from_xyzw(-q.y as f32, q.z as f32, -q.x as f32, q.w as f32).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Quat as SQuat;
    use sim_core::Vec3 as SVec3;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-5
    }

    #[test]
    fn sim_axes_map_to_bevy_axes() {
        let f = position(SVec3::new(1.0, 0.0, 0.0));
        assert_eq!(f, Vec3::new(0.0, 0.0, -1.0), "forward is bevy -z");
        let l = position(SVec3::new(0.0, 1.0, 0.0));
        assert_eq!(l, Vec3::new(-1.0, 0.0, 0.0), "left is bevy -x");
        let u = position(SVec3::new(0.0, 0.0, 1.0));
        assert_eq!(u, Vec3::new(0.0, 1.0, 0.0), "up is bevy +y");
    }

    #[test]
    fn to_sim_undoes_position() {
        let v = SVec3::new(1.5, -2.0, 0.25);
        let back = to_sim(position(v));
        assert!((back.x - v.x).abs() < 1e-6 && (back.y - v.y).abs() < 1e-6);
        assert!((back.z - v.z).abs() < 1e-6);
    }

    #[test]
    fn identity_attitude_is_identity() {
        let r = rotation(SQuat::IDENTITY);
        assert!(r.angle_between(Quat::IDENTITY) < 1e-6);
    }

    #[test]
    fn yaw_left_turns_the_nose_to_the_left() {
        // +90 deg yaw (positive left) points the nose along sim +y = bevy -x
        let q = SQuat::from_euler(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        let nose = rotation(q) * Vec3::NEG_Z;
        assert!(close(nose, Vec3::NEG_X), "{nose}");
    }

    #[test]
    fn positive_pitch_puts_the_nose_down_and_roll_the_right_side_down() {
        let pitch = SQuat::from_euler(0.0, 0.3, 0.0);
        let nose = rotation(pitch) * Vec3::NEG_Z;
        assert!(nose.y < -0.25, "nose down: {nose}");
        let roll = SQuat::from_euler(0.3, 0.0, 0.0);
        // the body's right side is sim -y = bevy +x
        let right = rotation(roll) * Vec3::X;
        assert!(right.y < -0.25, "right side down: {right}");
    }

    #[test]
    fn rotating_then_mapping_equals_mapping_then_rotating() {
        let q = SQuat::from_euler(0.4, -0.7, 2.1);
        for v in [
            SVec3::new(1.0, 0.0, 0.0),
            SVec3::new(0.0, 1.0, 0.0),
            SVec3::new(0.3, -0.2, 0.9),
        ] {
            let a = position(q.rotate(v));
            let b = rotation(q) * position(v);
            assert!(close(a, b), "{a} vs {b}");
        }
    }
}
