//! aerodynamic forces on the airframe: quadratic body drag, rotor drag (linear
//! in airspeed, scales with thrust, the dominant drag on small quads) and
//! ground effect (cheeseman-bennett) near the floor.
//!
//! NOT in M1, with hooks left for them:
//! - ceiling effect: `ceiling_effect_factor` always returns 1 until the world
//!   has overhead surfaces to measure the gap to (parry3d, later milestone).
//! - downwash from another drone and drafts: they would enter as a non-zero air
//!   velocity. every force here takes the airspeed (drone velocity minus the
//!   local air velocity), and M1 passes still air.

use crate::math::Vec3;
use crate::profile::Aero;

/// thrust multiplier from ground effect for one rotor whose disc sits
/// `height` m above the floor. 1 / (1 - gain (R / 4z)^2), with z/R floored
pub fn ground_effect_factor(a: &Aero, prop_radius: f64, height: f64) -> f64 {
    let z = height.max(a.ground_effect_min_ratio * prop_radius);
    let k = prop_radius / (4.0 * z);
    1.0 / (1.0 - a.ground_effect_gain * k * k)
}

/// thrust multiplier from a surface above the drone. not modelled in M1:
/// always 1 (the hook is wired into the thrust so adding it later is local)
pub fn ceiling_effect_factor(gap_above: Option<f64>) -> f64 {
    let _ = gap_above;
    1.0
}

/// quadratic drag on the body, body frame, N. `airspeed` is body frame
pub fn body_drag(a: &Aero, density: f64, airspeed: Vec3) -> Vec3 {
    let v = airspeed;
    let speed_abs = Vec3::new(v.x.abs(), v.y.abs(), v.z.abs());
    -(a.body_drag_area.mul_elem(speed_abs).mul_elem(v) * (0.5 * density))
}

/// rotor drag (h-force / blade flapping), body frame, N. opposes the in-plane
/// airspeed, proportional to it and to the total thrust
pub fn rotor_drag(a: &Aero, total_thrust: f64, airspeed: Vec3) -> Vec3 {
    -(airspeed.horizontal() * (a.rotor_drag_coeff * total_thrust))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Profile;

    fn aero() -> Aero {
        Profile::cde_default().aero
    }

    fn radius() -> f64 {
        Profile::cde_default().motors.prop_diameter / 2.0
    }

    #[test]
    fn ground_effect_helps_only_near_the_floor() {
        let (a, r) = (aero(), radius());
        let rotor = Profile::cde_default().motors.rotor_height;
        let low = ground_effect_factor(&a, r, rotor + 0.05);
        let high = ground_effect_factor(&a, r, rotor + 0.75);
        assert!(low > high, "low {low} high {high}");
        assert!(low > 1.003);
        assert!((high - 1.0).abs() < 1e-3);
        // cheeseman-bennett by hand at z = 2R
        let z = 2.0 * r;
        let expect = 1.0 / (1.0 - a.ground_effect_gain * (1.0f64 / 8.0).powi(2));
        assert!((ground_effect_factor(&a, r, z) - expect).abs() < 1e-12);
    }

    #[test]
    fn ground_effect_stays_finite_on_the_floor() {
        let (a, r) = (aero(), radius());
        let floor = ground_effect_factor(&a, r, 0.0);
        let at_min = ground_effect_factor(&a, r, a.ground_effect_min_ratio * r);
        assert!(floor.is_finite() && floor > 1.0);
        assert_eq!(floor, at_min);
    }

    #[test]
    fn no_ceiling_effect_yet() {
        assert_eq!(ceiling_effect_factor(None), 1.0);
        assert_eq!(ceiling_effect_factor(Some(0.05)), 1.0);
    }

    #[test]
    fn body_drag_is_quadratic_and_opposes_motion() {
        let a = aero();
        let d1 = body_drag(&a, 1.2, Vec3::new(1.0, 0.0, -2.0));
        let d2 = body_drag(&a, 1.2, Vec3::new(2.0, 0.0, -4.0));
        assert!(d1.x < 0.0 && d1.z > 0.0 && d1.y == 0.0);
        assert!((d2.x / d1.x - 4.0).abs() < 1e-12);
        let expect_z = 0.5 * 1.2 * a.body_drag_area.z * 4.0;
        assert!((d1.z - expect_z).abs() < 1e-15);
        let thin = body_drag(&a, 0.6, Vec3::new(1.0, 0.0, -2.0));
        assert!((thin.x / d1.x - 0.5).abs() < 1e-12);
    }

    #[test]
    fn rotor_drag_is_linear_and_in_plane() {
        let a = aero();
        let d = rotor_drag(&a, 0.5, Vec3::new(1.0, -0.5, 3.0));
        assert_eq!(d.z, 0.0);
        assert!((d.x + a.rotor_drag_coeff * 0.5).abs() < 1e-15);
        assert!((d.y - a.rotor_drag_coeff * 0.25).abs() < 1e-15);
        let twice = rotor_drag(&a, 1.0, Vec3::new(2.0, -1.0, 0.0));
        assert!((twice.x / d.x - 4.0).abs() < 1e-12);
        assert_eq!(rotor_drag(&a, 0.0, Vec3::new(2.0, 0.0, 0.0)), Vec3::ZERO);
    }
}
