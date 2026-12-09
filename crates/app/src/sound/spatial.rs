//! where a sound sits relative to the listener: 1/distance attenuation
//! beyond a reference distance (free field point source) and equal power
//! panning from the angle to the listener's right ear.

use bevy::math::Vec3;
use std::f32::consts::FRAC_PI_4;

/// left/right gains for a source at `source`, heard by a listener at
/// `listener` whose right hand points along `right` (unit vector)
pub fn gains(
    listener: Vec3,
    right: Vec3,
    source: Vec3,
    reference_distance: f32,
    pan_width: f32,
) -> [f32; 2] {
    let d = source - listener;
    let dist = d.length();
    let attenuation = reference_distance / dist.max(reference_distance);
    let side = if dist > 1e-6 {
        (d.dot(right) / dist).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    // -1 = all left, +1 = all right. equal power: L^2 + R^2 = 2 (1 per ear
    // in the middle)
    let theta = (side * pan_width + 1.0) * FRAC_PI_4;
    let s = std::f32::consts::SQRT_2;
    [attenuation * theta.cos() * s, attenuation * theta.sin() * s]
}

#[cfg(test)]
mod tests {
    use super::*;

    const RIGHT: Vec3 = Vec3::X;

    #[test]
    fn straight_ahead_is_centred_and_full_level_at_the_reference_distance() {
        let g = gains(Vec3::ZERO, RIGHT, Vec3::new(0.0, 0.0, -1.0), 1.0, 0.8);
        assert!(
            (g[0] - 1.0).abs() < 1e-5 && (g[1] - 1.0).abs() < 1e-5,
            "{g:?}"
        );
    }

    #[test]
    fn level_falls_as_one_over_distance_and_never_rises_closer() {
        let at = |d: f32| gains(Vec3::ZERO, RIGHT, Vec3::new(0.0, 0.0, -d), 1.0, 0.8)[0];
        assert!((at(2.0) - 0.5).abs() < 1e-5);
        assert!((at(8.0) - 0.125).abs() < 1e-5);
        assert!((at(0.2) - 1.0).abs() < 1e-5);
        assert!(
            (at(0.0) - 1.0).abs() < 1e-5,
            "on top of the listener: centred"
        );
    }

    #[test]
    fn a_source_on_the_right_is_louder_on_the_right_with_constant_power() {
        let g = gains(Vec3::ZERO, RIGHT, Vec3::new(3.0, 0.0, 0.0), 1.0, 0.8);
        assert!(g[1] > 3.0 * g[0], "{g:?}");
        let power = g[0] * g[0] + g[1] * g[1];
        assert!((power - 2.0 / 9.0).abs() < 1e-4, "{power}");
        let l = gains(Vec3::ZERO, RIGHT, Vec3::new(-3.0, 0.0, 0.0), 1.0, 0.8);
        assert!(
            (l[0] - g[1]).abs() < 1e-6 && (l[1] - g[0]).abs() < 1e-6,
            "mirror"
        );
    }

    #[test]
    fn the_listener_turning_moves_the_sound() {
        // listener faces +x now, so its right is +z; a source at +x is ahead
        let g = gains(Vec3::ZERO, Vec3::Z, Vec3::new(3.0, 0.0, 0.0), 1.0, 0.8);
        assert!((g[0] - g[1]).abs() < 1e-5);
    }
}
