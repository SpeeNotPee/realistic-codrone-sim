//! the only place that converts between sim-core's frame (x forward, y left,
//! z up, like codrone_edu) and bevy's (y up, right handed). sim x -> bevy -z,
//! sim y -> bevy -x, sim z -> bevy y. owner: core (B1)

use bevy::prelude::*;

/// a sim-core position (m, f64) as a bevy translation (f32)
pub fn position(v: sim_core::Vec3) -> Vec3 {
    Vec3::new(-v.y as f32, v.z as f32, -v.x as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_axes_map_to_bevy_axes() {
        let f = position(sim_core::Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        });
        assert_eq!(f, Vec3::new(0.0, 0.0, -1.0), "forward is bevy -z");
        let l = position(sim_core::Vec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        });
        assert_eq!(l, Vec3::new(-1.0, 0.0, 0.0), "left is bevy -x");
        let u = position(sim_core::Vec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        });
        assert_eq!(u, Vec3::new(0.0, 1.0, 0.0), "up is bevy +y");
    }
}
