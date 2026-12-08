//! the minimal world the range sensors look at in M2: flat walls, each an
//! endless plane. the floor is handled by `contact`. M4/M5 replace this with
//! parry3d shapes (gates, cubes, net, the other drone).

use crate::math::Vec3;

/// an endless flat wall through `point`, facing along `normal` (unit length)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wall {
    pub point: Vec3,
    pub normal: Vec3,
}

impl Wall {
    /// a wall through `point` facing `normal` (normalised here)
    pub fn new(point: Vec3, normal: Vec3) -> Wall {
        let n = normal.norm();
        let normal = if n > 0.0 { normal / n } else { Vec3::X };
        Wall { point, normal }
    }

    /// distance along a ray to this wall, None if parallel or behind
    pub fn ray(&self, origin: Vec3, direction: Vec3) -> Option<f64> {
        let facing = direction.dot(self.normal);
        if facing.abs() < PARALLEL {
            return None;
        }
        let t = (self.point - origin).dot(self.normal) / facing;
        (t >= 0.0).then_some(t)
    }
}

/// a ray this close to parallel never hits (avoids huge distances)
const PARALLEL: f64 = 1e-9;

/// everything solid besides the floor
#[derive(Clone, Debug, Default, PartialEq)]
pub struct World {
    walls: Vec<Wall>,
}

impl World {
    pub fn add_wall(&mut self, wall: Wall) {
        self.walls.push(wall);
    }

    pub fn clear_walls(&mut self) {
        self.walls.clear();
    }

    pub fn walls(&self) -> &[Wall] {
        &self.walls
    }

    /// distance to the nearest wall along a ray (direction need not be unit
    /// length; the distance is in units of its length), None if nothing is hit
    pub fn ray(&self, origin: Vec3, direction: Vec3) -> Option<f64> {
        let n = direction.norm();
        if n == 0.0 {
            return None;
        }
        let d = direction / n;
        self.walls
            .iter()
            .filter_map(|w| w.ray(origin, d))
            .min_by(f64::total_cmp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_hits_the_nearest_wall_in_front() {
        let mut w = World::default();
        assert_eq!(w.ray(Vec3::ZERO, Vec3::X), None);
        w.add_wall(Wall::new(
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
        ));
        w.add_wall(Wall::new(
            Vec3::new(1.0, 5.0, 0.0),
            Vec3::new(-3.0, 0.0, 0.0),
        ));
        assert_eq!(w.ray(Vec3::ZERO, Vec3::X), Some(1.0));
        assert_eq!(w.ray(Vec3::ZERO, Vec3::X * 4.0), Some(1.0));
        // behind and parallel walls are never seen
        assert_eq!(w.ray(Vec3::ZERO, -Vec3::X), None);
        assert_eq!(w.ray(Vec3::ZERO, Vec3::Y), None);
        w.clear_walls();
        assert!(w.walls().is_empty());
    }

    #[test]
    fn a_slanted_ray_goes_further() {
        let mut w = World::default();
        w.add_wall(Wall::new(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let d = w.ray(Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0)).unwrap();
        assert!((d - 2f64.sqrt()).abs() < 1e-12);
    }
}
