//! the drone as the pieces feel it: an oriented box (its outline, feet to
//! prop guards) moving with the body, and a penalty spring-damper with
//! friction for whatever it presses on. what one side gets, the other gets
//! back reversed, so the pieces push the drone too.

use super::DroneInfluence;
use super::params::ContactParams;
use crate::math::{Quat, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hull {
    pub centre: Vec3,
    pub attitude: Quat,
    /// body frame box corners relative to the centre of mass
    pub min: Vec3,
    pub max: Vec3,
    pub velocity: Vec3,
    /// world frame
    pub angular_velocity: Vec3,
    /// bounding sphere about the centre of mass
    pub radius: f64,
}

/// one touch: where, the push on the drone and the push on the piece
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touch {
    pub point: Vec3,
    /// force on the drone; the piece gets the opposite
    pub force: Vec3,
}

impl Hull {
    pub fn new(d: &DroneInfluence) -> Hull {
        let far = Vec3::new(
            d.hull_min.x.abs().max(d.hull_max.x.abs()),
            d.hull_min.y.abs().max(d.hull_max.y.abs()),
            d.hull_min.z.abs().max(d.hull_max.z.abs()),
        );
        Hull {
            centre: d.position,
            attitude: d.attitude,
            min: d.hull_min,
            max: d.hull_max,
            velocity: d.velocity,
            angular_velocity: d.angular_velocity,
            radius: far.norm(),
        }
    }

    /// velocity of a point fixed to the drone
    pub fn point_velocity(&self, p: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(p - self.centre)
    }

    pub fn near(&self, p: Vec3, reach: f64) -> bool {
        let d = p - self.centre;
        let r = self.radius + reach;
        d.dot(d) < r * r
    }

    /// the 8 corners and the middle of the bottom face, world
    pub fn points(&self) -> [Vec3; 9] {
        let (a, b) = (self.min, self.max);
        let local = [
            Vec3::new(a.x, a.y, a.z),
            Vec3::new(b.x, a.y, a.z),
            Vec3::new(b.x, b.y, a.z),
            Vec3::new(a.x, b.y, a.z),
            Vec3::new(a.x, a.y, b.z),
            Vec3::new(b.x, a.y, b.z),
            Vec3::new(b.x, b.y, b.z),
            Vec3::new(a.x, b.y, b.z),
            Vec3::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y), a.z),
        ];
        local.map(|l| self.centre + self.attitude.rotate(l))
    }

    /// a sphere against the box: depth, unit normal out of the box toward
    /// the sphere, and the box's surface point
    pub fn sphere(&self, c: Vec3, r: f64) -> Option<(f64, Vec3, Vec3)> {
        let l = self.attitude.rotate_inv(c - self.centre);
        let q = Vec3::new(
            l.x.clamp(self.min.x, self.max.x),
            l.y.clamp(self.min.y, self.max.y),
            l.z.clamp(self.min.z, self.max.z),
        );
        let d = l - q;
        let dist = d.norm();
        if dist > 1e-12 {
            if dist >= r {
                return None;
            }
            let n = self.attitude.rotate(d / dist);
            return Some((r - dist, n, self.centre + self.attitude.rotate(q)));
        }
        // centre inside the box: out through the nearest face
        let (depth, n) = self.inside(l)?;
        Some((depth + r, self.attitude.rotate(n), c))
    }

    /// a point inside the box: depth to the nearest face and that face's
    /// outward normal (body frame)
    pub fn inside(&self, l: Vec3) -> Option<(f64, Vec3)> {
        let faces = [
            (l.x - self.min.x, -Vec3::X),
            (self.max.x - l.x, Vec3::X),
            (l.y - self.min.y, -Vec3::Y),
            (self.max.y - l.y, Vec3::Y),
            (l.z - self.min.z, -Vec3::Z),
            (self.max.z - l.z, Vec3::Z),
        ];
        if faces.iter().any(|f| f.0 < 0.0) {
            return None;
        }
        faces.into_iter().min_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// a world point inside the box: depth and outward normal, world
    pub fn point_inside(&self, p: Vec3) -> Option<(f64, Vec3)> {
        let l = self.attitude.rotate_inv(p - self.centre);
        self.inside(l).map(|(d, n)| (d, self.attitude.rotate(n)))
    }
}

/// penalty force on the drone at a touch: `normal` points from the piece
/// into the drone, `relative` is the drone point's velocity minus the
/// piece point's
pub fn penalty(c: &ContactParams, depth: f64, normal: Vec3, relative: Vec3) -> Vec3 {
    let closing = relative.dot(normal);
    let push = (c.stiffness * depth - c.damping * closing).max(0.0);
    if push == 0.0 {
        return Vec3::ZERO;
    }
    let slide = relative - normal * closing;
    let speed = slide.norm();
    let friction = if speed > 1e-9 {
        // regularised below 1 cm/s so a resting touch doesn't chatter
        slide * (-c.friction * push / speed.max(0.01))
    } else {
        Vec3::ZERO
    };
    normal * push + friction
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pieces::params::PieceParams;

    fn hull() -> Hull {
        Hull {
            centre: Vec3::new(0.0, 0.0, 1.0),
            attitude: Quat::IDENTITY,
            min: Vec3::new(-0.07, -0.07, -0.015),
            max: Vec3::new(0.07, 0.07, 0.02),
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            radius: 0.1,
        }
    }

    #[test]
    fn a_sphere_below_the_box_is_pushed_down() {
        let h = hull();
        let (depth, n, _) = h
            .sphere(Vec3::new(0.01, 0.0, 1.0 - 0.015 - 0.02), 0.021)
            .unwrap();
        assert!((depth - 0.001).abs() < 1e-12);
        assert!((n - Vec3::new(0.0, 0.0, -1.0)).norm() < 1e-12);
        assert!(h.sphere(Vec3::new(0.0, 0.0, 0.9), 0.02).is_none());
        // centre inside: out through the nearest face
        let (d, n, _) = h.sphere(Vec3::new(0.065, 0.0, 1.0), 0.02).unwrap();
        assert!((d - 0.025).abs() < 1e-12 && n.x > 0.99);
    }

    #[test]
    fn penalty_pushes_damps_and_rubs() {
        let c = PieceParams::bundled().contact;
        let f = penalty(&c, 0.002, Vec3::Z, Vec3::ZERO);
        assert!((f.z - c.stiffness * 0.002).abs() < 1e-12);
        // closing faster pushes harder, separating fast lets go
        let closing = penalty(&c, 0.002, Vec3::Z, Vec3::new(0.0, 0.0, -0.1));
        assert!(closing.z > f.z);
        assert_eq!(
            penalty(&c, 0.0001, Vec3::Z, Vec3::new(0.0, 0.0, 5.0)),
            Vec3::ZERO
        );
        // sliding: friction opposes, at most mu times the push
        let s = penalty(&c, 0.002, Vec3::Z, Vec3::new(1.0, 0.0, 0.0));
        assert!(s.x < 0.0 && (s.x.abs() - c.friction * s.z).abs() < 1e-12);
    }
}
