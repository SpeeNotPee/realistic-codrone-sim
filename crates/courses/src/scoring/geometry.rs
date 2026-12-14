//! geometry of the scoring triggers in the world frame: gate planes and
//! their apertures, boxes turned about z, landing areas. plain f64 math,
//! nothing allocates (the engine runs this every 1 ms tick)

use super::rules::Region;
use crate::triggers::{Aperture, Area};
use sim_core::Vec3;

/// a gate plane with its own axes: `normal` = pass direction, `up` the
/// aperture's up, `left` = up x normal
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GatePlane {
    pub center: Vec3,
    pub normal: Vec3,
    pub up: Vec3,
    pub left: Vec3,
    pub aperture: Aperture,
}

fn unit(v: Vec3, fallback: Vec3) -> Vec3 {
    let n = v.norm();
    if n > 1e-12 && n.is_finite() {
        v / n
    } else {
        fallback
    }
}

impl GatePlane {
    pub fn new(center: Vec3, normal: Vec3, up: Vec3, aperture: Aperture) -> GatePlane {
        let normal = unit(normal, Vec3::X);
        // up made square to the normal
        let up = unit(up - normal * up.dot(normal), Vec3::Z);
        let left = up.cross(normal);
        GatePlane {
            center,
            normal,
            up,
            left,
            aperture,
        }
    }

    /// signed distance of a point along the normal
    pub fn side(&self, p: Vec3) -> f64 {
        (p - self.center).dot(self.normal)
    }

    /// where a point in the plane lies: (left, up) from the centre
    pub fn local(&self, p: Vec3) -> (f64, f64) {
        let r = p - self.center;
        (r.dot(self.left), r.dot(self.up))
    }
}

/// which part of a gate's plane a point (left, up) is in, None = neither
/// the aperture nor over it
pub fn classify(a: &Aperture, left: f64, up: f64) -> Option<Region> {
    match *a {
        Aperture::Circle { radius } => {
            if left * left + up * up <= radius * radius {
                Some(Region::Aperture)
            } else if left.abs() <= radius && up > radius {
                Some(Region::Over)
            } else {
                None
            }
        }
        Aperture::Rect {
            half_width,
            half_height,
        } => {
            if left.abs() <= half_width && up.abs() <= half_height {
                Some(Region::Aperture)
            } else if left.abs() <= half_width && up > half_height {
                Some(Region::Over)
            } else {
                None
            }
        }
        Aperture::Arch { half_width, height } => {
            if half_width <= 0.0 || height <= 0.0 {
                return None;
            }
            let (x, y) = (left / half_width, up / height);
            if up >= 0.0 && x * x + y * y <= 1.0 {
                Some(Region::Aperture)
            } else if left.abs() <= half_width && up > height {
                Some(Region::Over)
            } else {
                None
            }
        }
        Aperture::Sector {
            inner,
            outer,
            from,
            to,
        } => {
            let r = (left * left + up * up).sqrt();
            // clock angle from 12 toward 3 o'clock, seen along the normal
            let angle = (-left).atan2(up);
            (r >= inner && r <= outer && angle >= from && angle <= to).then_some(Region::Aperture)
        }
    }
}

/// a box turned `yaw` about z around its centre
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnedBox {
    pub center: Vec3,
    pub half: Vec3,
    cos: f64,
    sin: f64,
}

impl TurnedBox {
    pub fn new(center: Vec3, half: Vec3, yaw: f64) -> TurnedBox {
        TurnedBox {
            center,
            half,
            cos: yaw.cos(),
            sin: yaw.sin(),
        }
    }

    /// a point in the box's own frame
    pub fn local(&self, p: Vec3) -> Vec3 {
        let d = p - self.center;
        Vec3::new(
            d.x * self.cos + d.y * self.sin,
            -d.x * self.sin + d.y * self.cos,
            d.z,
        )
    }

    pub fn contains(&self, p: Vec3) -> bool {
        let l = self.local(p);
        l.x.abs() <= self.half.x && l.y.abs() <= self.half.y && l.z.abs() <= self.half.z
    }

    /// the face a point outside the box is beyond the most (relative to the
    /// half size): 0 +x, 1 -x, 2 +y, 3 -y, 4 +z, 5 -z
    pub fn face_of(&self, p: Vec3) -> u8 {
        let l = self.local(p);
        let rx = l.x.abs() / self.half.x.max(1e-9);
        let ry = l.y.abs() / self.half.y.max(1e-9);
        let rz = l.z.abs() / self.half.z.max(1e-9);
        if rx >= ry && rx >= rz {
            if l.x >= 0.0 { 0 } else { 1 }
        } else if ry >= rz {
            if l.y >= 0.0 { 2 } else { 3 }
        } else if l.z >= 0.0 {
            4
        } else {
            5
        }
    }
}

/// a side face (not top or bottom)
pub fn is_side(face: u8) -> bool {
    face < 4
}

/// the area's centre (on the floor plane; z unused)
pub fn area_center(a: &Area) -> Vec3 {
    match *a {
        Area::Disc { center, .. } | Area::Rect { center, .. } => center,
    }
}

/// a point is over the area (horizontally)
pub fn area_contains(a: &Area, p: Vec3) -> bool {
    match *a {
        Area::Disc { center, radius } => {
            let (dx, dy) = (p.x - center.x, p.y - center.y);
            dx * dx + dy * dy <= radius * radius
        }
        Area::Rect { center, half, yaw } => {
            let (dx, dy) = (p.x - center.x, p.y - center.y);
            let (c, s) = (yaw.cos(), yaw.sin());
            let (lx, ly) = (dx * c + dy * s, -dx * s + dy * c);
            lx.abs() <= half[0] && ly.abs() <= half[1]
        }
    }
}

/// horizontal distance between two points
pub fn horizontal_distance(a: Vec3, b: Vec3) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arch_aperture_and_over() {
        let a = Aperture::Arch {
            half_width: 0.76,
            height: 1.6,
        };
        assert_eq!(classify(&a, 0.0, 1.0), Some(Region::Aperture));
        assert_eq!(classify(&a, 0.7, 1.5), None, "outside the ellipse");
        assert_eq!(classify(&a, 0.2, 1.8), Some(Region::Over));
        assert_eq!(classify(&a, 1.0, 1.8), None, "beside, not over");
    }

    #[test]
    fn sector_is_between_ten_and_two_o_clock() {
        let s = Aperture::Sector {
            inner: 0.38,
            outer: 0.99,
            from: -60f64.to_radians(),
            to: 60f64.to_radians(),
        };
        assert_eq!(classify(&s, 0.0, 0.6), Some(Region::Aperture), "12 o'clock");
        assert_eq!(classify(&s, 0.5, 0.0), None, "9 or 3 o'clock");
        assert_eq!(classify(&s, 0.0, 0.2), None, "inside the ring");
    }

    #[test]
    fn box_faces() {
        let b = TurnedBox::new(Vec3::new(1.0, 0.0, 0.25), Vec3::new(0.2, 0.2, 0.25), 0.0);
        assert!(b.contains(Vec3::new(1.0, 0.1, 0.3)));
        assert_eq!(b.face_of(Vec3::new(0.5, 0.0, 0.3)), 1);
        assert_eq!(b.face_of(Vec3::new(1.0, 0.5, 0.3)), 2);
        let turned = TurnedBox::new(
            Vec3::ZERO,
            Vec3::new(0.2, 0.1, 1.0),
            std::f64::consts::FRAC_PI_2,
        );
        assert!(turned.contains(Vec3::new(0.05, 0.15, 0.0)));
    }
}
