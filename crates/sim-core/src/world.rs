//! the solid things the range sensors look at, besides the floor (which is
//! `contact`'s, and which the sensors add themselves as the plane z = 0):
//!
//! - `Wall`: an endless flat wall (M2, what the control port's add_wall makes)
//! - `WorldBox`: a solid box turned about z (gym walls with an end, tables,
//!   gate posts and cubes later)
//! - `NetPanel`: a thin vertical rectangle of netting. infrared partly goes
//!   through netting, so a range sensor ray returns from it only with
//!   `hit_probability` (SPEC sensors notes; a hardware check)
//! - `Solid` (M5): a course element's solid part (cuboid, cylinder or
//!   capsule, any attitude; rigid, soft or net). the drone collides with
//!   these (contact.rs) and the range sensors see them
//! - `FloorPatch` (M5): pads, mats and track pieces lying on the floor. the
//!   feet and the bottom range meet their top, the colour sensors, the
//!   optical flow and the infrared see their surface
//!
//! walls, boxes and nets are seen by the sensors only; the drone flies
//! through them as before M5. ray casts on boxes, nets and solids use
//! parry3d-f64 (exact, f64), behind per solid bounds (the broad phase).
//! walls are plain plane math. distances to solids for the contacts are
//! closed form (see `SolidShape::distance_local`). everything here is plain copyable data so a `World` can be
//! cloned into the sim, handed between threads and compared in tests.

use crate::math::{Quat, Vec3};
use crate::sensors::color::ColorClass;
use parry3d_f64::math::{Pose, Rotation, Vector};
use parry3d_f64::query::{Ray, RayCast};
use parry3d_f64::shape::{Capsule, Cuboid, Cylinder, Shape};

/// reflectivity of a surface nobody gave one (walls, boxes by default): the
/// sensors' reference target, so their reach is the profile's range_max
pub const REFERENCE_REFLECTIVITY: f64 = 1.0;

/// half thickness of a net panel for ray casts, m (netting is a few mm)
const NET_HALF_THICKNESS: f64 = 0.002;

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

/// a solid box, `half_extents` along its own x, y, z, turned `yaw` rad (left
/// positive) about the world z axis around its centre
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldBox {
    pub center: Vec3,
    pub half_extents: Vec3,
    pub yaw: f64,
    /// infrared reflectivity relative to the sensors' reference target
    /// (1 = reference, a dark box maybe 0.2)
    pub reflectivity: f64,
}

impl WorldBox {
    /// an axis aligned box of full size `size` around `center`
    pub fn new(center: Vec3, size: Vec3) -> WorldBox {
        WorldBox {
            center,
            half_extents: size * 0.5,
            yaw: 0.0,
            reflectivity: REFERENCE_REFLECTIVITY,
        }
    }

    /// a box standing on the floor: `size` with its bottom at z = 0
    pub fn on_floor(x: f64, y: f64, size: Vec3) -> WorldBox {
        WorldBox::new(Vec3::new(x, y, size.z * 0.5), size)
    }

    pub fn with_yaw(self, yaw: f64) -> WorldBox {
        WorldBox { yaw, ..self }
    }

    pub fn with_reflectivity(self, reflectivity: f64) -> WorldBox {
        WorldBox {
            reflectivity,
            ..self
        }
    }

    fn shape(&self) -> (Cuboid, Pose) {
        let h = self.half_extents;
        (
            Cuboid::new(Vector::new(h.x.abs(), h.y.abs(), h.z.abs())),
            pose(self.center, self.yaw),
        )
    }

    /// the hit along a unit ray within `max` m: distance and outward normal
    pub fn ray(&self, origin: Vec3, direction: Vec3, max: f64) -> Option<(f64, Vec3)> {
        let (shape, pose) = self.shape();
        cast(&shape, &pose, origin, direction, max)
    }
}

/// a vertical net panel: `width` along its own x, `height` along z, centred
/// on `center`, turned `yaw` about z (yaw 0: the panel lies in the x-z plane
/// and faces +-y)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetPanel {
    pub center: Vec3,
    pub width: f64,
    pub height: f64,
    pub yaw: f64,
    /// chance that an infrared ray hitting the panel returns from it (the
    /// rest pass through the mesh), 0..1
    pub hit_probability: f64,
    /// reflectivity of the strands that do return, relative to the reference
    pub reflectivity: f64,
}

impl NetPanel {
    /// a panel between two floor points `a` and `b`, from z = `bottom` up to `top`
    pub fn between(a: Vec3, b: Vec3, bottom: f64, top: f64, hit_probability: f64) -> NetPanel {
        let d = b - a;
        NetPanel {
            center: Vec3::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (bottom + top) * 0.5),
            width: d.horizontal().norm(),
            height: (top - bottom).abs(),
            yaw: d.y.atan2(d.x),
            hit_probability: hit_probability.clamp(0.0, 1.0),
            reflectivity: REFERENCE_REFLECTIVITY,
        }
    }

    fn shape(&self) -> (Cuboid, Pose) {
        (
            Cuboid::new(Vector::new(
                self.width.abs() * 0.5,
                NET_HALF_THICKNESS,
                self.height.abs() * 0.5,
            )),
            pose(self.center, self.yaw),
        )
    }

    pub fn ray(&self, origin: Vec3, direction: Vec3, max: f64) -> Option<(f64, Vec3)> {
        let (shape, pose) = self.shape();
        cast(&shape, &pose, origin, direction, max)
    }
}

fn pose(center: Vec3, yaw: f64) -> Pose {
    Pose::new(
        Vector::new(center.x, center.y, center.z),
        Vector::new(0.0, 0.0, yaw),
    )
}

fn cast(shape: &Cuboid, pose: &Pose, o: Vec3, d: Vec3, max: f64) -> Option<(f64, Vec3)> {
    let ray = Ray::new(Vector::new(o.x, o.y, o.z), Vector::new(d.x, d.y, d.z));
    let hit = shape.cast_ray_and_get_normal(pose, &ray, max, true)?;
    let n = hit.normal;
    Some((hit.time_of_impact, Vec3::new(n.x, n.y, n.z)))
}

/// which course element a solid, floor patch or contact belongs to: the
/// index of the element in its course file's element list (the courses crate
/// hands them out when it builds a world). M5
pub type ElementId = u32;

/// a solid's shape in its own frame, centred on the solid's position. M5,
/// owner P (collisions) may add shapes
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SolidShape {
    /// box with these half extents along its own x, y, z
    Cuboid { half: Vec3 },
    /// cylinder along its own z
    Cylinder { radius: f64, half_height: f64 },
    /// capsule between two points of its own frame (poles, rods, tubes, wires)
    Capsule { a: Vec3, b: Vec3, radius: f64 },
}

impl SolidShape {
    /// signed distance from a point of the shape's own frame to its surface
    /// (negative inside) and the outward unit normal at the nearest surface
    /// point
    pub fn distance_local(&self, p: Vec3) -> (f64, Vec3) {
        match *self {
            SolidShape::Cuboid { half } => box_distance(p, abs3(half)),
            SolidShape::Cylinder {
                radius,
                half_height,
            } => cylinder_distance(p, radius.abs(), half_height.abs()),
            SolidShape::Capsule { a, b, radius } => capsule_distance(p, a, b, radius.abs()),
        }
    }
}

fn abs3(v: Vec3) -> Vec3 {
    Vec3::new(v.x.abs(), v.y.abs(), v.z.abs())
}

/// signed distance and outward normal of a box with half extents `h` around
/// the origin
pub(crate) fn box_distance(p: Vec3, h: Vec3) -> (f64, Vec3) {
    let q = Vec3::new(p.x.abs() - h.x, p.y.abs() - h.y, p.z.abs() - h.z);
    if q.x > 0.0 || q.y > 0.0 || q.z > 0.0 {
        let out = Vec3::new(
            q.x.max(0.0).copysign(p.x),
            q.y.max(0.0).copysign(p.y),
            q.z.max(0.0).copysign(p.z),
        );
        let d = out.norm();
        (d, out / d)
    } else if q.x >= q.y && q.x >= q.z {
        (q.x, Vec3::new(1f64.copysign(p.x), 0.0, 0.0))
    } else if q.y >= q.z {
        (q.y, Vec3::new(0.0, 1f64.copysign(p.y), 0.0))
    } else {
        (q.z, Vec3::new(0.0, 0.0, 1f64.copysign(p.z)))
    }
}

fn cylinder_distance(p: Vec3, r: f64, hh: f64) -> (f64, Vec3) {
    let rho = p.x.hypot(p.y);
    let radial = if rho > 0.0 {
        Vec3::new(p.x / rho, p.y / rho, 0.0)
    } else {
        Vec3::X
    };
    let up = Vec3::new(0.0, 0.0, 1f64.copysign(p.z));
    let (dr, dz) = (rho - r, p.z.abs() - hh);
    if dr > 0.0 || dz > 0.0 {
        let v = radial * dr.max(0.0) + up * dz.max(0.0);
        let d = v.norm();
        (d, v / d)
    } else if dr >= dz {
        (dr, radial)
    } else {
        (dz, up)
    }
}

fn capsule_distance(p: Vec3, a: Vec3, b: Vec3, r: f64) -> (f64, Vec3) {
    let ab = b - a;
    let len2 = ab.dot(ab);
    let t = if len2 > 0.0 {
        ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let v = p - (a + ab * t);
    let d = v.norm();
    let n = if d > 0.0 {
        v / d
    } else {
        // on the axis: any direction square to it
        let helper = if ab.z.abs() < 0.9 * len2.sqrt() {
            Vec3::Z
        } else {
            Vec3::X
        };
        let u = ab.cross(helper);
        let un = u.norm();
        if un > 0.0 { u / un } else { Vec3::Z }
    };
    (d - r, n)
}

/// how a solid behaves when the drone meets it. M5, owner P
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SolidKind {
    /// hard: the drone bounces off it or rests on it
    Rigid,
    /// netting: catches the drone softly, infrared mostly passes through
    Net { hit_probability: f64 },
    /// fabric or foam that gives (arch banners, the tunnel, pop-up cubes)
    Soft,
}

/// a field element's solid part: what the drone can hit or land on and the
/// range sensors can see. M5, owner P
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Solid {
    pub shape: SolidShape,
    /// world position of the shape's centre, m
    pub position: Vec3,
    /// world attitude of the shape's frame
    pub attitude: Quat,
    pub kind: SolidKind,
    /// infrared reflectivity relative to the sensors' reference target
    pub reflectivity: f64,
    /// what the colour sensors read when the drone sits on it (cube tops),
    /// None = not a colour target
    pub color: Option<ColorClass>,
    pub element: Option<ElementId>,
}

/// the parry shape of a solid, for ray casts and the drone's hull contacts
pub(crate) enum ParryShape {
    Cuboid(Cuboid),
    Cylinder(Cylinder),
    Capsule(Capsule),
}

impl ParryShape {
    pub(crate) fn shape(&self) -> &dyn Shape {
        match self {
            ParryShape::Cuboid(s) => s,
            ParryShape::Cylinder(s) => s,
            ParryShape::Capsule(s) => s,
        }
    }
}

/// a parry pose from a position and an attitude
pub(crate) fn parry_pose(position: Vec3, attitude: Quat) -> Pose {
    Pose::from_parts(
        Vector::new(position.x, position.y, position.z),
        Rotation::from_xyzw(attitude.x, attitude.y, attitude.z, attitude.w),
    )
}

impl Solid {
    /// a solid with the reference reflectivity, no colour and no element
    pub fn new(shape: SolidShape, position: Vec3, attitude: Quat, kind: SolidKind) -> Solid {
        Solid {
            shape,
            position,
            attitude,
            kind,
            reflectivity: REFERENCE_REFLECTIVITY,
            color: None,
            element: None,
        }
    }

    pub fn with_element(self, element: ElementId) -> Solid {
        Solid {
            element: Some(element),
            ..self
        }
    }

    pub fn with_color(self, color: ColorClass) -> Solid {
        Solid {
            color: Some(color),
            ..self
        }
    }

    pub fn with_reflectivity(self, reflectivity: f64) -> Solid {
        Solid {
            reflectivity,
            ..self
        }
    }

    /// a world point in the shape's own frame
    pub fn to_local(&self, p: Vec3) -> Vec3 {
        self.attitude.rotate_inv(p - self.position)
    }

    /// signed distance from a world point to the surface (negative inside)
    /// and the outward unit normal there, world
    pub fn distance(&self, p: Vec3) -> (f64, Vec3) {
        let (d, n) = self.shape.distance_local(self.to_local(p));
        (d, self.attitude.rotate(n))
    }

    /// the infrared hit probability of a net, None for the other kinds
    pub fn net_probability(&self) -> Option<f64> {
        match self.kind {
            SolidKind::Net { hit_probability } => Some(hit_probability.clamp(0.0, 1.0)),
            _ => None,
        }
    }

    /// axis aligned bounds in the world
    pub fn bounds(&self) -> Aabb {
        let q = self.attitude;
        match self.shape {
            SolidShape::Cuboid { half } => {
                let h = abs3(half);
                let e = abs3(q.rotate(Vec3::X * h.x))
                    + abs3(q.rotate(Vec3::Y * h.y))
                    + abs3(q.rotate(Vec3::Z * h.z));
                Aabb::around(self.position, e)
            }
            SolidShape::Cylinder {
                radius,
                half_height,
            } => {
                let a = q.rotate(Vec3::Z);
                let (r, hh) = (radius.abs(), half_height.abs());
                let side = |c: f64| c.abs() * hh + r * (1.0 - c * c).max(0.0).sqrt();
                Aabb::around(self.position, Vec3::new(side(a.x), side(a.y), side(a.z)))
            }
            SolidShape::Capsule { a, b, radius } => {
                let (a, b) = (self.position + q.rotate(a), self.position + q.rotate(b));
                let r = Vec3::new(radius.abs(), radius.abs(), radius.abs());
                Aabb {
                    min: Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)) - r,
                    max: Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z)) + r,
                }
            }
        }
    }

    /// the parry shape and its pose (parry's cylinders stand on their y axis)
    pub(crate) fn parry(&self) -> (ParryShape, Pose) {
        let at = |q: Quat| parry_pose(self.position, q);
        match self.shape {
            SolidShape::Cuboid { half } => {
                let h = abs3(half);
                (
                    ParryShape::Cuboid(Cuboid::new(Vector::new(h.x, h.y, h.z))),
                    at(self.attitude),
                )
            }
            SolidShape::Cylinder {
                radius,
                half_height,
            } => {
                let stand = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
                (
                    ParryShape::Cylinder(Cylinder::new(half_height.abs(), radius.abs())),
                    at(self.attitude * stand),
                )
            }
            SolidShape::Capsule { a, b, radius } => (
                ParryShape::Capsule(Capsule::new(
                    Vector::new(a.x, a.y, a.z),
                    Vector::new(b.x, b.y, b.z),
                    radius.abs(),
                )),
                at(self.attitude),
            ),
        }
    }

    /// the hit along a unit ray within `max` m: distance and the surface
    /// normal facing back toward the ray (a ray starting inside hits at 0)
    pub fn ray(&self, origin: Vec3, direction: Vec3, max: f64) -> Option<(f64, Vec3)> {
        let (shape, pose) = self.parry();
        let ray = Ray::new(
            Vector::new(origin.x, origin.y, origin.z),
            Vector::new(direction.x, direction.y, direction.z),
        );
        let hit = shape
            .shape()
            .cast_ray_and_get_normal(&pose, &ray, max, true)?;
        let n = Vec3::new(hit.normal.x, hit.normal.y, hit.normal.z);
        let n = if n.norm() < 0.5 {
            -direction
        } else if n.dot(direction) > 0.0 {
            -n
        } else {
            n
        };
        Some((hit.time_of_impact, n))
    }
}

/// an axis aligned box in the world (bounds for the broad phase)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    /// the box `half` around `center`
    pub fn around(center: Vec3, half: Vec3) -> Aabb {
        Aabb {
            min: center - half,
            max: center + half,
        }
    }

    pub fn grown(&self, by: f64) -> Aabb {
        let d = Vec3::new(by, by, by);
        Aabb {
            min: self.min - d,
            max: self.max + d,
        }
    }

    pub fn contains(&self, p: Vec3) -> bool {
        p.x >= self.min.x
            && p.x <= self.max.x
            && p.y >= self.min.y
            && p.y <= self.max.y
            && p.z >= self.min.z
            && p.z <= self.max.z
    }

    pub fn contains_xy(&self, x: f64, y: f64) -> bool {
        x >= self.min.x && x <= self.max.x && y >= self.min.y && y <= self.max.y
    }

    pub fn overlaps(&self, o: &Aabb) -> bool {
        self.min.x <= o.max.x
            && o.min.x <= self.max.x
            && self.min.y <= o.max.y
            && o.min.y <= self.max.y
            && self.min.z <= o.max.z
            && o.min.z <= self.max.z
    }

    /// squared distance from a point to the box, 0 inside
    pub fn distance2(&self, p: Vec3) -> f64 {
        let d = |v: f64, lo: f64, hi: f64| (lo - v).max(0.0) + (v - hi).max(0.0);
        let (x, y, z) = (
            d(p.x, self.min.x, self.max.x),
            d(p.y, self.min.y, self.max.y),
            d(p.z, self.min.z, self.max.z),
        );
        x * x + y * y + z * z
    }

    /// a ray from `origin` along `dir` meets the box within `max` (in units
    /// of `dir`'s length)
    pub fn ray_hits(&self, origin: Vec3, dir: Vec3, max: f64) -> bool {
        let (mut t0, mut t1) = (0.0f64, max);
        for (o, d, lo, hi) in [
            (origin.x, dir.x, self.min.x, self.max.x),
            (origin.y, dir.y, self.min.y, self.max.y),
            (origin.z, dir.z, self.min.z, self.max.z),
        ] {
            if d == 0.0 {
                if o < lo || o > hi {
                    return false;
                }
                continue;
            }
            let (a, b) = ((lo - o) / d, (hi - o) / d);
            let (a, b) = if a <= b { (a, b) } else { (b, a) };
            t0 = t0.max(a);
            t1 = t1.min(b);
            if t0 > t1 {
                return false;
            }
        }
        true
    }
}

/// where a floor patch lies, on the floor plane (z of the centre ignored)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PatchShape {
    Disc {
        center: Vec3,
        radius: f64,
    },
    Ring {
        center: Vec3,
        inner: f64,
        outer: f64,
    },
    /// rectangle with half sizes along its own x and y, turned yaw rad
    Rect {
        center: Vec3,
        half: [f64; 2],
        yaw: f64,
    },
}

impl PatchShape {
    /// the floor point (x, y) lies on it (edges included)
    pub fn contains(&self, x: f64, y: f64) -> bool {
        match *self {
            PatchShape::Disc { center, radius } => {
                (x - center.x).hypot(y - center.y) <= radius.abs()
            }
            PatchShape::Ring {
                center,
                inner,
                outer,
            } => {
                let d = (x - center.x).hypot(y - center.y);
                d >= inner.abs().min(outer.abs()) && d <= outer.abs().max(inner.abs())
            }
            PatchShape::Rect { center, half, yaw } => {
                let (s, c) = yaw.sin_cos();
                let (dx, dy) = (x - center.x, y - center.y);
                let (lx, ly) = (c * dx + s * dy, -s * dx + c * dy);
                lx.abs() <= half[0].abs() && ly.abs() <= half[1].abs()
            }
        }
    }

    /// floor bounds (x, y; z 0)
    fn bounds(&self) -> Aabb {
        let (center, e) = match *self {
            PatchShape::Disc { center, radius } => (center, Vec3::new(radius, radius, 0.0)),
            PatchShape::Ring {
                center,
                outer,
                inner,
            } => {
                let r = outer.abs().max(inner.abs());
                (center, Vec3::new(r, r, 0.0))
            }
            PatchShape::Rect { center, half, yaw } => {
                let (s, c) = yaw.sin_cos();
                let (hx, hy) = (half[0].abs(), half[1].abs());
                (
                    center,
                    Vec3::new(
                        c.abs() * hx + s.abs() * hy,
                        s.abs() * hx + c.abs() * hy,
                        0.0,
                    ),
                )
            }
        };
        let e = abs3(e);
        Aabb {
            min: Vec3::new(center.x - e.x, center.y - e.y, 0.0),
            max: Vec3::new(center.x + e.x, center.y + e.y, 0.0),
        }
    }
}

/// a flat thing on the floor that differs from the bare floor (landing pads,
/// programming mats, track pieces): what the colour sensors, the optical
/// flow and the bottom range see there. M5, owner P
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloorPatch {
    pub shape: PatchShape,
    /// height of its top above the floor, m (a mat is a few mm)
    pub thickness: f64,
    pub color: Option<ColorClass>,
    /// optical-flow texture there (0..1), None = the floor's own
    pub flow_texture: Option<f64>,
    /// infrared reflectivity there, None = the floor's own
    pub ir_reflectivity: Option<f64>,
    pub element: Option<ElementId>,
}

/// what a ray hit
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub distance: f64,
    /// unit surface normal at the hit, facing back toward the ray (world)
    pub normal: Vec3,
    pub reflectivity: f64,
    /// Some(net index) when the hit is netting: panels first (index into
    /// nets), then the solids of kind Net in the order they were added
    /// (`World::net_hit_probability` takes either)
    pub net: Option<usize>,
}

/// what lies under a point: the bare floor, a floor patch or a solid
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroundKind {
    Floor,
    /// index into `World::patches`
    Patch(usize),
    /// index into `World::solids`
    Solid(usize),
}

/// the surface under a point and the height of its top
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ground {
    /// m above the floor (0 for the bare floor)
    pub z: f64,
    pub kind: GroundKind,
}

impl Ground {
    pub const FLOOR: Ground = Ground {
        z: 0.0,
        kind: GroundKind::Floor,
    };
}

/// what the broad phase keeps per solid
#[derive(Clone, Copy, Debug, PartialEq)]
struct SolidMeta {
    bounds: Aabb,
    /// its place among the net solids, if it is one
    net: Option<usize>,
}

/// everything solid besides the floor, and what colour the floor is under
/// the colour sensors
#[derive(Clone, Debug, Default, PartialEq)]
pub struct World {
    walls: Vec<Wall>,
    boxes: Vec<WorldBox>,
    nets: Vec<NetPanel>,
    /// field elements' solid parts (M5)
    solids: Vec<Solid>,
    /// bounds and net index of each solid (kept with `solids`)
    solid_meta: Vec<SolidMeta>,
    /// how many solids are nets
    net_solids: usize,
    /// pads, mats and track pieces on the floor (M5)
    patches: Vec<FloorPatch>,
    /// floor bounds of each patch (kept with `patches`)
    patch_bounds: Vec<Aabb>,
    /// the thickest patch, m
    patch_top: f64,
    /// a colour card or pad under the drone wherever it lands (the control
    /// port's set_floor_color); None = the bare floor
    floor_color: Option<ColorClass>,
}

impl World {
    /// what the colour sensors see on the floor at (x, y): the colour of the
    /// patch there (None if it isn't a colour target), else the colour card
    /// of `set_floor_color`, None for the bare floor
    pub fn floor_color(&self, x: f64, y: f64) -> Option<ColorClass> {
        match self.patch_at(x, y) {
            Some(i) => self.patches[i].color.filter(|c| *c != ColorClass::Unknown),
            None => self.floor_color,
        }
    }

    /// put a colour under the drone everywhere (None or Unknown = bare floor)
    pub fn set_floor_color(&mut self, color: Option<ColorClass>) {
        self.floor_color = color.filter(|c| *c != ColorClass::Unknown);
    }

    pub fn add_wall(&mut self, wall: Wall) {
        self.walls.push(wall);
    }

    pub fn clear_walls(&mut self) {
        self.walls.clear();
    }

    pub fn walls(&self) -> &[Wall] {
        &self.walls
    }

    pub fn add_box(&mut self, b: WorldBox) {
        self.boxes.push(b);
    }

    pub fn boxes(&self) -> &[WorldBox] {
        &self.boxes
    }

    pub fn add_net(&mut self, n: NetPanel) {
        self.nets.push(n);
    }

    pub fn nets(&self) -> &[NetPanel] {
        &self.nets
    }

    /// a course solid: the drone collides with it and the range sensors see
    /// it (nets with their hit probability)
    pub fn add_solid(&mut self, s: Solid) {
        let net = s.net_probability().map(|_| {
            self.net_solids += 1;
            self.net_solids - 1
        });
        self.solid_meta.push(SolidMeta {
            bounds: s.bounds(),
            net,
        });
        self.solids.push(s);
    }

    pub fn solids(&self) -> &[Solid] {
        &self.solids
    }

    /// world bounds of solid `i`
    pub fn solid_bounds(&self, i: usize) -> Aabb {
        self.solid_meta[i].bounds
    }

    /// a patch on the floor: its top is the floor there for the drone's feet
    /// and the bottom range, its colour, texture and reflectivity are what
    /// the downward sensors see
    pub fn add_patch(&mut self, p: FloorPatch) {
        self.patch_bounds.push(p.shape.bounds());
        self.patch_top = self.patch_top.max(p.thickness.max(0.0));
        self.patches.push(p);
    }

    pub fn patches(&self) -> &[FloorPatch] {
        &self.patches
    }

    /// the world has course geometry (solids or patches), so the full
    /// contact model runs. without it the drone meets the floor exactly as
    /// in M1
    pub fn has_course(&self) -> bool {
        !self.solids.is_empty() || !self.patches.is_empty()
    }

    /// solids whose bounds come within `radius` of `center`, into `out`
    /// (cleared first), in order
    pub fn solids_near(&self, center: Vec3, radius: f64, out: &mut Vec<usize>) {
        out.clear();
        let r2 = radius * radius;
        for (i, m) in self.solid_meta.iter().enumerate() {
            if m.bounds.distance2(center) <= r2 {
                out.push(i);
            }
        }
    }

    /// the topmost floor patch at (x, y) (the thickest; the later one on a tie)
    pub fn patch_at(&self, x: f64, y: f64) -> Option<usize> {
        let mut best: Option<usize> = None;
        for (i, (p, b)) in self.patches.iter().zip(&self.patch_bounds).enumerate() {
            if !b.contains_xy(x, y) || !p.shape.contains(x, y) {
                continue;
            }
            if best.is_none_or(|j| p.thickness >= self.patches[j].thickness) {
                best = Some(i);
            }
        }
        best
    }

    /// the thickest patch's top, m (0 without patches)
    pub fn patch_top(&self) -> f64 {
        self.patch_top
    }

    /// the floor (or the patch on it) at (x, y)
    pub fn floor_at(&self, x: f64, y: f64) -> Ground {
        if self.patches.is_empty() {
            return Ground::FLOOR;
        }
        match self.patch_at(x, y) {
            Some(i) => Ground {
                z: self.patches[i].thickness.max(0.0),
                kind: GroundKind::Patch(i),
            },
            None => Ground::FLOOR,
        }
    }

    /// the first surface straight below `p`: the top of a solid (nets
    /// excluded: nothing rests on netting), else the floor or a patch. a
    /// point inside a solid has its ground at its own height
    pub fn ground_below(&self, p: Vec3) -> Ground {
        let mut best = self.floor_at(p.x, p.y);
        for (i, (s, m)) in self.solids.iter().zip(&self.solid_meta).enumerate() {
            let b = &m.bounds;
            if m.net.is_some() || !b.contains_xy(p.x, p.y) || b.max.z <= best.z || b.min.z > p.z {
                continue;
            }
            let reach = p.z - best.z;
            if reach <= 0.0 {
                continue;
            }
            if let Some((t, _)) = s.ray(p, -Vec3::Z, reach) {
                let z = p.z - t;
                if z > best.z {
                    best = Ground {
                        z,
                        kind: GroundKind::Solid(i),
                    };
                }
            }
        }
        best
    }

    /// height a drone set down at (x, y) rests on: the top of the highest
    /// solid or floor patch there, 0 on the bare floor
    pub fn rest_height(&self, x: f64, y: f64) -> f64 {
        let top = self
            .solid_meta
            .iter()
            .map(|m| m.bounds.max.z)
            .fold(self.patch_top, f64::max);
        self.ground_below(Vec3::new(x, y, top + 1.0)).z
    }

    /// the course element a ground belongs to
    pub fn element_of(&self, g: GroundKind) -> Option<ElementId> {
        match g {
            GroundKind::Floor => None,
            GroundKind::Patch(i) => self.patches.get(i).and_then(|p| p.element),
            GroundKind::Solid(i) => self.solids.get(i).and_then(|s| s.element),
        }
    }

    /// what the colour sensors read on this ground at (x, y)
    pub fn color_on(&self, g: GroundKind, x: f64, y: f64) -> Option<ColorClass> {
        match g {
            GroundKind::Solid(i) => self.solids[i].color.filter(|c| *c != ColorClass::Unknown),
            _ => self.floor_color(x, y),
        }
    }

    /// netting the range sensors may see through: the panels, then the net
    /// solids
    pub fn net_count(&self) -> usize {
        self.nets.len() + self.net_solids
    }

    /// infrared hit probability of net `i` (see `Hit::net`), 0 if no such net
    pub fn net_hit_probability(&self, i: usize) -> f64 {
        if let Some(n) = self.nets.get(i) {
            return n.hit_probability;
        }
        let k = i - self.nets.len();
        self.solids
            .iter()
            .zip(&self.solid_meta)
            .find(|(_, m)| m.net == Some(k))
            .and_then(|(s, _)| s.net_probability())
            .unwrap_or(0.0)
    }

    /// where a downward ray (dir.z < 0) meets the floor or the top of the
    /// patch there: distance (never negative) and what it hit
    pub fn floor_hit(&self, origin: Vec3, dir: Vec3) -> (f64, Ground) {
        let t = (-origin.z / dir.z).max(0.0);
        if self.patches.is_empty() {
            return (t, Ground::FLOOR);
        }
        let at = origin + dir * t;
        let g = self.floor_at(at.x, at.y);
        if g.kind == GroundKind::Floor {
            return (t, g);
        }
        (((g.z - origin.z) / dir.z).max(0.0), g)
    }

    /// walls, boxes, nets, solids and patches all gone
    pub fn clear(&mut self) {
        self.walls.clear();
        self.boxes.clear();
        self.nets.clear();
        self.solids.clear();
        self.solid_meta.clear();
        self.net_solids = 0;
        self.patches.clear();
        self.patch_bounds.clear();
        self.patch_top = 0.0;
    }

    pub fn is_empty(&self) -> bool {
        self.walls.is_empty()
            && self.boxes.is_empty()
            && self.nets.is_empty()
            && self.solids.is_empty()
            && self.patches.is_empty()
    }

    /// distance (m) to the nearest surface (wall, box, net or solid) along a
    /// ray (direction need not be unit length), None if nothing is hit. pure
    /// geometry: nets count as solid
    pub fn ray(&self, origin: Vec3, direction: Vec3) -> Option<f64> {
        let n = direction.norm();
        if n == 0.0 {
            return None;
        }
        self.cast(origin, direction / n, f64::INFINITY, u64::MAX)
            .map(|h| h.distance)
    }

    /// the nearest hit along a unit ray within `max` m. `nets` is a bit mask
    /// of the netting to consider (bit i = net index i, see `Hit::net`;
    /// netting from index 64 on is always considered)
    pub fn cast(&self, origin: Vec3, dir: Vec3, max: f64, nets: u64) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        let mut limit = max;
        for w in &self.walls {
            if let Some(t) = w.ray(origin, dir).filter(|t| *t <= limit) {
                let normal = if dir.dot(w.normal) < 0.0 {
                    w.normal
                } else {
                    -w.normal
                };
                limit = t;
                best = Some(Hit {
                    distance: t,
                    normal,
                    reflectivity: REFERENCE_REFLECTIVITY,
                    net: None,
                });
            }
        }
        // parry's cuboid cast needs a finite limit
        let finite = if limit.is_finite() { limit } else { f64::MAX };
        let mut limit = finite;
        for b in &self.boxes {
            if let Some((t, normal)) = b.ray(origin, dir, limit) {
                limit = t;
                best = Some(Hit {
                    distance: t,
                    normal,
                    reflectivity: b.reflectivity,
                    net: None,
                });
            }
        }
        for (i, p) in self.nets.iter().enumerate() {
            if i < 64 && nets & (1 << i) == 0 {
                continue;
            }
            if let Some((t, normal)) = p.ray(origin, dir, limit) {
                let normal = if dir.dot(normal) < 0.0 {
                    normal
                } else {
                    -normal
                };
                limit = t;
                best = Some(Hit {
                    distance: t,
                    normal,
                    reflectivity: p.reflectivity,
                    net: Some(i),
                });
            }
        }
        for (s, m) in self.solids.iter().zip(&self.solid_meta) {
            let net = m.net.map(|k| self.nets.len() + k);
            if let Some(i) = net
                && i < 64
                && nets & (1 << i) == 0
            {
                continue;
            }
            if !m.bounds.ray_hits(origin, dir, limit) {
                continue;
            }
            if let Some((t, normal)) = s.ray(origin, dir, limit) {
                limit = t;
                best = Some(Hit {
                    distance: t,
                    normal,
                    reflectivity: s.reflectivity,
                    net,
                });
            }
        }
        best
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

    #[test]
    fn boxes_are_hit_exactly_on_their_near_face() {
        let mut w = World::default();
        w.add_box(WorldBox::on_floor(2.0, 0.0, Vec3::new(0.4, 0.4, 1.0)));
        let o = Vec3::new(0.0, 0.0, 0.5);
        let hit = w.cast(o, Vec3::X, 10.0, 0).expect("hits the box");
        assert!((hit.distance - 1.8).abs() < 1e-9, "{hit:?}");
        assert!((hit.normal - (-Vec3::X)).norm() < 1e-9);
        // above it and beside it nothing
        assert!(w.cast(Vec3::new(0.0, 0.0, 1.2), Vec3::X, 10.0, 0).is_none());
        assert!(w.cast(Vec3::new(0.0, 0.3, 0.5), Vec3::X, 10.0, 0).is_none());
        // straight down onto its top
        let down = w
            .cast(Vec3::new(2.0, 0.1, 1.75), -Vec3::Z, 10.0, 0)
            .unwrap();
        assert!((down.distance - 0.75).abs() < 1e-9);
        // out of reach
        assert!(w.cast(o, Vec3::X, 1.0, 0).is_none());
    }

    #[test]
    fn a_turned_box_is_hit_on_its_corner_side() {
        let mut w = World::default();
        w.add_box(
            WorldBox::on_floor(2.0, 0.0, Vec3::new(0.4, 0.4, 1.0))
                .with_yaw(std::f64::consts::FRAC_PI_4),
        );
        let hit = w.cast(Vec3::new(0.0, 0.0, 0.5), Vec3::X, 10.0, 0).unwrap();
        // the corner points at the ray: 0.2 * sqrt 2 in front of the centre
        assert!(
            (hit.distance - (2.0 - 0.2 * 2f64.sqrt())).abs() < 1e-9,
            "{hit:?}"
        );
    }

    #[test]
    fn nets_can_be_masked_out() {
        let mut w = World::default();
        w.add_net(NetPanel::between(
            Vec3::new(1.0, -2.0, 0.0),
            Vec3::new(1.0, 2.0, 0.0),
            0.0,
            2.0,
            0.3,
        ));
        w.add_wall(Wall::new(Vec3::new(3.0, 0.0, 0.0), -Vec3::X));
        let o = Vec3::new(0.0, 0.0, 1.0);
        let net = w.cast(o, Vec3::X, 10.0, u64::MAX).unwrap();
        assert_eq!(net.net, Some(0));
        assert!((net.distance - (1.0 - NET_HALF_THICKNESS)).abs() < 1e-9);
        assert!((net.normal - (-Vec3::X)).norm() < 1e-9);
        let through = w.cast(o, Vec3::X, 10.0, 0).unwrap();
        assert_eq!(through.net, None);
        assert!((through.distance - 3.0).abs() < 1e-12);
        // pure geometry counts the net as solid
        assert!((w.ray(o, Vec3::X).unwrap() - 0.998).abs() < 1e-9);
        // over the top of the net
        let high = w.cast(Vec3::new(0.0, 0.0, 2.5), Vec3::X, 10.0, u64::MAX);
        assert_eq!(high.unwrap().net, None);
    }

    fn solid(shape: SolidShape, at: Vec3, q: Quat, kind: SolidKind) -> Solid {
        Solid::new(shape, at, q, kind)
    }

    #[test]
    fn signed_distances_and_normals_of_each_shape() {
        let b = SolidShape::Cuboid {
            half: Vec3::new(0.2, 0.3, 0.5),
        };
        let (d, n) = b.distance_local(Vec3::new(0.5, 0.0, 0.0));
        assert!((d - 0.3).abs() < 1e-12 && n == Vec3::X);
        let (d, n) = b.distance_local(Vec3::new(0.0, 0.25, 0.1));
        assert!(
            (d + 0.05).abs() < 1e-12 && n == Vec3::Y,
            "inside: {d} {n:?}"
        );
        // off a corner
        let (d, _) = b.distance_local(Vec3::new(0.5, 0.7, 0.5));
        assert!((d - (0.3f64.hypot(0.4))).abs() < 1e-12);
        let c = SolidShape::Cylinder {
            radius: 0.1,
            half_height: 0.5,
        };
        let (d, n) = c.distance_local(Vec3::new(0.0, 0.3, 0.2));
        assert!((d - 0.2).abs() < 1e-12 && (n - Vec3::Y).norm() < 1e-12);
        let (d, n) = c.distance_local(Vec3::new(0.05, 0.0, 0.7));
        assert!((d - 0.2).abs() < 1e-12 && n == Vec3::Z);
        let (d, n) = c.distance_local(Vec3::new(0.0, 0.0, 0.45));
        assert!(
            (d + 0.05).abs() < 1e-12 && n == Vec3::Z,
            "near the cap inside"
        );
        let k = SolidShape::Capsule {
            a: Vec3::new(0.0, 0.0, -1.0),
            b: Vec3::new(0.0, 0.0, 1.0),
            radius: 0.02,
        };
        let (d, n) = k.distance_local(Vec3::new(0.0, -0.1, 0.3));
        assert!((d - 0.08).abs() < 1e-12 && (n + Vec3::Y).norm() < 1e-12);
        let (d, n) = k.distance_local(Vec3::new(0.0, 0.0, 1.5));
        assert!((d - 0.48).abs() < 1e-12 && (n - Vec3::Z).norm() < 1e-12);
        // on the axis: some direction square to it
        let (d, n) = k.distance_local(Vec3::ZERO);
        assert!((d + 0.02).abs() < 1e-12 && n.z.abs() < 1e-12 && (n.norm() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_turned_solid_measures_in_its_own_frame() {
        let q = Quat::from_euler(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        let s = solid(
            SolidShape::Cuboid {
                half: Vec3::new(1.0, 0.1, 0.1),
            },
            Vec3::new(5.0, 0.0, 1.0),
            q,
            SolidKind::Rigid,
        );
        // turned 90 deg: long along world y
        let (d, n) = s.distance(Vec3::new(5.0, 0.95, 1.0));
        assert!((d + 0.05).abs() < 1e-9, "{d}");
        assert!((n - Vec3::Y).norm() < 1e-9, "{n:?}");
        let (d, n) = s.distance(Vec3::new(5.3, 0.0, 1.0));
        assert!((d - 0.2).abs() < 1e-9 && (n - Vec3::X).norm() < 1e-9);
        let b = s.bounds();
        assert!((b.min - Vec3::new(4.9, -1.0, 0.9)).norm() < 1e-9, "{b:?}");
        assert!((b.max - Vec3::new(5.1, 1.0, 1.1)).norm() < 1e-9);
    }

    #[test]
    fn bounds_hold_every_shape() {
        // a cylinder lying along x
        let lying = solid(
            SolidShape::Cylinder {
                radius: 0.1,
                half_height: 0.5,
            },
            Vec3::new(0.0, 0.0, 1.0),
            Quat::from_euler(0.0, std::f64::consts::FRAC_PI_2, 0.0),
            SolidKind::Soft,
        );
        let b = lying.bounds();
        assert!((b.max.x - 0.5).abs() < 1e-9 && (b.max.y - 0.1).abs() < 1e-9);
        assert!((b.max.z - 1.1).abs() < 1e-9);
        let cap = solid(
            SolidShape::Capsule {
                a: Vec3::new(-0.3, 0.0, 0.0),
                b: Vec3::new(0.3, 0.2, 0.0),
                radius: 0.05,
            },
            Vec3::new(1.0, 1.0, 1.0),
            Quat::IDENTITY,
            SolidKind::Rigid,
        );
        let b = cap.bounds();
        assert!(
            (b.min - Vec3::new(0.65, 0.95, 0.95)).norm() < 1e-12,
            "{b:?}"
        );
        assert!((b.max - Vec3::new(1.35, 1.25, 1.05)).norm() < 1e-12);
        assert!(b.contains(Vec3::new(1.0, 1.1, 1.0)));
        assert!((b.distance2(Vec3::new(1.0, 1.1, 2.05)) - 1.0).abs() < 1e-12);
        assert!(b.ray_hits(Vec3::new(0.0, 1.1, 1.0), Vec3::X, 10.0));
        assert!(!b.ray_hits(Vec3::new(0.0, 1.1, 1.0), Vec3::X, 0.5));
        assert!(!b.ray_hits(Vec3::new(0.0, 1.1, 1.0), -Vec3::X, 10.0));
    }

    #[test]
    fn rays_meet_cylinders_and_capsules() {
        let mut w = World::default();
        w.add_solid(solid(
            SolidShape::Cylinder {
                radius: 0.05,
                half_height: 1.0,
            },
            Vec3::new(2.0, 0.0, 1.0),
            Quat::IDENTITY,
            SolidKind::Rigid,
        ));
        let o = Vec3::new(0.0, 0.0, 0.5);
        let h = w.cast(o, Vec3::X, 10.0, u64::MAX).expect("the pillar");
        assert!((h.distance - 1.95).abs() < 1e-9, "{h:?}");
        assert!((h.normal + Vec3::X).norm() < 1e-9);
        // straight down onto its top
        let down = w
            .cast(Vec3::new(2.0, 0.01, 3.0), -Vec3::Z, 10.0, 0)
            .unwrap();
        assert!((down.distance - 1.0).abs() < 1e-9 && (down.normal - Vec3::Z).norm() < 1e-9);
        w.clear();
        w.add_solid(solid(
            SolidShape::Capsule {
                a: Vec3::new(0.0, -1.0, 0.0),
                b: Vec3::new(0.0, 1.0, 0.0),
                radius: 0.0127,
            },
            Vec3::new(1.0, 0.0, 0.5),
            Quat::IDENTITY,
            SolidKind::Rigid,
        ));
        let h = w.cast(o, Vec3::X, 10.0, 0).expect("the bar");
        assert!((h.distance - (1.0 - 0.0127)).abs() < 1e-9);
        assert_eq!(w.ray(Vec3::new(0.0, 0.0, 0.6), Vec3::X), None);
    }

    #[test]
    fn net_solids_are_netting_after_the_panels() {
        let mut w = World::default();
        w.add_net(NetPanel::between(
            Vec3::new(5.0, -1.0, 0.0),
            Vec3::new(5.0, 1.0, 0.0),
            0.0,
            2.0,
            0.6,
        ));
        w.add_solid(solid(
            SolidShape::Cuboid {
                half: Vec3::new(0.2, 0.2, 0.2),
            },
            Vec3::new(9.0, 0.0, 1.0),
            Quat::IDENTITY,
            SolidKind::Rigid,
        ));
        w.add_solid(solid(
            SolidShape::Cuboid {
                half: Vec3::new(0.002, 1.0, 1.0),
            },
            Vec3::new(1.0, 0.0, 1.0),
            Quat::IDENTITY,
            SolidKind::Net {
                hit_probability: 0.25,
            },
        ));
        assert_eq!(w.net_count(), 2);
        assert_eq!(w.net_hit_probability(0), 0.6);
        assert_eq!(w.net_hit_probability(1), 0.25);
        let o = Vec3::new(0.0, 0.0, 1.0);
        let h = w.cast(o, Vec3::X, 10.0, u64::MAX).unwrap();
        assert_eq!(h.net, Some(1));
        assert!((h.distance - 0.998).abs() < 1e-9);
        // masked: through it to the panel, then through both to the box
        assert_eq!(w.cast(o, Vec3::X, 10.0, 0b01).unwrap().net, Some(0));
        let solid_box = w.cast(o, Vec3::X, 10.0, 0).unwrap();
        assert_eq!(solid_box.net, None);
        assert!((solid_box.distance - 8.8).abs() < 1e-9);
    }

    fn patch(shape: PatchShape, thickness: f64, color: Option<ColorClass>) -> FloorPatch {
        FloorPatch {
            shape,
            thickness,
            color,
            flow_texture: None,
            ir_reflectivity: None,
            element: Some(3),
        }
    }

    #[test]
    fn patches_lie_on_the_floor_with_the_thickest_on_top() {
        let mut w = World::default();
        w.set_floor_color(Some(ColorClass::Green));
        w.add_patch(patch(
            PatchShape::Rect {
                center: Vec3::new(1.0, 0.0, 0.0),
                half: [1.0, 0.2],
                yaw: std::f64::consts::FRAC_PI_2,
            },
            0.002,
            None,
        ));
        w.add_patch(patch(
            PatchShape::Disc {
                center: Vec3::new(1.0, 0.5, 0.0),
                radius: 0.3,
            },
            0.004,
            Some(ColorClass::Red),
        ));
        w.add_patch(patch(
            PatchShape::Ring {
                center: Vec3::new(-2.0, 0.0, 0.0),
                inner: 0.2,
                outer: 0.4,
            },
            0.001,
            Some(ColorClass::Blue),
        ));
        assert!(w.has_course());
        // the mat turned to run along y: (1, 0.9) is on it, (1.5, 0) isn't
        assert_eq!(w.patch_at(1.0, -0.9), Some(0));
        assert_eq!(w.patch_at(1.5, 0.0), None);
        // the disc lies on the mat there
        assert_eq!(w.patch_at(1.0, 0.5), Some(1));
        assert_eq!(w.floor_at(1.0, 0.5).z, 0.004);
        assert_eq!(w.floor_color(1.0, 0.5), Some(ColorClass::Red));
        // the mat is no colour target, the bare floor has the card
        assert_eq!(w.floor_color(1.0, -0.9), None);
        assert_eq!(w.floor_color(4.0, 4.0), Some(ColorClass::Green));
        assert_eq!(w.patch_at(-2.0, 0.0), None, "the ring's hole");
        assert_eq!(w.floor_color(-2.3, 0.0), Some(ColorClass::Blue));
        assert_eq!(w.patch_top(), 0.004);
        // a ray down meets the patch top
        let (t, g) = w.floor_hit(Vec3::new(1.0, 0.5, 1.0), -Vec3::Z);
        assert!((t - 0.996).abs() < 1e-12 && g.kind == GroundKind::Patch(1));
        assert_eq!(w.element_of(g.kind), Some(3));
    }

    #[test]
    fn the_ground_below_is_the_highest_top_under_a_point() {
        let mut w = World::default();
        w.add_patch(patch(
            PatchShape::Disc {
                center: Vec3::ZERO,
                radius: 2.0,
            },
            0.003,
            Some(ColorClass::Red),
        ));
        w.add_solid(
            solid(
                SolidShape::Cuboid {
                    half: Vec3::new(0.2, 0.2, 0.25),
                },
                Vec3::new(0.0, 0.0, 0.25),
                Quat::IDENTITY,
                SolidKind::Rigid,
            )
            .with_element(7)
            .with_color(ColorClass::Blue),
        );
        w.add_solid(solid(
            SolidShape::Cuboid {
                half: Vec3::new(0.002, 2.0, 1.0),
            },
            Vec3::new(0.1, 0.0, 1.0),
            Quat::IDENTITY,
            SolidKind::Net {
                hit_probability: 1.0,
            },
        ));
        let g = w.ground_below(Vec3::new(0.05, 0.0, 2.0));
        assert!(
            (g.z - 0.5).abs() < 1e-12 && g.kind == GroundKind::Solid(0),
            "{g:?}"
        );
        assert_eq!(w.color_on(g.kind, 0.05, 0.0), Some(ColorClass::Blue));
        assert_eq!(w.element_of(g.kind), Some(7));
        // beside the cube: the patch
        let g = w.ground_below(Vec3::new(0.5, 0.0, 2.0));
        assert_eq!(g.kind, GroundKind::Patch(0));
        // under nothing but floor
        assert_eq!(w.ground_below(Vec3::new(3.0, 0.0, 2.0)), Ground::FLOOR);
        // below the cube's top a point sits at its own height (inside)
        let inside = w.ground_below(Vec3::new(0.0, 0.0, 0.3));
        assert!((inside.z - 0.3).abs() < 1e-12);
        assert!((w.rest_height(0.1, 0.1) - 0.5).abs() < 1e-12);
        assert!((w.rest_height(1.0, 0.0) - 0.003).abs() < 1e-12);
        assert_eq!(w.rest_height(5.0, 0.0), 0.0);
        let mut near = Vec::new();
        w.solids_near(Vec3::new(0.0, 0.0, 0.7), 0.15, &mut near);
        assert_eq!(near, vec![1]);
        w.solids_near(Vec3::new(0.0, 0.0, 0.6), 0.15, &mut near);
        assert_eq!(near, vec![0, 1]);
        w.clear();
        assert!(!w.has_course() && w.patch_top() == 0.0 && w.net_count() == 0);
    }

    #[test]
    fn clearing_and_cloning_keep_everything_plain() {
        let mut w = World::default();
        assert!(w.is_empty());
        w.add_box(WorldBox::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)));
        let copy = w.clone();
        assert_eq!(copy, w);
        assert_eq!(copy.boxes().len(), 1);
        w.clear();
        assert!(w.is_empty());
    }
}
