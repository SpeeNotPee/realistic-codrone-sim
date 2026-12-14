//! the solid things the range sensors look at, besides the floor (which is
//! `contact`'s, and which the sensors add themselves as the plane z = 0):
//!
//! - `Wall`: an endless flat wall (M2, what the control port's add_wall makes)
//! - `WorldBox`: a solid box turned about z (gym walls with an end, tables,
//!   gate posts and cubes later)
//! - `NetPanel`: a thin vertical rectangle of netting. infrared partly goes
//!   through netting, so a range sensor ray returns from it only with
//!   `hit_probability` (SPEC sensors notes; a hardware check)
//!
//! ray casts on boxes and nets use parry3d-f64 (exact, f64). walls are plain
//! plane math. everything here is plain copyable data so a `World` can be
//! cloned into the sim, handed between threads and compared in tests.

use crate::math::{Quat, Vec3};
use crate::sensors::color::ColorClass;
use parry3d_f64::math::{Pose, Vector};
use parry3d_f64::query::{Ray, RayCast};
use parry3d_f64::shape::Cuboid;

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
    /// Some(index into nets) when the hit is a net panel
    pub net: Option<usize>,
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
    /// pads, mats and track pieces on the floor (M5)
    patches: Vec<FloorPatch>,
    /// a colour card or pad under the drone wherever it lands (the control
    /// port's set_floor_color); None = the bare floor
    floor_color: Option<ColorClass>,
}

impl World {
    /// the colour pad on the floor at (x, y), None for the bare floor
    pub fn floor_color(&self, _x: f64, _y: f64) -> Option<ColorClass> {
        self.floor_color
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

    /// M5: not yet seen by the sensors or the contact model (owner P)
    pub fn add_solid(&mut self, s: Solid) {
        self.solids.push(s);
    }

    pub fn solids(&self) -> &[Solid] {
        &self.solids
    }

    /// M5: not yet seen by the sensors (owner P)
    pub fn add_patch(&mut self, p: FloorPatch) {
        self.patches.push(p);
    }

    pub fn patches(&self) -> &[FloorPatch] {
        &self.patches
    }

    /// walls, boxes, nets, solids and patches all gone
    pub fn clear(&mut self) {
        self.walls.clear();
        self.boxes.clear();
        self.nets.clear();
        self.solids.clear();
        self.patches.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.walls.is_empty()
            && self.boxes.is_empty()
            && self.nets.is_empty()
            && self.solids.is_empty()
            && self.patches.is_empty()
    }

    /// distance (m) to the nearest surface (wall, box or net) along a ray
    /// (direction need not be unit length), None if nothing is hit. pure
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
    /// of the net panels to consider (bit i = nets[i]; panels from index 64 on
    /// are always considered)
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
