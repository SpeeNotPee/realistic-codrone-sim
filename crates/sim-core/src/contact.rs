//! contact of the drone with the floor and, from M5, with the course.
//!
//! M1 floor (`step_body`; the sim uses it whenever the world has no solids
//! and no floor patches, so that case stays bit for bit as before). the drone
//! touches the floor at four feet, assumed to sit under the motor hubs at the
//! bottom of the body. each step, after the forces have changed the
//! velocities, feet that would end up below z = 0 get impulses:
//! - normal: bounce with the profile restitution if the impact is faster than
//!   bounce_speed, otherwise just stop at the floor (so resting stays resting)
//! - friction: coulomb, capped at friction * normal impulse
//!
//! solved with a few rounds of sequential impulses, then any leftover
//! penetration is pushed out by moving the body up.
//!
//! M5 world (`step_body_world`, docs/collisions.md): the same scheme with
//! - a hull: the four feet, 17 points on the frame box (corners, edge
//!   middles, top centre) and the box itself
//! - surfaces: the floor and the tops of floor patches (normal +z), solids by
//!   closed form signed distance for the points, and one parry contact
//!   between the frame box and each solid near it, for poles, rings and
//!   edges that slip between the points
//! - rigid and soft solids: speculative impulses (a point that would cross
//!   the surface this step is stopped at it), restitution and coulomb
//!   friction per kind
//! - nets (cuboid panels): a spring and damper on the centre of mass along
//!   the panel's normal, toward the side the drone came from, so it can
//!   stretch the net but never pass through
//! - broad phase: only solids whose bounds come near the drone's sphere
//! - leftover penetration pushed out: solids (capped per step), then floor
//!
//! ```text
//!        top centre        corners and edge middles, top and bottom
//!     +------o------+      of the frame box (airframe.size, from
//!     o             o      contact.hull_clearance above the feet)
//!     +--o-------o--+
//!        |       |         feet under the motor hubs
//! ```

use crate::body::{MassProps, RigidBody};
use crate::math::Vec3;
use crate::profile::{Contact, NetLaw, Profile, SurfaceLaw};
use crate::world::{Aabb, ElementId, GroundKind, Solid, SolidKind, SolidShape, World, parry_pose};
use parry3d_f64::math::Vector;
use parry3d_f64::shape::Cuboid;

/// rounds of the sequential impulse solver per step. a solver setting, not physics
const SOLVER_ROUNDS: usize = 8;

/// most elements a contact report lists at once
pub const MAX_TOUCHED: usize = 8;

/// what carries the drone's weight while it rests
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Support {
    Floor,
    Element(ElementId),
}

/// what the drone touches this tick, for scoring and the app (M5)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactReport {
    /// a foot or the body is on the floor (or a floor patch)
    pub floor: bool,
    /// elements the drone touches (solids, nets, floor patches): the
    /// smallest MAX_TOUCHED ids, sorted, no repeats
    pub elements: [Option<ElementId>; MAX_TOUCHED],
    /// the drone touches a net (a net solid holds it)
    pub net: bool,
    /// what carries the drone's weight: the surface with the largest upward
    /// contact impulse this tick (Floor for the bare floor and patches
    /// without an element). None while flying, and on solids that belong
    /// to no element
    pub support: Option<Support>,
    /// fastest impact speed into anything this tick, m/s (a resting drone
    /// reads about g * 1 ms)
    pub impact_speed: f64,
    /// world positions of the four feet (order FR RR RL FL)
    pub feet: [Vec3; 4],
    /// which feet touch something (floor, patch or solid)
    pub feet_down: [bool; 4],
    /// height of the surface straight under the bottom range sensor (the
    /// top of a cube, a patch, 0 on the bare floor), m
    pub surface_height: f64,
}

impl ContactReport {
    /// the elements touched, in order
    pub fn touched(&self) -> impl Iterator<Item = ElementId> + '_ {
        self.elements.iter().flatten().copied()
    }
}

/// what the floor did this step
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FloorContact {
    /// a foot is on (or about to reach) the floor
    pub touching: bool,
    /// fastest downward foot speed met this step, m/s (0 if none)
    pub impact_speed: f64,
}

/// foot positions in the body frame, relative to the centre of mass
pub fn foot_points(p: &Profile) -> [Vec3; 4] {
    let a = p.motors.arm_offset;
    let z = -p.airframe.cg_height;
    [
        Vec3::new(a, -a, z),
        Vec3::new(-a, -a, z),
        Vec3::new(-a, a, z),
        Vec3::new(a, a, z),
    ]
}

/// one foot in contact while the solver runs
struct Touch {
    /// world offset from the centre of mass
    r: Vec3,
    /// wanted normal speed after the impulse
    target: f64,
    /// effective masses along z, x and y at this foot
    mass_n: f64,
    mass_x: f64,
    mass_y: f64,
    /// impulses applied so far (accumulated, so they can be clamped)
    normal: f64,
    friction: Vec3,
}

impl Touch {
    fn new(body: &RigidBody, m: &MassProps, r: Vec3, target: f64) -> Touch {
        let mass = |n| 1.0 / body.inverse_effective_mass(m, r, n);
        Touch {
            r,
            target,
            mass_n: mass(Vec3::Z),
            mass_x: mass(Vec3::X),
            mass_y: mass(Vec3::Y),
            normal: 0.0,
            friction: Vec3::ZERO,
        }
    }

    fn solve_normal(&mut self, body: &mut RigidBody, m: &MassProps) {
        let vn = body.point_velocity(self.r).z;
        let total = (self.normal + (self.target - vn) * self.mass_n).max(0.0);
        body.apply_impulse(m, self.r, Vec3::Z * (total - self.normal));
        self.normal = total;
    }

    fn solve_friction(&mut self, body: &mut RigidBody, m: &MassProps, mu: f64) {
        let v = body.point_velocity(self.r);
        let want = self.friction + Vec3::new(-v.x * self.mass_x, -v.y * self.mass_y, 0.0);
        let limit = mu * self.normal;
        let len = want.norm();
        let total = if len > limit {
            want * (limit / len)
        } else {
            want
        };
        body.apply_impulse(m, self.r, total - self.friction);
        self.friction = total;
    }
}

/// change the body's velocities so no foot goes through the floor this step
pub fn resolve_floor(
    body: &mut RigidBody,
    m: &MassProps,
    feet: &[Vec3; 4],
    c: &Contact,
    dt: f64,
) -> FloorContact {
    let mut result = FloorContact::default();
    let mut touches: [Option<Touch>; 4] = [None, None, None, None];
    for (slot, foot) in touches.iter_mut().zip(feet) {
        let r = body.attitude.rotate(*foot);
        let gap = body.position.z + r.z;
        let vn = body.point_velocity(r).z;
        if gap + vn * dt >= 0.0 {
            continue;
        }
        result.touching = true;
        result.impact_speed = result.impact_speed.max(-vn);
        let target = if vn < -c.bounce_speed {
            -c.restitution * vn
        } else {
            // just reach the floor by the end of the step (or stop if already in it)
            (-gap / dt).min(0.0)
        };
        *slot = Some(Touch::new(body, m, r, target));
    }
    for _ in 0..SOLVER_ROUNDS {
        for t in touches.iter_mut().flatten() {
            t.solve_normal(body, m);
            t.solve_friction(body, m, c.friction);
        }
    }
    result
}

/// move the body up if a foot ended up below the floor
pub fn push_out_of_floor(body: &mut RigidBody, feet: &[Vec3; 4]) {
    let lowest = feet
        .iter()
        .map(|f| body.position.z + body.attitude.rotate(*f).z)
        .fold(f64::INFINITY, f64::min);
    if lowest < 0.0 {
        body.position.z -= lowest;
    }
}

/// one whole rigid body step with the floor: forces, contact, then motion
pub fn step_body(
    body: &mut RigidBody,
    m: &MassProps,
    force: Vec3,
    torque: Vec3,
    feet: &[Vec3; 4],
    c: &Contact,
    dt: f64,
) -> FloorContact {
    body.integrate_velocities(m, force, torque, dt);
    let contact = resolve_floor(body, m, feet, c, dt);
    body.integrate_positions(m, dt);
    push_out_of_floor(body, feet);
    contact
}

// ---------------------------------------------------------------- M5: the course

/// points on the frame box besides the feet
pub const HULL_POINTS: usize = 17;
/// extra distance for the broad phase and the hysteresis of a net's hold, m
const NEAR_MARGIN: f64 = 0.01;
/// a contact point this far off a surface still counts as touching it, m
const SLOP: f64 = 1e-4;
/// most a solid pushes the body out of itself per step, m (penetration is
/// normally ~0: the speculative impulses stop points at the surface)
const MAX_PUSH: f64 = 0.002;
/// a contact normal at least this steep carries weight (support)
const SUPPORT_NZ: f64 = 0.5;

/// the drone's collision shape, body frame from the centre of mass
#[derive(Clone, Debug, PartialEq)]
pub struct Hull {
    /// under the motor hubs (`foot_points`)
    pub feet: [Vec3; 4],
    /// the frame box's 8 corners, the middles of its 8 top and bottom edges
    /// and the top centre
    pub points: [Vec3; HULL_POINTS],
    /// the frame box: centre and half extents
    pub box_center: Vec3,
    pub box_half: Vec3,
    /// a sphere around the centre of mass holding all of it, m
    pub radius: f64,
}

impl Hull {
    /// the box is airframe.size from contact.hull_clearance above the feet
    /// up to the top of the body
    pub fn from_profile(p: &Profile) -> Hull {
        let feet = foot_points(p);
        let cg = p.airframe.cg_height;
        let (hx, hy) = (p.airframe.size.x / 2.0, p.airframe.size.y / 2.0);
        let bottom = -cg + p.contact.hull_clearance;
        let top = -cg + p.airframe.size.z;
        let mut points = [Vec3::ZERO; HULL_POINTS];
        let mut k = 0;
        for z in [bottom, top] {
            for (x, y) in [(hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)] {
                points[k] = Vec3::new(x, y, z);
                k += 1;
            }
        }
        for z in [bottom, top] {
            for (x, y) in [(hx, 0.0), (0.0, -hy), (-hx, 0.0), (0.0, hy)] {
                points[k] = Vec3::new(x, y, z);
                k += 1;
            }
        }
        points[k] = Vec3::new(0.0, 0.0, top);
        let radius = points
            .iter()
            .chain(&feet)
            .map(|v| v.norm())
            .fold(0.0, f64::max);
        Hull {
            feet,
            points,
            box_center: Vec3::new(0.0, 0.0, (bottom + top) / 2.0),
            box_half: Vec3::new(hx, hy, (top - bottom) / 2.0),
            radius,
        }
    }

    /// every contact point with its foot number, feet first
    fn each(&self) -> impl Iterator<Item = (Option<usize>, Vec3)> + '_ {
        self.feet
            .iter()
            .enumerate()
            .map(|(i, f)| (Some(i), *f))
            .chain(self.points.iter().map(|p| (None, *p)))
    }
}

/// contact state carried between steps (which side of a net the drone came
/// from) plus scratch space reused every step
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WorldContacts {
    /// nets holding the drone: solid index and the side (+1 or -1 along the
    /// panel's normal) it came from
    nets: Vec<(usize, f64)>,
    near: Vec<usize>,
    touches: Vec<WorldTouch>,
    net_touches: Vec<NetTouch>,
}

/// what one world step did
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WorldStep {
    /// the floor and patches part, as `step_body` reports it
    pub floor: FloorContact,
    /// everything (`surface_height` is left 0 for the caller)
    pub report: ContactReport,
}

/// one point (or the box) on one surface while the solver runs
#[derive(Clone, Copy, Debug, PartialEq)]
struct WorldTouch {
    /// world offset from the centre of mass
    r: Vec3,
    /// surface normal (out of the surface) and two tangents
    n: Vec3,
    t1: Vec3,
    t2: Vec3,
    /// wanted normal speed after the impulse
    target: f64,
    mass_n: f64,
    mass_t1: f64,
    mass_t2: f64,
    mu: f64,
    /// accumulated impulses
    normal: f64,
    f1: f64,
    f2: f64,
    ground: GroundKind,
    foot: Option<usize>,
    /// the frame box's contact (not a point)
    boxed: bool,
    /// speed into the surface when met, m/s
    approach: f64,
}

/// two unit vectors square to `n` (x and y for a floor normal)
fn tangents(n: Vec3) -> (Vec3, Vec3) {
    let helper = if n.z.abs() > 0.9 { Vec3::Y } else { Vec3::Z };
    let t1 = helper.cross(n);
    let t1 = t1 / t1.norm();
    (t1, n.cross(t1))
}

/// the body's velocities in the world frame while the solver runs, with the
/// world inverse inertia from the attitude at the start of the step (the
/// same impulse response as `RigidBody::apply_impulse`, without turning
/// vectors in and out of the body frame on every call)
struct Rig {
    v: Vec3,
    w: Vec3,
    inv_mass: f64,
    /// body axes in the world and the inverse principal moments
    axes: [Vec3; 3],
    inv_inertia: [f64; 3],
}

impl Rig {
    fn new(body: &RigidBody, m: &MassProps) -> Rig {
        let q = body.attitude;
        Rig {
            v: body.velocity,
            w: q.rotate(body.body_rates),
            inv_mass: 1.0 / m.mass,
            axes: [q.rotate(Vec3::X), q.rotate(Vec3::Y), q.rotate(Vec3::Z)],
            inv_inertia: [1.0 / m.inertia.x, 1.0 / m.inertia.y, 1.0 / m.inertia.z],
        }
    }

    /// world inverse inertia times `l`
    fn turn(&self, l: Vec3) -> Vec3 {
        let [a, b, c] = self.axes;
        let [ia, ib, ic] = self.inv_inertia;
        a * (ia * a.dot(l)) + b * (ib * b.dot(l)) + c * (ic * c.dot(l))
    }

    fn point_velocity(&self, r: Vec3) -> Vec3 {
        self.v + self.w.cross(r)
    }

    fn apply(&mut self, r: Vec3, j: Vec3) {
        self.v += j * self.inv_mass;
        self.w += self.turn(r.cross(j));
    }

    fn inverse_effective_mass(&self, r: Vec3, n: Vec3) -> f64 {
        self.inv_mass + n.dot(self.turn(r.cross(n)).cross(r))
    }

    fn store(&self, body: &mut RigidBody) {
        body.velocity = self.v;
        body.body_rates = body.attitude.rotate_inv(self.w);
    }
}

/// where a touch is and how its surface answers
struct Meet {
    r: Vec3,
    n: Vec3,
    gap: f64,
    vn: f64,
    law: SurfaceLaw,
    ground: GroundKind,
    foot: Option<usize>,
    boxed: bool,
}

impl WorldTouch {
    fn new(rig: &Rig, k: Meet, bounce_speed: f64, dt: f64) -> WorldTouch {
        let target = if k.vn < -bounce_speed {
            -k.law.restitution * k.vn
        } else {
            // just reach the surface by the end of the step (or stop if in it)
            (-k.gap / dt).min(0.0)
        };
        let (t1, t2) = tangents(k.n);
        let mass = |d| 1.0 / rig.inverse_effective_mass(k.r, d);
        WorldTouch {
            r: k.r,
            n: k.n,
            t1,
            t2,
            target,
            mass_n: mass(k.n),
            mass_t1: mass(t1),
            mass_t2: mass(t2),
            mu: k.law.friction,
            normal: 0.0,
            f1: 0.0,
            f2: 0.0,
            ground: k.ground,
            foot: k.foot,
            boxed: k.boxed,
            approach: (-k.vn).max(0.0),
        }
    }

    fn solve_normal(&mut self, rig: &mut Rig) {
        let vn = rig.point_velocity(self.r).dot(self.n);
        let total = (self.normal + (self.target - vn) * self.mass_n).max(0.0);
        rig.apply(self.r, self.n * (total - self.normal));
        self.normal = total;
    }

    fn solve_friction(&mut self, rig: &mut Rig) {
        let v = rig.point_velocity(self.r);
        let w1 = self.f1 - v.dot(self.t1) * self.mass_t1;
        let w2 = self.f2 - v.dot(self.t2) * self.mass_t2;
        let limit = self.mu * self.normal;
        let len = w1.hypot(w2);
        let (w1, w2) = if len > limit {
            (w1 * limit / len, w2 * limit / len)
        } else {
            (w1, w2)
        };
        let j = self.t1 * (w1 - self.f1) + self.t2 * (w2 - self.f2);
        rig.apply(self.r, j);
        self.f1 = w1;
        self.f2 = w2;
    }
}

/// a net holding the drone: a soft constraint on the centre of mass
#[derive(Clone, Copy, Debug, PartialEq)]
struct NetTouch {
    solid: usize,
    /// push direction (the panel normal toward the side the drone came from)
    n: Vec3,
    /// how far the hull is past the panel's plane, m
    depth: f64,
    law: NetLaw,
    impulse: f64,
    friction: Vec3,
    approach: f64,
}

impl NetTouch {
    /// the implicit spring and damper (unconditionally stable): the impulse
    /// is the spring force at the end of the step, h (k (d - h vn') - c vn')
    fn solve(&mut self, rig: &mut Rig, dt: f64) {
        let NetLaw {
            stiffness: k,
            damping: c,
            friction: mu,
        } = self.law;
        let soft = dt * (k * dt + c);
        let vn = rig.v.dot(self.n);
        let dp = (dt * k * self.depth - soft * vn - self.impulse) / (1.0 + soft * rig.inv_mass);
        let total = (self.impulse + dp).max(0.0);
        rig.apply(Vec3::ZERO, self.n * (total - self.impulse));
        self.impulse = total;
        // friction along the panel, at the centre of mass
        let v = rig.v;
        let along = v - self.n * v.dot(self.n);
        let want = self.friction - along / rig.inv_mass;
        let limit = mu * self.impulse;
        let len = want.norm();
        let want = if len > limit {
            want * (limit / len)
        } else {
            want
        };
        rig.apply(Vec3::ZERO, want - self.friction);
        self.friction = want;
    }
}

/// a net panel's plane: normal, and the two in-plane axes with their half
/// sizes (the thinnest axis of the cuboid is the normal)
fn net_plane(s: &Solid) -> Option<(Vec3, Vec3, f64, Vec3, f64)> {
    let SolidShape::Cuboid { half } = s.shape else {
        return None;
    };
    let h = Vec3::new(half.x.abs(), half.y.abs(), half.z.abs());
    let (n, u, hu, v, hv) = if h.x <= h.y && h.x <= h.z {
        (Vec3::X, Vec3::Y, h.y, Vec3::Z, h.z)
    } else if h.y <= h.z {
        (Vec3::Y, Vec3::X, h.x, Vec3::Z, h.z)
    } else {
        (Vec3::Z, Vec3::X, h.x, Vec3::Y, h.y)
    };
    let q = s.attitude;
    Some((q.rotate(n), q.rotate(u), hu, q.rotate(v), hv))
}

/// the law of a hard (non panel) solid
fn law_of(c: &Contact, kind: SolidKind) -> SurfaceLaw {
    match kind {
        SolidKind::Rigid => c.rigid,
        SolidKind::Soft => c.soft,
        // a net that isn't a panel: a dead stop with the net's friction
        SolidKind::Net { .. } => SurfaceLaw {
            restitution: 0.0,
            friction: c.net.friction,
        },
    }
}

/// world bounds of the frame box
fn hull_bounds(body: &RigidBody, hull: &Hull) -> Aabb {
    let q = body.attitude;
    let h = hull.box_half;
    let a = |v: Vec3| Vec3::new(v.x.abs(), v.y.abs(), v.z.abs());
    let e = a(q.rotate(Vec3::X * h.x)) + a(q.rotate(Vec3::Y * h.y)) + a(q.rotate(Vec3::Z * h.z));
    Aabb::around(body.position + q.rotate(hull.box_center), e)
}

/// the frame box against a solid, within `prediction`: (point on the
/// drone, normal out of the solid, distance; negative inside). cuboids by
/// parry (separating axes), poles (capsules, and cylinders by the capsule
/// inside them) in closed form, which also holds when a pole's axis is
/// deep inside the box
fn box_contact(
    body: &RigidBody,
    hull: &Hull,
    s: &Solid,
    prediction: f64,
) -> Option<(Vec3, Vec3, f64)> {
    let q = body.attitude;
    let center = body.position + q.rotate(hull.box_center);
    let at = |v: Vec3| s.position + s.attitude.rotate(v);
    match s.shape {
        SolidShape::Cuboid { .. } => {
            let pose = parry_pose(center, q);
            let h = hull.box_half;
            let frame = Cuboid::new(Vector::new(h.x, h.y, h.z));
            let (shape, solid_pose) = s.parry();
            let c =
                parry3d_f64::query::contact(&pose, &frame, &solid_pose, shape.shape(), prediction)
                    .ok()
                    .flatten()?;
            let v = |v: Vector| Vec3::new(v.x, v.y, v.z);
            let n = v(c.normal2);
            (n.norm() > 0.5).then(|| (v(c.point1), n, c.dist))
        }
        SolidShape::Capsule { a, b, radius } => {
            pole_contact(body, hull, at(a), at(b), radius.abs(), prediction)
        }
        SolidShape::Cylinder {
            radius,
            half_height,
        } => {
            // flat discs: the points cover them
            let (r, hh) = (radius.abs(), half_height.abs());
            if hh < r {
                return None;
            }
            let inner = Vec3::new(0.0, 0.0, hh - r);
            pole_contact(body, hull, at(-inner), at(inner), r, prediction)
        }
    }
}

/// the frame box against a capsule from `a` to `b` (world) of radius `r`.
/// the box's signed distance along the axis is convex, so a ternary search
/// over the part of the axis near the box finds the closest (or deepest)
/// point
fn pole_contact(
    body: &RigidBody,
    hull: &Hull,
    a: Vec3,
    b: Vec3,
    r: f64,
    prediction: f64,
) -> Option<(Vec3, Vec3, f64)> {
    let q = body.attitude;
    let center = body.position + q.rotate(hull.box_center);
    let (a, b) = (q.rotate_inv(a - center), q.rotate_inv(b - center));
    let h = hull.box_half;
    let reach = h + Vec3::new(1.0, 1.0, 1.0) * (r + prediction);
    let (t0, t1) = clip_segment(a, b - a, reach)?;
    let f = |t: f64| crate::world::box_distance(a + (b - a) * t, h).0;
    let (mut lo, mut hi) = (t0, t1);
    for _ in 0..POLE_SEARCH {
        let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if f(m1) <= f(m2) {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    let axis = a + (b - a) * ((lo + hi) / 2.0);
    let (d, n) = crate::world::box_distance(axis, h);
    if d < 0.0 {
        // the axis is inside the box: the shortest way out for the whole
        // pole, not just for its deepest point
        let (depth, push) = pole_overlap(a, b, r, h);
        let inside = Vec3::new(
            axis.x.clamp(-h.x, h.x),
            axis.y.clamp(-h.y, h.y),
            axis.z.clamp(-h.z, h.z),
        );
        return Some((center + q.rotate(inside), q.rotate(push), -depth));
    }
    let gap = d - r;
    if gap > prediction {
        return None;
    }
    let surface = axis - n * d;
    Some((center + q.rotate(surface), q.rotate(-n), gap))
}

/// separating axes of a box (half `h`, at the origin) and a capsule from
/// `a` to `b` of radius `r` that overlap: the smallest overlap and the way
/// the box has to move to end it
fn pole_overlap(a: Vec3, b: Vec3, r: f64, h: Vec3) -> (f64, Vec3) {
    let d = b - a;
    let mut best = (f64::INFINITY, Vec3::X);
    for axis in [
        Vec3::X,
        Vec3::Y,
        Vec3::Z,
        d.cross(Vec3::X),
        d.cross(Vec3::Y),
        d.cross(Vec3::Z),
    ] {
        let len = axis.norm();
        if len < 1e-9 * (1.0 + d.norm()) {
            continue;
        }
        let n = axis / len;
        let reach = n.x.abs() * h.x + n.y.abs() * h.y + n.z.abs() * h.z;
        let (pa, pb) = (a.dot(n), b.dot(n));
        let (lo, hi) = (pa.min(pb) - r, pa.max(pb) + r);
        // move the box down n until its top clears lo, or up until its bottom clears hi
        let (down, up) = (reach - lo, hi + reach);
        let (o, dir) = if down <= up { (down, -n) } else { (up, n) };
        if o < best.0 {
            best = (o, dir);
        }
    }
    best
}

/// rounds of the ternary search along a pole's axis ((2/3)^30: a few um)
const POLE_SEARCH: usize = 30;

/// the part t in 0..1 of the segment o + d t inside the box `half` around
/// the origin, None if it misses
fn clip_segment(o: Vec3, d: Vec3, half: Vec3) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (o, d, h) in [(o.x, d.x, half.x), (o.y, d.y, half.y), (o.z, d.z, half.z)] {
        if d == 0.0 {
            if o.abs() > h {
                return None;
            }
            continue;
        }
        let (u, v) = ((-h - o) / d, (h - o) / d);
        let (u, v) = if u <= v { (u, v) } else { (v, u) };
        t0 = t0.max(u);
        t1 = t1.min(v);
        if t0 > t1 {
            return None;
        }
    }
    Some((t0, t1))
}

/// a net panel and where the drone is relative to it
struct NetView {
    n: Vec3,
    /// signed distance of the centre of mass from the plane
    sd: f64,
    in_region: bool,
}

fn net_view(body: &RigidBody, hull: &Hull, s: &Solid) -> Option<NetView> {
    let (n, u, hu, v, hv) = net_plane(s)?;
    let rel = body.position - s.position;
    Some(NetView {
        n,
        sd: rel.dot(n),
        in_region: rel.dot(u).abs() <= hu + hull.radius && rel.dot(v).abs() <= hv + hull.radius,
    })
}

/// how far the hull reaches from the centre of mass along `dir` (world)
fn reach_along(body: &RigidBody, hull: &Hull, dir: Vec3) -> f64 {
    let local = body.attitude.rotate_inv(dir);
    hull.each()
        .map(|(_, p)| p.dot(local))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// one whole rigid body step in a world with course geometry: forces,
/// contacts with the floor, patches and solids, then motion
#[allow(clippy::too_many_arguments)]
pub fn step_body_world(
    body: &mut RigidBody,
    m: &MassProps,
    force: Vec3,
    torque: Vec3,
    hull: &Hull,
    c: &Contact,
    world: &World,
    state: &mut WorldContacts,
    dt: f64,
) -> WorldStep {
    body.integrate_velocities(m, force, torque, dt);
    state.touches.clear();
    state.net_touches.clear();
    let mut rig = Rig::new(body, m);
    let q = body.attitude;
    let spin = q.rotate(body.body_rates).norm();
    // how far a hull point can move this step, plus the touching slop
    let travel = (body.velocity.norm() + spin * hull.radius) * dt + SLOP;
    let floor_law = SurfaceLaw {
        restitution: c.restitution,
        friction: c.friction,
    };

    // the floor and the patches on it
    let patch_top = world.patch_top();
    for (foot, local) in hull.each() {
        let r = q.rotate(local);
        let p = body.position + r;
        if p.z > patch_top + travel {
            continue;
        }
        let g = world.floor_at(p.x, p.y);
        let gap = p.z - g.z;
        let vn = body.point_velocity(r).z;
        if gap + vn * dt >= 0.0 {
            continue;
        }
        let meet = Meet {
            r,
            n: Vec3::Z,
            gap,
            vn,
            law: floor_law,
            ground: g.kind,
            foot,
            boxed: false,
        };
        state
            .touches
            .push(WorldTouch::new(&rig, meet, c.bounce_speed, dt));
    }

    // solids near the drone
    world.solids_near(
        body.position,
        hull.radius + travel + NEAR_MARGIN,
        &mut state.near,
    );
    let frame = hull_bounds(body, hull).grown(travel);
    for k in 0..state.near.len() {
        let i = state.near[k];
        let s = &world.solids()[i];
        if s.net_probability().is_some() && net_plane(s).is_some() {
            continue;
        }
        let law = law_of(c, s.kind);
        let bounds = world.solid_bounds(i).grown(travel);
        for (foot, local) in hull.each() {
            let r = q.rotate(local);
            let p = body.position + r;
            if !bounds.contains(p) {
                continue;
            }
            let (gap, n) = s.distance(p);
            let vn = body.point_velocity(r).dot(n);
            if gap + vn * dt >= 0.0 {
                continue;
            }
            let meet = Meet {
                r,
                n,
                gap,
                vn,
                law,
                ground: GroundKind::Solid(i),
                foot,
                boxed: false,
            };
            state
                .touches
                .push(WorldTouch::new(&rig, meet, c.bounce_speed, dt));
        }
        // the frame box: poles, rings and edges between the points
        if frame.overlaps(&bounds)
            && let Some((at, n, gap)) = box_contact(body, hull, s, travel)
        {
            let r = at - body.position;
            let vn = body.point_velocity(r).dot(n);
            if gap + vn * dt < 0.0 {
                let meet = Meet {
                    r,
                    n,
                    gap,
                    vn,
                    law,
                    ground: GroundKind::Solid(i),
                    foot: None,
                    boxed: true,
                };
                state
                    .touches
                    .push(WorldTouch::new(&rig, meet, c.bounce_speed, dt));
            }
        }
    }

    nets(body, hull, c, world, state);

    if !state.touches.is_empty() || !state.net_touches.is_empty() {
        for _ in 0..SOLVER_ROUNDS {
            for t in state.touches.iter_mut() {
                t.solve_normal(&mut rig);
                t.solve_friction(&mut rig);
            }
            for t in state.net_touches.iter_mut() {
                t.solve(&mut rig, dt);
            }
        }
        rig.store(body);
    }
    let mut out = report(world, state);
    body.integrate_positions(m, dt);
    push_out(body, hull, world, state);
    for (i, f) in hull.feet.iter().enumerate() {
        out.report.feet[i] = body.position + body.attitude.rotate(*f);
    }
    out
}

/// the nets: keep holding the ones that hold the drone, catch it with new
/// ones, and add a soft constraint for each it is pressed into
fn nets(body: &RigidBody, hull: &Hull, c: &Contact, world: &World, state: &mut WorldContacts) {
    // nets already holding, wherever the drone is now
    let mut k = 0;
    while k < state.nets.len() {
        let (i, side) = state.nets[k];
        let view = world.solids().get(i).and_then(|s| net_view(body, hull, s));
        match view {
            Some(v) if v.in_region && side * v.sd <= hull.radius + 2.0 * NEAR_MARGIN => k += 1,
            _ => {
                state.nets.remove(k);
            }
        }
    }
    // new ones within reach
    for k in 0..state.near.len() {
        let i = state.near[k];
        let s = &world.solids()[i];
        if s.net_probability().is_none() || state.nets.iter().any(|(j, _)| *j == i) {
            continue;
        }
        let Some(v) = net_view(body, hull, s) else {
            continue;
        };
        if !v.in_region || v.sd.abs() > hull.radius + NEAR_MARGIN {
            continue;
        }
        let side = if v.sd > 0.0 {
            1.0
        } else if v.sd < 0.0 || body.velocity.dot(v.n) > 0.0 {
            -1.0
        } else {
            1.0
        };
        state.nets.push((i, side));
    }
    for &(i, side) in &state.nets {
        let Some(v) = net_view(body, hull, &world.solids()[i]) else {
            continue;
        };
        let push = v.n * side;
        let depth = reach_along(body, hull, -push) - side * v.sd;
        if depth <= 0.0 {
            continue;
        }
        state.net_touches.push(NetTouch {
            solid: i,
            n: push,
            depth,
            law: c.net,
            impulse: 0.0,
            friction: Vec3::ZERO,
            approach: (-body.velocity.dot(push)).max(0.0),
        });
    }
}

/// the report of the touches just solved (feet positions filled after the move)
fn report(world: &World, state: &WorldContacts) -> WorldStep {
    let mut out = WorldStep::default();
    let r = &mut out.report;
    let mut ids = [0 as ElementId; 64];
    let mut n_ids = 0;
    let mut add = |id: Option<ElementId>| {
        if let Some(id) = id
            && !ids[..n_ids].contains(&id)
            && n_ids < ids.len()
        {
            ids[n_ids] = id;
            n_ids += 1;
        }
    };
    // weight carried per surface, for the support
    let mut carried: [(GroundKind, f64); 16] = [(GroundKind::Floor, 0.0); 16];
    let mut n_carried = 0;
    for t in &state.touches {
        let on_floor = matches!(t.ground, GroundKind::Floor | GroundKind::Patch(_));
        if on_floor {
            out.floor.touching = true;
            out.floor.impact_speed = out.floor.impact_speed.max(t.approach);
            r.floor = true;
        }
        r.impact_speed = r.impact_speed.max(t.approach);
        if let Some(f) = t.foot {
            r.feet_down[f] = true;
        }
        add(world.element_of(t.ground));
        if t.n.z >= SUPPORT_NZ {
            let up = t.normal * t.n.z;
            let room = n_carried < carried.len();
            match carried[..n_carried]
                .iter_mut()
                .find(|(g, _)| *g == t.ground)
            {
                Some((_, w)) => *w += up,
                None if room => {
                    carried[n_carried] = (t.ground, up);
                    n_carried += 1;
                }
                None => {}
            }
        }
    }
    for t in &state.net_touches {
        r.net = true;
        r.impact_speed = r.impact_speed.max(t.approach);
        add(world.solids()[t.solid].element);
    }
    ids[..n_ids].sort_unstable();
    for (slot, id) in r.elements.iter_mut().zip(&ids[..n_ids]) {
        *slot = Some(*id);
    }
    // the first surface with the most weight on it
    let mut best: Option<(GroundKind, f64)> = None;
    for &(g, w) in &carried[..n_carried] {
        if best.is_none_or(|(_, b)| w > b) {
            best = Some((g, w));
        }
    }
    r.support = best.and_then(|(g, _)| support_of(world, g));
    out
}

/// what a ground means as support
pub fn support_of(world: &World, g: GroundKind) -> Option<Support> {
    match g {
        GroundKind::Floor => Some(Support::Floor),
        GroundKind::Patch(_) => Some(world.element_of(g).map_or(Support::Floor, Support::Element)),
        GroundKind::Solid(_) => world.element_of(g).map(Support::Element),
    }
}

/// leftover penetration: out of each touched solid (capped), then up out
/// of the floor
fn push_out(body: &mut RigidBody, hull: &Hull, world: &World, state: &WorldContacts) {
    let mut last: Option<usize> = None;
    for t in &state.touches {
        let GroundKind::Solid(i) = t.ground else {
            continue;
        };
        if last == Some(i) {
            continue;
        }
        last = Some(i);
        let s = &world.solids()[i];
        let bounds = world.solid_bounds(i);
        let (mut deepest, mut dir) = (0.0, Vec3::ZERO);
        for (_, local) in hull.each() {
            let p = body.position + body.attitude.rotate(local);
            if !bounds.contains(p) {
                continue;
            }
            let (d, n) = s.distance(p);
            if d < deepest {
                (deepest, dir) = (d, n);
            }
        }
        let boxed = state
            .touches
            .iter()
            .any(|u| u.boxed && u.ground == t.ground);
        if boxed
            && let Some((_, n, d)) = box_contact(body, hull, s, 0.0)
            && d < deepest
        {
            (deepest, dir) = (d, n);
        }
        if deepest < 0.0 {
            body.position += dir * (-deepest).min(MAX_PUSH);
        }
    }
    let patch_top = world.patch_top();
    let mut lowest: f64 = 0.0;
    for (_, local) in hull.each() {
        let p = body.position + body.attitude.rotate(local);
        if p.z > patch_top {
            continue;
        }
        lowest = lowest.min(p.z - world.floor_at(p.x, p.y).z);
    }
    if lowest < 0.0 {
        body.position.z -= lowest;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::STANDARD_GRAVITY as G;
    use crate::math::Quat;

    const DT: f64 = 0.001;

    struct Setup {
        m: MassProps,
        feet: [Vec3; 4],
        c: Contact,
        cg: f64,
    }

    fn setup() -> Setup {
        let p = Profile::cde_default();
        Setup {
            m: MassProps {
                mass: p.airframe.mass,
                inertia: p.airframe.inertia,
            },
            feet: foot_points(&p),
            c: p.contact.clone(),
            cg: p.airframe.cg_height,
        }
    }

    fn fall(s: &Setup, b: &mut RigidBody, seconds: f64) -> Vec<FloorContact> {
        let gravity = Vec3::new(0.0, 0.0, -s.m.mass * G);
        (0..(seconds / DT).round() as usize)
            .map(|_| step_body(b, &s.m, gravity, Vec3::ZERO, &s.feet, &s.c, DT))
            .collect()
    }

    #[test]
    fn feet_sit_under_the_motors() {
        let p = Profile::cde_default();
        let f = foot_points(&p);
        let a = p.motors.arm_offset;
        assert_eq!(f[0], Vec3::new(a, -a, -p.airframe.cg_height));
        assert_eq!(f[2], Vec3::new(-a, a, -p.airframe.cg_height));
    }

    #[test]
    fn a_resting_drone_stays_put() {
        let s = setup();
        let start = Vec3::new(0.3, -0.2, s.cg);
        let mut b = RigidBody::at_rest(start);
        let contacts = fall(&s, &mut b, 10.0);
        assert!(contacts.iter().all(|c| c.touching));
        // the iterative solver leaves residuals around 1e-9 m over the 10 s
        assert!(
            (b.position - start).norm() < 1e-6,
            "moved to {:?}",
            b.position
        );
        assert!(b.velocity.norm() < 1e-6 && b.body_rates.norm() < 1e-6);
        assert!((b.attitude.w - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_drop_bounces_with_the_restitution() {
        let s = setup();
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, s.cg + 0.5));
        let mut impact = 0.0;
        let mut rebound: f64 = 0.0;
        let gravity = Vec3::new(0.0, 0.0, -s.m.mass * G);
        for _ in 0..1000 {
            let c = step_body(&mut b, &s.m, gravity, Vec3::ZERO, &s.feet, &s.c, DT);
            if c.impact_speed > 0.0 && impact == 0.0 {
                impact = c.impact_speed;
                rebound = b.velocity.z;
                break;
            }
        }
        let free = (2.0 * G * 0.5f64).sqrt();
        assert!((impact - free).abs() < 0.02, "impact {impact} vs {free}");
        assert!(
            (rebound / impact - s.c.restitution).abs() < 0.01,
            "rebound {rebound}"
        );
        // and it settles again
        fall(&s, &mut b, 2.0);
        assert!(b.velocity.norm() < 1e-6 && (b.position.z - s.cg).abs() < 1e-6);
    }

    #[test]
    fn friction_stops_a_slide() {
        let s = setup();
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, s.cg));
        b.velocity = Vec3::new(1.0, 0.0, 0.0);
        fall(&s, &mut b, 1.0);
        let expect = 1.0 / (2.0 * s.c.friction * G);
        assert!(b.velocity.norm() < 1e-6);
        assert!(
            (b.position.x - expect).abs() / expect < 0.05,
            "slid {}",
            b.position.x
        );
    }

    #[test]
    fn a_tilted_drop_settles_on_its_feet() {
        let s = setup();
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, 0.2));
        b.attitude = Quat::from_euler(0.35, -0.2, 1.0);
        fall(&s, &mut b, 3.0);
        let (roll, pitch, _) = b.attitude.to_euler();
        assert!(
            roll.abs() < 1e-3 && pitch.abs() < 1e-3,
            "roll {roll} pitch {pitch}"
        );
        assert!((b.position.z - s.cg).abs() < 1e-4);
        assert!(b.velocity.norm() < 1e-4 && b.body_rates.norm() < 1e-3);
    }

    #[test]
    fn no_contact_in_the_air() {
        let s = setup();
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, 1.0));
        let c = fall(&s, &mut b, 0.1);
        assert!(c.iter().all(|c| !c.touching && c.impact_speed == 0.0));
    }

    // ------------------------------------------------------------ M5 world

    use crate::world::{FloorPatch, PatchShape, Solid, SolidKind, SolidShape, World};

    struct Course {
        s: Setup,
        hull: Hull,
        c: Contact,
        state: WorldContacts,
    }

    fn course() -> Course {
        let p = Profile::cde_default();
        Course {
            s: setup(),
            hull: Hull::from_profile(&p),
            c: p.contact.clone(),
            state: WorldContacts::default(),
        }
    }

    fn run(
        k: &mut Course,
        w: &World,
        b: &mut RigidBody,
        force: Vec3,
        seconds: f64,
    ) -> Vec<WorldStep> {
        (0..(seconds / DT).round() as usize)
            .map(|_| {
                step_body_world(
                    b,
                    &k.s.m,
                    force,
                    Vec3::ZERO,
                    &k.hull,
                    &k.c,
                    w,
                    &mut k.state,
                    DT,
                )
            })
            .collect()
    }

    fn run_g(k: &mut Course, w: &World, b: &mut RigidBody, seconds: f64) -> Vec<WorldStep> {
        let g = weight(&k.s.m);
        run(k, w, b, g, seconds)
    }

    fn weight(m: &MassProps) -> Vec3 {
        Vec3::new(0.0, 0.0, -m.mass * G)
    }

    /// a world with course geometry far away, so the full contact model runs
    fn far_course() -> World {
        let mut w = World::default();
        w.add_solid(Solid::new(
            SolidShape::Cuboid {
                half: Vec3::new(0.1, 0.1, 0.1),
            },
            Vec3::new(50.0, 0.0, 0.1),
            Quat::IDENTITY,
            SolidKind::Rigid,
        ));
        w
    }

    fn cube_at(x: f64, height: f64, id: u32) -> Solid {
        Solid::new(
            SolidShape::Cuboid {
                half: Vec3::new(0.2, 0.2, height / 2.0),
            },
            Vec3::new(x, 0.0, height / 2.0),
            Quat::IDENTITY,
            SolidKind::Rigid,
        )
        .with_element(id)
    }

    #[test]
    fn the_hull_is_the_frame_box_from_the_clearance_up() {
        let p = Profile::cde_default();
        let h = Hull::from_profile(&p);
        let cg = p.airframe.cg_height;
        assert_eq!(h.feet, foot_points(&p));
        let lowest = h.points.iter().map(|q| q.z).fold(f64::INFINITY, f64::min);
        let highest = h
            .points
            .iter()
            .map(|q| q.z)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((lowest - (p.contact.hull_clearance - cg)).abs() < 1e-12);
        assert!((highest - (p.airframe.size.z - cg)).abs() < 1e-12);
        assert!((h.box_half.x - p.airframe.size.x / 2.0).abs() < 1e-12);
        assert!(h.radius > 0.09 && h.radius < 0.11, "{}", h.radius);
        // the feet are the lowest points
        assert!(h.feet.iter().all(|f| f.z < lowest));
    }

    #[test]
    fn on_the_floor_the_course_model_matches_the_m1_floor() {
        let mut k = course();
        let w = far_course();
        let start = Vec3::new(0.3, -0.2, k.s.cg);
        let mut b = RigidBody::at_rest(start);
        let steps = run_g(&mut k, &w, &mut b, 5.0);
        assert!(steps.iter().all(|s| s.floor.touching && s.report.floor));
        assert!((b.position - start).norm() < 1e-6, "{:?}", b.position);
        let last = steps.last().unwrap().report;
        assert_eq!(last.support, Some(Support::Floor));
        assert_eq!(last.feet_down, [true; 4]);
        assert_eq!(last.elements, [None; MAX_TOUCHED]);
        // a drop bounces as on the M1 floor
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, k.s.cg + 0.5));
        let mut m1 = b;
        for _ in 0..2000 {
            step_body_world(
                &mut b,
                &k.s.m,
                weight(&k.s.m),
                Vec3::ZERO,
                &k.hull,
                &k.c,
                &w,
                &mut k.state,
                DT,
            );
            step_body(
                &mut m1,
                &k.s.m,
                weight(&k.s.m),
                Vec3::ZERO,
                &k.s.feet,
                &k.s.c,
                DT,
            );
        }
        assert!(
            (b.position - m1.position).norm() < 1e-9,
            "{:?} vs {:?}",
            b.position,
            m1.position
        );
    }

    #[test]
    fn a_drone_rests_on_a_cube_top_and_names_it() {
        let mut k = course();
        let mut w = World::default();
        w.add_solid(cube_at(0.0, 0.5, 7));
        let start = Vec3::new(0.02, -0.01, 0.5 + k.s.cg);
        let mut b = RigidBody::at_rest(start);
        let steps = run_g(&mut k, &w, &mut b, 5.0);
        assert!((b.position - start).norm() < 1e-6, "{:?}", b.position);
        assert!(b.velocity.norm() < 1e-6);
        let r = steps.last().unwrap().report;
        assert!(!r.floor);
        assert_eq!(r.support, Some(Support::Element(7)));
        assert_eq!(r.elements[0], Some(7));
        assert_eq!(r.feet_down, [true; 4]);
        // and dropped onto it, it bounces with the rigid restitution
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, 0.5 + k.s.cg + 0.3));
        let mut bounce = None;
        for _ in 0..400 {
            let s = step_body_world(
                &mut b,
                &k.s.m,
                weight(&k.s.m),
                Vec3::ZERO,
                &k.hull,
                &k.c,
                &w,
                &mut k.state,
                DT,
            );
            if s.report.impact_speed > 1.0 {
                bounce = Some((s.report.impact_speed, b.velocity.z));
                break;
            }
        }
        let (impact, up) = bounce.expect("hits the top");
        assert!(
            (impact - (2.0 * G * 0.3f64).sqrt()).abs() < 0.02,
            "{impact}"
        );
        assert!((up / impact - k.c.rigid.restitution).abs() < 0.01, "{up}");
    }

    #[test]
    fn upside_down_it_rests_on_its_top() {
        let mut k = course();
        let w = far_course();
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, 0.2));
        b.attitude = Quat::from_euler(std::f64::consts::PI, 0.0, 0.3);
        run_g(&mut k, &w, &mut b, 3.0);
        let p = Profile::cde_default();
        let top = p.airframe.size.z - k.s.cg;
        assert!((b.position.z - top).abs() < 1e-4, "{:?}", b.position);
        assert!(b.velocity.norm() < 1e-4);
        let (roll, _, _) = b.attitude.to_euler();
        assert!((roll.abs() - std::f64::consts::PI).abs() < 1e-3, "{roll}");
    }

    #[test]
    fn a_pole_through_the_frame_is_pushed_out_not_through() {
        let k = course();
        // a vertical pole 3 cm into the frame's +y side
        let b = RigidBody::at_rest(Vec3::new(0.0, 0.0, 1.0));
        let y = k.hull.box_half.y - 0.03;
        let (at, n, gap) = pole_contact(
            &b,
            &k.hull,
            Vec3::new(0.0, y, 0.0),
            Vec3::new(0.0, y, 2.0),
            0.01,
            0.0,
        )
        .unwrap();
        assert!((gap + 0.04).abs() < 1e-6, "{gap}");
        assert!((n + Vec3::Y).norm() < 1e-6, "{n:?}");
        // on the pole's axis, inside the frame (the lever arm along the push
        // doesn't matter)
        assert!((at.y - y).abs() < 1e-6, "{at:?}");
        // and one that misses
        let far = pole_contact(
            &b,
            &k.hull,
            Vec3::new(0.0, 0.3, 0.0),
            Vec3::new(0.0, 0.3, 2.0),
            0.01,
            0.001,
        );
        assert!(far.is_none());
    }

    #[test]
    fn a_side_hit_on_a_pole_bounces_and_soft_fabric_barely_does() {
        for (kind, e) in [(SolidKind::Rigid, 0.3), (SolidKind::Soft, 0.05)] {
            let mut k = course();
            let mut w = World::default();
            w.add_solid(Solid::new(
                SolidShape::Capsule {
                    a: Vec3::new(0.0, 0.0, -1.0),
                    b: Vec3::new(0.0, 0.0, 1.0),
                    radius: 0.0127,
                },
                Vec3::new(0.0, 0.5, 1.0),
                Quat::IDENTITY,
                kind,
            ));
            let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.3, 1.0));
            b.velocity = Vec3::new(0.0, 2.5, 0.0);
            let steps = run(&mut k, &w, &mut b, Vec3::ZERO, 0.2);
            assert!(steps.iter().any(|s| s.report.impact_speed > 2.4));
            assert!(
                (b.velocity.y / -2.5 - e).abs() < 0.03,
                "{kind:?}: {:?}",
                b.velocity
            );
            assert!(b.position.y < 0.5 - 0.0127 - 0.06, "{:?}", b.position);
        }
    }

    #[test]
    fn a_net_holds_the_side_the_drone_came_from() {
        let mut k = course();
        let mut w = World::default();
        w.add_solid(
            Solid::new(
                SolidShape::Cuboid {
                    half: Vec3::new(0.002, 2.0, 1.0),
                },
                Vec3::new(1.0, 0.0, 1.0),
                Quat::IDENTITY,
                SolidKind::Net {
                    hit_probability: 0.1,
                },
            )
            .with_element(40),
        );
        let mut b = RigidBody::at_rest(Vec3::new(0.5, 0.0, 1.0));
        b.velocity = Vec3::new(2.5, 0.0, 0.0);
        let mut deepest: f64 = 0.0;
        let mut netted = false;
        for _ in 0..1500 {
            let s = step_body_world(
                &mut b,
                &k.s.m,
                Vec3::ZERO,
                Vec3::ZERO,
                &k.hull,
                &k.c,
                &w,
                &mut k.state,
                DT,
            );
            netted |= s.report.net && s.report.elements[0] == Some(40);
            deepest = deepest.max(b.position.x);
        }
        assert!(netted);
        // the hull meets the plane with its centre a half width before it
        let stretch = deepest - (1.0 - k.hull.box_half.x);
        assert!(stretch > 0.05 && stretch < 0.2, "{stretch}");
        // the centre went past the plane and still came back
        assert!(deepest > 1.0, "{deepest}");
        assert!(
            b.position.x < 1.0 - k.hull.box_half.x + 0.01,
            "{:?}",
            b.position
        );
        assert!(b.velocity.x <= 0.0);
    }

    #[test]
    fn a_patch_is_a_step_on_the_floor() {
        let mut k = course();
        let mut w = World::default();
        w.add_patch(FloorPatch {
            shape: PatchShape::Disc {
                center: Vec3::ZERO,
                radius: 0.5,
            },
            thickness: 0.006,
            color: None,
            flow_texture: None,
            ir_reflectivity: None,
            element: Some(11),
        });
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, k.s.cg + 0.1));
        let steps = run_g(&mut k, &w, &mut b, 2.0);
        assert!(
            (b.position.z - (0.006 + k.s.cg)).abs() < 1e-6,
            "{:?}",
            b.position
        );
        let r = steps.last().unwrap().report;
        assert!(r.floor);
        assert_eq!(r.support, Some(Support::Element(11)));
        assert_eq!(r.elements[0], Some(11));
    }
}
