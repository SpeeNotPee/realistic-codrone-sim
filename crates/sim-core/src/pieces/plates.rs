//! switch plates (1 dof hinges), the blocks their wires pull and the bean
//! bags that ride on them.
//!
//! a plate turns about its pivot pipe (an axis across the plate through its
//! middle). its angle phi is measured from rest; the slope of the +x end is
//! alpha = alpha_rest + dir phi. torques about the axis: the plate's weight
//! (centre of mass `com_above_pivot` over the axis, so a tilted plate wants
//! to fall further), bean bags pressing on it, the wake's pressure
//! (rho (u.n)|u.n| per area over a 6 x 2 grid), the drone's hull (penalty
//! contact) and the wire. Coulomb friction in the pivot, end stops with a
//! small bounce.
//!
//! low switch: at rest the end over its track lies on it (closing the
//! track); tipping it over its balance point drops the other end on the
//! floor and lifts this one off: the track stays open until it is tipped
//! back. high switch: level at rest on its level plate, held there by the
//! tension wire; pushing the bean bag end (+x) down lifts the wire end (-x),
//! which drags the block off track 4, and the bean bag slides off once the
//! slope beats its friction.

use super::hull::{Hull, penalty};
use super::params::PieceParams;
use super::track::ChannelFit;
use super::wake::Wake;
use super::{
    Bag, BagState, BeanBagSetup, Block, BlockSetup, Gate, Pieces, Reaction, Switch, SwitchKind,
    SwitchSetup, Wire,
};
use crate::math::{Quat, Vec3};

const G: f64 = 9.806_65;

/// wake pressure grid on a plate
const GRID_U: usize = 6;
const GRID_V: usize = 2;

impl Switch {
    fn alpha(&self) -> f64 {
        self.alpha_rest + self.dir * self.phi
    }

    /// along the plate (x), along the pivot axis (y), the plate's upward
    /// normal (n), world
    pub(super) fn frame(&self) -> (Vec3, Vec3, Vec3) {
        let a = self.alpha();
        let (cy, sy) = (self.yaw.cos(), self.yaw.sin());
        let xh = Vec3::new(cy, sy, 0.0);
        let yh = Vec3::new(-sy, cy, 0.0);
        let (ca, sa) = (a.cos(), a.sin());
        (xh * ca + Vec3::Z * sa, yh, Vec3::Z * ca - xh * sa)
    }

    pub(super) fn attitude(&self) -> Quat {
        Quat::from_euler(0.0, -self.alpha(), self.yaw)
    }

    /// velocity of a point on the plate
    fn point_velocity(&self, point: Vec3) -> Vec3 {
        let (_, y, _) = self.frame();
        (y * (-self.dir * self.omega)).cross(point - self.pivot)
    }
}

impl Pieces {
    pub(super) fn new_block(&self, b: &BlockSetup) -> Block {
        let mut crossing = None;
        let mut best = f64::MAX;
        for (i, t) in self.tracks.iter().enumerate() {
            if let Some((s, _, dist)) = t.path.project(b.center.x, b.center.y)
                && dist < 0.5 * b.length
                && dist < best
            {
                best = dist;
                crossing = Some((i, s));
            }
        }
        Block {
            pos: Vec3::new(b.center.x, b.center.y, b.center.z),
            vel: Vec3::ZERO,
            yaw: b.yaw,
            length: b.length,
            width: b.width,
            height: b.height,
            mass: b.mass.max(1e-3),
            crossing,
            blocking: crossing.is_some(),
        }
    }

    pub(super) fn new_switch(&self, s: &SwitchSetup, p: &PieceParams, ball_radius: f64) -> Switch {
        let length = s.plate_length.max(0.01);
        let width = s.plate_width.max(0.01);
        let area = 0.9 * length * width;
        let mass = p.plate.areal_density * area;
        let c = p.plate.com_above_pivot;
        let inertia = mass * (length * length + p.plate.thickness.powi(2)) / 12.0
            + (mass + p.plate.pipe_mass) * c * c;
        let (cy, sy) = (s.yaw.cos(), s.yaw.sin());
        let xh = Vec3::new(cy, sy, 0.0);
        let mut sw = Switch {
            kind: s.kind,
            pivot: s.base,
            yaw: s.yaw,
            length,
            width,
            alpha_rest: s.rest_angle,
            dir: -1.0,
            travel: s.travel.max(0.0),
            phi: 0.0,
            omega: 0.0,
            accel: 0.0,
            inertia: inertia.max(1e-6),
            mass,
            thickness: p.plate.thickness,
            gate: None,
            wire: None,
            loads: Vec::new(),
        };
        match s.kind {
            SwitchKind::High => {
                sw.pivot = s.base + Vec3::new(0.0, 0.0, s.height);
            }
            SwitchKind::Low => {
                sw.pivot = s.base + Vec3::new(0.0, 0.0, s.height);
                let rest = s.rest_angle.abs();
                // which half of the plate lies over a track (the horizontal
                // footprint is the same whichever end is down)
                let mut found: Option<(f64, usize, f64, f64)> = None;
                for side in [-1.0, 1.0] {
                    for k in 0..=24 {
                        let h = side * 0.5 * length * rest.cos() * k as f64 / 24.0;
                        let q = s.base + xh * h;
                        for (ti, t) in self.tracks.iter().enumerate() {
                            if let Some((ts, _, dist)) = t.path.project(q.x, q.y)
                                && dist <= 0.5 * t.path.width
                                && found.is_none_or(|f| dist < f.3)
                            {
                                found = Some((side, ti, ts, dist));
                                sw.gate = Some(Gate {
                                    track: ti,
                                    s: ts,
                                    reach: h,
                                    clear: 0.0,
                                    half: ball_radius,
                                });
                            }
                        }
                    }
                }
                if let (Some((side, ti, ts, _)), Some(g)) = (found, sw.gate.as_mut()) {
                    // the end over the track is down at rest, tipping lifts it
                    sw.alpha_rest = -side * rest;
                    sw.dir = side;
                    let t = &self.tracks[ti];
                    let fit =
                        ChannelFit::new(t.path.width, t.path.depth, ball_radius, p.ball.track_base);
                    let (zb, _) = t.path.base(ts);
                    g.clear = zb + fit.rest + ball_radius;
                } else {
                    sw.alpha_rest = rest;
                }
            }
        }
        sw
    }

    pub(super) fn attach_wire(&mut self, switch: usize, block: usize, p: &PieceParams) {
        let sw = &self.switches[switch];
        let (x, _, _) = sw.frame();
        let u = -(0.5 * sw.length - p.high_switch.wire_inset);
        let at = sw.pivot + x * u;
        let b = &self.blocks[block];
        let eye = b.pos + Vec3::new(0.0, 0.0, b.height);
        let rest = ((eye - at).norm()
            - p.high_switch.wire_pretension / p.high_switch.wire_stiffness)
            .max(0.01);
        self.switches[switch].wire = Some(Wire {
            block,
            u,
            rest,
            tension: 0.0,
            pull: Vec3::ZERO,
        });
    }

    pub(super) fn new_bag(&self, b: &BeanBagSetup, p: &PieceParams) -> Bag {
        let mut bag = Bag {
            state: BagState::Loose,
            u: 0.0,
            v: 0.0,
            du: 0.0,
            dv: 0.0,
            size: b.size.max(0.01),
            thickness: b.thickness.max(0.001),
            mass: b.mass.max(1e-4),
            pos: b.position,
            yaw: b.yaw,
        };
        if let Some(i) = b.on.filter(|i| *i < self.switches.len()) {
            bag.state = BagState::OnPlate(i);
            bag.u = p.high_switch.bag_offset.min(0.5 * self.switches[i].length);
            bag.yaw = 0.0;
            bag.pos = self.bag_centre(&bag, i, p);
        }
        bag
    }

    fn bag_centre(&self, bag: &Bag, i: usize, p: &PieceParams) -> Vec3 {
        let sw = &self.switches[i];
        let (x, y, n) = sw.frame();
        sw.pivot + x * bag.u + y * bag.v + n * (0.5 * (p.plate.thickness + bag.thickness))
    }

    pub(super) fn gate_closed(&self, i: usize) -> bool {
        let sw = &self.switches[i];
        let Some(g) = sw.gate else {
            return false;
        };
        let a = sw.alpha();
        let cos = a.cos();
        let end = 0.5 * sw.length * cos;
        if g.reach.abs() - g.half > end {
            return false;
        }
        // lowest point of the plate over the ball's path
        let h = g.reach.signum() * g.reach.abs().min(end);
        let under = sw.pivot.z + h * a.tan() - 0.5 * sw.thickness / cos.max(0.1);
        under < g.clear
    }

    pub(super) fn step_switches(
        &mut self,
        p: &PieceParams,
        wake: &Wake,
        hull: &Hull,
        dt: f64,
        reaction: &mut Reaction,
    ) {
        let t_half = 0.5 * p.plate.thickness;
        for i in 0..self.switches.len() {
            let sw = &self.switches[i];
            let (x, y, n) = sw.frame();
            let pivot = sw.pivot;
            let mut torque = 0.0;
            let push = |at: Vec3, f: Vec3| (at - pivot).cross(f).dot(y);
            // the plate's weight, its centre of mass over the axis
            torque += push(
                pivot + n * p.plate.com_above_pivot,
                Vec3::new(0.0, 0.0, -sw.mass * G),
            );
            for &(u, load) in &sw.loads {
                torque += push(pivot + x * u + n * t_half, -n * load);
            }
            // the wake pressing on the top (or bottom)
            if wake.active() && self.plate_in_wake(i, wake) {
                let da = sw.length * sw.width / (GRID_U * GRID_V) as f64;
                let rho = wake.density();
                for a in 0..GRID_U {
                    let u = sw.length * ((a as f64 + 0.5) / GRID_U as f64 - 0.5);
                    for b in 0..GRID_V {
                        let v = sw.width * ((b as f64 + 0.5) / GRID_V as f64 - 0.5);
                        let at = pivot + x * u + y * v + n * t_half;
                        let un = wake.velocity(&p.wake, at).dot(n);
                        if un != 0.0 {
                            torque += push(at, n * (rho * un * un.abs() * da));
                        }
                    }
                }
            }
            // the drone's hull
            if hull.near(pivot, 0.5 * sw.length + 0.05) {
                for (at, on_drone) in plate_touches(sw, hull, p) {
                    reaction.add(at, on_drone, hull.centre);
                    torque += push(at, -on_drone);
                }
            }
            // the wire
            let mut wire = sw.wire;
            if let Some(w) = wire.as_mut() {
                let at = pivot + x * w.u;
                let blk = &self.blocks[w.block];
                let eye = blk.pos + Vec3::new(0.0, 0.0, blk.height);
                let d = eye - at;
                let dist = d.norm();
                let stretch = dist - w.rest;
                if stretch > 0.0 && dist > 1e-9 {
                    let dir = d / dist;
                    let rate = dir.dot(blk.vel - sw.point_velocity(at));
                    let tension = (p.high_switch.wire_stiffness * stretch
                        + p.high_switch.wire_damping * rate)
                        .max(0.0);
                    torque += push(at, dir * tension);
                    w.tension = tension;
                    w.pull = -dir * tension;
                } else {
                    w.tension = 0.0;
                    w.pull = Vec3::ZERO;
                }
            }
            let sw = &mut self.switches[i];
            sw.wire = wire;
            sw.loads.clear();
            let accel = -sw.dir * torque / sw.inertia;
            sw.accel = accel;
            // resting on a stop and pushed into it: stays
            if (sw.phi <= 0.0 && sw.omega <= 0.0 && accel <= 0.0)
                || (sw.phi >= sw.travel && sw.omega >= 0.0 && accel >= 0.0)
            {
                sw.omega = 0.0;
                sw.accel = 0.0;
                continue;
            }
            let mut w = sw.omega + accel * dt;
            let lose = p.plate.pivot_friction / sw.inertia * dt;
            w = if w.abs() <= lose {
                0.0
            } else {
                w - lose * w.signum()
            };
            sw.omega = w;
            sw.phi += w * dt;
            let e = p.plate.stop_restitution;
            if sw.phi < 0.0 {
                sw.phi = 0.0;
                sw.omega = if sw.omega < -0.05 { -e * sw.omega } else { 0.0 };
            } else if sw.phi > sw.travel {
                sw.phi = sw.travel;
                sw.omega = if sw.omega > 0.05 { -e * sw.omega } else { 0.0 };
            }
        }
    }

    /// could the wake reach this plate (it's below the rotors and near the
    /// jets' cone)?
    fn plate_in_wake(&self, i: usize, wake: &Wake) -> bool {
        let sw = &self.switches[i];
        let c = wake.centre();
        let gap = c.z - sw.pivot.z;
        if gap < -0.5 * sw.length {
            return false;
        }
        let side = (sw.pivot - c).horizontal().norm();
        side < 0.5 * sw.length + wake.footprint() + 0.3 * gap.max(0.0) + 0.05
    }

    pub(super) fn step_blocks(&mut self, p: &PieceParams, dt: f64) {
        for bi in 0..self.blocks.len() {
            let mut pull = Vec3::ZERO;
            for sw in &self.switches {
                if let Some(w) = sw.wire.filter(|w| w.block == bi) {
                    pull += w.pull;
                }
            }
            let b = &mut self.blocks[bi];
            let normal = (b.mass * G - pull.z).max(0.0);
            let drive = pull.horizontal();
            let resting = b.vel == Vec3::ZERO;
            if !(resting && drive.norm() <= p.block.static_friction * normal) {
                let mut v = b.vel + drive / b.mass * dt;
                let speed = v.norm();
                let lose = p.block.kinetic_friction * normal / b.mass * dt;
                v = if speed <= lose {
                    Vec3::ZERO
                } else {
                    v * (1.0 - lose / speed)
                };
                b.vel = v;
                b.pos += v * dt;
            }
            if let Some((t, s)) = b.crossing {
                b.blocking = block_covers(b, &self.tracks[t].path, s);
            }
        }
    }

    pub(super) fn step_bags(
        &mut self,
        p: &PieceParams,
        wake: &Wake,
        hull: &Hull,
        dt: f64,
        reaction: &mut Reaction,
    ) {
        let rho = wake.density();
        for bi in 0..self.bags.len() {
            let BagState::OnPlate(si) = self.bags[bi].state else {
                continue;
            };
            let sw = &self.switches[si];
            let (x, y, n) = sw.frame();
            let bag = &self.bags[bi];
            let centre = self.bag_centre(bag, si, p);
            let r = centre - sw.pivot;
            // rate and acceleration of the plate about its axis (world y)
            let w = -sw.dir * sw.omega;
            let wdot = -sw.dir * sw.accel;
            let r_perp = r - y * r.dot(y);
            let surface = y.cross(r) * wdot - r_perp * (w * w);
            let plate_v = sw.point_velocity(centre);
            let bag_v = plate_v + x * bag.du + y * bag.dv;
            let m = bag.mass;
            let mut f = Vec3::new(0.0, 0.0, -m * G);
            if wake.active() && self.plate_in_wake(si, wake) {
                let mut air = wake.velocity(&p.wake, centre);
                // the merged wake spreading over the plate's surface
                if let Some(jet) =
                    wake.surface_jet(&p.wake, sw.pivot + n * (0.5 * p.plate.thickness), n)
                {
                    let d = jet.impact - sw.pivot;
                    if d.dot(x).abs() <= 0.5 * sw.length && d.dot(y).abs() <= 0.5 * sw.width {
                        air += jet.velocity(&p.wake, centre);
                    }
                }
                let un = air.dot(n);
                if un < 0.0 {
                    f -= n * (rho * un * un * bag.size * bag.size);
                }
                let rel = air - bag_v;
                let rel_t = rel - n * rel.dot(n);
                let area = bag.size * bag.thickness;
                f += rel_t * (0.5 * rho * p.bean_bag.drag_coefficient * area * rel_t.norm());
            }
            if hull.near(centre, 0.5 * bag.size + 0.01)
                && let Some((depth, out, at)) = hull.sphere(centre, 0.5 * bag.size)
            {
                let on_drone = penalty(&p.contact, depth, -out, hull.point_velocity(at) - bag_v);
                reaction.add(at, on_drone, hull.centre);
                f -= on_drone;
            }
            // pressed onto the plate by whatever doesn't follow its surface
            let normal = (m * surface.dot(n) - f.dot(n)).max(0.0);
            let rel_accel = (f - n * f.dot(n)) / m - (surface - n * surface.dot(n));
            let (au, av) = (rel_accel.dot(x), rel_accel.dot(y));
            let u0 = bag.u;
            let (mut du, mut dv) = (bag.du, bag.dv);
            let resting = du == 0.0 && dv == 0.0;
            if !(resting && m * au.hypot(av) <= p.bean_bag.static_friction * normal) {
                du += au * dt;
                dv += av * dt;
                let speed = du.hypot(dv);
                let lose = p.bean_bag.kinetic_friction * normal / m * dt;
                if speed <= lose {
                    du = 0.0;
                    dv = 0.0;
                } else {
                    du *= 1.0 - lose / speed;
                    dv *= 1.0 - lose / speed;
                }
            }
            let (half_l, half_w) = (0.5 * sw.length, 0.5 * sw.width);
            self.switches[si].loads.push((u0, normal));
            let bag = &mut self.bags[bi];
            bag.du = du;
            bag.dv = dv;
            bag.u += du * dt;
            bag.v += dv * dt;
            if bag.u.abs() > half_l || bag.v.abs() > half_w {
                // over the edge: it slides off and drops to the floor
                let edge = centre + x * (du * dt) + y * (dv * dt);
                bag.state = BagState::Cleared;
                bag.pos = Vec3::new(edge.x, edge.y, 0.5 * bag.thickness);
                bag.yaw = self.switches[si].yaw;
                continue;
            }
            let bag = self.bags[bi].clone();
            self.bags[bi].pos = self.bag_centre(&bag, si, p);
        }
    }
}

/// where the drone's hull presses on a plate: (point, force on the drone)
fn plate_touches(sw: &Switch, hull: &Hull, p: &PieceParams) -> Vec<(Vec3, Vec3)> {
    let (x, y, n) = sw.frame();
    let t_half = 0.5 * p.plate.thickness;
    let (half_l, half_w) = (0.5 * sw.length, 0.5 * sw.width);
    let mut out = Vec::new();
    let side = if (hull.centre - sw.pivot).dot(n) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    // the hull's corners in the plate
    for q in hull.points() {
        let l = q - sw.pivot;
        if l.dot(x).abs() > half_l || l.dot(y).abs() > half_w {
            continue;
        }
        let depth = t_half - side * l.dot(n);
        if depth > 0.0 && depth < 2.0 * t_half + p.contact.margin {
            let rel = hull.point_velocity(q) - sw.point_velocity(q);
            let f = penalty(&p.contact, depth, n * side, rel);
            if f != Vec3::ZERO {
                out.push((q, f));
            }
        }
    }
    // the plate's corners and edge middles in the hull
    for (a, b) in [
        (1.0, 1.0),
        (1.0, -1.0),
        (-1.0, 1.0),
        (-1.0, -1.0),
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
    ] {
        let q = sw.pivot + x * (a * half_l) + y * (b * half_w);
        if let Some((depth, out_normal)) = hull.point_inside(q) {
            let rel = hull.point_velocity(q) - sw.point_velocity(q);
            let f = penalty(&p.contact, depth, -out_normal, rel);
            if f != Vec3::ZERO {
                out.push((q, f));
            }
        }
    }
    out
}

/// is the block still lying across the channel at s?
fn block_covers(b: &Block, path: &super::track::TrackPath, s: f64) -> bool {
    let (pt, h) = path.at(s);
    let n = Vec3::new(-h.sin(), h.cos(), 0.0);
    let (c, sn) = (b.yaw.cos(), b.yaw.sin());
    let half = 0.5 * path.width;
    [0.0, half, -half].iter().any(|k| {
        let q = pt + n * *k - b.pos;
        let lx = q.x * c + q.y * sn;
        let ly = -q.x * sn + q.y * c;
        lx.abs() <= 0.5 * b.length && ly.abs() <= 0.5 * b.width
    })
}
