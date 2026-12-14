//! balls: rolling along a track's channel (arc length s plus a small
//! sideways offset y), stopped by closed gates and blocks, bumping into each
//! other, leaving the track, captured by goals.
//!
//! on a track, with m_eff = m (1 + k) for rolling (k = I / m r^2):
//!
//! ```text
//!   m_eff s'' = F_air . t - m g sin(slope)            rolling resistance
//!   m_eff y'' = F_air . n - N dh/dy - m kappa s'^2    c_rr N against (s', y')
//!   N = m g - F_air,z (the wake pressing down adds to it)
//! ```
//!
//! h(y) is the channel's lift of the ball's centre, a parabola reaching the
//! rim's height at the escape offset (track.rs ChannelFit); past it the ball
//! has rolled over the rim and is out of play. the drag is a sphere's,
//! sampled at three heights through the ball (strips of equal area order),
//! with the cross-track part sheltered below the rims. rolling resistance
//! is applied as a velocity projection, so a ball whose drive is below
//! c_rr N stays exactly at rest.

use super::hull::{Hull, penalty};
use super::params::PieceParams;
use super::track::ChannelFit;
use super::wake::Wake;
use super::{BallSetup, Pieces, Place, Reaction, Track};
use crate::math::{Quat, Vec3};

const G: f64 = 9.806_65;

/// sample heights through the ball (in radii) and their share of its
/// frontal area: three strips cut at +-r/3
const STRIPS: [(f64, f64); 3] = [(-0.62, 0.2918), (0.0, 0.4164), (0.62, 0.2918)];

/// below this the ball stops dead against a wall instead of bouncing
const DEAD_SPEED: f64 = 0.01;

/// what happened to a ball on a track this tick
enum Leave {
    Stay,
    /// rolled off the far end at s into goal g
    Goal(usize),
    /// rolled over a rim or off an end
    Out,
}

fn track_frame(tr: &Track, s: f64) -> (Vec3, Vec3, Vec3) {
    let (pt, h) = tr.path.at(s);
    let (c, sn) = (h.cos(), h.sin());
    (pt, Vec3::new(c, sn, 0.0), Vec3::new(-sn, c, 0.0))
}

fn track_position(tr: &Track, fit: &ChannelFit, s: f64, y: f64) -> Vec3 {
    let (pt, _, n) = track_frame(tr, s);
    let (zb, _) = tr.path.base(s);
    pt + n * y + Vec3::new(0.0, 0.0, zb - pt.z + fit.height(y))
}

/// sphere drag from the wake (or still air), world, N
#[allow(clippy::too_many_arguments)]
fn drag(
    p: &PieceParams,
    wake: &Wake,
    in_wake: bool,
    centre: Vec3,
    velocity: Vec3,
    r: f64,
    density: f64,
    shelter: Option<(f64, Vec3)>,
) -> Vec3 {
    let area = std::f64::consts::PI * r * r;
    let k = 0.5 * density * p.ball.drag_coefficient * area;
    if !in_wake {
        return -velocity * (k * velocity.norm());
    }
    let zs = STRIPS.map(|(dz, _)| centre.z + dz * r);
    let air = wake.column(&p.wake, centre.x, centre.y, zs);
    let mut f = Vec3::ZERO;
    for ((_, share), (a, z)) in STRIPS.iter().zip(air.iter().zip(zs)) {
        let mut rel = *a - velocity;
        if let Some((rim, n)) = shelter
            && z < rim
        {
            rel -= n * (rel.dot(n) * (1.0 - p.ball.channel_shield));
        }
        f += rel * (k * share * rel.norm());
    }
    f
}

/// the slowest air that can start a ball at rest against rolling resistance
fn start_speed(p: &PieceParams, r: f64, mass: f64, density: f64, c_rr: f64) -> f64 {
    let k = 0.5 * density * p.ball.drag_coefficient * std::f64::consts::PI * r * r;
    if k <= 0.0 {
        return f64::INFINITY;
    }
    (c_rr * mass * G / k).sqrt()
}

impl Pieces {
    pub(super) fn add_ball(&mut self, b: &BallSetup, p: &PieceParams) {
        let r = 0.5 * b.diameter.max(1e-3);
        let idx = self.balls.len();
        let on = match b.track {
            Some(t) if t < self.tracks.len() => Some((t, b.at, 0.0)),
            _ => self.find_track(b.position),
        };
        let mut ball = super::Ball {
            radius: r,
            mass: b.mass.max(1e-5),
            place: Place::Out,
            s: 0.0,
            ds: 0.0,
            y: 0.0,
            dy: 0.0,
            prev: 0.0,
            fit: ChannelFit::new(0.04, 0.01, r, p.ball.track_base),
            pos: Vec3::new(b.position.x, b.position.y, r),
            vel: Vec3::ZERO,
            spin: Quat::IDENTITY,
        };
        if let Some((t, s, y)) = on {
            let tr = &self.tracks[t];
            ball.fit = ChannelFit::new(tr.path.width, tr.path.depth, r, p.ball.track_base);
            ball.place = Place::Track(t);
            ball.s = s.clamp(0.0, tr.path.length());
            ball.prev = ball.s;
            ball.y = y.clamp(-0.9 * ball.fit.escape, 0.9 * ball.fit.escape);
            ball.pos = track_position(tr, &ball.fit, ball.s, ball.y);
            let order = &self.tracks[t].order;
            let at = order.partition_point(|o| self.balls[*o].s <= ball.s);
            self.tracks[t].order.insert(at, idx);
        } else if let Some(g) = self
            .goals
            .iter()
            .position(|g| g.distance(b.position.x, b.position.y) <= r)
        {
            ball.place = Place::Goal(g);
            self.goals[g].balls.push(idx);
        }
        self.balls.push(ball);
    }

    /// the track a free point lies in: index, arc length, sideways offset
    fn find_track(&self, at: Vec3) -> Option<(usize, f64, f64)> {
        let mut best: Option<(usize, f64, f64, f64)> = None;
        for (i, t) in self.tracks.iter().enumerate() {
            if let Some((s, off, dist)) = t.path.project(at.x, at.y)
                && dist <= 0.5 * t.path.width
                && best.is_none_or(|b| dist < b.3)
            {
                best = Some((i, s, off, dist));
            }
        }
        best.map(|(i, s, off, _)| (i, s, off))
    }

    pub(super) fn step_balls(
        &mut self,
        p: &PieceParams,
        wake: &Wake,
        hull: &Hull,
        dt: f64,
        reaction: &mut Reaction,
    ) {
        if self.balls.is_empty() {
            return;
        }
        let reach = wake.reach();
        let centre = wake.floor_centre();
        let density = wake.density();
        let in_wake = |pos: Vec3| {
            reach > 0.0 && {
                let d = (pos - centre).horizontal();
                d.dot(d) < reach * reach
            }
        };
        let mut leaving: Vec<(usize, Leave)> = Vec::new();
        for i in 0..self.balls.len() {
            let b = &self.balls[i];
            let mut blown = in_wake(b.pos);
            let touched = hull.near(b.pos, b.radius + 0.01);
            // a ball at rest the floor flow can't start: leave it alone
            if blown && b.ds == 0.0 && b.dy == 0.0 && b.vel == Vec3::ZERO {
                let c_rr = match b.place {
                    Place::Goal(_) => p.ball.floor_rolling_resistance,
                    _ => p.ball.rolling_resistance,
                };
                let start = start_speed(p, b.radius, b.mass, density, c_rr);
                if wake.floor_bound(&p.wake, b.pos.x, b.pos.y, b.pos.z) < start {
                    blown = false;
                }
            }
            match b.place {
                Place::Track(t) => {
                    let leave = self
                        .roll_on_track(i, t, p, wake, hull, blown, touched, density, dt, reaction);
                    if !matches!(leave, Leave::Stay) {
                        leaving.push((i, leave));
                    }
                }
                Place::Goal(g) => {
                    self.roll_in_goal(i, g, p, wake, hull, blown, touched, density, dt, reaction);
                }
                Place::Out => {}
            }
        }
        for (i, leave) in leaving {
            let Place::Track(t) = self.balls[i].place else {
                continue;
            };
            self.tracks[t].order.retain(|o| *o != i);
            let b = &mut self.balls[i];
            match leave {
                Leave::Goal(g) => {
                    b.place = Place::Goal(g);
                    b.pos.z = b.radius;
                    self.goals[g].balls.push(i);
                }
                _ => {
                    b.place = Place::Out;
                    b.pos.z = b.radius;
                    b.vel = Vec3::ZERO;
                }
            }
        }
        for t in 0..self.tracks.len() {
            if self.tracks[t].order.is_empty() {
                continue;
            }
            for _ in 0..2 {
                self.collide_on_track(t, p);
                self.hold_at_barriers(t, p);
            }
            for &i in &self.tracks[t].order {
                let b = &mut self.balls[i];
                b.pos = track_position(&self.tracks[t], &b.fit, b.s, b.y);
            }
        }
        for g in 0..self.goals.len() {
            self.collide_in_goal(g, p);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn roll_on_track(
        &mut self,
        i: usize,
        t: usize,
        p: &PieceParams,
        wake: &Wake,
        hull: &Hull,
        blown: bool,
        touched: bool,
        density: f64,
        dt: f64,
        reaction: &mut Reaction,
    ) -> Leave {
        let tr = &self.tracks[t];
        let b = &mut self.balls[i];
        b.prev = b.s;
        let (_, slope) = tr.path.base(b.s);
        let c_rr = p.ball.rolling_resistance;
        let at_rest = b.ds == 0.0 && b.dy == 0.0;
        if at_rest && !blown && !touched && slope.abs() <= c_rr {
            return Leave::Stay;
        }
        let (_, t_dir, n_dir) = track_frame(tr, b.s);
        let m = b.mass;
        let m_eff = m * (1.0 + p.ball.inertia_factor);
        let velocity = t_dir * b.ds + n_dir * b.dy;
        let (zb, _) = tr.path.base(b.s);
        let rim = zb + b.fit.rim;
        let mut f = Vec3::ZERO;
        if blown || !at_rest {
            f += drag(
                p,
                wake,
                blown,
                b.pos,
                velocity,
                b.radius,
                density,
                Some((rim, n_dir)),
            );
        }
        if touched && let Some((depth, out, at)) = hull.sphere(b.pos, b.radius) {
            let on_drone = penalty(&p.contact, depth, -out, hull.point_velocity(at) - velocity);
            reaction.add(at, on_drone, hull.centre);
            f -= on_drone;
        }
        let cos = 1.0 / (1.0 + slope * slope).sqrt();
        let normal = (m * G * cos - f.z).max(0.0);
        let f_t = f.dot(t_dir) - m * G * slope * cos;
        let kappa = tr.path.curvature(b.s);
        let f_n = f.dot(n_dir) - normal * b.fit.slope(b.y) - m * kappa * b.ds * b.ds;
        let mut ds = b.ds + f_t / m_eff * dt;
        let mut dy = b.dy + f_n / m_eff * dt;
        let speed = ds.hypot(dy);
        let lose = c_rr * normal / m_eff * dt;
        let weak = f_t.hypot(f_n) <= c_rr * normal;
        if speed <= lose || (weak && speed < p.ball.stop_speed) {
            ds = 0.0;
            dy = 0.0;
        } else {
            let k = 1.0 - lose / speed;
            ds *= k;
            dy *= k;
        }
        b.ds = ds;
        b.dy = dy;
        b.s += ds * dt;
        b.y += dy * dt;
        let moved = ds.hypot(dy) * dt;
        if moved > 0.0 {
            let v = t_dir * ds + n_dir * dy;
            let axis = Vec3::Z.cross(v);
            let a = axis.norm();
            if a > 0.0 {
                b.spin = (Quat::from_axis_angle(axis / a, moved / b.radius) * b.spin).normalized();
            }
        }
        b.vel = t_dir * ds + n_dir * dy;
        if b.y.abs() > b.fit.escape {
            b.pos = track_position(tr, &b.fit, b.s, b.y);
            return Leave::Out;
        }
        let len = tr.path.length();
        if b.s < -b.radius {
            b.pos = track_position(tr, &b.fit, b.s, b.y);
            return Leave::Out;
        }
        if b.s > len {
            b.pos = track_position(tr, &b.fit, b.s, b.y);
            return match tr.goal {
                Some((g, _)) => Leave::Goal(g),
                None => Leave::Out,
            };
        }
        Leave::Stay
    }

    #[allow(clippy::too_many_arguments)]
    fn roll_in_goal(
        &mut self,
        i: usize,
        g: usize,
        p: &PieceParams,
        wake: &Wake,
        hull: &Hull,
        blown: bool,
        touched: bool,
        density: f64,
        dt: f64,
        reaction: &mut Reaction,
    ) {
        let b = &mut self.balls[i];
        let at_rest = b.vel == Vec3::ZERO;
        if at_rest && !blown && !touched {
            return;
        }
        let m = b.mass;
        let m_eff = m * (1.0 + p.ball.inertia_factor);
        let mut f = Vec3::ZERO;
        if blown || !at_rest {
            f += drag(p, wake, blown, b.pos, b.vel, b.radius, density, None);
        }
        if touched && let Some((depth, out, at)) = hull.sphere(b.pos, b.radius) {
            let on_drone = penalty(&p.contact, depth, -out, hull.point_velocity(at) - b.vel);
            reaction.add(at, on_drone, hull.centre);
            f -= on_drone;
        }
        let normal = (m * G - f.z).max(0.0);
        let mut v = (b.vel + f.horizontal() / m_eff * dt).horizontal();
        let speed = v.norm();
        let lose = p.ball.floor_rolling_resistance * normal / m_eff * dt;
        v = if speed <= lose {
            Vec3::ZERO
        } else {
            v * (1.0 - lose / speed)
        };
        b.vel = v;
        b.pos += v * dt;
        b.pos.z = b.radius;
        let moved = v.norm() * dt;
        if moved > 0.0 {
            let axis = Vec3::Z.cross(v);
            b.spin =
                (Quat::from_axis_angle(axis / axis.norm(), moved / b.radius) * b.spin).normalized();
        }
        // the walls
        for (a, n) in self.goals[g].edges() {
            let d = (b.pos - a).dot(n) - b.radius;
            if d < 0.0 {
                b.pos -= n * d;
                let vn = b.vel.dot(n);
                if vn < 0.0 {
                    let e = if -vn < DEAD_SPEED {
                        0.0
                    } else {
                        p.ball.wall_restitution
                    };
                    b.vel -= n * ((1.0 + e) * vn);
                }
            }
        }
    }

    /// neighbours along a track: they can't pass each other
    fn collide_on_track(&mut self, t: usize, p: &PieceParams) {
        let order = &self.tracks[t].order;
        let k = 1.0 + p.ball.inertia_factor;
        for w in 0..order.len().saturating_sub(1) {
            let (ia, ib) = (order[w], order[w + 1]);
            let (a, b) = (&self.balls[ia], &self.balls[ib]);
            let overlap = a.radius + b.radius - (b.s - a.s);
            if overlap <= 0.0 {
                continue;
            }
            let (ma, mb) = (a.mass * k, b.mass * k);
            let inv = 1.0 / ma + 1.0 / mb;
            let closing = a.ds - b.ds;
            let (mut da, mut db) = (a.ds, b.ds);
            if closing > 0.0 {
                let e = if closing < DEAD_SPEED {
                    0.0
                } else {
                    p.ball.restitution
                };
                let j = (1.0 + e) * closing / inv;
                da -= j / ma;
                db += j / mb;
            }
            let push = overlap / inv;
            let (sa, sb) = (a.s - push / ma, b.s + push / mb);
            let a = &mut self.balls[ia];
            a.ds = da;
            a.s = sa;
            let b = &mut self.balls[ib];
            b.ds = db;
            b.s = sb;
        }
    }

    /// closed gates and blocks: a ball can't roll into the stretch they cover
    fn hold_at_barriers(&mut self, t: usize, p: &PieceParams) {
        let tr = &self.tracks[t];
        for bar in tr.barriers.iter().filter(|b| b.closed) {
            for &i in &tr.order {
                let b = &mut self.balls[i];
                let r = b.radius;
                let e = p.ball.wall_restitution;
                if b.prev <= bar.lo - r + 1e-9 && b.s > bar.lo - r {
                    b.s = bar.lo - r;
                    if b.ds > 0.0 {
                        b.ds = if b.ds < DEAD_SPEED { 0.0 } else { -e * b.ds };
                    }
                } else if b.prev >= bar.hi + r - 1e-9 && b.s < bar.hi + r {
                    b.s = bar.hi + r;
                    if b.ds < 0.0 {
                        b.ds = if -b.ds < DEAD_SPEED { 0.0 } else { -e * b.ds };
                    }
                }
            }
        }
    }

    /// balls in a goal knock into each other (flat, equal spheres)
    fn collide_in_goal(&mut self, g: usize, p: &PieceParams) {
        let list = &self.goals[g].balls;
        for x in 0..list.len() {
            for y in x + 1..list.len() {
                let (ia, ib) = (list[x], list[y]);
                let (a, b) = (&self.balls[ia], &self.balls[ib]);
                let d = (b.pos - a.pos).horizontal();
                let dist = d.norm();
                let overlap = a.radius + b.radius - dist;
                if overlap <= 0.0 || dist < 1e-12 {
                    continue;
                }
                let n = d / dist;
                let (ma, mb) = (a.mass, b.mass);
                let inv = 1.0 / ma + 1.0 / mb;
                let closing = (a.vel - b.vel).dot(n);
                let mut j = 0.0;
                if closing > 0.0 {
                    let e = if closing < DEAD_SPEED {
                        0.0
                    } else {
                        p.ball.restitution
                    };
                    j = (1.0 + e) * closing / inv;
                }
                let push = overlap / inv;
                let a = &mut self.balls[ia];
                a.vel -= n * (j / ma);
                a.pos -= n * (push / ma);
                let b = &mut self.balls[ib];
                b.vel += n * (j / mb);
                b.pos += n * (push / mb);
            }
        }
    }
}
