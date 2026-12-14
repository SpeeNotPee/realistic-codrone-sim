//! the two time of flight range sensors (front, bottom). each looks along a
//! narrow cone: several rays (the axis and a ring at the half angle), and the
//! closest valid return wins (SPEC sensors notes).
//!
//! a return is valid when it is within the sensor's reach for that surface.
//! Ideal mode: the reach is the hard limit (range_max) for everything.
//! Realistic mode: the return signal falls with distance squared and grows
//! with the surface's infrared reflectivity and the cosine of the incidence
//! angle, and ambient infrared adds noise, so
//!
//! ```text
//! reach = range_max * sqrt(reflectivity * cos(incidence) * (1 + E_ref/E0) / (1 + E/E0))
//! ```
//!
//! capped at range_max (E = light on the target, E0 = sensors.range_ambient_lux,
//! E_ref = the reference room light). netting (net panels and net solids)
//! returns a ray only with its hit probability (Realistic: drawn per ray;
//! Ideal: solid when >= 0.5).
//!
//! M5: rays also meet the course's solids (their reflectivity) and the tops
//! of floor patches (their thickness and infrared reflectivity, else the
//! floor's).

use crate::environment::{Environment, Realism};
use crate::math::{Quat, Vec3};
use crate::profile::SensorParams;
use crate::rng::Rng;
use crate::sensors::floors::FloorProperties;
use crate::world::{GroundKind, World};

/// rays in a cone: the axis plus this many around it
const RING: usize = 8;
/// most net panels one ray may pass through before giving up
const MAX_NETS_PASSED: usize = 4;

/// body frame ray directions of one sensor
#[derive(Clone, Debug, PartialEq)]
pub struct Cone {
    pub dirs: [Vec3; RING + 1],
}

impl Cone {
    /// a cone around the body `axis` (unit) with this half angle (rad)
    pub fn new(axis: Vec3, half_angle: f64) -> Cone {
        // two unit vectors square to the axis
        let helper = if axis.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let u = axis.cross(helper);
        let u = u / u.norm();
        let v = axis.cross(u);
        let (s, c) = half_angle.sin_cos();
        let mut dirs = [axis; RING + 1];
        for (k, d) in dirs.iter_mut().skip(1).enumerate() {
            let phi = std::f64::consts::TAU * k as f64 / RING as f64;
            let (sp, cp) = phi.sin_cos();
            *d = axis * c + (u * cp + v * sp) * s;
        }
        Cone { dirs }
    }
}

/// what one range measurement needs to know about the world
pub struct RangeScene<'a> {
    pub world: &'a World,
    pub env: &'a Environment,
    pub p: &'a SensorParams,
    pub floor: FloorProperties,
}

impl RangeScene<'_> {
    fn realistic(&self) -> bool {
        self.env.realism == Realism::Realistic
    }

    /// how far a return from this surface reaches
    fn reach(&self, reflectivity: f64, cos_incidence: f64, lux: f64) -> f64 {
        let max = self.p.range_max;
        if !self.realistic() {
            return max;
        }
        let e0 = self.p.range_ambient_lux;
        let ambient = (1.0 + self.p.reference_lux / e0) / (1.0 + lux.max(0.0) / e0);
        let signal = reflectivity.max(0.0) * cos_incidence.abs() * ambient;
        (max * signal.sqrt()).min(max)
    }
}

/// light falling on a floor point, lux: the room plus any sun patch over it.
/// the reference room light unless Lighting is on in Realistic mode
pub fn floor_lux(env: &Environment, p: &SensorParams, x: f64, y: f64) -> f64 {
    if env.realism != Realism::Realistic || !env.lighting.enabled {
        return p.reference_lux;
    }
    let l = &env.lighting;
    let sun: f64 = l
        .sun_patches
        .iter()
        .flatten()
        .filter(|s| (Vec3::new(x - s.center.x, y - s.center.y, 0.0)).norm() <= s.radius)
        .map(|s| s.illuminance_lux.max(0.0))
        .sum();
    l.illuminance_lux.max(0.0) + sun
}

/// general room light on walls and objects, lux
pub fn room_lux(env: &Environment, p: &SensorParams) -> f64 {
    if env.realism == Realism::Realistic && env.lighting.enabled {
        env.lighting.illuminance_lux.max(0.0)
    } else {
        p.reference_lux
    }
}

/// the closest valid return of a cone from `origin` (world) with the body at
/// `attitude`: the true distance, and the reach for that surface. None = the
/// sensor times out. draws from `rng` only in Realistic mode with nets around
pub fn cone_return(
    origin: Vec3,
    attitude: Quat,
    cone: &Cone,
    scene: &RangeScene,
    rng: &mut Rng,
) -> Option<(f64, f64)> {
    let max = scene.p.range_max;
    let realistic = scene.realistic();
    // ideal: nets at even odds or better are solid, the rest invisible
    let mut ideal_nets = u64::MAX;
    if !realistic {
        for i in 0..scene.world.net_count().min(64) {
            if scene.world.net_hit_probability(i) < 0.5 {
                ideal_nets &= !(1 << i);
            }
        }
    }
    let room = room_lux(scene.env, scene.p);
    let mut best: Option<(f64, f64)> = None;
    for d in &cone.dirs {
        let dir = attitude.rotate(*d);
        let floor = (dir.z < 0.0).then(|| scene.world.floor_hit(origin, dir));
        let mut mask = ideal_nets;
        for _ in 0..=MAX_NETS_PASSED {
            let limit = floor.map_or(max, |(t, _)| t).min(max);
            let hit = scene.world.cast(origin, dir, limit, mask);
            let (dist, reach) = match hit {
                Some(h) => {
                    if let Some(i) = h.net.filter(|_| realistic)
                        && rng.next_f64() >= scene.world.net_hit_probability(i)
                    {
                        // through the mesh: look again without this panel
                        mask &= !(1u64 << i.min(63));
                        continue;
                    }
                    let cos = dir.dot(h.normal);
                    (h.distance, scene.reach(h.reflectivity, cos, room))
                }
                None => match floor.filter(|(t, _)| *t <= max) {
                    Some((t, g)) => {
                        let at = origin + dir * t;
                        let lux = floor_lux(scene.env, scene.p, at.x, at.y);
                        let ir = match g.kind {
                            GroundKind::Patch(i) => scene.world.patches()[i]
                                .ir_reflectivity
                                .unwrap_or(scene.floor.ir_reflectivity),
                            _ => scene.floor.ir_reflectivity,
                        };
                        (t, scene.reach(ir, dir.z, lux))
                    }
                    None => break,
                },
            };
            if dist <= reach && best.is_none_or(|(b, _)| dist < b) {
                best = Some((dist, reach));
            }
            break;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Profile;
    use crate::sensors::floors::FloorTable;
    use crate::world::{NetPanel, Wall, WorldBox};

    fn scene<'a>(world: &'a World, env: &'a Environment, p: &'a SensorParams) -> RangeScene<'a> {
        RangeScene {
            world,
            env,
            p,
            floor: FloorTable::bundled().effective(env),
        }
    }

    #[test]
    fn a_cone_has_its_axis_and_a_ring_at_the_half_angle() {
        let c = Cone::new(Vec3::X, 0.1);
        assert_eq!(c.dirs[0], Vec3::X);
        for d in &c.dirs[1..] {
            assert!((d.norm() - 1.0).abs() < 1e-12);
            assert!((d.dot(Vec3::X) - 0.1f64.cos()).abs() < 1e-12);
        }
        let down = Cone::new(-Vec3::Z, 0.1);
        assert!(down.dirs.iter().all(|d| d.z < 0.0));
    }

    #[test]
    fn the_front_cone_sees_the_floor_close_ahead_when_landed() {
        let p = Profile::cde_default().sensors;
        let env = Environment::ideal();
        let w = World::default();
        let cone = Cone::new(Vec3::X, p.range_cone_half_angle);
        let mut rng = Rng::new(1);
        // sensor 15 mm up: the lower edge meets the floor 0.015 / tan(6.5 deg) ahead
        let (d, _) = cone_return(
            Vec3::new(0.07, 0.0, 0.015),
            Quat::IDENTITY,
            &cone,
            &scene(&w, &env, &p),
            &mut rng,
        )
        .expect("the floor");
        let want = 0.015 / p.range_cone_half_angle.sin();
        assert!((d - want).abs() < 1e-9, "{d} vs {want}");
        assert!(
            (0.10..=0.25).contains(&d),
            "measured 10-25 cm on the ground: {d}"
        );
        // at hover height the floor is far beyond the limit
        let r = cone_return(
            Vec3::new(0.0, 0.0, 0.75),
            Quat::IDENTITY,
            &cone,
            &scene(&w, &env, &p),
            &mut rng,
        );
        assert_eq!(r, None);
    }

    #[test]
    fn walls_inside_the_limit_are_seen_and_beyond_it_never() {
        let p = Profile::cde_default().sensors;
        let env = Environment::ideal();
        let cone = Cone::new(Vec3::X, p.range_cone_half_angle);
        let mut rng = Rng::new(1);
        let o = Vec3::new(0.0, 0.0, 0.75);
        for (at, seen) in [(1.0, true), (1.49, true), (1.6, false), (3.0, false)] {
            let mut w = World::default();
            w.add_wall(Wall::new(Vec3::new(at, 0.0, 0.0), -Vec3::X));
            let r = cone_return(o, Quat::IDENTITY, &cone, &scene(&w, &env, &p), &mut rng);
            assert_eq!(r.is_some(), seen, "wall at {at}: {r:?}");
            if let Some((d, _)) = r {
                assert!((d - at).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn realistic_reach_shrinks_for_dark_slanted_and_sunlit_targets() {
        let p = Profile::cde_default().sensors;
        let mut env = Environment::standard();
        let w = World::default();
        let s = scene(&w, &env, &p);
        assert!((s.reach(1.0, 1.0, p.reference_lux) - p.range_max).abs() < 1e-12);
        let dark = s.reach(0.25, 1.0, p.reference_lux);
        assert!((dark - p.range_max * 0.5).abs() < 1e-9, "{dark}");
        let slanted = s.reach(1.0, 0.5, p.reference_lux);
        assert!(slanted < p.range_max * 0.75);
        let sun = s.reach(1.0, 1.0, 60_000.0);
        assert!(sun < 0.6 * p.range_max, "{sun}");
        env.realism = Realism::Ideal;
        let ideal = scene(&w, &env, &p);
        assert_eq!(ideal.reach(0.01, 0.01, 1e6), p.range_max);
    }

    #[test]
    fn a_dark_box_near_the_limit_drops_out_in_realistic_mode() {
        let p = Profile::cde_default().sensors;
        let mut w = World::default();
        w.add_box(WorldBox::on_floor(1.3, 0.0, Vec3::new(0.3, 1.0, 2.0)).with_reflectivity(0.2));
        let o = Vec3::new(0.0, 0.0, 0.75);
        let cone = Cone::new(Vec3::X, p.range_cone_half_angle);
        let mut rng = Rng::new(1);
        let ideal = Environment::ideal();
        assert!(cone_return(o, Quat::IDENTITY, &cone, &scene(&w, &ideal, &p), &mut rng).is_some());
        let real = Environment::standard();
        assert!(cone_return(o, Quat::IDENTITY, &cone, &scene(&w, &real, &p), &mut rng).is_none());
    }

    #[test]
    fn netting_is_a_partial_target() {
        let p = Profile::cde_default().sensors;
        let mut w = World::default();
        w.add_net(NetPanel::between(
            Vec3::new(0.8, -3.0, 0.0),
            Vec3::new(0.8, 3.0, 0.0),
            0.0,
            2.0,
            0.3,
        ));
        let o = Vec3::new(0.0, 0.0, 0.75);
        // a narrow cone so only a few rays can make it through
        let cone = Cone::new(Vec3::X, 0.0);
        let real = Environment::standard();
        let mut rng = Rng::new(4);
        let n = 4000;
        let hits = (0..n)
            .filter(|_| {
                cone_return(o, Quat::IDENTITY, &cone, &scene(&w, &real, &p), &mut rng).is_some()
            })
            .count();
        // every ray is the same here, so 1 - (1 - 0.3)^9 of the cones see it
        let want = 1.0 - 0.7f64.powi(9);
        let got = hits as f64 / n as f64;
        assert!((got - want).abs() < 0.03, "{got} vs {want}");
        // ideal: a 0.3 net is invisible, a 0.6 one solid
        let ideal = Environment::ideal();
        assert!(cone_return(o, Quat::IDENTITY, &cone, &scene(&w, &ideal, &p), &mut rng).is_none());
        let mut solid = World::default();
        solid.add_net(NetPanel::between(
            Vec3::new(0.8, -3.0, 0.0),
            Vec3::new(0.8, 3.0, 0.0),
            0.0,
            2.0,
            0.6,
        ));
        assert!(
            cone_return(
                o,
                Quat::IDENTITY,
                &cone,
                &scene(&solid, &ideal, &p),
                &mut rng
            )
            .is_some()
        );
    }
}
