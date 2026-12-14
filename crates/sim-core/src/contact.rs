//! floor contact (the only collision in M1; parry3d and the field come later).
//! the drone touches the floor at four feet, assumed to sit under the motor
//! hubs at the bottom of the body. each step, after the forces have changed the
//! velocities, feet that would end up below z = 0 get impulses:
//! - normal: bounce with the profile restitution if the impact is faster than
//!   bounce_speed, otherwise just stop at the floor (so resting stays resting)
//! - friction: coulomb, capped at friction * normal impulse
//!
//! solved with a few rounds of sequential impulses, then any leftover
//! penetration is pushed out by moving the body up.

use crate::body::{MassProps, RigidBody};
use crate::math::Vec3;
use crate::profile::{Contact, Profile};
use crate::world::ElementId;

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

/// what the drone touches this tick, for scoring and the app. M5, owner P
/// fills it (until then only `floor`, `feet` and `feet_down` are set)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactReport {
    /// a foot or the body is on the floor (or a floor patch)
    pub floor: bool,
    /// elements the drone touches: the first MAX_TOUCHED, sorted, no repeats
    pub elements: [Option<ElementId>; MAX_TOUCHED],
    /// the drone touches a net
    pub net: bool,
    /// what carries the drone's weight while it rests, None while flying
    pub support: Option<Support>,
    /// fastest impact speed into anything this tick, m/s
    pub impact_speed: f64,
    /// world positions of the four feet (order FR RR RL FL)
    pub feet: [Vec3; 4],
    /// which feet touch something
    pub feet_down: [bool; 4],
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
}
