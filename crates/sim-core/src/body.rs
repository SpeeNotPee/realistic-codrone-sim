//! the 6-dof rigid body and its integrator.
//!
//! integrator: semi-implicit (symplectic) euler at the fixed 1 kHz step.
//! - velocity first from the forces, then position from the new velocity. it is
//!   symplectic, so energy errors stay bounded instead of drifting, and it costs
//!   one force evaluation per step. that matters because the forces come from
//!   the firmware and the contact solver, which are not smooth functions you can
//!   evaluate four times per step like rk4 wants.
//! - floor contacts are velocity-level impulses, which slot in between the two
//!   halves of the step (see contact.rs).
//! - the fastest dynamics (motor lag 30 ms, rate loop 50 ms) are far slower than
//!   the 1 ms step, so first order accuracy is plenty.
//! - rotation keeps the angular momentum in the world frame exactly: torques
//!   change it, then the body turns at the midpoint rate (half step ahead), and
//!   the body rates are re-read from that same momentum in the turned frame. a
//!   plain explicit step drifts the energy of a tumbling body by % over seconds,
//!   this keeps it to about 1e-6.
//!
//! state: position and velocity of the centre of mass (world, m and m/s),
//! attitude (body -> world) and body rates (rad/s, body frame).

use crate::math::{Quat, Vec3};

/// mass and principal moments, body frame
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProps {
    pub mass: f64,
    pub inertia: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidBody {
    pub position: Vec3,
    pub velocity: Vec3,
    pub attitude: Quat,
    pub body_rates: Vec3,
}

impl RigidBody {
    /// still and level at a position
    pub fn at_rest(position: Vec3) -> RigidBody {
        RigidBody {
            position,
            velocity: Vec3::ZERO,
            attitude: Quat::IDENTITY,
            body_rates: Vec3::ZERO,
        }
    }

    /// world frame angular momentum, kg m^2/s
    pub fn angular_momentum(&self, m: &MassProps) -> Vec3 {
        self.attitude.rotate(m.inertia.mul_elem(self.body_rates))
    }

    /// translational plus rotational kinetic energy, J
    pub fn kinetic_energy(&self, m: &MassProps) -> f64 {
        let spin = m.inertia.mul_elem(self.body_rates).dot(self.body_rates);
        0.5 * (m.mass * self.velocity.dot(self.velocity) + spin)
    }

    /// world velocity of a point fixed to the body (offset `r` in the world frame)
    pub fn point_velocity(&self, r_world: Vec3) -> Vec3 {
        self.velocity + self.attitude.rotate(self.body_rates).cross(r_world)
    }

    /// first half of a step: forces (world) and torques (body) change the velocity
    /// and the angular momentum
    pub fn integrate_velocities(&mut self, m: &MassProps, force: Vec3, torque: Vec3, dt: f64) {
        self.velocity += force * (dt / m.mass);
        let momentum = m.inertia.mul_elem(self.body_rates) + torque * dt;
        self.body_rates = momentum.div_elem(m.inertia);
    }

    /// second half: move and turn with the (contact corrected) velocities
    pub fn integrate_positions(&mut self, m: &MassProps, dt: f64) {
        self.position += self.velocity * dt;
        // body frame momentum; the world one stays fixed while the body turns
        let momentum = m.inertia.mul_elem(self.body_rates);
        let rate = self.body_rates;
        let half = Quat::from_axis_angle(rate, rate.norm() * dt * 0.5);
        let mid_rate = half.rotate_inv(momentum).div_elem(m.inertia);
        let turn = Quat::from_axis_angle(mid_rate, mid_rate.norm() * dt);
        self.attitude = (self.attitude * turn).normalized();
        self.body_rates = turn.rotate_inv(momentum).div_elem(m.inertia);
    }

    /// add an impulse `j` (world, N s) at a world offset `r` from the centre of mass
    pub fn apply_impulse(&mut self, m: &MassProps, r_world: Vec3, j: Vec3) {
        self.velocity += j / m.mass;
        let dl_body = self.attitude.rotate_inv(r_world.cross(j));
        self.body_rates += dl_body.div_elem(m.inertia);
    }

    /// 1 / effective mass for an impulse along unit `n` at world offset `r`
    pub fn inverse_effective_mass(&self, m: &MassProps, r_world: Vec3, n: Vec3) -> f64 {
        let rn_body = self.attitude.rotate_inv(r_world.cross(n));
        let turn = self.attitude.rotate(rn_body.div_elem(m.inertia));
        1.0 / m.mass + n.dot(turn.cross(r_world))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::STANDARD_GRAVITY as G;
    use crate::profile::Profile;

    const DT: f64 = 0.001;

    fn drone() -> MassProps {
        let p = Profile::cde_default();
        MassProps {
            mass: p.airframe.mass,
            inertia: p.airframe.inertia,
        }
    }

    fn step(b: &mut RigidBody, m: &MassProps, force: Vec3, torque: Vec3) {
        b.integrate_velocities(m, force, torque, DT);
        b.integrate_positions(m, DT);
    }

    fn total_energy(b: &RigidBody, m: &MassProps) -> f64 {
        b.kinetic_energy(m) + m.mass * G * b.position.z
    }

    #[test]
    fn energy_is_conserved_in_drag_free_flight() {
        let m = drone();
        let mut b = RigidBody::at_rest(Vec3::new(0.0, 0.0, 2.0));
        b.velocity = Vec3::new(1.0, 0.5, 4.0);
        b.body_rates = Vec3::new(3.0, 2.0, 5.0);
        let e0 = total_energy(&b, &m);
        let gravity = Vec3::new(0.0, 0.0, -m.mass * G);
        let mut worst: f64 = 0.0;
        for _ in 0..1000 {
            step(&mut b, &m, gravity, Vec3::ZERO);
            worst = worst.max((total_energy(&b, &m) - e0).abs() / e0);
        }
        // semi-implicit euler: the error is bounded by about g*dt*|dv|/2 per kg
        assert!(worst < 2e-3, "energy error {worst}");
    }

    #[test]
    fn rotation_conserves_momentum_and_energy() {
        let m = drone();
        let mut b = RigidBody::at_rest(Vec3::ZERO);
        b.body_rates = Vec3::new(10.0, -6.0, 8.0);
        let l0 = b.angular_momentum(&m);
        let e0 = b.kinetic_energy(&m);
        for _ in 0..10_000 {
            step(&mut b, &m, Vec3::ZERO, Vec3::ZERO);
        }
        let dl = (b.angular_momentum(&m) - l0).norm() / l0.norm();
        let de = (b.kinetic_energy(&m) - e0).abs() / e0;
        assert!(dl < 1e-12, "momentum drift {dl}");
        assert!(de < 1e-4, "energy drift {de}");
    }

    #[test]
    fn linear_momentum_is_conserved_without_forces() {
        let m = drone();
        let mut b = RigidBody::at_rest(Vec3::ZERO);
        b.velocity = Vec3::new(0.3, -1.2, 0.7);
        b.body_rates = Vec3::new(1.0, 2.0, 3.0);
        for _ in 0..5000 {
            step(&mut b, &m, Vec3::ZERO, Vec3::ZERO);
        }
        assert_eq!(b.velocity, Vec3::new(0.3, -1.2, 0.7));
        assert!((b.position - Vec3::new(1.5, -6.0, 3.5)).norm() < 1e-9);
    }

    #[test]
    fn quaternion_stays_normalized_over_a_long_run() {
        let m = drone();
        let mut b = RigidBody::at_rest(Vec3::ZERO);
        b.body_rates = Vec3::new(4.0, -3.0, 9.0);
        for i in 0..200_000 {
            // a wobbling torque so the rates keep changing
            let t = (i as f64 * DT).sin() * 1e-4;
            step(&mut b, &m, Vec3::ZERO, Vec3::new(t, -t, 0.5 * t));
            assert!((b.attitude.norm() - 1.0).abs() < 1e-12, "step {i}");
        }
    }

    #[test]
    fn constant_force_follows_kinematics() {
        let m = drone();
        let mut b = RigidBody::at_rest(Vec3::ZERO);
        let a = 2.0;
        for _ in 0..1000 {
            step(&mut b, &m, Vec3::new(m.mass * a, 0.0, 0.0), Vec3::ZERO);
        }
        assert!((b.velocity.x - a).abs() < 1e-12);
        // x_n = a dt^2 n(n+1)/2 = a t^2/2 + a t dt/2 for semi-implicit euler
        assert!((b.position.x - (0.5 * a + 0.5 * a * DT)).abs() < 1e-9);
    }

    #[test]
    fn impulses_change_spin_and_speed() {
        let m = drone();
        let mut b = RigidBody::at_rest(Vec3::ZERO);
        let r = Vec3::new(0.05, 0.0, 0.0);
        b.apply_impulse(&m, r, Vec3::new(0.0, 0.0, 1e-3));
        assert!((b.velocity.z - 1e-3 / m.mass).abs() < 1e-15);
        // an upward push at the nose pitches it up (negative pitch rate)
        assert!(b.body_rates.y < 0.0);
        assert!((b.body_rates.y + 0.05 * 1e-3 / m.inertia.y).abs() < 1e-12);
        let k = b.inverse_effective_mass(&m, r, Vec3::Z);
        assert!((k - (1.0 / m.mass + 0.05 * 0.05 / m.inertia.y)).abs() < 1e-9);
    }
}
