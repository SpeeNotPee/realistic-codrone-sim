//! the four motors and props: x layout, first order motor lag, thrust and
//! reaction torque that scale with air density, and the electrical power the
//! battery has to supply. max speed (so max thrust) follows the loaded battery
//! voltage, so a sagging battery really does lose climb.
//!
//! ```text
//!        front (+x)
//!   3 FL (cw)    0 FR (ccw)        spin seen from above, from the profile
//!          \      /                (assumed: betaflight "props in")
//!           [body]
//!          /      \                y+ left, z+ up
//!   2 RL (ccw)   1 RR (cw)
//! ```
//!
//! T = k_T (rho/rho0) w^2 and Q = k_Q (rho/rho0) w^2. a ccw prop (spin +1)
//! pushes the body clockwise, so its yaw torque on the body is -Q.
//! left out for now: rotor inertia (spin up torque, gyroscopic coupling) and
//! thrust changes with inflow speed.

use crate::math::Vec3;
use crate::profile::Motors;

/// motor speeds plus the bits of the profile they need each step
#[derive(Clone, Debug, PartialEq)]
pub struct MotorSet {
    speeds: [f64; 4],
    /// share of the gap to the target closed per step, 1 - exp(-dt/tau)
    alpha: f64,
    p: Motors,
    /// share of healthy thrust and drag torque per prop (drone condition),
    /// 1 for a healthy one
    factors: [f64; 4],
}

impl MotorSet {
    pub fn new(p: &Motors, dt: f64) -> MotorSet {
        MotorSet {
            speeds: [0.0; 4],
            alpha: 1.0 - (-dt / p.time_constant).exp(),
            p: p.clone(),
            factors: [1.0; 4],
        }
    }

    /// worn or chipped props: each one's thrust and drag torque at a given
    /// speed scale by its factor (0..1, both go with the blade area; assumed)
    pub fn set_thrust_factors(&mut self, factors: [f64; 4]) {
        self.factors = factors;
    }

    pub fn thrust_factors(&self) -> [f64; 4] {
        self.factors
    }

    /// rad/s, order FR RR RL FL
    pub fn speeds(&self) -> [f64; 4] {
        self.speeds
    }

    /// advance one step toward duty * speed_per_volt * loaded battery voltage
    pub fn step(&mut self, duty: [f64; 4], voltage: f64) {
        for (w, d) in self.speeds.iter_mut().zip(duty) {
            let target = target_speed(&self.p, d, voltage);
            *w += (target - *w) * self.alpha;
        }
    }

    /// thrust of each prop in free air, N
    pub fn thrusts(&self, density_ratio: f64) -> [f64; 4] {
        let mut out = [0.0; 4];
        for ((t, w), f) in out.iter_mut().zip(self.speeds).zip(self.factors) {
            *t = self.p.thrust_coeff * density_ratio * w * w * f;
        }
        out
    }

    /// aerodynamic torque on each prop, N m (always >= 0, sign comes from spin)
    pub fn torques(&self, density_ratio: f64) -> [f64; 4] {
        let mut out = [0.0; 4];
        for ((q, w), f) in out.iter_mut().zip(self.speeds).zip(self.factors) {
            *q = self.p.torque_coeff * density_ratio * w * w * f;
        }
        out
    }

    /// what the battery has to supply, W: shaft power / efficiency + avionics
    pub fn electrical_power(&self, density_ratio: f64) -> f64 {
        let torques = self.torques(density_ratio);
        let shaft: f64 = torques.iter().zip(self.speeds).map(|(q, w)| q * w).sum();
        shaft / self.p.efficiency + self.p.avionics_power
    }
}

/// steady speed for a duty at a battery voltage, rad/s
pub fn target_speed(p: &Motors, duty: f64, voltage: f64) -> f64 {
    duty.clamp(0.0, 1.0) * p.speed_per_volt * voltage.max(0.0)
}

/// the most one motor can push at this loaded voltage and density, N
pub fn max_thrust(p: &Motors, voltage: f64, density_ratio: f64) -> f64 {
    let w = target_speed(p, 1.0, voltage);
    p.thrust_coeff * density_ratio * w * w
}

/// motor (prop hub) positions in the body frame, relative to the centre of
/// mass. z is the prop plane: rotor_height above the feet, cg_height above them
pub fn motor_positions(p: &Motors, cg_height: f64) -> [Vec3; 4] {
    let a = p.arm_offset;
    let z = p.rotor_height - cg_height;
    [
        Vec3::new(a, -a, z),
        Vec3::new(-a, -a, z),
        Vec3::new(-a, a, z),
        Vec3::new(a, a, z),
    ]
}

/// total body frame force and torque from the props' thrusts and torques
pub fn rotor_wrench(
    positions: &[Vec3; 4],
    spin: &[f64; 4],
    thrusts: &[f64; 4],
    torques: &[f64; 4],
) -> (Vec3, Vec3) {
    let mut force = Vec3::ZERO;
    let mut torque = Vec3::ZERO;
    for i in 0..4 {
        let f = Vec3::Z * thrusts[i];
        force += f;
        torque += positions[i].cross(f) - Vec3::Z * (spin[i] * torques[i]);
    }
    (force, torque)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Profile;

    const DT: f64 = 0.001;

    fn p() -> Motors {
        Profile::cde_default().motors
    }

    #[test]
    fn step_response_is_first_order() {
        let p = p();
        let mut m = MotorSet::new(&p, DT);
        let target = target_speed(&p, 1.0, 4.0);
        let n = (p.time_constant / DT).round() as usize;
        for _ in 0..n {
            m.step([1.0; 4], 4.0);
        }
        let share = m.speeds()[0] / target;
        assert!((share - 0.632).abs() < 0.002, "share at tau {share}");
        for _ in 0..(10 * n) {
            m.step([1.0; 4], 4.0);
        }
        assert!((m.speeds()[2] / target - 1.0).abs() < 1e-3);
        // spin down after a cut follows the same lag
        for _ in 0..n {
            m.step([0.0; 4], 4.0);
        }
        assert!((m.speeds()[1] / target - 0.368).abs() < 0.003);
    }

    #[test]
    fn thrust_scales_with_density_and_speed_squared() {
        let p = p();
        let mut m = MotorSet::new(&p, DT);
        for _ in 0..500 {
            m.step([0.5, 0.5, 1.0, 1.0], 4.0);
        }
        let t = m.thrusts(1.0);
        let thin = m.thrusts(0.85);
        assert!((thin[0] / t[0] - 0.85).abs() < 1e-12);
        assert!((t[2] / t[0] - 4.0).abs() < 1e-6);
        let w = m.speeds()[2];
        assert!((t[2] - p.thrust_coeff * w * w).abs() < 1e-15);
        assert!((m.torques(1.0)[2] - p.torque_coeff * w * w).abs() < 1e-18);
    }

    #[test]
    fn max_thrust_follows_loaded_voltage() {
        let p = p();
        let full = max_thrust(&p, 4.1, 1.0);
        let sagged = max_thrust(&p, 3.5, 1.0);
        assert!((full / sagged - (4.1f64 / 3.5).powi(2)).abs() < 1e-12);
        // full duty on a sagging battery really spins slower
        let mut a = MotorSet::new(&p, DT);
        let mut b = MotorSet::new(&p, DT);
        for _ in 0..500 {
            a.step([1.0; 4], 4.1);
            b.step([1.0; 4], 3.5);
        }
        assert!(b.thrusts(1.0)[0] < a.thrusts(1.0)[0] * 0.75);
        // and the profile gives a sensible thrust to weight on a full battery
        let weight = Profile::cde_default().airframe.mass * 9.80665;
        let tw = 4.0 * max_thrust(&p, 4.05, 1.0) / weight;
        assert!((1.8..3.0).contains(&tw), "thrust to weight {tw}");
    }

    #[test]
    fn electrical_power_includes_avionics() {
        let p = p();
        let m = MotorSet::new(&p, DT);
        assert_eq!(m.electrical_power(1.0), p.avionics_power);
        let mut m = MotorSet::new(&p, DT);
        for _ in 0..500 {
            m.step([0.7; 4], 3.9);
        }
        let w = m.speeds()[0];
        let shaft = 4.0 * p.torque_coeff * w * w * w;
        let expect = shaft / p.efficiency + p.avionics_power;
        assert!((m.electrical_power(1.0) - expect).abs() < 1e-9);
    }

    #[test]
    fn a_worn_prop_loses_thrust_and_torque_by_its_factor() {
        let p = p();
        let mut m = MotorSet::new(&p, DT);
        for _ in 0..500 {
            m.step([0.6; 4], 3.9);
        }
        let healthy = (m.thrusts(1.0), m.torques(1.0), m.electrical_power(1.0));
        m.set_thrust_factors([1.0; 4]);
        assert_eq!(
            (m.thrusts(1.0), m.torques(1.0), m.electrical_power(1.0)),
            healthy,
            "factor 1 is bit for bit healthy"
        );
        m.set_thrust_factors([0.8, 1.0, 0.0, 1.0]);
        assert_eq!(m.thrust_factors(), [0.8, 1.0, 0.0, 1.0]);
        let t = m.thrusts(1.0);
        let q = m.torques(1.0);
        assert!((t[0] / healthy.0[0] - 0.8).abs() < 1e-12 && t[1] == healthy.0[1]);
        assert!((q[0] / healthy.1[0] - 0.8).abs() < 1e-12);
        assert_eq!((t[2], q[2]), (0.0, 0.0), "a dead motor");
        assert!(m.electrical_power(1.0) < healthy.2, "same speed, less drag");
    }

    #[test]
    fn layout_is_an_x_in_protocol_order() {
        let p = p();
        let pos = motor_positions(&p, 0.015);
        let a = p.arm_offset;
        let z = p.rotor_height - 0.015;
        assert_eq!(pos[0], Vec3::new(a, -a, z)); // front right
        assert_eq!(pos[1], Vec3::new(-a, -a, z)); // rear right
        assert_eq!(pos[2], Vec3::new(-a, a, z)); // rear left
        assert_eq!(pos[3], Vec3::new(a, a, z)); // front left
    }

    #[test]
    fn wrench_signs() {
        let p = p();
        let pos = motor_positions(&p, 0.015);
        let even = [0.1; 4];
        let (f, t) = rotor_wrench(&pos, &p.spin, &even, &[0.001; 4]);
        assert!((f - Vec3::new(0.0, 0.0, 0.4)).norm() < 1e-15);
        assert!(t.norm() < 1e-15, "balanced props, no torque: {t:?}");
        // right side props harder lift the right side: a roll to the left (negative)
        let (_, t) = rotor_wrench(&pos, &p.spin, &[0.2, 0.2, 0.1, 0.1], &[0.0; 4]);
        assert!(t.x < 0.0 && t.y.abs() < 1e-15);
        // rear props harder: nose goes down = positive pitch (tilts forward)
        let (_, t) = rotor_wrench(&pos, &p.spin, &[0.1, 0.2, 0.2, 0.1], &[0.0; 4]);
        assert!(t.y > 0.0 && t.x.abs() < 1e-15);
        // ccw props (FR, RL) dragging harder push the body clockwise (negative yaw)
        let (_, t) = rotor_wrench(&pos, &p.spin, &even, &[0.002, 0.001, 0.002, 0.001]);
        assert!(t.z < 0.0);
    }
}
