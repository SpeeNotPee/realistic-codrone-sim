//! the inner loops of the firmware model, from a velocity setpoint down to
//! motor duties:
//!
//! ```text
//! velocity sp --PI--> accel --tilt + collective--> attitude sp
//!     --P--> body rate sp --P x inertia--> torque --mixer--> thrust per motor
//!     --thrust model + measured battery voltage--> duty per motor
//! ```
//!
//! the firmware works with its own nominal model of the drone (mass, inertia,
//! k_T, layout from the profile). it does not know the air density or ground
//! effect; the climb rate integral soaks those up, like on the real drone.
//! scaling the duty by the measured battery voltage is assumed.

use crate::environment::STANDARD_GRAVITY;
use crate::estimator::Estimate;
use crate::frames;
use crate::math::{Quat, Vec3};
use crate::motors::motor_positions;
use crate::profile::{FirmwareParams, Profile};

/// what the firmware believes about the airframe (from the profile)
#[derive(Clone, Debug, PartialEq)]
pub struct NominalModel {
    pub mass: f64,
    pub inertia: Vec3,
    pub thrust_coeff: f64,
    /// k_Q / k_T, m: yaw torque per newton of thrust
    pub torque_per_thrust: f64,
    pub arm_offset: f64,
    pub spin: [f64; 4],
    pub speed_per_volt: f64,
    pub positions: [Vec3; 4],
}

impl NominalModel {
    pub fn from_profile(p: &Profile) -> NominalModel {
        NominalModel {
            mass: p.airframe.mass,
            inertia: p.airframe.inertia,
            thrust_coeff: p.motors.thrust_coeff,
            torque_per_thrust: p.motors.torque_coeff / p.motors.thrust_coeff,
            arm_offset: p.motors.arm_offset,
            spin: p.motors.spin,
            speed_per_volt: p.motors.speed_per_volt,
            positions: motor_positions(&p.motors, p.airframe.cg_height),
        }
    }

    /// most thrust one motor gives at full duty at this voltage, N (standard air)
    pub fn max_motor_thrust(&self, voltage: f64) -> f64 {
        let w = self.speed_per_volt * voltage.max(0.0);
        self.thrust_coeff * w * w
    }
}

/// the attitude loop's input
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeCmd {
    pub roll: f64,
    pub pitch: f64,
    pub yaw_rate: f64,
    /// total thrust, N
    pub thrust: f64,
}

/// integrator state of the velocity loops
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VelocityLoop {
    integral: Vec3,
}

impl VelocityLoop {
    pub fn reset(&mut self) {
        self.integral = Vec3::ZERO;
    }

    /// forget the horizontal integral only (attitude mode flies without it)
    pub fn reset_side(&mut self) {
        self.integral = Vec3::new(0.0, 0.0, self.integral.z);
    }

    /// world velocity setpoint -> world acceleration command (PI, clamped integrals)
    pub fn update(&mut self, p: &FirmwareParams, v_sp: Vec3, est: &Estimate, dt: f64) -> Vec3 {
        let err = v_sp - est.velocity;
        let side = err.horizontal();
        let side_i = clamp_norm(
            self.integral.horizontal() + side * (p.velocity_integral * dt),
            p.velocity_integral_limit,
        );
        let up_i = (self.integral.z + err.z * p.climb_integral * dt)
            .clamp(-p.climb_integral_limit, p.climb_integral_limit);
        self.integral = Vec3::new(side_i.x, side_i.y, up_i);
        side * p.velocity_gain + side_i + Vec3::Z * (p.climb_gain * err.z + up_i)
    }
}

/// world acceleration -> roll and pitch setpoints plus total thrust.
/// tilt is limited to `max_tilt`; the thrust compensates the actual tilt
pub fn accel_to_attitude(
    m: &NominalModel,
    accel: Vec3,
    yaw_rate: f64,
    max_tilt: f64,
    est: &Estimate,
) -> AttitudeCmd {
    let a = frames::world_to_heading(accel, est.heading);
    // wanted thrust direction per kg, heading frame; never asks for negative lift
    let up = (STANDARD_GRAVITY + a.z).max(0.0);
    let side = clamp_norm(a.horizontal(), up * max_tilt.tan());
    let f = Vec3::new(side.x, side.y, up);
    let n = f.norm();
    let (roll, pitch) = if n > 0.0 {
        ((-f.y / n).asin(), f.x.atan2(f.z))
    } else {
        (0.0, 0.0)
    };
    // enough thrust that its vertical part holds the wanted climb at the real tilt
    let tilt_cos = est.attitude.rotate(Vec3::Z).z.max(max_tilt.cos());
    AttitudeCmd {
        roll,
        pitch,
        yaw_rate,
        thrust: m.mass * up / tilt_cos,
    }
}

/// shorten `v` to at most `max` long
pub fn clamp_norm(v: Vec3, max: f64) -> Vec3 {
    let n = v.norm();
    if n > max && n > 0.0 { v * (max / n) } else { v }
}

/// angle errors -> body rate setpoint (euler rates turned into body rates)
pub fn attitude_to_rates(p: &FirmwareParams, cmd: &AttitudeCmd, attitude: Quat) -> Vec3 {
    let (roll, pitch, _) = frames::euler(attitude);
    let d_roll = p.attitude_gain * (cmd.roll - roll);
    let d_pitch = p.attitude_gain * (cmd.pitch - pitch);
    let d_yaw = cmd.yaw_rate;
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    Vec3::new(
        d_roll - d_yaw * sp,
        d_pitch * cr + d_yaw * sr * cp,
        -d_pitch * sr + d_yaw * cr * cp,
    )
}

/// body rate error -> torque, N m
pub fn rates_to_torque(p: &FirmwareParams, m: &NominalModel, rate_sp: Vec3, rates: Vec3) -> Vec3 {
    m.inertia.mul_elem(rate_sp - rates) * p.rate_gain
}

/// total thrust and body torque -> thrust per motor, kept within 0..max. when it
/// can't fit, attitude wins over the collective
pub fn mix(m: &NominalModel, thrust: f64, torque: Vec3, max_motor: f64) -> [f64; 4] {
    // the inverse of motors::rotor_wrench for a square x
    let a2 = 4.0 * m.arm_offset * m.arm_offset;
    let yaw = torque.z / (4.0 * m.torque_per_thrust);
    let mut diff = [0.0; 4];
    for (d, (pos, spin)) in diff.iter_mut().zip(m.positions.iter().zip(m.spin)) {
        *d = (torque.x * pos.y - torque.y * pos.x) / a2 - spin * yaw;
    }
    let hi = diff.iter().copied().fold(f64::MIN, f64::max);
    let lo = diff.iter().copied().fold(f64::MAX, f64::min);
    if hi - lo > max_motor {
        let k = max_motor / (hi - lo);
        diff = diff.map(|d| d * k);
    }
    let hi = diff.iter().copied().fold(f64::MIN, f64::max);
    let lo = diff.iter().copied().fold(f64::MAX, f64::min);
    // collective gives way first, so attitude control is kept
    let base = (thrust / 4.0).min(max_motor - hi).max(-lo);
    diff.map(|d| (base + d).clamp(0.0, max_motor))
}

/// thrust per motor -> duty, using the nominal thrust model and measured voltage
pub fn duties(m: &NominalModel, thrusts: [f64; 4], voltage: f64) -> [f64; 4] {
    if voltage <= 0.0 {
        return [0.0; 4];
    }
    thrusts.map(|t| {
        let w = (t.max(0.0) / m.thrust_coeff).sqrt();
        (w / (m.speed_per_volt * voltage)).clamp(0.0, 1.0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motors::{rotor_wrench, target_speed};
    use std::f64::consts::FRAC_PI_2;

    fn model() -> NominalModel {
        NominalModel::from_profile(&Profile::cde_default())
    }

    fn level_estimate(heading: f64) -> Estimate {
        Estimate {
            position: Vec3::ZERO,
            velocity: Vec3::ZERO,
            attitude: Quat::from_euler(0.0, 0.0, heading),
            body_rates: Vec3::ZERO,
            height: 0.75,
            heading,
            battery_voltage: 3.9,
        }
    }

    #[test]
    fn mixer_inverts_the_rotor_wrench() {
        let m = model();
        let torque = Vec3::new(1e-3, -2e-3, 5e-4);
        let t = mix(&m, 0.6, torque, 1.0);
        let (f, tau) = rotor_wrench(
            &m.positions,
            &m.spin,
            &t,
            &t.map(|x| x * m.torque_per_thrust),
        );
        assert!((f.z - 0.6).abs() < 1e-12);
        assert!((tau - torque).norm() < 1e-12, "{tau:?}");
    }

    #[test]
    fn mixer_keeps_attitude_when_saturated() {
        let m = model();
        let max = 0.2;
        let t = mix(&m, 0.79, Vec3::new(2e-3, 0.0, 0.0), max);
        assert!(t.iter().all(|x| (0.0..=max + 1e-15).contains(x)), "{t:?}");
        let (_, tau) = rotor_wrench(&m.positions, &m.spin, &t, &[0.0; 4]);
        assert!((tau.x - 2e-3).abs() < 1e-9, "roll torque kept: {tau:?}");
        let t = mix(&m, 0.01, Vec3::new(0.0, 0.0, 1e-3), max);
        assert!(t.iter().all(|x| *x >= 0.0));
    }

    #[test]
    fn duty_round_trips_through_the_motor_model() {
        let p = Profile::cde_default();
        let m = model();
        let d = duties(&m, [0.12, 0.13, 0.14, 0.0], 3.8);
        let w = target_speed(&p.motors, d[1], 3.8);
        assert!((p.motors.thrust_coeff * w * w - 0.13).abs() < 1e-12);
        assert_eq!(d[3], 0.0);
        assert_eq!(duties(&m, [0.1; 4], 0.0), [0.0; 4]);
        assert!(duties(&m, [5.0; 4], 3.8).iter().all(|x| *x == 1.0));
    }

    #[test]
    fn forward_acceleration_pitches_forward() {
        let m = model();
        let g = STANDARD_GRAVITY;
        let cmd = accel_to_attitude(&m, Vec3::new(1.0, 0.0, 0.0), 0.0, 0.5, &level_estimate(0.0));
        assert!((cmd.pitch - (1.0 / g).atan()).abs() < 1e-12);
        assert!(cmd.roll.abs() < 1e-12);
        assert!(
            (cmd.thrust - m.mass * g).abs() < 1e-12,
            "level now, so no tilt compensation yet"
        );
        // facing left, world +y is straight ahead
        let cmd = accel_to_attitude(
            &m,
            Vec3::new(0.0, 1.0, 0.0),
            0.0,
            0.5,
            &level_estimate(FRAC_PI_2),
        );
        assert!(cmd.pitch > 0.0 && cmd.roll.abs() < 1e-12);
        // facing forward, world +y is to the left: roll left (negative)
        let cmd = accel_to_attitude(&m, Vec3::new(0.0, 1.0, 0.0), 0.0, 0.5, &level_estimate(0.0));
        assert!(cmd.roll < 0.0 && cmd.pitch.abs() < 1e-12);
    }

    #[test]
    fn tilt_is_limited() {
        let m = model();
        let max = 0.3;
        let cmd = accel_to_attitude(
            &m,
            Vec3::new(20.0, 20.0, 0.0),
            0.0,
            max,
            &level_estimate(0.0),
        );
        let tilt_cos = cmd.roll.cos() * cmd.pitch.cos();
        assert!(
            (tilt_cos - max.cos()).abs() < 1e-9,
            "tilt {}",
            tilt_cos.acos()
        );
    }

    #[test]
    fn rates_and_torques_point_the_right_way() {
        let p = Profile::cde_default();
        let m = model();
        let cmd = AttitudeCmd {
            roll: 0.1,
            pitch: -0.1,
            yaw_rate: 0.5,
            thrust: 0.5,
        };
        let w = attitude_to_rates(&p.firmware, &cmd, Quat::IDENTITY);
        assert!((w.x - p.firmware.attitude_gain * 0.1).abs() < 1e-12);
        assert!((w.y + p.firmware.attitude_gain * 0.1).abs() < 1e-12);
        assert!((w.z - 0.5).abs() < 1e-12);
        let tau = rates_to_torque(&p.firmware, &m, w, Vec3::ZERO);
        assert!((tau.x - m.inertia.x * p.firmware.rate_gain * w.x).abs() < 1e-15);
        assert!(tau.y < 0.0 && tau.z > 0.0);
    }
}
