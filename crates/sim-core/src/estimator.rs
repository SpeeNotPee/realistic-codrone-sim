//! the firmware's view of the drone. the firmware may only ever read an
//! `Estimate`, never the truth, so the drone holds where it THINKS it is and
//! estimator error becomes real drift (SPEC: estimators).
//!
//! Ideal mode (`update`): the estimate is the truth and the rng is never
//! drawn from (M1 behaviour).
//!
//! Realistic mode (`fuse`): built from the sensor readings like the drone's
//! own estimator (assumed structure, the real one is unpublished):
//! - attitude: roll and pitch from a complementary filter (gyro, corrected
//!   toward the accelerometer's gravity direction), heading from the gyro
//!   alone (no compass, so it drifts). modelled in error form: the truth
//!   turned by the integrated gyro error and the filter's tilt error
//! - body rates: the gyro through the firmware's low pass
//! - height: imu prediction corrected toward the bottom range; the barometer
//!   learns its offset meanwhile and takes over (drifting) when the bottom
//!   range has no reading, e.g. above 1.5 m (Robolink: Z combines range and
//!   pressure; above the limit is hardware check 8)
//! - horizontal velocity: imu prediction corrected toward the optical flow
//!   (rotated by the estimated heading); position integrates it. without
//!   usable flow the velocity decays toward zero (assumed)
//! - on the floor with the motors off: zero velocity, zero height
//!
//! height is always over the surface under the bottom range sensor, as the
//! drone's own height is (M5): `set_surface` tells the estimator how high
//! that surface is (a cube top, a pad; 0 on the bare floor). Ideal mode
//! reports the truth over it, Realistic starts from it and then follows the
//! bottom range, which sees the same surface

use crate::body::RigidBody;
use crate::clock::DT;
use crate::environment::{STANDARD_GRAVITY, pressure_altitude};
use crate::frames;
use crate::math::{Quat, Vec3};
use crate::profile::{Profile, SensorParams};
use crate::rng::Rng;
use crate::sensors::{Fresh, SensorReadings};

/// what the firmware knows of its own state, for the estimator
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Ready: on the ground by definition (height 0), motors off
    Landed,
    /// motors cut (Stop): falling, or resting wherever it came down
    MotorsOff,
    /// motors running
    Flying,
}

/// what the firmware believes, in the frames of `frames`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    /// centre of mass, world, m
    pub position: Vec3,
    /// world, m/s
    pub velocity: Vec3,
    pub attitude: Quat,
    /// body frame, rad/s
    pub body_rates: Vec3,
    /// feet (bottom range sensor) above the floor, m
    pub height: f64,
    /// heading, rad, positive left
    pub heading: f64,
    /// measured battery voltage, V
    pub battery_voltage: f64,
}

/// the fused state of Realistic mode
#[derive(Clone, Copy, Debug, PartialEq)]
struct Fused {
    /// horizontal position and velocity in the estimated frame (z unused)
    position: Vec3,
    velocity: Vec3,
    height: f64,
    climb: f64,
    /// accelerometer bias along world z the height filter has learned, m/s2
    climb_bias: f64,
    /// heading error from integrating the gyro, rad
    heading_error: f64,
    /// roll and pitch error of the complementary filter, rad
    tilt: [f64; 2],
    /// roll and pitch gyro bias the filter has learned (its integral term), rad/s
    tilt_gyro_bias: [f64; 2],
    rates: Vec3,
    /// barometric altitude minus height, m (None until the first sample)
    baro_offset: Option<f64>,
}

/// turns the true state and the sensor readings into an estimate
#[derive(Clone, Debug, PartialEq)]
pub struct Estimator {
    /// the bottom range sensor's spot, body frame
    bottom: Vec3,
    /// height of the surface under the bottom range sensor, m (M5)
    surface: f64,
    p: SensorParams,
    /// flow quality the measured drift belongs to (full trust at or above it)
    flow_reference_quality: f64,
    fused: Option<Fused>,
}

/// share of the way a first order filter with time constant `tau` moves in `dt`
fn blend(dt: f64, tau: f64) -> f64 {
    (dt / tau.max(1e-9)).min(1.0)
}

impl Estimator {
    pub fn new(p: &Profile) -> Estimator {
        Estimator {
            bottom: Vec3::new(0.0, 0.0, -p.airframe.cg_height),
            surface: 0.0,
            p: p.sensors.clone(),
            flow_reference_quality: crate::sensors::reference_flow_quality(&p.sensors).max(1e-6),
            fused: None,
        }
    }

    /// the surface under the bottom range sensor is this high now, m
    pub fn set_surface(&mut self, z: f64) {
        self.surface = z;
    }

    /// ideal sensors: returns the truth and draws nothing from `rng`. a later
    /// `fuse` starts again from the truth
    pub fn update(&mut self, truth: &RigidBody, battery_voltage: f64, rng: &mut Rng) -> Estimate {
        let _ = rng;
        self.fused = None;
        Estimate {
            position: truth.position,
            velocity: truth.velocity,
            attitude: truth.attitude,
            body_rates: truth.body_rates,
            height: truth.position.z + truth.attitude.rotate(self.bottom).z - self.surface,
            heading: frames::heading(truth.attitude),
            battery_voltage,
        }
    }

    /// one tick of the Realistic estimator. `truth` is only used for the
    /// error form of the attitude (see the module notes) and to start from
    pub fn fuse(
        &mut self,
        truth: &RigidBody,
        r: &SensorReadings,
        fresh: Fresh,
        phase: Phase,
        battery_voltage: f64,
    ) -> Estimate {
        let landed = phase == Phase::Landed;
        let p = &self.p;
        let bottom = self.bottom;
        let surface = self.surface;
        let f = self.fused.get_or_insert_with(|| Fused {
            position: truth.position,
            velocity: truth.velocity,
            height: truth.position.z + truth.attitude.rotate(bottom).z - surface,
            climb: truth.velocity.z,
            climb_bias: 0.0,
            heading_error: 0.0,
            tilt: [0.0, 0.0],
            tilt_gyro_bias: [0.0, 0.0],
            rates: truth.body_rates,
            baro_offset: None,
        });

        // attitude: gyro error integrates; accelerometer error pulls the tilt
        let gyro_err = r.gyro - truth.body_rates;
        f.heading_error += truth.attitude.rotate(gyro_err).z * DT;
        let k_tilt = blend(DT, p.fusion_tilt_time);
        // what the accelerometer's gravity direction says the tilt error is
        let accel_err = r.accel
            - truth
                .attitude
                .rotate_inv(Vec3::new(0.0, 0.0, STANDARD_GRAVITY));
        let target = [
            accel_err.y / STANDARD_GRAVITY,
            -accel_err.x / STANDARD_GRAVITY,
        ];
        // a PI filter like mahony's: the integral learns the roll/pitch gyro bias,
        // so a constant bias leaves no steady tilt error (yaw can't, no compass)
        let k_bias = DT / (p.fusion_tilt_time * p.fusion_gyro_bias_time).max(1e-9);
        for (i, err) in [gyro_err.x, gyro_err.y].into_iter().enumerate() {
            let innovation = target[i] - f.tilt[i];
            f.tilt_gyro_bias[i] -= innovation * k_bias;
            f.tilt[i] += (err - f.tilt_gyro_bias[i]) * DT + innovation * k_tilt;
        }
        let attitude = (Quat::from_axis_angle(Vec3::Z, f.heading_error)
            * truth.attitude
            * Quat::from_euler(f.tilt[0], f.tilt[1], 0.0))
        .normalized();
        let heading = frames::heading(attitude);

        // rates: the firmware's low pass on the gyro
        let k_rate = 1.0 - (-std::f64::consts::TAU * p.gyro_filter * DT).exp();
        f.rates += (r.gyro - f.rates) * k_rate;

        // imu prediction of the motion
        let accel = attitude.rotate(r.accel) - Vec3::new(0.0, 0.0, STANDARD_GRAVITY);
        // with the motors off, an imu reading 1 g without rotation means the
        // drone rests on something (it can't hover): it has come down
        let resting = phase == Phase::MotorsOff
            && (r.accel.norm() - STANDARD_GRAVITY).abs() < p.fusion_still_accel
            && r.gyro.norm() < p.fusion_still_gyro;
        if landed || resting {
            f.velocity = Vec3::ZERO;
            f.climb = 0.0;
            f.height = 0.0;
        } else {
            f.velocity += Vec3::new(accel.x, accel.y, 0.0) * DT;
            f.climb += (accel.z - f.climb_bias) * DT;
            f.height += f.climb * DT;
        }

        // height: bottom range first, barometer as the fallback. a second
        // order observer (double pole at w) plus a slow integrator that
        // learns the accelerometer's vertical bias, so the barometer phase
        // doesn't inherit it as a climb rate error
        let baro_alt = pressure_altitude(r.pressure_pa);
        if fresh.baro && f.baro_offset.is_none() {
            f.baro_offset = Some(baro_alt - f.height);
        }
        let bias_time = p.fusion_accel_bias_time;
        let correct = |f: &mut Fused, innovation: f64, w: f64, dt: f64| {
            f.height += (2.0 * w * dt).min(1.0) * innovation;
            f.climb += w * w * dt * innovation;
            f.climb_bias -= w * w / bias_time * dt * innovation;
        };
        if !landed {
            match r.bottom_range_m {
                Some(range) if fresh.range => {
                    let innovation = range - f.height;
                    correct(f, innovation, 1.0 / p.fusion_range_time, 1.0 / p.range_rate);
                }
                None if fresh.baro => {
                    if let Some(offset) = f.baro_offset {
                        let innovation = baro_alt - offset - f.height;
                        correct(f, innovation, 1.0 / p.fusion_baro_time, 1.0 / p.baro_rate);
                    }
                }
                _ => {}
            }
        }
        if fresh.baro
            && r.bottom_range_m.is_some()
            && let Some(offset) = f.baro_offset.as_mut()
        {
            let k = blend(1.0 / p.baro_rate, p.fusion_baro_offset_time);
            *offset += (baro_alt - f.height - *offset) * k;
        }

        // horizontal: optical flow when it's good enough, else decay
        if !landed {
            let usable = r.flow_quality >= p.flow_min_quality;
            if fresh.flow && usable {
                let flow = frames::heading_to_world(
                    Vec3::new(r.flow_velocity.x, r.flow_velocity.y, 0.0),
                    heading,
                );
                // trust follows quality (a noisier measurement gets a smaller gain,
                // like a kalman gain) instead of a cliff at the cutoff: a little
                // more vibration mustn't switch the position hold off
                let trust = (r.flow_quality / self.flow_reference_quality).clamp(0.0, 1.0);
                let k = blend(1.0 / p.flow_rate, p.fusion_flow_time) * trust;
                f.velocity += (flow - f.velocity) * k;
            } else if !usable {
                f.velocity -= f.velocity * blend(DT, p.fusion_velocity_decay);
            }
        }
        f.position += Vec3::new(f.velocity.x, f.velocity.y, 0.0) * DT;

        let z = f.height - attitude.rotate(bottom).z;
        Estimate {
            position: Vec3::new(f.position.x, f.position.y, z),
            velocity: Vec3::new(f.velocity.x, f.velocity.y, f.climb),
            attitude,
            body_rates: f.rates,
            height: f.height,
            heading,
            battery_voltage,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::Environment;
    use crate::sensors::Sensors;
    use crate::world::World;

    #[test]
    fn ideal_estimate_is_the_truth() {
        let p = Profile::cde_default();
        let mut e = Estimator::new(&p);
        let mut rng = Rng::new(3);
        let before = rng.clone();
        let mut truth = RigidBody::at_rest(Vec3::new(1.0, 2.0, 0.8));
        truth.velocity = Vec3::new(0.1, 0.2, -0.3);
        truth.attitude = Quat::from_euler(0.0, 0.0, 0.7);
        truth.body_rates = Vec3::new(0.01, 0.02, 0.03);
        let est = e.update(&truth, 3.9, &mut rng);
        assert_eq!(est.position, truth.position);
        assert_eq!(est.velocity, truth.velocity);
        assert_eq!(est.attitude, truth.attitude);
        assert_eq!(est.body_rates, truth.body_rates);
        assert!((est.height - (0.8 - p.airframe.cg_height)).abs() < 1e-15);
        assert!((est.heading - 0.7).abs() < 1e-12);
        assert_eq!(est.battery_voltage, 3.9);
        assert_eq!(rng, before, "ideal sensors draw no noise");
    }

    /// perfect readings of a body: the fused estimate follows the truth
    fn perfect(truth: &RigidBody, height: f64, base: &SensorReadings) -> SensorReadings {
        SensorReadings {
            bottom_range_m: Some(height),
            flow_velocity: truth.attitude.rotate_inv(truth.velocity),
            flow_quality: 1.0,
            accel: truth
                .attitude
                .rotate_inv(Vec3::new(0.0, 0.0, STANDARD_GRAVITY)),
            gyro: truth.body_rates,
            ..*base
        }
    }

    #[test]
    fn perfect_sensors_fuse_to_the_truth() {
        let p = Profile::cde_default();
        let mut e = Estimator::new(&p);
        let mut truth = RigidBody::at_rest(Vec3::new(0.0, 0.0, 0.8));
        truth.velocity = Vec3::new(0.3, -0.1, 0.0);
        let s = Sensors::new(&p, &Environment::ideal(), &truth, &World::default());
        let height = 0.8 - p.airframe.cg_height;
        let mut est = None;
        for _ in 0..2000 {
            truth.position += truth.velocity * DT;
            let r = perfect(&truth, height, &s.readings());
            let fresh = Fresh {
                range: true,
                flow: true,
                baro: true,
            };
            est = Some(e.fuse(&truth, &r, fresh, Phase::Flying, 3.9));
        }
        let est = est.unwrap();
        // one tick of lead (the estimate integrates in the tick it starts)
        assert!(
            (est.position - truth.position).norm() < 1e-3,
            "{:?}",
            est.position
        );
        assert!((est.velocity - truth.velocity).norm() < 1e-9);
        assert!((est.height - height).abs() < 1e-9);
        assert!(est.heading.abs() < 1e-12);
    }

    #[test]
    fn a_flow_error_becomes_a_position_error_and_gyro_bias_heading_drift() {
        let p = Profile::cde_default();
        let mut e = Estimator::new(&p);
        let truth = RigidBody::at_rest(Vec3::new(0.0, 0.0, 0.8));
        let s = Sensors::new(&p, &Environment::ideal(), &truth, &World::default());
        let height = 0.8 - p.airframe.cg_height;
        let mut r = perfect(&truth, height, &s.readings());
        r.flow_velocity = Vec3::new(0.05, 0.0, 0.0);
        r.gyro = Vec3::new(0.0, 0.0, 0.001);
        let fresh = Fresh {
            range: true,
            flow: true,
            baro: true,
        };
        let mut est = e.fuse(&truth, &r, fresh, Phase::Flying, 3.9);
        for _ in 0..10_000 {
            est = e.fuse(&truth, &r, fresh, Phase::Flying, 3.9);
        }
        // 10 s of a 5 cm/s flow error: about 50 cm the drone believes it moved
        assert!((est.position.x - 0.5).abs() < 0.03, "{:?}", est.position);
        // 10 s of a 1 mrad/s gyro bias: 10 mrad of heading
        assert!((est.heading - 0.01).abs() < 1e-3, "{}", est.heading);
        // landed: no motion at all
        let landed = e.fuse(&truth, &r, fresh, Phase::Landed, 3.9);
        assert_eq!(landed.velocity, Vec3::ZERO);
        assert_eq!(landed.height, 0.0);
    }

    #[test]
    fn above_the_range_limit_the_barometer_holds_the_height() {
        let p = Profile::cde_default();
        let mut e = Estimator::new(&p);
        let truth = RigidBody::at_rest(Vec3::new(0.0, 0.0, 1.0));
        let s = Sensors::new(&p, &Environment::ideal(), &truth, &World::default());
        let height = 1.0 - p.airframe.cg_height;
        let ground = s.readings().pressure_pa;
        let at = |h: f64| crate::environment::pressure_at_height(ground, 15.0, h);
        let fresh = Fresh {
            range: true,
            flow: true,
            baro: true,
        };
        let mut r = perfect(&truth, height, &s.readings());
        r.pressure_pa = at(height);
        for _ in 0..3000 {
            e.fuse(&truth, &r, fresh, Phase::Flying, 3.9);
        }
        // the bottom range times out; the baro says 1 m higher
        r.bottom_range_m = None;
        r.pressure_pa = at(height + 1.0);
        let mut est = e.fuse(&truth, &r, fresh, Phase::Flying, 3.9);
        for _ in 0..8000 {
            est = e.fuse(&truth, &r, fresh, Phase::Flying, 3.9);
        }
        assert!((est.height - (height + 1.0)).abs() < 0.05, "{}", est.height);
    }
}
