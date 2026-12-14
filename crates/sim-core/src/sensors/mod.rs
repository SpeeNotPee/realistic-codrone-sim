//! the drone's sensors as the firmware and the telemetry packets see them:
//! front and bottom range (`range`), optical flow, imu, barometer, the
//! drone's own temperature and the two colour sensors (`color`).
//!
//! every sensor runs at its own rate (profile `sensors.*_rate`, assumed until
//! measured; the imu every 1 ms tick) and holds its last reading in between.
//!
//! Ideal mode: no noise, bias, drift or environment effect, and the rng is
//! never touched. the hard limits stay: the 1.5 m range limit (beyond it a
//! range sensor times out, 9999 mm on the wire), never below the minimum
//! reading, the bottom range exactly 0 while landed, the colour sensors only
//! while landed, the cone seeing the floor close ahead on the ground.
//!
//! Realistic mode: every model below, drawing from the run's one rng. a
//! disabled environment group means the reference conditions the profile's
//! measured drift belongs to (floors.toml `reference`, sensors.reference_lux).
//! docs/sensors.md has each model with its sources.
//!
//! M5 (docs/collisions.md): with a course in the world, the downward sensors
//! look at the surface under them: the optical flow tracks the top of a
//! cube or a floor patch (its height, the patch's flow texture), the colour
//! sensors read a patch's or a solid top's colour, and the range sensors
//! meet solids and patch tops (range.rs).

pub mod color;
pub mod floors;
pub mod noise;
pub mod range;

use crate::body::RigidBody;
use crate::clock::DT;
use crate::environment::{Environment, Realism, pressure_at_height};
use crate::math::Vec3;
use crate::profile::{Profile, SensorParams};
use crate::rng::Rng;
use crate::world::{GroundKind, World};
use color::{ColorClass, ColorLook, ColorModel, ColorReading};
use floors::{FloorProperties, FloorTable};
use noise::{Normal, Wander};
use range::{Cone, RangeScene, cone_return, floor_lux};

/// how often the slow biases (gyro bias, baro drift) move, ticks
const SLOW_PERIOD_TICKS: u64 = 100;
/// colour sensors sit this far ahead of / behind the centre, m (assumed; only
/// matters with several colour pads, which the world doesn't have yet)
const COLOR_SENSOR_OFFSET: f64 = 0.03;

/// the latest reading of every sensor
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorReadings {
    /// front range, m. None = timed out (beyond reach or the 1.5 m limit;
    /// 9999 mm on the wire)
    pub front_range_m: Option<f64>,
    /// bottom range, m. Some(0.0) exactly while landed (it switches off so
    /// the colour sensors can work), None = timed out
    pub bottom_range_m: Option<f64>,
    /// optical flow velocity, body frame (x forward, y left; z always 0), m/s,
    /// scaled with the firmware's height estimate as the drone does
    pub flow_velocity: Vec3,
    /// optical flow quality, 0..1 (Ideal: 1)
    pub flow_quality: f64,
    /// barometer, Pa
    pub pressure_pa: f64,
    /// the drone's internal temperature, C (not the room's)
    pub drone_temperature_c: f64,
    /// accelerometer: specific force in the body frame, m/s2 (about +9.8 on z at rest)
    pub accel: Vec3,
    /// gyro, body frame, rad/s
    pub gyro: Vec3,
    /// both colour sensors; None in the air (they only read while landed)
    pub colors: Option<ColorReading>,
}

/// which slow sensors produced a new sample this tick (the imu always does)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Fresh {
    pub range: bool,
    pub flow: bool,
    pub baro: bool,
}

/// everything the sensors look at in one tick
pub struct SensorInput<'a> {
    pub tick: u64,
    pub body: &'a RigidBody,
    /// what an ideal accelerometer reads, body frame, m/s2
    pub specific_force: Vec3,
    /// motors off on the floor (flight state Ready): bottom range off, colour on
    pub landed: bool,
    pub world: &'a World,
    pub env: &'a Environment,
    /// electrical power into the motors, W (self heating)
    pub motor_power: f64,
    /// the firmware's height estimate, m (the flow is scaled with it)
    pub estimated_height: f64,
}

/// optical flow quality, 0..1: the floor's texture times how well lit it is,
/// less with vibration (blur), none below the focus distance
pub fn flow_quality(
    p: &SensorParams,
    floor: &FloorProperties,
    lux: f64,
    vibration: f64,
    height: f64,
) -> f64 {
    if height < p.flow_min_height {
        return 0.0;
    }
    let lux = lux.max(0.0);
    let light = lux / (lux + p.flow_light_half);
    let shake = (1.0 - p.vibration_flow_loss * vibration.clamp(0.0, 1.0)).max(0.0);
    (floor.flow_texture * light * shake).clamp(0.0, 1.0)
}

/// flow quality in the reference conditions (what the measured drift belongs to)
pub fn reference_flow_quality(p: &SensorParams) -> f64 {
    flow_quality(
        p,
        &FloorTable::bundled().reference,
        p.reference_lux,
        0.0,
        p.flow_reference_height,
    )
}

/// how much worse than the reference the flow error is at this quality and
/// height (1 = reference). None when the flow is unusable
pub fn flow_error_scale(p: &SensorParams, quality: f64, height: f64) -> Option<f64> {
    if quality < p.flow_min_quality || quality <= 0.0 {
        return None;
    }
    let h = height.max(p.flow_min_height) / p.flow_reference_height;
    Some(reference_flow_quality(p) / quality * h)
}

/// vibration level (0..) from damaged props and motor imbalance. 0 unless the
/// Condition group is on in Realistic mode
pub fn vibration(p: &SensorParams, env: &Environment) -> f64 {
    if env.realism != Realism::Realistic || !env.condition.enabled {
        return 0.0;
    }
    let c = &env.condition;
    let worst = c
        .motor_thrust_factor
        .iter()
        .map(|f| (1.0 - f).clamp(0.0, 1.0))
        .fold(0.0, f64::max);
    c.vibration.max(0.0) + p.imbalance_vibration * worst
}

/// the sensor biases of the Condition group (zero unless it's on, Realistic)
fn biases(env: &Environment) -> crate::environment::SensorBias {
    if env.realism == Realism::Realistic && env.condition.enabled {
        env.condition.sensor_bias
    } else {
        crate::environment::SensorBias::default()
    }
}

/// state of the Realistic models (drawn on the first Realistic tick)
#[derive(Clone, Debug, PartialEq)]
struct Noisy {
    normal: Normal,
    flow_bias: [Wander; 2],
    gyro_bias: [Wander; 3],
    baro_drift: Wander,
    accel_bias: Vec3,
    temperature: f64,
    /// temperature at the last gyro calibration (power on)
    calibrated_at: f64,
}

/// the whole sensor suite of one drone
#[derive(Clone, Debug)]
pub struct Sensors {
    p: SensorParams,
    colors: ColorModel,
    front: Vec3,
    bottom: Vec3,
    front_cone: Cone,
    bottom_cone: Cone,
    range_period: u64,
    flow_period: u64,
    baro_period: u64,
    color_period: u64,
    noisy: Option<Noisy>,
    readings: SensorReadings,
    fresh: Fresh,
}

fn period(rate_hz: f64) -> u64 {
    ((1.0 / (rate_hz * DT)).round() as u64).max(1)
}

impl Sensors {
    /// readings start as an ideal sensor would see the drone at rest
    pub fn new(profile: &Profile, env: &Environment, body: &RigidBody, world: &World) -> Sensors {
        let p = profile.sensors.clone();
        let cg = profile.airframe.cg_height;
        let mut s = Sensors {
            front_cone: Cone::new(Vec3::X, p.range_cone_half_angle),
            bottom_cone: Cone::new(-Vec3::Z, p.range_cone_half_angle),
            range_period: period(p.range_rate),
            flow_period: period(p.flow_rate),
            baro_period: period(p.baro_rate),
            color_period: period(p.color_rate),
            front: Vec3::new(p.front_range_offset, 0.0, 0.0),
            bottom: Vec3::new(0.0, 0.0, -cg),
            colors: profile.colors.clone(),
            noisy: None,
            readings: SensorReadings {
                front_range_m: None,
                bottom_range_m: Some(0.0),
                flow_velocity: Vec3::ZERO,
                flow_quality: 1.0,
                pressure_pa: env.pressure_pa,
                drone_temperature_c: env.air_temperature_c,
                accel: Vec3::new(0.0, 0.0, crate::environment::STANDARD_GRAVITY),
                gyro: Vec3::ZERO,
                colors: None,
            },
            fresh: Fresh::default(),
            p,
        };
        // first samples of everything, without noise (no rng yet)
        let ideal = Environment {
            realism: Realism::Ideal,
            ..*env
        };
        let mut rng = Rng::new(0);
        s.update(
            &SensorInput {
                tick: 0,
                body,
                specific_force: s.readings.accel,
                landed: true,
                world,
                env: &ideal,
                motor_power: 0.0,
                estimated_height: 0.0,
            },
            &mut rng,
        );
        s
    }

    pub fn readings(&self) -> SensorReadings {
        self.readings
    }

    pub fn fresh(&self) -> Fresh {
        self.fresh
    }

    pub fn params(&self) -> &SensorParams {
        &self.p
    }

    /// one tick: every sensor that is due takes a new sample
    pub fn update(&mut self, i: &SensorInput, rng: &mut Rng) -> SensorReadings {
        let realistic = i.env.realism == Realism::Realistic;
        if !realistic {
            self.noisy = None;
        } else if self.noisy.is_none() {
            self.noisy = Some(self.start_noise(i.env, rng));
        }
        let t = i.tick;
        self.fresh = Fresh {
            range: t.is_multiple_of(self.range_period),
            flow: t.is_multiple_of(self.flow_period),
            baro: t.is_multiple_of(self.baro_period),
        };
        let floor = FloorTable::bundled().effective(i.env);
        let bias = biases(i.env);
        let vib = vibration(&self.p, i.env);
        self.imu(i, vib, &bias, rng);
        if self.fresh.range {
            self.ranges(i, floor, &bias, rng);
        }
        if self.fresh.flow {
            self.flow(i, &floor, vib, &bias, rng);
        }
        if self.fresh.baro {
            self.baro(i, &bias, rng);
        }
        if !i.landed {
            self.readings.colors = None;
        } else if t.is_multiple_of(self.color_period) || self.readings.colors.is_none() {
            self.color(i, &floor, rng);
        }
        self.readings
    }

    fn start_noise(&self, env: &Environment, rng: &mut Rng) -> Noisy {
        let p = &self.p;
        let mut normal = Normal::default();
        let flow_dt = self.flow_period as f64 * DT;
        let slow_dt = SLOW_PERIOD_TICKS as f64 * DT;
        let mut flow_bias = [Wander::new(p.flow_bias_time, flow_dt); 2];
        for w in &mut flow_bias {
            w.start(&mut normal, rng);
        }
        let mut gyro_bias = [Wander::new(p.gyro_bias_time, slow_dt); 3];
        for w in &mut gyro_bias {
            w.start(&mut normal, rng);
        }
        let mut baro_drift = Wander::new(p.baro_drift_time, slow_dt);
        baro_drift.start(&mut normal, rng);
        let accel_bias = normal.vec3(rng) * p.accel_bias;
        let temperature = env.air_temperature_c + p.temperature_idle_rise;
        Noisy {
            normal,
            flow_bias,
            gyro_bias,
            baro_drift,
            accel_bias,
            temperature,
            calibrated_at: temperature,
        }
    }

    fn imu(
        &mut self,
        i: &SensorInput,
        vib: f64,
        bias: &crate::environment::SensorBias,
        rng: &mut Rng,
    ) {
        let rates = i.body.body_rates;
        let Some(n) = self.noisy.as_mut() else {
            self.readings.accel = i.specific_force;
            self.readings.gyro = rates;
            return;
        };
        let p = &self.p;
        if i.tick.is_multiple_of(SLOW_PERIOD_TICKS) {
            for w in &mut n.gyro_bias {
                w.step(&mut n.normal, rng);
            }
        }
        let gyro_bias = Vec3::new(
            n.gyro_bias[0].value,
            n.gyro_bias[1].value,
            n.gyro_bias[2].value,
        ) * p.gyro_bias;
        let warm = p.gyro_temp_coeff * (n.temperature - n.calibrated_at);
        let gyro_sigma = p.gyro_noise.hypot(vib * p.vibration_gyro);
        let accel_sigma = p.accel_noise.hypot(vib * p.vibration_accel);
        self.readings.gyro = rates
            + gyro_bias
            + Vec3::new(warm, warm, warm)
            + n.normal.vec3(rng) * gyro_sigma
            + bias.gyro_dps * (std::f64::consts::PI / 180.0);
        self.readings.accel =
            i.specific_force + n.accel_bias + n.normal.vec3(rng) * accel_sigma + bias.accel_ms2;
    }

    fn ranges(
        &mut self,
        i: &SensorInput,
        floor: FloorProperties,
        bias: &crate::environment::SensorBias,
        rng: &mut Rng,
    ) {
        let scene = RangeScene {
            world: i.world,
            env: i.env,
            p: &self.p,
            floor,
        };
        let q = i.body.attitude;
        let front_at = i.body.position + q.rotate(self.front);
        let front = cone_return(front_at, q, &self.front_cone, &scene, rng);
        let bottom = if i.landed {
            None
        } else {
            let at = i.body.position + q.rotate(self.bottom);
            cone_return(at, q, &self.bottom_cone, &scene, rng)
        };
        let front = self.measured(front, bias.range_m, rng);
        let bottom = if i.landed {
            Some(0.0)
        } else {
            self.measured(bottom, bias.range_m, rng)
        };
        self.readings.front_range_m = front;
        self.readings.bottom_range_m = bottom;
    }

    /// a true return turned into what the sensor reports: noise growing with
    /// distance (Realistic), the bias, never below the minimum reading, and a
    /// timeout past the limit
    fn measured(&mut self, hit: Option<(f64, f64)>, bias: f64, rng: &mut Rng) -> Option<f64> {
        let (d, reach) = hit?;
        let p = &self.p;
        let min = p.range_min_reading / 1000.0;
        let d = match self.noisy.as_mut() {
            None => d,
            Some(n) => {
                let share = (d / reach.max(1e-6)).clamp(0.0, 1.0);
                let [near, far] = p.range_noise;
                let sigma = near + (far - near) * share * share;
                d + sigma * n.normal.draw(rng) + bias
            }
        };
        (d <= p.range_max).then_some(d.max(min))
    }

    fn flow(
        &mut self,
        i: &SensorInput,
        floor: &FloorProperties,
        vib: f64,
        bias: &crate::environment::SensorBias,
        rng: &mut Rng,
    ) {
        let b = i.body;
        let v_body = b.attitude.rotate_inv(b.velocity);
        let v = Vec3::new(v_body.x, v_body.y, 0.0);
        let Some(n) = self.noisy.as_mut() else {
            self.readings.flow_velocity = v;
            self.readings.flow_quality = 1.0;
            return;
        };
        let p = &self.p;
        let (height, floor) = surface_under(i.world, b, self.bottom, floor);
        let floor = &floor;
        let below = b.position;
        let lux = floor_lux(i.env, p, below.x, below.y);
        let q = flow_quality(p, floor, lux, vib, height);
        for w in &mut n.flow_bias {
            w.step(&mut n.normal, rng);
        }
        self.readings.flow_quality = q;
        let Some(scale) = flow_error_scale(p, q, height) else {
            // nothing to track: the sensor reports no motion
            self.readings.flow_velocity = Vec3::ZERO;
            return;
        };
        // the firmware turns image motion into velocity with its own height
        let h_true = height.max(p.flow_min_height);
        let h_scale = i.estimated_height.max(p.flow_min_height) / h_true;
        let wander =
            Vec3::new(n.flow_bias[0].value, n.flow_bias[1].value, 0.0) * p.flow_bias_spread;
        let white = Vec3::new(n.normal.draw(rng), n.normal.draw(rng), 0.0) * p.flow_noise;
        self.readings.flow_velocity =
            v * (h_scale * (1.0 + bias.flow_scale)) + (wander + white) * scale;
    }

    fn baro(&mut self, i: &SensorInput, bias: &crate::environment::SensorBias, rng: &mut Rng) {
        let b = i.body;
        let p = &self.p;
        let height = (b.position.z + b.attitude.rotate(self.bottom).z).max(0.0);
        let truth = pressure_at_height(i.env.pressure_pa, i.env.air_temperature_c, height);
        let Some(n) = self.noisy.as_mut() else {
            self.readings.pressure_pa = truth;
            self.readings.drone_temperature_c = i.env.air_temperature_c;
            return;
        };
        if i.tick.is_multiple_of(SLOW_PERIOD_TICKS) {
            n.baro_drift.step(&mut n.normal, rng);
        }
        self.readings.pressure_pa = truth
            + n.baro_drift.value * p.baro_drift
            + p.baro_noise * n.normal.draw(rng)
            + bias.pressure_pa;
        // self heating: first order toward room + idle rise + motor power share
        let target = i.env.air_temperature_c
            + p.temperature_idle_rise
            + p.temperature_rise_per_watt * i.motor_power.max(0.0);
        let dt = self.baro_period as f64 * DT;
        n.temperature += (target - n.temperature) * (1.0 - (-dt / p.temperature_time).exp());
        self.readings.drone_temperature_c = n.temperature;
    }

    fn color(&mut self, i: &SensorInput, floor: &FloorProperties, rng: &mut Rng) {
        let b = i.body;
        let p = &self.p;
        let at = |dx: f64| b.position + b.attitude.rotate(Vec3::new(dx, 0.0, 0.0));
        let spots = [at(COLOR_SENSOR_OFFSET), at(-COLOR_SENSOR_OFFSET)];
        let under = spots.map(|s| color_at(i.world, s));
        let gains = spots.map(|s| color::light_gain(floor_lux(i.env, p, s.x, s.y), p));
        let reading = match self.noisy.as_mut() {
            None => {
                let look = ColorLook {
                    realistic: None,
                    light_gain: [1.0, 1.0],
                };
                self.colors.read(under, &look, &mut Normal::default(), rng)
            }
            Some(n) => {
                let look = ColorLook {
                    realistic: Some((p, floor.hsvl)),
                    light_gain: gains,
                };
                self.colors.read(under, &look, &mut n.normal, rng)
            }
        };
        self.readings.colors = Some(reading);
    }
}

/// the true colour class on the floor at (x, y) (a patch there, or the
/// colour card), for tests and the app. a cube top: `class_below`
pub fn class_under(world: &World, x: f64, y: f64) -> ColorClass {
    world.floor_color(x, y).unwrap_or_default()
}

/// the true colour class of the first surface below a point (a solid's top,
/// a patch or the floor), for tests and the app
pub fn class_below(world: &World, at: Vec3) -> ColorClass {
    color_at(world, at).unwrap_or_default()
}

/// what a colour sensor at `at` sees under it
fn color_at(world: &World, at: Vec3) -> Option<ColorClass> {
    if world.solids().is_empty() {
        return world.floor_color(at.x, at.y);
    }
    let g = world.ground_below(at);
    world.color_on(g.kind, at.x, at.y)
}

/// the height of the bottom sensor over the surface under it, and what the
/// optical flow sees there (a patch's texture, else the floor's)
fn surface_under(
    world: &World,
    b: &RigidBody,
    bottom: Vec3,
    floor: &FloorProperties,
) -> (f64, FloorProperties) {
    let height = b.position.z + b.attitude.rotate(bottom).z;
    if !world.has_course() {
        return (height, *floor);
    }
    let g = world.ground_below(b.position + b.attitude.rotate(bottom));
    let mut seen = *floor;
    if let GroundKind::Patch(i) = g.kind
        && let Some(t) = world.patches()[i].flow_texture
    {
        seen.flow_texture = t.clamp(0.0, 1.0);
    }
    (height - g.z, seen)
}
