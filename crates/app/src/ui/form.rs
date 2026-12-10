//! what the physics panel edits: every environment factor in the spec's
//! units (C, %, kPa or m, m/s, deg, lux, ms, g, mm). turns into a
//! sim_core::Environment and back, and into a user preset.
//!
//! air factors that are off use standard air (as in M3). an M4 group that is
//! off becomes sim-core's neutral default for that group; the form keeps its
//! values so switching the group back on restores them.

use super::data::Param;
use super::limits::{Limits, limits};
use super::presets::{
    ConditionPreset, DraftsPreset, FloorPreset, HealthPreset, LightingPreset, Preset, RadioPreset,
    SunPatchPreset, Value, VentPreset, surface_from_name, surface_name, vent_kind_from_name,
    vent_kind_name,
};
use sim_core::environment::{
    BatteryHealth, Drafts, DroneCondition, Floor, FloorSurface, Lighting, MAX_SUN_PATCHES,
    MAX_VENTS, RadioConditions, STANDARD_PRESSURE, STANDARD_TEMPERATURE_C, SensorBias, SunPatch,
    Vent, VentKind, pressure_altitude, pressure_at_elevation,
};
use sim_core::{Environment, Realism, Vec3};

const PA_PER_KPA: f64 = 1000.0;
const PERCENT: f64 = 100.0;
const G_PER_KG: f64 = 1000.0;
const MM_PER_M: f64 = 1000.0;
const FULL_TURN_DEG: f64 = 360.0;

/// an air factor with its own on/off switch. off = standard conditions
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Factor {
    pub on: bool,
    pub value: f64,
}

impl Factor {
    fn from_value(p: &Option<Value<f64>>, default: f64) -> Factor {
        match p {
            Some(p) => Factor {
                on: true,
                value: p.value,
            },
            None => Factor {
                on: false,
                value: default,
            },
        }
    }
}

/// how the air pressure is given
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AirBy {
    Pressure,
    Elevation,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DraftsForm {
    pub on: bool,
    /// m/s
    pub wind_speed: f64,
    /// deg, the way the air moves, counterclockwise from +x
    pub wind_direction_deg: f64,
    /// m/s
    pub gust_strength: f64,
    /// m/s rms
    pub turbulence: f64,
    pub vents: Vec<VentForm>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VentForm {
    pub kind: VentKind,
    /// sim frame, m
    pub position: [f64; 3],
    /// deg counterclockwise from +x
    pub heading_deg: f64,
    /// deg above the horizontal
    pub tilt_deg: f64,
    /// m/s
    pub speed: f64,
    /// m
    pub radius: f64,
    /// m
    pub reach: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LightingForm {
    pub on: bool,
    pub lux: f64,
    pub patches: Vec<SunPatchForm>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SunPatchForm {
    /// sim frame x, y, m
    pub center: [f64; 2],
    /// m
    pub radius: f64,
    pub lux: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloorForm {
    pub on: bool,
    pub surface: FloorSurface,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RadioForm {
    pub on: bool,
    pub latency_ms: f64,
    pub jitter_ms: f64,
    pub loss_pct: f64,
    pub bursts_per_min: f64,
    pub burst_ms: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HealthForm {
    pub on: bool,
    pub capacity_pct: f64,
    /// multiple of new
    pub resistance: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConditionForm {
    pub on: bool,
    /// % of healthy, FR RR RL FL
    pub motor_pct: [f64; 4],
    /// 0..1
    pub vibration: f64,
    pub payload_g: f64,
    /// body frame, mm
    pub com_mm: [f64; 3],
    /// roll, pitch, deg
    pub trim_deg: [f64; 2],
    pub gyro_dps: [f64; 3],
    pub accel_ms2: [f64; 3],
    pub range_mm: f64,
    pub pressure_pa: f64,
    pub flow_scale_pct: f64,
}

/// what the physics panel edits. turns into a sim_core::Environment
#[derive(Debug, Clone, PartialEq)]
pub struct PhysicsForm {
    pub realism: Realism,
    /// C
    pub temperature: Factor,
    /// %
    pub humidity: Factor,
    pub air_on: bool,
    pub air_by: AirBy,
    pub pressure_kpa: f64,
    pub elevation_m: f64,
    /// C
    pub battery_temperature: Factor,
    /// %
    pub battery_start_pct: f64,
    pub drafts: DraftsForm,
    pub lighting: LightingForm,
    pub floor: FloorForm,
    pub radio: RadioForm,
    pub health: HealthForm,
    pub condition: ConditionForm,
}

impl Default for PhysicsForm {
    fn default() -> PhysicsForm {
        PhysicsForm::from_environment(&Environment::ideal())
    }
}

/// deg -> a horizontal unit vector, counterclockwise from +x
fn heading_vector(heading_deg: f64, tilt_deg: f64) -> Vec3 {
    let (h, t) = (heading_deg.to_radians(), tilt_deg.to_radians());
    Vec3::new(t.cos() * h.cos(), t.cos() * h.sin(), t.sin())
}

/// heading (0..360) and tilt (deg) of a direction; 0, 0 for a zero vector
fn heading_of(v: Vec3) -> (f64, f64) {
    let flat = v.x.hypot(v.y);
    if flat == 0.0 && v.z == 0.0 {
        return (0.0, 0.0);
    }
    let heading = if flat == 0.0 {
        0.0
    } else {
        v.y.atan2(v.x).to_degrees().rem_euclid(FULL_TURN_DEG)
    };
    (heading, v.z.atan2(flat).to_degrees())
}

fn value_or(v: &Option<Value<f64>>, neutral: f64) -> f64 {
    v.as_ref().map_or(neutral, |v| v.value)
}

impl DraftsForm {
    fn off() -> DraftsForm {
        DraftsForm {
            on: false,
            wind_speed: 0.0,
            wind_direction_deg: 0.0,
            gust_strength: 0.0,
            turbulence: 0.0,
            vents: Vec::new(),
        }
    }

    fn from_env(d: &Drafts) -> DraftsForm {
        if !d.enabled {
            return DraftsForm::off();
        }
        let (direction, _) = heading_of(Vec3::new(d.wind.x, d.wind.y, 0.0));
        DraftsForm {
            on: true,
            wind_speed: d.wind.x.hypot(d.wind.y),
            wind_direction_deg: direction,
            gust_strength: d.gust_strength,
            turbulence: d.turbulence,
            vents: d.vents.iter().flatten().map(VentForm::from_env).collect(),
        }
    }

    fn to_env(&self) -> Drafts {
        if !self.on {
            return Drafts::default();
        }
        let mut vents = [None; MAX_VENTS];
        for (slot, v) in vents.iter_mut().zip(&self.vents) {
            *slot = Some(v.to_env());
        }
        Drafts {
            enabled: true,
            wind: heading_vector(self.wind_direction_deg, 0.0) * self.wind_speed,
            gust_strength: self.gust_strength,
            turbulence: self.turbulence,
            vents,
        }
    }

    fn from_preset(p: &Option<DraftsPreset>) -> DraftsForm {
        let Some(d) = p else {
            return DraftsForm::off();
        };
        DraftsForm {
            on: true,
            wind_speed: value_or(&d.wind_speed, 0.0),
            wind_direction_deg: value_or(&d.wind_direction, 0.0),
            gust_strength: value_or(&d.gust_strength, 0.0),
            turbulence: value_or(&d.turbulence, 0.0),
            vents: d
                .vents
                .iter()
                .take(MAX_VENTS)
                .map(|v| VentForm {
                    kind: vent_kind_from_name(&v.kind).unwrap_or_default(),
                    position: v.position,
                    heading_deg: v.heading,
                    tilt_deg: v.tilt,
                    speed: v.speed,
                    radius: v.radius,
                    reach: v.reach,
                })
                .collect(),
        }
    }
}

impl VentForm {
    /// a new vent at `position` blowing along `heading_deg`, at the start
    /// values of the limits
    pub fn new(position: [f64; 3], heading_deg: f64, l: &Limits) -> VentForm {
        VentForm {
            kind: VentKind::Vent,
            position,
            heading_deg,
            tilt_deg: 0.0,
            speed: l.vent_speed.start_or(0.0),
            radius: l.vent_radius.start_or(l.vent_radius.min),
            reach: l.vent_reach.start_or(l.vent_reach.min),
        }
    }

    fn from_env(v: &Vent) -> VentForm {
        let (heading_deg, tilt_deg) = heading_of(v.direction);
        VentForm {
            kind: v.kind,
            position: [v.position.x, v.position.y, v.position.z],
            heading_deg,
            tilt_deg,
            speed: v.speed,
            radius: v.radius,
            reach: v.reach,
        }
    }

    pub fn to_env(&self) -> Vent {
        let [x, y, z] = self.position;
        Vent {
            kind: self.kind,
            position: Vec3::new(x, y, z),
            direction: heading_vector(self.heading_deg, self.tilt_deg),
            speed: self.speed,
            radius: self.radius,
            reach: self.reach,
        }
    }
}

impl LightingForm {
    fn off(l: &Limits) -> LightingForm {
        LightingForm {
            on: false,
            lux: l.illuminance.start_or(l.illuminance.max),
            patches: Vec::new(),
        }
    }

    fn from_env(g: &Lighting, l: &Limits) -> LightingForm {
        if !g.enabled {
            return LightingForm::off(l);
        }
        LightingForm {
            on: true,
            lux: g.illuminance_lux,
            patches: g
                .sun_patches
                .iter()
                .flatten()
                .map(|s| SunPatchForm {
                    center: [s.center.x, s.center.y],
                    radius: s.radius,
                    lux: s.illuminance_lux,
                })
                .collect(),
        }
    }

    fn to_env(&self) -> Lighting {
        if !self.on {
            return Lighting::default();
        }
        let mut sun_patches = [None; MAX_SUN_PATCHES];
        for (slot, s) in sun_patches.iter_mut().zip(&self.patches) {
            *slot = Some(s.to_env());
        }
        Lighting {
            enabled: true,
            illuminance_lux: self.lux,
            sun_patches,
        }
    }

    fn from_preset(p: &Option<LightingPreset>, l: &Limits) -> LightingForm {
        let Some(g) = p else {
            return LightingForm::off(l);
        };
        LightingForm {
            on: true,
            lux: g.illuminance.value,
            patches: g
                .sun_patches
                .iter()
                .take(MAX_SUN_PATCHES)
                .map(|s| SunPatchForm {
                    center: s.center,
                    radius: s.radius,
                    lux: s.illuminance,
                })
                .collect(),
        }
    }
}

impl SunPatchForm {
    pub fn new(center: [f64; 2], l: &Limits) -> SunPatchForm {
        SunPatchForm {
            center,
            radius: l.sun_radius.start_or(l.sun_radius.min),
            lux: l.sun_illuminance.start_or(l.sun_illuminance.min),
        }
    }

    pub fn to_env(&self) -> SunPatch {
        SunPatch {
            center: Vec3::new(self.center[0], self.center[1], 0.0),
            radius: self.radius,
            illuminance_lux: self.lux,
        }
    }
}

impl RadioForm {
    fn off() -> RadioForm {
        RadioForm::from_env(&RadioConditions::default(), false)
    }

    fn from_env(r: &RadioConditions, on: bool) -> RadioForm {
        RadioForm {
            on,
            latency_ms: r.extra_latency_ms,
            jitter_ms: r.jitter_ms,
            loss_pct: r.loss * PERCENT,
            bursts_per_min: r.bursts_per_minute,
            burst_ms: r.burst_length_ms,
        }
    }

    fn to_env(self) -> RadioConditions {
        if !self.on {
            return RadioConditions::default();
        }
        RadioConditions {
            enabled: true,
            extra_latency_ms: self.latency_ms,
            jitter_ms: self.jitter_ms,
            loss: self.loss_pct / PERCENT,
            bursts_per_minute: self.bursts_per_min,
            burst_length_ms: self.burst_ms,
        }
    }
}

impl HealthForm {
    fn from_env(h: &BatteryHealth) -> HealthForm {
        let h = if h.enabled {
            *h
        } else {
            BatteryHealth::default()
        };
        HealthForm {
            on: h.enabled,
            capacity_pct: h.capacity_factor * PERCENT,
            resistance: h.resistance_factor,
        }
    }

    fn to_env(self) -> BatteryHealth {
        if !self.on {
            return BatteryHealth::default();
        }
        BatteryHealth {
            enabled: true,
            capacity_factor: self.capacity_pct / PERCENT,
            resistance_factor: self.resistance,
        }
    }
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn vec3(v: [f64; 3], scale: f64) -> Vec3 {
    Vec3::new(v[0] * scale, v[1] * scale, v[2] * scale)
}

impl ConditionForm {
    fn from_env(c: &DroneCondition) -> ConditionForm {
        let c = if c.enabled {
            *c
        } else {
            DroneCondition::default()
        };
        let b = c.sensor_bias;
        ConditionForm {
            on: c.enabled,
            motor_pct: c.motor_thrust_factor.map(|f| f * PERCENT),
            vibration: c.vibration,
            payload_g: c.payload_kg * G_PER_KG,
            com_mm: v3(c.com_offset).map(|m| m * MM_PER_M),
            trim_deg: c.trim_offset_deg,
            gyro_dps: v3(b.gyro_dps),
            accel_ms2: v3(b.accel_ms2),
            range_mm: b.range_m * MM_PER_M,
            pressure_pa: b.pressure_pa,
            flow_scale_pct: b.flow_scale * PERCENT,
        }
    }

    fn to_env(self) -> DroneCondition {
        if !self.on {
            return DroneCondition::default();
        }
        DroneCondition {
            enabled: true,
            motor_thrust_factor: self.motor_pct.map(|p| p / PERCENT),
            vibration: self.vibration,
            payload_kg: self.payload_g / G_PER_KG,
            com_offset: vec3(self.com_mm, 1.0 / MM_PER_M),
            trim_offset_deg: self.trim_deg,
            sensor_bias: SensorBias {
                gyro_dps: vec3(self.gyro_dps, 1.0),
                accel_ms2: vec3(self.accel_ms2, 1.0),
                range_m: self.range_mm / MM_PER_M,
                pressure_pa: self.pressure_pa,
                flow_scale: self.flow_scale_pct / PERCENT,
            },
        }
    }

    fn from_preset(p: &Option<ConditionPreset>) -> ConditionForm {
        let neutral = ConditionForm::from_env(&DroneCondition::default());
        let Some(c) = p else {
            return neutral;
        };
        let or = |v: &Option<Value<f64>>, n: f64| value_or(v, n);
        ConditionForm {
            on: true,
            motor_pct: c
                .motor_thrust
                .as_ref()
                .map_or(neutral.motor_pct, |v| v.value),
            vibration: or(&c.vibration, neutral.vibration),
            payload_g: or(&c.payload, neutral.payload_g),
            com_mm: c.com_offset.as_ref().map_or(neutral.com_mm, |v| v.value),
            trim_deg: c.trim_offset.as_ref().map_or(neutral.trim_deg, |v| v.value),
            gyro_dps: c.gyro_bias.as_ref().map_or(neutral.gyro_dps, |v| v.value),
            accel_ms2: c.accel_bias.as_ref().map_or(neutral.accel_ms2, |v| v.value),
            range_mm: or(&c.range_bias, neutral.range_mm),
            pressure_pa: or(&c.pressure_bias, neutral.pressure_pa),
            flow_scale_pct: or(&c.flow_scale, neutral.flow_scale_pct),
        }
    }
}

impl PhysicsForm {
    pub fn from_preset(p: &Preset) -> PhysicsForm {
        let l = limits();
        let (air_on, air_by, pressure_kpa, elevation_m) = match (&p.pressure, &p.elevation) {
            (Some(kpa), _) => (
                true,
                AirBy::Pressure,
                kpa.value,
                pressure_altitude(kpa.value * PA_PER_KPA),
            ),
            (None, Some(m)) => (
                true,
                AirBy::Elevation,
                pressure_at_elevation(m.value) / PA_PER_KPA,
                m.value,
            ),
            (None, None) => (false, AirBy::Elevation, STANDARD_PRESSURE / PA_PER_KPA, 0.0),
        };
        let radio = match &p.radio {
            None => RadioForm::off(),
            Some(r) => RadioForm {
                on: true,
                latency_ms: value_or(&r.extra_latency, 0.0),
                jitter_ms: value_or(&r.jitter, 0.0),
                loss_pct: value_or(&r.loss, 0.0),
                bursts_per_min: value_or(&r.bursts_per_minute, 0.0),
                burst_ms: value_or(&r.burst_length, 0.0),
            },
        };
        let health = match &p.battery_health {
            None => HealthForm::from_env(&BatteryHealth::default()),
            Some(h) => HealthForm {
                on: true,
                capacity_pct: value_or(&h.capacity, PERCENT),
                resistance: value_or(&h.resistance, 1.0),
            },
        };
        PhysicsForm {
            realism: p.realism(),
            temperature: Factor::from_value(&p.air_temperature, STANDARD_TEMPERATURE_C),
            humidity: Factor::from_value(&p.relative_humidity, 0.0),
            air_on,
            air_by,
            pressure_kpa,
            elevation_m,
            battery_temperature: Factor::from_value(&p.battery_temperature, STANDARD_TEMPERATURE_C),
            battery_start_pct: p.battery_start.value,
            drafts: DraftsForm::from_preset(&p.drafts),
            lighting: LightingForm::from_preset(&p.lighting, l),
            floor: FloorForm {
                on: p.floor.is_some(),
                surface: p
                    .floor
                    .as_ref()
                    .and_then(|f| surface_from_name(&f.surface.value))
                    .unwrap_or_default(),
            },
            radio,
            health,
            condition: ConditionForm::from_preset(&p.condition),
        }
    }

    /// the form that reproduces an environment (air factors at their
    /// standard values and disabled groups show as switched off)
    pub fn from_environment(env: &Environment) -> PhysicsForm {
        let l = limits();
        let std = Environment::standard();
        let pressure_kpa = env.pressure_pa / PA_PER_KPA;
        PhysicsForm {
            realism: env.realism,
            temperature: Factor {
                on: env.air_temperature_c != std.air_temperature_c,
                value: env.air_temperature_c,
            },
            humidity: Factor {
                on: env.relative_humidity != std.relative_humidity,
                value: env.relative_humidity * PERCENT,
            },
            air_on: env.pressure_pa != std.pressure_pa,
            air_by: AirBy::Pressure,
            pressure_kpa,
            elevation_m: pressure_altitude(env.pressure_pa),
            battery_temperature: Factor {
                on: env.battery_temperature_c.is_some(),
                value: env.battery_temperature_c.unwrap_or(STANDARD_TEMPERATURE_C),
            },
            battery_start_pct: env.battery_start_charge * PERCENT,
            drafts: DraftsForm::from_env(&env.drafts),
            lighting: LightingForm::from_env(&env.lighting, l),
            floor: FloorForm {
                on: env.floor.enabled,
                surface: env.floor.surface,
            },
            radio: if env.radio.enabled {
                RadioForm::from_env(&env.radio, true)
            } else {
                RadioForm::off()
            },
            health: HealthForm::from_env(&env.battery_health),
            condition: ConditionForm::from_env(&env.condition),
        }
    }

    /// station pressure this form asks for, Pa
    pub fn pressure_pa(&self) -> f64 {
        if !self.air_on {
            return STANDARD_PRESSURE;
        }
        match self.air_by {
            AirBy::Pressure => self.pressure_kpa * PA_PER_KPA,
            AirBy::Elevation => pressure_at_elevation(self.elevation_m),
        }
    }

    pub fn to_environment(&self) -> Environment {
        let std = Environment::standard();
        let on = |f: Factor, standard: f64| if f.on { f.value } else { standard };
        Environment {
            realism: self.realism,
            air_temperature_c: on(self.temperature, std.air_temperature_c),
            pressure_pa: self.pressure_pa(),
            relative_humidity: on(self.humidity, 0.0) / PERCENT,
            battery_temperature_c: self
                .battery_temperature
                .on
                .then_some(self.battery_temperature.value),
            battery_start_charge: self.battery_start_pct / PERCENT,
            drafts: self.drafts.to_env(),
            lighting: self.lighting.to_env(),
            floor: if self.floor.on {
                Floor {
                    enabled: true,
                    surface: self.floor.surface,
                }
            } else {
                Floor::default()
            },
            radio: self.radio.to_env(),
            battery_health: self.health.to_env(),
            condition: self.condition.to_env(),
        }
    }

    /// save the form as a user preset (no ranges: Randomize draws from the
    /// bundled presets' ranges or ones written by hand)
    pub fn to_preset(&self, name: &str) -> Preset {
        const SOURCE: &str = "user";
        const NOTE: &str = "saved from the physics panel";
        let user = |v: f64, unit: &str| Value::new(v, unit, SOURCE, NOTE);
        let drafts = self.drafts.on.then(|| DraftsPreset {
            wind_speed: Some(user(self.drafts.wind_speed, "m/s")),
            wind_direction: Some(user(self.drafts.wind_direction_deg, "deg")),
            gust_strength: Some(user(self.drafts.gust_strength, "m/s")),
            turbulence: Some(user(self.drafts.turbulence, "m/s")),
            vents: self
                .drafts
                .vents
                .iter()
                .map(|v| VentPreset {
                    kind: vent_kind_name(v.kind).into(),
                    position: v.position,
                    heading: v.heading_deg,
                    tilt: v.tilt_deg,
                    speed: v.speed,
                    speed_range: None,
                    radius: v.radius,
                    reach: v.reach,
                    source: SOURCE.into(),
                    note: NOTE.into(),
                })
                .collect(),
        });
        let lighting = self.lighting.on.then(|| LightingPreset {
            illuminance: user(self.lighting.lux, "lux"),
            sun_patches: self
                .lighting
                .patches
                .iter()
                .map(|s| SunPatchPreset {
                    center: s.center,
                    radius: s.radius,
                    illuminance: s.lux,
                    source: SOURCE.into(),
                    note: NOTE.into(),
                })
                .collect(),
        });
        let r = &self.radio;
        let radio = r.on.then(|| RadioPreset {
            extra_latency: Some(user(r.latency_ms, "ms")),
            jitter: Some(user(r.jitter_ms, "ms")),
            loss: Some(user(r.loss_pct, "%")),
            bursts_per_minute: Some(user(r.bursts_per_min, "1/min")),
            burst_length: Some(user(r.burst_ms, "ms")),
        });
        let h = &self.health;
        let battery_health = h.on.then(|| HealthPreset {
            capacity: Some(user(h.capacity_pct, "%")),
            resistance: Some(user(h.resistance, "1")),
        });
        let c = &self.condition;
        let condition = c.on.then(|| ConditionPreset {
            motor_thrust: Some(Value::new(c.motor_pct, "%", SOURCE, NOTE)),
            vibration: Some(user(c.vibration, "1")),
            payload: Some(user(c.payload_g, "g")),
            com_offset: Some(Value::new(c.com_mm, "mm", SOURCE, NOTE)),
            trim_offset: Some(Value::new(c.trim_deg, "deg", SOURCE, NOTE)),
            gyro_bias: Some(Value::new(c.gyro_dps, "deg/s", SOURCE, NOTE)),
            accel_bias: Some(Value::new(c.accel_ms2, "m/s2", SOURCE, NOTE)),
            range_bias: Some(user(c.range_mm, "mm")),
            pressure_bias: Some(user(c.pressure_pa, "Pa")),
            flow_scale: Some(user(c.flow_scale_pct, "%")),
        });
        Preset {
            name: name.into(),
            description: NOTE.into(),
            realism: Param::new(
                match self.realism {
                    Realism::Ideal => "ideal".into(),
                    Realism::Realistic => "realistic".into(),
                },
                "",
                SOURCE,
                "",
            ),
            air_temperature: self
                .temperature
                .on
                .then(|| user(self.temperature.value, "C")),
            relative_humidity: self.humidity.on.then(|| user(self.humidity.value, "%")),
            pressure: (self.air_on && self.air_by == AirBy::Pressure)
                .then(|| user(self.pressure_kpa, "kPa")),
            elevation: (self.air_on && self.air_by == AirBy::Elevation)
                .then(|| user(self.elevation_m, "m")),
            battery_temperature: self
                .battery_temperature
                .on
                .then(|| user(self.battery_temperature.value, "C")),
            battery_start: user(self.battery_start_pct, "%"),
            drafts,
            lighting,
            floor: self.floor.on.then(|| FloorPreset {
                surface: Value::new(surface_name(self.floor.surface).into(), "", SOURCE, NOTE),
            }),
            radio,
            battery_health,
            condition,
        }
    }
}

/// every number of an environment in a fixed order (switches and choices as
/// 0/1/index), for comparing two of them with a tolerance
pub fn flatten(env: &Environment) -> Vec<f64> {
    let b = |x: bool| f64::from(u8::from(x));
    let mut out = vec![
        b(env.realism == Realism::Realistic),
        env.air_temperature_c,
        env.pressure_pa,
        env.relative_humidity,
        b(env.battery_temperature_c.is_some()),
        env.battery_temperature_c.unwrap_or(0.0),
        env.battery_start_charge,
    ];
    let d = &env.drafts;
    out.extend([
        b(d.enabled),
        d.wind.x,
        d.wind.y,
        d.wind.z,
        d.gust_strength,
        d.turbulence,
    ]);
    for v in &d.vents {
        out.push(b(v.is_some()));
        let v = v.unwrap_or_default();
        out.extend([
            v.kind as u8 as f64,
            v.position.x,
            v.position.y,
            v.position.z,
            v.direction.x,
            v.direction.y,
            v.direction.z,
            v.speed,
            v.radius,
            v.reach,
        ]);
    }
    let g = &env.lighting;
    out.extend([b(g.enabled), g.illuminance_lux]);
    for s in &g.sun_patches {
        out.push(b(s.is_some()));
        let s = s.unwrap_or_default();
        out.extend([
            s.center.x,
            s.center.y,
            s.center.z,
            s.radius,
            s.illuminance_lux,
        ]);
    }
    out.extend([b(env.floor.enabled), env.floor.surface as u8 as f64]);
    let r = &env.radio;
    out.extend([
        b(r.enabled),
        r.extra_latency_ms,
        r.jitter_ms,
        r.loss,
        r.bursts_per_minute,
        r.burst_length_ms,
    ]);
    let h = &env.battery_health;
    out.extend([b(h.enabled), h.capacity_factor, h.resistance_factor]);
    let c = &env.condition;
    out.push(b(c.enabled));
    out.extend(c.motor_thrust_factor);
    out.extend([c.vibration, c.payload_kg]);
    out.extend(v3(c.com_offset));
    out.extend(c.trim_offset_deg);
    let s = &c.sensor_bias;
    out.extend(v3(s.gyro_dps));
    out.extend(v3(s.accel_ms2));
    out.extend([s.range_m, s.pressure_pa, s.flow_scale]);
    out
}

/// the same environment up to rounding (unit conversions in the form)
pub fn same_environment(a: &Environment, b: &Environment) -> bool {
    let (fa, fb) = (flatten(a), flatten(b));
    fa.len() == fb.len()
        && fa
            .iter()
            .zip(&fb)
            .all(|(x, y)| (x - y).abs() <= 1e-9 * x.abs().max(y.abs()).max(1.0))
}

#[cfg(test)]
mod tests {
    use super::super::presets::bundled;
    use super::*;

    #[test]
    fn the_ideal_preset_is_sim_cores_ideal_environment() {
        let ideal = bundled().remove(0);
        let env = PhysicsForm::from_preset(&ideal).to_environment();
        assert_eq!(env, Environment::ideal());
    }

    #[test]
    fn realistic_presets_get_thinner_air_toward_the_worst_case() {
        let rho: Vec<f64> = bundled()
            .iter()
            .map(|p| {
                PhysicsForm::from_preset(p)
                    .to_environment()
                    .effective_air_density()
            })
            .collect();
        assert!(rho[1] < rho[0] + 1e-9, "{rho:?}");
        assert!(rho[3] < rho[2] && rho[2] <= rho[1], "{rho:?}");
    }

    #[test]
    fn switched_off_factors_and_groups_are_neutral() {
        let mut f = PhysicsForm::from_preset(&bundled()[3]);
        f.temperature.on = false;
        f.humidity.on = false;
        f.air_on = false;
        f.drafts.on = false;
        f.lighting.on = false;
        f.floor.on = false;
        f.radio.on = false;
        f.health.on = false;
        f.condition.on = false;
        let env = f.to_environment();
        assert_eq!(env.air_temperature_c, STANDARD_TEMPERATURE_C);
        assert_eq!(env.relative_humidity, 0.0);
        assert_eq!(env.pressure_pa, STANDARD_PRESSURE);
        assert_eq!(env.realism, Realism::Realistic);
        let std = Environment::standard();
        assert_eq!(env.drafts, std.drafts);
        assert_eq!(env.lighting, std.lighting);
        assert_eq!(env.floor, std.floor);
        assert_eq!(env.radio, std.radio);
        assert_eq!(env.battery_health, std.battery_health);
        assert_eq!(env.condition, std.condition);
        // the form keeps the values, so switching back on restores them
        f.drafts.on = true;
        assert!(!f.drafts.vents.is_empty());
        assert!(f.to_environment().drafts.vents[1].is_some());
    }

    #[test]
    fn elevation_and_pressure_forms_agree() {
        let mut f = PhysicsForm {
            air_on: true,
            air_by: AirBy::Elevation,
            elevation_m: 1600.0,
            ..PhysicsForm::default()
        };
        let by_elevation = f.to_environment().pressure_pa;
        assert!((by_elevation - pressure_at_elevation(1600.0)).abs() < 1e-9);
        f.air_by = AirBy::Pressure;
        f.pressure_kpa = by_elevation / 1000.0;
        assert!((f.to_environment().pressure_pa - by_elevation).abs() < 1e-6);
    }

    #[test]
    fn the_worst_case_reaches_sim_core_in_its_units() {
        let env = PhysicsForm::from_preset(&bundled()[3]).to_environment();
        let d = env.drafts;
        assert!(d.enabled);
        // 0.8 m/s toward 135 deg: back and to the pilot's left
        assert!((d.wind.norm() - 0.8).abs() < 1e-12);
        assert!(d.wind.x < 0.0 && d.wind.y > 0.0 && d.wind.z == 0.0);
        let fan = d.vents[0].unwrap();
        assert_eq!(fan.kind, VentKind::Fan);
        assert!((fan.direction.norm() - 1.0).abs() < 1e-12);
        assert!((fan.direction.y - 1.0).abs() < 1e-12, "{:?}", fan.direction);
        let door = d.vents[1].unwrap();
        assert_eq!(door.kind, VentKind::Doorway);
        assert!((door.direction.x + 1.0).abs() < 1e-12);
        assert!(d.vents[2].is_none());
        let g = env.lighting;
        assert!(g.enabled && g.illuminance_lux == 150.0);
        assert_eq!(g.sun_patches.iter().flatten().count(), 2);
        assert_eq!(env.floor.surface, FloorSurface::GlossyTile);
        assert!((env.radio.loss - 0.08).abs() < 1e-12);
        // the venue leaves the drone healthy; the wear lives in the Worn drone preset
        assert!(!env.battery_health.enabled && !env.condition.enabled);
        let env = PhysicsForm::from_preset(&bundled()[4]).to_environment();
        assert!(env.battery_health.enabled && env.condition.enabled);
        assert!((env.battery_health.capacity_factor - 0.7).abs() < 1e-12);
        let c = env.condition;
        assert!((c.motor_thrust_factor[2] - 0.94).abs() < 1e-12);
        assert!((c.payload_kg - 0.002).abs() < 1e-12);
        assert!((c.com_offset.x - 0.005).abs() < 1e-12);
        assert!((c.sensor_bias.range_m - 0.010).abs() < 1e-12);
        assert!((c.sensor_bias.flow_scale - 0.04).abs() < 1e-12);
        assert_eq!(c.trim_offset_deg, [1.0, -0.5]);
    }

    #[test]
    fn a_form_round_trips_through_an_environment_and_a_user_preset() {
        for p in bundled() {
            let form = PhysicsForm::from_preset(&p);
            let env = form.to_environment();
            let back = PhysicsForm::from_environment(&env);
            assert!(
                same_environment(&back.to_environment(), &env),
                "{}: {:?}",
                p.name,
                back.to_environment()
            );
            let saved = form.to_preset("mine");
            saved.validate().unwrap();
            let text = toml::to_string_pretty(&saved).unwrap();
            let again = PhysicsForm::from_preset(&Preset::parse(&text).unwrap());
            assert_eq!(again.to_environment(), env, "{}", p.name);
            assert_eq!(again, form, "{}", p.name);
        }
    }

    #[test]
    fn same_environment_ignores_rounding_only() {
        let a = PhysicsForm::from_preset(&bundled()[3]).to_environment();
        let mut b = a;
        b.condition.payload_kg += 1e-15;
        assert!(same_environment(&a, &b));
        b.condition.payload_kg += 1e-4;
        assert!(!same_environment(&a, &b));
        let mut c = a;
        c.drafts.vents[3] = c.drafts.vents[0];
        assert!(!same_environment(&a, &c));
        let mut d = a;
        d.floor.surface = FloorSurface::DarkCarpet;
        assert!(!same_environment(&a, &d));
    }

    #[test]
    fn directions_survive_the_trip_through_vectors() {
        for (h, t) in [(0.0, 0.0), (90.0, -30.0), (225.0, 10.0), (359.0, 0.0)] {
            let (h2, t2) = heading_of(heading_vector(h, t));
            assert!(
                (h2 - h).abs() < 1e-9 && (t2 - t).abs() < 1e-9,
                "{h} {t} -> {h2} {t2}"
            );
        }
        assert_eq!(heading_of(Vec3::ZERO), (0.0, 0.0));
        assert_eq!(heading_of(Vec3::new(0.0, 0.0, 1.0)), (0.0, 90.0));
    }
}
