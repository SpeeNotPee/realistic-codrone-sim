//! the drone profile: every tunable of the flight model and the firmware model,
//! loaded from a toml file (profiles/cde-default.toml). each parameter is a table
//! {value, unit, source, note}; loading checks the unit string, the source and
//! that nothing is missing or misspelt, then converts to SI (deg -> rad etc).

use crate::math::Vec3;
use serde::Deserialize;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// the default profile, bundled so tests and tools always have one
pub const DEFAULT_PROFILE_TOML: &str = include_str!("../../../profiles/cde-default.toml");

/// unit conversions used while loading
const COULOMB_PER_MAH: f64 = 3.6;
const SECONDS_PER_MINUTE: f64 = 60.0;

/// where a parameter's value comes from
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Published,
    Measured,
    Estimated,
    Assumed,
    Calibrated,
}

impl Source {
    fn parse(s: &str) -> Option<Source> {
        match s {
            "published" => Some(Source::Published),
            "measured" => Some(Source::Measured),
            "estimated" => Some(Source::Estimated),
            "assumed" => Some(Source::Assumed),
            "calibrated" => Some(Source::Calibrated),
            _ => None,
        }
    }
}

/// one parameter as written in the file (value kept as numbers)
#[derive(Clone, Debug, PartialEq)]
pub struct Param {
    pub value: Vec<f64>,
    pub unit: String,
    pub source: Source,
    pub note: String,
}

/// why a profile didn't load
#[derive(Clone, Debug, PartialEq)]
pub enum ProfileError {
    /// the text isn't valid toml or a table has the wrong shape
    Syntax(String),
    Missing(String),
    Unknown(String),
    UnknownSource {
        key: String,
        source: String,
    },
    WrongUnit {
        key: String,
        expected: String,
        found: String,
    },
    BadValue {
        key: String,
        reason: String,
    },
}

impl fmt::Display for ProfileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ProfileError::Syntax(m) => write!(f, "profile syntax: {m}"),
            ProfileError::Missing(k) => write!(f, "profile: missing parameter {k}"),
            ProfileError::Unknown(k) => write!(f, "profile: unknown parameter {k}"),
            ProfileError::UnknownSource { key, source } => write!(
                f,
                "profile: {key} has source '{source}', expected published, measured, estimated, assumed or calibrated"
            ),
            ProfileError::WrongUnit {
                key,
                expected,
                found,
            } => write!(f, "profile: {key} is in '{found}', expected '{expected}'"),
            ProfileError::BadValue { key, reason } => write!(f, "profile: {key}: {reason}"),
        }
    }
}

impl std::error::Error for ProfileError {}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct Meta {
    pub name: String,
    pub drone: String,
    pub firmware: String,
    pub description: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Airframe {
    /// kg, with battery
    pub mass: f64,
    /// m, length (x), width (y), height (z)
    pub size: Vec3,
    pub max_payload: f64,
    /// kg m^2, principal moments about body x, y, z
    pub inertia: Vec3,
    /// m, centre of mass above the bottom of the feet
    pub cg_height: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Motors {
    /// m, motor centre from the body centre along x and y
    pub arm_offset: f64,
    /// +1 counter clockwise seen from above, order FR RR RL FL
    pub spin: [f64; 4],
    pub prop_diameter: f64,
    /// m, prop plane above the bottom of the feet
    pub rotor_height: f64,
    /// N/(rad/s)^2 at standard density
    pub thrust_coeff: f64,
    /// N m/(rad/s)^2 at standard density
    pub torque_coeff: f64,
    /// rad/s per volt at full duty
    pub speed_per_volt: f64,
    /// s
    pub time_constant: f64,
    pub idle_duty: f64,
    pub efficiency: f64,
    /// W
    pub avionics_power: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BatteryParams {
    /// coulomb (A s)
    pub capacity: f64,
    pub nominal_voltage: f64,
    pub c_rating: f64,
    /// V at evenly spaced charge from 0 to 1
    pub ocv_curve: Vec<f64>,
    /// ohm
    pub internal_resistance: f64,
    /// ohm
    pub polarization_resistance: f64,
    /// s
    pub polarization_time: f64,
    /// C
    pub reference_temperature: f64,
    /// 1/C
    pub capacity_temp_coeff: f64,
    /// 1/C
    pub resistance_temp_coeff: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Aero {
    /// Cd*A along body x, y, z, m^2
    pub body_drag_area: Vec3,
    /// s/m
    pub rotor_drag_coeff: f64,
    pub ground_effect_gain: f64,
    pub ground_effect_min_ratio: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Contact {
    pub restitution: f64,
    pub friction: f64,
    /// m/s
    pub bounce_speed: f64,
}

/// the firmware model's settings. angles in rad, rates in rad/s
#[derive(Clone, Debug, PartialEq)]
pub struct FirmwareParams {
    pub speed_levels: [f64; 3],
    pub default_speed_level: u8,
    pub top_speed: f64,
    pub top_climb_speed: f64,
    pub top_yaw_rate: f64,
    pub max_tilt: f64,
    pub stick_accel: f64,
    pub brake_decel: f64,
    pub hold_capture_speed: f64,
    pub yaw_stick_sign: f64,
    pub throttle_stick_sign: f64,
    pub position_gain: f64,
    pub velocity_gain: f64,
    pub velocity_integral: f64,
    pub velocity_integral_limit: f64,
    pub height_gain: f64,
    pub climb_gain: f64,
    pub climb_integral: f64,
    pub climb_integral_limit: f64,
    pub attitude_gain: f64,
    pub rate_gain: f64,
    pub heading_gain: f64,
    pub takeoff_height: f64,
    pub takeoff_arm_delay: f64,
    pub takeoff_time: f64,
    pub takeoff_climb_speed: f64,
    pub land_speed: f64,
    pub land_time: f64,
    pub ground_detect_height: f64,
    pub rest_speed: f64,
    pub move_accel: f64,
    pub move_arrive_distance: f64,
    pub move_arrive_speed: f64,
    pub move_arrive_angle: f64,
    pub move_max_distance: f64,
    pub move_speed_range: [f64; 2],
    pub move_rotation_range: [f64; 2],
}

/// measured or published behaviour the tests hold the model to
#[derive(Clone, Debug, PartialEq)]
pub struct Targets {
    pub takeoff_peak_height: f64,
    pub takeoff_settle_band: [f64; 2],
    pub land_descent_time: f64,
    pub coast_speed: f64,
    pub coast_time: [f64; 2],
    pub coast_distance: f64,
    /// rad
    pub hover_attitude: f64,
    /// s
    pub flight_time: [f64; 2],
    pub full_stick_speed_s2: f64,
}

/// a loaded, checked profile in SI units
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub meta: Meta,
    pub airframe: Airframe,
    pub motors: Motors,
    pub battery: BatteryParams,
    pub aero: Aero,
    pub contact: Contact,
    pub firmware: FirmwareParams,
    pub targets: Targets,
    /// every parameter as written in the file, keyed "section.name"
    pub params: BTreeMap<String, Param>,
}

impl Profile {
    /// the bundled profiles/cde-default.toml
    pub fn cde_default() -> Profile {
        Profile::from_toml_str(DEFAULT_PROFILE_TOML).expect("bundled default profile is valid")
    }

    pub fn load(path: &std::path::Path) -> Result<Profile, Box<dyn std::error::Error>> {
        let text = std::fs::read_to_string(path)?;
        Ok(Profile::from_toml_str(&text)?)
    }

    pub fn from_toml_str(text: &str) -> Result<Profile, ProfileError> {
        let (meta, params) = parse_file(text)?;
        let mut l = Loader {
            params,
            used: BTreeSet::new(),
        };
        let airframe = load_airframe(&mut l)?;
        let motors = load_motors(&mut l)?;
        let battery = load_battery(&mut l)?;
        let aero = load_aero(&mut l)?;
        let contact = load_contact(&mut l)?;
        let firmware = load_firmware(&mut l)?;
        let targets = load_targets(&mut l)?;
        let params = l.finish()?;
        Ok(Profile {
            meta,
            airframe,
            motors,
            battery,
            aero,
            contact,
            firmware,
            targets,
            params,
        })
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawParam {
    value: toml::Value,
    unit: String,
    source: String,
    note: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMeta {
    name: String,
    drone: String,
    firmware: String,
    description: String,
}

/// toml text -> meta + every "section.name" parameter, sources checked
fn parse_file(text: &str) -> Result<(Meta, BTreeMap<String, Param>), ProfileError> {
    let table: toml::Table =
        toml::from_str(text).map_err(|e| ProfileError::Syntax(e.to_string()))?;
    let mut meta = None;
    let mut params = BTreeMap::new();
    for (section, body) in table {
        if section == "meta" {
            let raw: RawMeta = body
                .try_into()
                .map_err(|e| ProfileError::Syntax(format!("meta: {e}")))?;
            meta = Some(Meta {
                name: raw.name,
                drone: raw.drone,
                firmware: raw.firmware,
                description: raw.description,
            });
            continue;
        }
        let toml::Value::Table(entries) = body else {
            return Err(ProfileError::Syntax(format!(
                "{section} should hold parameter tables"
            )));
        };
        for (name, raw) in entries {
            let key = format!("{section}.{name}");
            let param = parse_param(&key, raw)?;
            params.insert(key, param);
        }
    }
    let meta = meta.ok_or_else(|| ProfileError::Missing("meta".into()))?;
    Ok((meta, params))
}

fn parse_param(key: &str, raw: toml::Value) -> Result<Param, ProfileError> {
    let raw: RawParam = raw
        .try_into()
        .map_err(|e| ProfileError::Syntax(format!("{key}: {e}")))?;
    let source = Source::parse(&raw.source).ok_or_else(|| ProfileError::UnknownSource {
        key: key.into(),
        source: raw.source.clone(),
    })?;
    Ok(Param {
        value: numbers(key, &raw.value)?,
        unit: raw.unit,
        source,
        note: raw.note,
    })
}

/// a number or a flat array of numbers
fn numbers(key: &str, v: &toml::Value) -> Result<Vec<f64>, ProfileError> {
    let one = |v: &toml::Value| match v {
        toml::Value::Float(f) if f.is_finite() => Ok(*f),
        toml::Value::Integer(i) => Ok(*i as f64),
        _ => Err(ProfileError::BadValue {
            key: key.into(),
            reason: format!("expected a finite number, got {v:?}"),
        }),
    };
    match v {
        toml::Value::Array(items) => items.iter().map(one).collect(),
        other => Ok(vec![one(other)?]),
    }
}

/// hands out parameters by key and unit, and remembers which ones were used
struct Loader {
    params: BTreeMap<String, Param>,
    used: BTreeSet<String>,
}

impl Loader {
    fn list(&mut self, key: &str, unit: &str, len: usize) -> Result<Vec<f64>, ProfileError> {
        let p = self
            .params
            .get(key)
            .ok_or_else(|| ProfileError::Missing(key.into()))?;
        if p.unit != unit {
            return Err(ProfileError::WrongUnit {
                key: key.into(),
                expected: unit.into(),
                found: p.unit.clone(),
            });
        }
        if p.value.len() != len {
            return Err(bad(
                key,
                &format!("expected {len} value(s), got {}", p.value.len()),
            ));
        }
        self.used.insert(key.into());
        Ok(p.value.clone())
    }

    fn num(&mut self, key: &str, unit: &str) -> Result<f64, ProfileError> {
        Ok(self.list(key, unit, 1)?[0])
    }

    /// a number that must be > 0 (masses, times, gains...)
    fn positive(&mut self, key: &str, unit: &str) -> Result<f64, ProfileError> {
        let v = self.num(key, unit)?;
        if v > 0.0 {
            Ok(v)
        } else {
            Err(bad(key, "must be > 0"))
        }
    }

    /// a number in 0..=1
    fn fraction(&mut self, key: &str, unit: &str) -> Result<f64, ProfileError> {
        let v = self.num(key, unit)?;
        if (0.0..=1.0).contains(&v) {
            Ok(v)
        } else {
            Err(bad(key, "must be in 0..1"))
        }
    }

    /// +1 or -1
    fn sign(&mut self, key: &str) -> Result<f64, ProfileError> {
        let v = self.num(key, "sign")?;
        if v == 1.0 || v == -1.0 {
            Ok(v)
        } else {
            Err(bad(key, "must be 1 or -1"))
        }
    }

    fn vec3(&mut self, key: &str, unit: &str) -> Result<Vec3, ProfileError> {
        let v = self.list(key, unit, 3)?;
        if v.iter().all(|x| *x > 0.0) {
            Ok(Vec3::new(v[0], v[1], v[2]))
        } else {
            Err(bad(key, "every value must be > 0"))
        }
    }

    fn pair(&mut self, key: &str, unit: &str) -> Result<[f64; 2], ProfileError> {
        let v = self.list(key, unit, 2)?;
        if v[0] <= v[1] {
            Ok([v[0], v[1]])
        } else {
            Err(bad(key, "expected [low, high]"))
        }
    }

    /// everything in the file must have been asked for, so typos don't hide
    fn finish(self) -> Result<BTreeMap<String, Param>, ProfileError> {
        match self.params.keys().find(|k| !self.used.contains(*k)) {
            Some(k) => Err(ProfileError::Unknown(k.clone())),
            None => Ok(self.params),
        }
    }
}

fn bad(key: &str, reason: &str) -> ProfileError {
    ProfileError::BadValue {
        key: key.into(),
        reason: reason.into(),
    }
}

fn load_airframe(l: &mut Loader) -> Result<Airframe, ProfileError> {
    Ok(Airframe {
        mass: l.positive("airframe.mass", "kg")?,
        size: l.vec3("airframe.size", "m")?,
        max_payload: l.positive("airframe.max_payload", "kg")?,
        inertia: l.vec3("airframe.inertia", "kg m^2")?,
        cg_height: l.positive("airframe.cg_height", "m")?,
    })
}

fn load_motors(l: &mut Loader) -> Result<Motors, ProfileError> {
    let spin = l.list("motors.spin", "ccw=+1", 4)?;
    if spin.iter().any(|s| s.abs() != 1.0) || spin.iter().sum::<f64>() != 0.0 {
        return Err(bad("motors.spin", "need two +1 and two -1"));
    }
    Ok(Motors {
        arm_offset: l.positive("motors.arm_offset", "m")?,
        spin: [spin[0], spin[1], spin[2], spin[3]],
        prop_diameter: l.positive("motors.prop_diameter", "m")?,
        rotor_height: l.positive("motors.rotor_height", "m")?,
        thrust_coeff: l.positive("motors.thrust_coeff", "N/(rad/s)^2")?,
        torque_coeff: l.positive("motors.torque_coeff", "N m/(rad/s)^2")?,
        speed_per_volt: l.positive("motors.speed_per_volt", "rad/s/V")?,
        time_constant: l.positive("motors.time_constant", "s")?,
        idle_duty: l.fraction("motors.idle_duty", "1")?,
        efficiency: l.positive("motors.efficiency", "1")?,
        avionics_power: l.num("motors.avionics_power", "W")?,
    })
}

fn load_battery(l: &mut Loader) -> Result<BatteryParams, ProfileError> {
    let curve = l
        .params
        .get("battery.ocv_curve")
        .map_or(0, |p| p.value.len());
    let ocv_curve = l.list("battery.ocv_curve", "V", curve.max(2))?;
    if ocv_curve.windows(2).any(|w| w[1] <= w[0]) {
        return Err(bad("battery.ocv_curve", "must rise with charge"));
    }
    Ok(BatteryParams {
        capacity: l.positive("battery.capacity", "mAh")? * COULOMB_PER_MAH,
        nominal_voltage: l.positive("battery.nominal_voltage", "V")?,
        c_rating: l.positive("battery.c_rating", "C")?,
        ocv_curve,
        internal_resistance: l.positive("battery.internal_resistance", "Ohm")?,
        polarization_resistance: l.positive("battery.polarization_resistance", "Ohm")?,
        polarization_time: l.positive("battery.polarization_time", "s")?,
        reference_temperature: l.num("battery.reference_temperature", "degC")?,
        capacity_temp_coeff: l.num("battery.capacity_temp_coeff", "1/degC")?,
        resistance_temp_coeff: l.num("battery.resistance_temp_coeff", "1/degC")?,
    })
}

fn load_aero(l: &mut Loader) -> Result<Aero, ProfileError> {
    Ok(Aero {
        body_drag_area: l.vec3("aero.body_drag_area", "m^2")?,
        rotor_drag_coeff: l.num("aero.rotor_drag_coeff", "s/m")?,
        ground_effect_gain: l.num("aero.ground_effect_gain", "1")?,
        ground_effect_min_ratio: l.positive("aero.ground_effect_min_ratio", "1")?,
    })
}

fn load_contact(l: &mut Loader) -> Result<Contact, ProfileError> {
    Ok(Contact {
        restitution: l.fraction("contact.restitution", "1")?,
        friction: l.positive("contact.friction", "1")?,
        bounce_speed: l.positive("contact.bounce_speed", "m/s")?,
    })
}

fn load_firmware(l: &mut Loader) -> Result<FirmwareParams, ProfileError> {
    let levels = l.list("firmware.speed_levels", "1", 3)?;
    let default_level = l.num("firmware.default_speed_level", "level")?;
    if ![1.0, 2.0, 3.0].contains(&default_level) {
        return Err(bad("firmware.default_speed_level", "must be 1, 2 or 3"));
    }
    let deg = |v: [f64; 2]| [v[0].to_radians(), v[1].to_radians()];
    Ok(FirmwareParams {
        speed_levels: [levels[0], levels[1], levels[2]],
        default_speed_level: default_level as u8,
        top_speed: l.positive("firmware.top_speed", "m/s")?,
        top_climb_speed: l.positive("firmware.top_climb_speed", "m/s")?,
        top_yaw_rate: l.positive("firmware.top_yaw_rate", "deg/s")?.to_radians(),
        max_tilt: l.positive("firmware.max_tilt", "deg")?.to_radians(),
        stick_accel: l.positive("firmware.stick_accel", "m/s^2")?,
        brake_decel: l.positive("firmware.brake_decel", "m/s^2")?,
        hold_capture_speed: l.positive("firmware.hold_capture_speed", "m/s")?,
        yaw_stick_sign: l.sign("firmware.yaw_stick_sign")?,
        throttle_stick_sign: l.sign("firmware.throttle_stick_sign")?,
        position_gain: l.positive("firmware.position_gain", "1/s")?,
        velocity_gain: l.positive("firmware.velocity_gain", "1/s")?,
        velocity_integral: l.num("firmware.velocity_integral", "1/s^2")?,
        velocity_integral_limit: l.num("firmware.velocity_integral_limit", "m/s^2")?,
        height_gain: l.positive("firmware.height_gain", "1/s")?,
        climb_gain: l.positive("firmware.climb_gain", "1/s")?,
        climb_integral: l.num("firmware.climb_integral", "1/s^2")?,
        climb_integral_limit: l.num("firmware.climb_integral_limit", "m/s^2")?,
        attitude_gain: l.positive("firmware.attitude_gain", "1/s")?,
        rate_gain: l.positive("firmware.rate_gain", "1/s")?,
        heading_gain: l.positive("firmware.heading_gain", "1/s")?,
        takeoff_height: l.positive("firmware.takeoff_height", "m")?,
        takeoff_arm_delay: l.num("firmware.takeoff_arm_delay", "s")?,
        takeoff_time: l.positive("firmware.takeoff_time", "s")?,
        takeoff_climb_speed: l.positive("firmware.takeoff_climb_speed", "m/s")?,
        land_speed: l.positive("firmware.land_speed", "m/s")?,
        land_time: l.positive("firmware.land_time", "s")?,
        ground_detect_height: l.positive("firmware.ground_detect_height", "m")?,
        rest_speed: l.positive("firmware.rest_speed", "m/s")?,
        move_accel: l.positive("firmware.move_accel", "m/s^2")?,
        move_arrive_distance: l.positive("firmware.move_arrive_distance", "m")?,
        move_arrive_speed: l.positive("firmware.move_arrive_speed", "m/s")?,
        move_arrive_angle: l
            .positive("firmware.move_arrive_angle", "deg")?
            .to_radians(),
        move_max_distance: l.positive("firmware.move_max_distance", "m")?,
        move_speed_range: l.pair("firmware.move_speed_range", "m/s")?,
        move_rotation_range: deg(l.pair("firmware.move_rotation_range", "deg/s")?),
    })
}

fn load_targets(l: &mut Loader) -> Result<Targets, ProfileError> {
    let minutes = l.pair("targets.flight_time", "min")?;
    Ok(Targets {
        takeoff_peak_height: l.positive("targets.takeoff_peak_height", "m")?,
        takeoff_settle_band: l.pair("targets.takeoff_settle_band", "m")?,
        land_descent_time: l.positive("targets.land_descent_time", "s")?,
        coast_speed: l.positive("targets.coast_speed", "m/s")?,
        coast_time: l.pair("targets.coast_time", "s")?,
        coast_distance: l.positive("targets.coast_distance", "m")?,
        hover_attitude: l.positive("targets.hover_attitude", "deg")?.to_radians(),
        flight_time: [
            minutes[0] * SECONDS_PER_MINUTE,
            minutes[1] * SECONDS_PER_MINUTE,
        ],
        full_stick_speed_s2: l.positive("targets.full_stick_speed_s2", "m/s")?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edit(key_header: &str, from: &str, to: &str) -> String {
        // change one line inside the [key_header] table of the default profile
        let start = DEFAULT_PROFILE_TOML
            .find(&format!("[{key_header}]"))
            .expect("table exists");
        let rel = DEFAULT_PROFILE_TOML[start..]
            .find(from)
            .expect("line exists");
        let at = start + rel;
        format!(
            "{}{}{}",
            &DEFAULT_PROFILE_TOML[..at],
            to,
            &DEFAULT_PROFILE_TOML[at + from.len()..]
        )
    }

    #[test]
    fn default_profile_loads_with_published_facts() {
        let p = Profile::cde_default();
        assert_eq!(p.airframe.mass, 0.0548);
        assert_eq!(p.airframe.size, Vec3::new(0.1388, 0.1385, 0.0348));
        assert_eq!(p.battery.capacity, 530.0 * 3.6);
        assert_eq!(p.firmware.top_speed, 2.5);
        assert_eq!(p.firmware.default_speed_level, 2);
        assert_eq!(p.params["airframe.mass"].source, Source::Published);
        assert_eq!(p.params["airframe.inertia"].source, Source::Estimated);
        assert_eq!(p.params["firmware.takeoff_height"].source, Source::Measured);
        assert_eq!(p.meta.firmware, "25.2.1");
    }

    #[test]
    fn converts_degrees_and_minutes() {
        let p = Profile::cde_default();
        assert!((p.firmware.max_tilt - 30f64.to_radians()).abs() < 1e-15);
        assert_eq!(p.targets.flight_time, [420.0, 480.0]);
    }

    #[test]
    fn every_parameter_has_a_note() {
        let p = Profile::cde_default();
        assert!(p.params.len() > 60, "only {} params", p.params.len());
        for (k, v) in &p.params {
            assert!(v.note.trim().len() > 5, "{k} needs a note");
        }
    }

    #[test]
    fn rejects_a_missing_parameter() {
        let text =
            DEFAULT_PROFILE_TOML.replace("[airframe.cg_height]", "[airframe.cg_height_typo]");
        assert_eq!(
            Profile::from_toml_str(&text),
            Err(ProfileError::Missing("airframe.cg_height".into()))
        );
    }

    #[test]
    fn rejects_an_unknown_parameter() {
        let text = format!(
            "{DEFAULT_PROFILE_TOML}\n[aero.wobble]\nvalue = 1.0\nunit = \"1\"\nsource = \"assumed\"\nnote = \"no such thing\"\n"
        );
        assert_eq!(
            Profile::from_toml_str(&text),
            Err(ProfileError::Unknown("aero.wobble".into()))
        );
    }

    #[test]
    fn rejects_an_unknown_source() {
        let text = edit(
            "motors.time_constant",
            "source = \"assumed\"",
            "source = \"guessed\"",
        );
        assert_eq!(
            Profile::from_toml_str(&text),
            Err(ProfileError::UnknownSource {
                key: "motors.time_constant".into(),
                source: "guessed".into()
            })
        );
    }

    #[test]
    fn rejects_a_wrong_unit() {
        let text = edit("airframe.mass", "unit = \"kg\"", "unit = \"g\"");
        assert_eq!(
            Profile::from_toml_str(&text),
            Err(ProfileError::WrongUnit {
                key: "airframe.mass".into(),
                expected: "kg".into(),
                found: "g".into()
            })
        );
    }

    #[test]
    fn rejects_a_table_without_a_note() {
        let text = edit("contact.friction", "note = ", "notes = ");
        assert!(matches!(
            Profile::from_toml_str(&text),
            Err(ProfileError::Syntax(m)) if m.contains("contact.friction")
        ));
    }

    #[test]
    fn rejects_bad_values() {
        let text = edit("airframe.mass", "value = 0.0548", "value = -1.0");
        assert!(matches!(
            Profile::from_toml_str(&text),
            Err(ProfileError::BadValue { key, .. }) if key == "airframe.mass"
        ));
        let text = edit(
            "airframe.inertia",
            "value = [7.3e-5, 7.7e-5, 1.5e-4]",
            "value = [7.3e-5, 7.7e-5]",
        );
        assert!(matches!(
            Profile::from_toml_str(&text),
            Err(ProfileError::BadValue { key, .. }) if key == "airframe.inertia"
        ));
    }

    #[test]
    fn accepts_every_source_kind() {
        for s in [
            "published",
            "measured",
            "estimated",
            "assumed",
            "calibrated",
        ] {
            let text = edit(
                "contact.friction",
                "source = \"assumed\"",
                &format!("source = \"{s}\""),
            );
            assert!(Profile::from_toml_str(&text).is_ok(), "{s}");
        }
    }
}
