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
    // M6 calibrated profiles (calibration crate, profile_out.rs); all optional
    /// rfc 3339 date of the fit
    pub calibrated: Option<String>,
    /// name of the profile the fit started from
    pub base: Option<String>,
    /// the sessions the fit used (session folder names)
    pub sessions: Vec<String>,
    /// one line, e.g. "5 of 5 targets met on 23 holdout segments"
    pub fit_quality: Option<String>,
    /// team average: the profiles it averages
    pub average_of: Vec<String>,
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

/// floor contact (M1) and the course's solids (M5, contact.rs)
#[derive(Clone, Debug, PartialEq)]
pub struct Contact {
    /// the floor (and floor patches)
    pub restitution: f64,
    pub friction: f64,
    /// m/s, slower impacts don't bounce (floor and solids)
    pub bounce_speed: f64,
    /// rigid solids (pipe frames, cube walls, pillars)
    pub rigid: SurfaceLaw,
    /// fabric and foam (arch banners, the tunnel, pop-up cubes)
    pub soft: SurfaceLaw,
    /// netting: a spring and damper that catches the drone
    pub net: NetLaw,
    /// m, the frame's underside above the bottom of the feet (the hull box
    /// is airframe.size from there up)
    pub hull_clearance: f64,
}

/// how a hard surface answers an impact
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceLaw {
    pub restitution: f64,
    pub friction: f64,
}

/// how a net catches: N/m, N s/m and the friction along it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetLaw {
    pub stiffness: f64,
    pub damping: f64,
    pub friction: f64,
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
    /// s, how long Flip is reported
    pub flip_time: f64,
    /// s at full collective before the roll over
    pub flip_boost_time: f64,
    /// rad turned before the level attitude loop takes over
    pub flip_handover_angle: f64,
    /// s per 360 deg of commanded roll over
    pub flip_rotate_time: f64,
    /// share of the hover thrust during the roll over
    pub flip_rotate_thrust: f64,
    pub flip_min_height: f64,
    /// m: a descent in Flight that brings the estimated height down to this lands
    pub auto_land_height: f64,
    /// m/s: only while sinking at least this fast (so hovering or climbing low doesn't)
    pub auto_land_descent_speed: f64,
    /// trim values are clamped to +- this
    pub trim_range: f64,
    /// rad of roll/pitch offset per trim step
    pub trim_angle_per_step: f64,
    /// s that Motion_Calibrating stays set after ClearBias
    pub gyro_calibration_time: f64,
    /// Motor packet value that means full duty
    pub direct_motor_max: f64,
    /// ms: timeNeutral, timeLanding, timeStop before a script sets them
    pub lost_connection_times: [f64; 3],
}

/// the radio between controller and drone, and the usb hop to the pc (seconds)
#[derive(Clone, Debug, PartialEq)]
pub struct LinkParams {
    pub controller_reply_time: f64,
    pub drone_round_trip: f64,
    pub drone_round_trip_jitter: f64,
    /// share of drone requests never answered (Realistic mode)
    pub request_loss: f64,
    /// drone packets closer than this to the last accepted one are lost
    pub min_packet_gap: f64,
    /// commands reach the firmware after this share of the round trip
    pub command_delay_share: f64,
}

/// the physical controller as the pc sees it
#[derive(Clone, Debug, PartialEq)]
pub struct ControllerParams {
    /// s from Down to the first Press
    pub button_first_press: f64,
    /// s between Press repeats while held
    pub button_repeat: f64,
    /// s a quick tap is held
    pub button_tap: f64,
    /// s between unrequested Joystick packets in LINK mode
    pub joystick_push_interval: f64,
    /// stick values up to this count as the middle of an axis
    pub stick_middle_limit: f64,
    /// stick values from this count as the edge of an axis
    pub stick_edge_limit: f64,
}

/// the controller's own firmware in the remote control state: what it sends
/// the drone for the pilot's sticks and buttons (device-emulator `pilot`)
#[derive(Clone, Debug, PartialEq)]
pub struct PilotParams {
    /// s between Control packets while a stick is off centre
    pub control_interval: f64,
    /// centred Control packets sent after the sticks come back to centre
    pub neutral_repeats: u32,
    /// copies of each event packet (takeoff, land, stop, flip, speed, trim, led)
    pub event_repeats: u32,
    /// s L1 is held to take off or land
    pub l1_hold_time: f64,
    /// s a button is held for its "press and hold" action (R1 flip, H return home, S settings)
    pub hold_time: f64,
    /// s P is held to pair
    pub pair_hold_time: f64,
    /// s after the quick takeoff pose in which left stick up takes off
    pub quick_takeoff_window: f64,
    /// trim counts per d-pad press
    pub trim_step: i16,
    /// Control yaw = this * left stick x
    pub yaw_sign: f64,
    /// LightModeDrone value R1 sets with each colour
    pub led_mode: u8,
    /// the colours R1 cycles through
    pub led_colors: Vec<[u8; 3]>,
}

/// sensor limits and telemetry scales
#[derive(Clone, Debug, PartialEq)]
pub struct SensorParams {
    /// m, range sensors time out beyond this
    pub range_max: f64,
    /// mm, what a timed out range sensor reports
    pub range_timeout_reading: f64,
    /// mm, the smallest reading a range sensor gives
    pub range_min_reading: f64,
    /// m, front range sensor ahead of the centre of mass
    pub front_range_offset: f64,
    pub imu_accel_counts_per_g: f64,
    pub imu_gyro_counts_per_dps: f64,
    // M4 sensor models (sensors/, docs/sensors.md). SI units: rad, rad/s, m, Pa
    /// Hz, both range sensors
    pub range_rate: f64,
    /// rad
    pub range_cone_half_angle: f64,
    /// m, 1 sigma close up and at the edge of reach
    pub range_noise: [f64; 2],
    pub range_ambient_lux: f64,
    pub flow_rate: f64,
    pub flow_min_height: f64,
    pub flow_light_half: f64,
    pub flow_min_quality: f64,
    /// m/s
    pub flow_noise: f64,
    pub flow_bias_spread: f64,
    /// s
    pub flow_bias_time: f64,
    pub flow_reference_height: f64,
    pub reference_lux: f64,
    pub vibration_flow_loss: f64,
    /// rad/s
    pub gyro_noise: f64,
    pub gyro_bias: f64,
    pub gyro_bias_time: f64,
    /// rad/s per C
    pub gyro_temp_coeff: f64,
    /// m/s2
    pub accel_noise: f64,
    pub accel_bias: f64,
    /// rad/s at vibration 1
    pub vibration_gyro: f64,
    /// m/s2 at vibration 1
    pub vibration_accel: f64,
    pub imbalance_vibration: f64,
    pub baro_rate: f64,
    /// Pa
    pub baro_noise: f64,
    pub baro_drift: f64,
    pub baro_drift_time: f64,
    /// C
    pub temperature_idle_rise: f64,
    /// C/W
    pub temperature_rise_per_watt: f64,
    pub temperature_time: f64,
    pub color_rate: f64,
    pub color_ambient_leak: f64,
    pub color_led_lux: f64,
    /// h, s, v, l
    pub color_spread: [f64; 4],
    pub color_neighbours: usize,
    pub color_unknown_distance: f64,
    /// Hz
    pub gyro_filter: f64,
    /// s
    pub fusion_flow_time: f64,
    pub fusion_range_time: f64,
    pub fusion_accel_bias_time: f64,
    pub fusion_baro_time: f64,
    pub fusion_baro_offset_time: f64,
    pub fusion_tilt_time: f64,
    /// s, the integral (gyro bias learning) time of the tilt filter
    pub fusion_gyro_bias_time: f64,
    pub fusion_velocity_decay: f64,
    /// m/s2
    pub fusion_still_accel: f64,
    /// rad/s
    pub fusion_still_gyro: f64,
}

/// what the drone and controller say about themselves (Information packet)
#[derive(Clone, Debug, PartialEq)]
pub struct Identity {
    /// major, minor, build
    pub firmware_version: [u16; 3],
    /// year, month, day
    pub firmware_date: [u16; 3],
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
    /// m/s, low and high wander speed seen in hover (Realistic)
    pub hover_drift_speed: [f64; 2],
    /// m/s, fitted wander spread per axis (Realistic)
    pub hover_drift_spread: f64,
    /// m, [reported by optical flow, measured with a tape]
    pub flow_distance_check: [f64; 2],
}

/// moving air (M4 drafts, see drafts.rs): jet, turbulence and gust models
#[derive(Clone, Debug, PartialEq)]
pub struct AirParams {
    /// round jet velocity half width per m from the outlet
    pub jet_spread_round: f64,
    /// plane jet (doorway) half width per m
    pub jet_spread_plane: f64,
    /// rms fluctuation inside a jet as a share of its local speed
    pub jet_turbulence_intensity: f64,
    /// share of a jet's reach over which it fades out
    pub jet_reach_taper: f64,
    /// m, a doorway blows from the floor up to this
    pub doorway_height: f64,
    /// s, correlation time of the turbulence at hover
    pub turbulence_time: f64,
    /// m, eddy size (moving through the air shortens the correlation time)
    pub turbulence_length: f64,
    /// vertical rms as a share of the horizontal
    pub turbulence_vertical_share: f64,
    /// s, mean time between gusts
    pub gust_interval: f64,
    /// s, shortest and longest gust
    pub gust_duration: [f64; 2],
}

/// drone condition (M4, see condition.rs)
#[derive(Clone, Debug, PartialEq)]
pub struct ConditionParams {
    /// m, body frame, where a payload sits relative to the nominal centre of mass
    pub payload_offset: Vec3,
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
    pub link: LinkParams,
    pub controller: ControllerParams,
    pub pilot: PilotParams,
    pub sensors: SensorParams,
    pub identity: Identity,
    pub targets: Targets,
    pub air: AirParams,
    pub condition: ConditionParams,
    /// per colour HSVL distributions of the colour sensors. the bundled
    /// surface-colors.toml table unless the device emulator found the user's
    /// codrone_edu samples (not part of the toml)
    pub colors: crate::sensors::color::ColorModel,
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
        let link = load_link(&mut l)?;
        let controller = load_controller(&mut l)?;
        let pilot = load_pilot(&mut l)?;
        let sensors = load_sensors(&mut l)?;
        let identity = load_identity(&mut l)?;
        let targets = load_targets(&mut l)?;
        let air = load_air(&mut l)?;
        let condition = load_condition(&mut l)?;
        let params = l.finish()?;
        Ok(Profile {
            meta,
            airframe,
            motors,
            battery,
            aero,
            contact,
            firmware,
            link,
            controller,
            pilot,
            sensors,
            identity,
            targets,
            air,
            condition,
            colors: crate::sensors::color::ColorModel::bundled(),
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
    #[serde(default)]
    calibrated: Option<String>,
    #[serde(default)]
    base: Option<String>,
    #[serde(default)]
    sessions: Vec<String>,
    #[serde(default)]
    fit_quality: Option<String>,
    #[serde(default)]
    average_of: Vec<String>,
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
                calibrated: raw.calibrated,
                base: raw.base,
                sessions: raw.sessions,
                fit_quality: raw.fit_quality,
                average_of: raw.average_of,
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
    let hull_clearance = l.num("contact.hull_clearance", "m")?;
    if !(0.0..0.03).contains(&hull_clearance) {
        return Err(bad("contact.hull_clearance", "must be in 0..0.03 m"));
    }
    Ok(Contact {
        restitution: l.fraction("contact.restitution", "1")?,
        friction: l.positive("contact.friction", "1")?,
        bounce_speed: l.positive("contact.bounce_speed", "m/s")?,
        rigid: SurfaceLaw {
            restitution: l.fraction("contact.rigid_restitution", "1")?,
            friction: l.positive("contact.rigid_friction", "1")?,
        },
        soft: SurfaceLaw {
            restitution: l.fraction("contact.soft_restitution", "1")?,
            friction: l.positive("contact.soft_friction", "1")?,
        },
        net: NetLaw {
            stiffness: l.positive("contact.net_stiffness", "N/m")?,
            damping: l.positive("contact.net_damping", "N s/m")?,
            friction: l.positive("contact.net_friction", "1")?,
        },
        hull_clearance,
    })
}

fn load_firmware(l: &mut Loader) -> Result<FirmwareParams, ProfileError> {
    let levels = l.list("firmware.speed_levels", "1", 3)?;
    let default_level = l.num("firmware.default_speed_level", "level")?;
    if ![1.0, 2.0, 3.0].contains(&default_level) {
        return Err(bad("firmware.default_speed_level", "must be 1, 2 or 3"));
    }
    let deg = |v: [f64; 2]| [v[0].to_radians(), v[1].to_radians()];
    let (flip_time, flip_boost_time, flip_rotate_time) = load_flip_times(l)?;
    let lost = l.list("firmware.lost_connection_times", "ms", 3)?;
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
        flip_time,
        flip_boost_time,
        flip_handover_angle: l
            .positive("firmware.flip_handover_angle", "deg")?
            .to_radians(),
        flip_rotate_time,
        flip_rotate_thrust: l.fraction("firmware.flip_rotate_thrust", "1")?,
        flip_min_height: l.positive("firmware.flip_min_height", "m")?,
        auto_land_height: l.positive("firmware.auto_land_height", "m")?,
        auto_land_descent_speed: l.positive("firmware.auto_land_descent_speed", "m/s")?,
        trim_range: l.positive("firmware.trim_range", "trim")?,
        trim_angle_per_step: l
            .positive("firmware.trim_angle_per_step", "deg")?
            .to_radians(),
        gyro_calibration_time: l.positive("firmware.gyro_calibration_time", "s")?,
        direct_motor_max: l.positive("firmware.direct_motor_max", "1")?,
        lost_connection_times: [lost[0], lost[1], lost[2]],
    })
}

/// the flip phases have to fit inside the time Flip is reported
fn load_flip_times(l: &mut Loader) -> Result<(f64, f64, f64), ProfileError> {
    let total = l.positive("firmware.flip_time", "s")?;
    let boost = l.positive("firmware.flip_boost_time", "s")?;
    let rotate = l.positive("firmware.flip_rotate_time", "s")?;
    if boost + rotate >= total {
        return Err(bad(
            "firmware.flip_time",
            "must be longer than flip_boost_time + flip_rotate_time",
        ));
    }
    Ok((total, boost, rotate))
}

fn load_link(l: &mut Loader) -> Result<LinkParams, ProfileError> {
    let round_trip = l.positive("link.drone_round_trip", "s")?;
    let jitter = l.num("link.drone_round_trip_jitter", "s")?;
    if !(0.0..round_trip).contains(&jitter) {
        return Err(bad(
            "link.drone_round_trip_jitter",
            "must be in 0..drone_round_trip",
        ));
    }
    Ok(LinkParams {
        controller_reply_time: l.positive("link.controller_reply_time", "s")?,
        drone_round_trip: round_trip,
        drone_round_trip_jitter: jitter,
        request_loss: l.fraction("link.request_loss", "1")?,
        min_packet_gap: l.num("link.min_packet_gap", "s")?.max(0.0),
        command_delay_share: l.fraction("link.command_delay_share", "1")?,
    })
}

fn load_controller(l: &mut Loader) -> Result<ControllerParams, ProfileError> {
    let middle = l.positive("controller.stick_middle_limit", "stick")?;
    let edge = l.positive("controller.stick_edge_limit", "stick")?;
    if middle >= edge {
        return Err(bad(
            "controller.stick_edge_limit",
            "must be above stick_middle_limit",
        ));
    }
    Ok(ControllerParams {
        button_first_press: l.positive("controller.button_first_press", "s")?,
        button_repeat: l.positive("controller.button_repeat", "s")?,
        button_tap: l.positive("controller.button_tap", "s")?,
        joystick_push_interval: l.positive("controller.joystick_push_interval", "s")?,
        stick_middle_limit: middle,
        stick_edge_limit: edge,
    })
}

/// a whole number in lo..=hi
fn whole(l: &mut Loader, key: &str, unit: &str, lo: f64, hi: f64) -> Result<f64, ProfileError> {
    let v = l.num(key, unit)?;
    if v.fract() == 0.0 && (lo..=hi).contains(&v) {
        Ok(v)
    } else {
        Err(bad(key, &format!("must be a whole number in {lo}..{hi}")))
    }
}

fn load_pilot(l: &mut Loader) -> Result<PilotParams, ProfileError> {
    const RGB_MAX: f64 = 255.0;
    let n = l
        .params
        .get("pilot.led_colors")
        .map_or(0, |p| p.value.len());
    let raw = l.list("pilot.led_colors", "rgb", n.max(3))?;
    if raw.len() % 3 != 0
        || raw
            .iter()
            .any(|v| v.fract() != 0.0 || !(0.0..=RGB_MAX).contains(v))
    {
        return Err(bad(
            "pilot.led_colors",
            "expected r, g, b triples of 0..255",
        ));
    }
    let led_colors = raw
        .chunks(3)
        .map(|c| [c[0] as u8, c[1] as u8, c[2] as u8])
        .collect();
    Ok(PilotParams {
        control_interval: l.positive("pilot.control_interval", "s")?,
        neutral_repeats: whole(l, "pilot.neutral_repeats", "count", 0.0, 100.0)? as u32,
        event_repeats: whole(l, "pilot.event_repeats", "count", 1.0, 100.0)? as u32,
        l1_hold_time: l.positive("pilot.l1_hold_time", "s")?,
        hold_time: l.positive("pilot.hold_time", "s")?,
        pair_hold_time: l.positive("pilot.pair_hold_time", "s")?,
        quick_takeoff_window: l.positive("pilot.quick_takeoff_window", "s")?,
        trim_step: whole(l, "pilot.trim_step", "trim", 1.0, 100.0)? as i16,
        yaw_sign: l.sign("pilot.yaw_sign")?,
        led_mode: whole(
            l,
            "pilot.led_mode",
            "LightModeDrone",
            0x20 as f64,
            0x29 as f64,
        )? as u8,
        led_colors,
    })
}

fn load_sensors(l: &mut Loader) -> Result<SensorParams, ProfileError> {
    Ok(SensorParams {
        range_max: l.positive("sensors.range_max", "m")?,
        range_timeout_reading: l.positive("sensors.range_timeout_reading", "mm")?,
        range_min_reading: l.positive("sensors.range_min_reading", "mm")?,
        front_range_offset: l.positive("sensors.front_range_offset", "m")?,
        imu_accel_counts_per_g: l.positive("sensors.imu_accel_counts_per_g", "count/g")?,
        imu_gyro_counts_per_dps: l.positive("sensors.imu_gyro_counts_per_dps", "count/(deg/s)")?,
        range_rate: l.positive("sensors.range_rate", "Hz")?,
        range_cone_half_angle: l
            .positive("sensors.range_cone_half_angle", "deg")?
            .to_radians(),
        range_noise: l.pair("sensors.range_noise", "m")?,
        range_ambient_lux: l.positive("sensors.range_ambient_lux", "lux")?,
        flow_rate: l.positive("sensors.flow_rate", "Hz")?,
        flow_min_height: l.positive("sensors.flow_min_height", "m")?,
        flow_light_half: l.positive("sensors.flow_light_half", "lux")?,
        flow_min_quality: l.fraction("sensors.flow_min_quality", "1")?,
        flow_noise: l.num("sensors.flow_noise", "m/s")?.max(0.0),
        flow_bias_spread: l.num("sensors.flow_bias_spread", "m/s")?.max(0.0),
        flow_bias_time: l.positive("sensors.flow_bias_time", "s")?,
        flow_reference_height: l.positive("sensors.flow_reference_height", "m")?,
        reference_lux: l.positive("sensors.reference_lux", "lux")?,
        vibration_flow_loss: l.fraction("sensors.vibration_flow_loss", "1")?,
        gyro_noise: l.num("sensors.gyro_noise", "deg/s")?.max(0.0).to_radians(),
        gyro_bias: l.num("sensors.gyro_bias", "deg/s")?.max(0.0).to_radians(),
        gyro_bias_time: l.positive("sensors.gyro_bias_time", "s")?,
        gyro_temp_coeff: l.num("sensors.gyro_temp_coeff", "deg/s/degC")?.to_radians(),
        accel_noise: l.num("sensors.accel_noise", "m/s^2")?.max(0.0),
        accel_bias: l.num("sensors.accel_bias", "m/s^2")?.max(0.0),
        vibration_gyro: l
            .num("sensors.vibration_gyro", "deg/s")?
            .max(0.0)
            .to_radians(),
        vibration_accel: l.num("sensors.vibration_accel", "m/s^2")?.max(0.0),
        imbalance_vibration: l.num("sensors.imbalance_vibration", "1")?.max(0.0),
        baro_rate: l.positive("sensors.baro_rate", "Hz")?,
        baro_noise: l.num("sensors.baro_noise", "Pa")?.max(0.0),
        baro_drift: l.num("sensors.baro_drift", "Pa")?.max(0.0),
        baro_drift_time: l.positive("sensors.baro_drift_time", "s")?,
        temperature_idle_rise: l.num("sensors.temperature_idle_rise", "degC")?,
        temperature_rise_per_watt: l.num("sensors.temperature_rise_per_watt", "degC/W")?,
        temperature_time: l.positive("sensors.temperature_time", "s")?,
        color_rate: l.positive("sensors.color_rate", "Hz")?,
        color_ambient_leak: l.fraction("sensors.color_ambient_leak", "1")?,
        color_led_lux: l.positive("sensors.color_led_lux", "lux")?,
        color_spread: {
            let v = l.list("sensors.color_spread", "hsvl", 4)?;
            [v[0].max(0.0), v[1].max(0.0), v[2].max(0.0), v[3].max(0.0)]
        },
        color_neighbours: whole(l, "sensors.color_neighbours", "count", 1.0, 100.0)? as usize,
        color_unknown_distance: l.positive("sensors.color_unknown_distance", "hsvl")?,
        gyro_filter: l.positive("sensors.gyro_filter", "Hz")?,
        fusion_flow_time: l.positive("sensors.fusion_flow_time", "s")?,
        fusion_range_time: l.positive("sensors.fusion_range_time", "s")?,
        fusion_accel_bias_time: l.positive("sensors.fusion_accel_bias_time", "s")?,
        fusion_baro_time: l.positive("sensors.fusion_baro_time", "s")?,
        fusion_baro_offset_time: l.positive("sensors.fusion_baro_offset_time", "s")?,
        fusion_tilt_time: l.positive("sensors.fusion_tilt_time", "s")?,
        fusion_gyro_bias_time: l.positive("sensors.fusion_gyro_bias_time", "s")?,
        fusion_velocity_decay: l.positive("sensors.fusion_velocity_decay", "s")?,
        fusion_still_accel: l.positive("sensors.fusion_still_accel", "m/s^2")?,
        fusion_still_gyro: l
            .positive("sensors.fusion_still_gyro", "deg/s")?
            .to_radians(),
    })
}

fn load_identity(l: &mut Loader) -> Result<Identity, ProfileError> {
    Ok(Identity {
        firmware_version: whole_numbers(l, "identity.firmware_version", "version")?,
        firmware_date: whole_numbers(l, "identity.firmware_date", "date")?,
    })
}

/// three whole numbers that fit a u16 (versions, dates)
fn whole_numbers(l: &mut Loader, key: &str, unit: &str) -> Result<[u16; 3], ProfileError> {
    let v = l.list(key, unit, 3)?;
    let mut out = [0u16; 3];
    for (o, x) in out.iter_mut().zip(&v) {
        if x.fract() != 0.0 || !(0.0..=f64::from(u16::MAX)).contains(x) {
            return Err(bad(key, "expected whole numbers from 0 to 65535"));
        }
        *o = *x as u16;
    }
    Ok(out)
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
        hover_drift_speed: l.pair("targets.hover_drift_speed", "m/s")?,
        hover_drift_spread: l.positive("targets.hover_drift_spread", "m/s")?,
        flow_distance_check: l.pair("targets.flow_distance_check", "m")?,
    })
}

fn load_air(l: &mut Loader) -> Result<AirParams, ProfileError> {
    let gust_duration = l.pair("air.gust_duration", "s")?;
    if gust_duration[0] <= 0.0 {
        return Err(bad("air.gust_duration", "must be > 0"));
    }
    Ok(AirParams {
        jet_spread_round: l.positive("air.jet_spread_round", "1")?,
        jet_spread_plane: l.positive("air.jet_spread_plane", "1")?,
        jet_turbulence_intensity: l.fraction("air.jet_turbulence_intensity", "1")?,
        jet_reach_taper: l.fraction("air.jet_reach_taper", "1")?,
        doorway_height: l.positive("air.doorway_height", "m")?,
        turbulence_time: l.positive("air.turbulence_time", "s")?,
        turbulence_length: l.positive("air.turbulence_length", "m")?,
        turbulence_vertical_share: l.fraction("air.turbulence_vertical_share", "1")?,
        gust_interval: l.positive("air.gust_interval", "s")?,
        gust_duration,
    })
}

fn load_condition(l: &mut Loader) -> Result<ConditionParams, ProfileError> {
    let v = l.list("condition.payload_offset", "m", 3)?;
    Ok(ConditionParams {
        payload_offset: Vec3::new(v[0], v[1], v[2]),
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
    fn loads_the_emulator_sections() {
        let p = Profile::cde_default();
        assert_eq!(p.link.controller_reply_time, 0.0003);
        assert_eq!(p.link.drone_round_trip, 0.0065);
        assert_eq!(p.link.drone_round_trip_jitter, 0.0005);
        assert_eq!(p.link.request_loss, 0.125);
        assert_eq!(p.link.min_packet_gap, 0.0025);
        assert_eq!(p.link.command_delay_share, 0.5);
        assert_eq!(p.controller.button_first_press, 0.04);
        assert_eq!(p.controller.button_repeat, 0.08);
        assert_eq!(p.controller.button_tap, 0.1);
        assert_eq!(p.controller.joystick_push_interval, 0.04);
        assert_eq!(p.controller.stick_middle_limit, 29.0);
        assert_eq!(p.controller.stick_edge_limit, 51.0);
        assert_eq!(p.sensors.range_max, 1.5);
        assert_eq!(p.sensors.range_timeout_reading, 9999.0);
        assert_eq!(p.sensors.range_min_reading, 9.0);
        assert_eq!(p.sensors.front_range_offset, 0.07);
        assert_eq!(p.identity.firmware_version, [25, 2, 1]);
        assert_eq!(p.identity.firmware_date, [2025, 2, 21]);
        assert_eq!(p.params["link.request_loss"].source, Source::Measured);
        assert_eq!(p.params["link.min_packet_gap"].source, Source::Assumed);
    }

    #[test]
    fn loads_the_m2_firmware_parameters_in_si() {
        let f = Profile::cde_default().firmware;
        assert_eq!(f.flip_time, 1.5);
        assert!(f.flip_boost_time > 0.0 && f.flip_rotate_time > 0.0);
        assert!(f.flip_boost_time + f.flip_rotate_time < f.flip_time);
        assert_eq!(f.flip_min_height, 0.5);
        assert!((f.flip_handover_angle - 300f64.to_radians()).abs() < 1e-12);
        assert_eq!(f.trim_range, 100.0);
        assert!((f.trim_angle_per_step - 0.05f64.to_radians()).abs() < 1e-15);
        assert_eq!(f.gyro_calibration_time, 1.0);
        assert_eq!(f.lost_connection_times, [1000.0, 3000.0, 6000.0]);
    }

    #[test]
    fn rejects_a_flip_longer_than_the_flip_state() {
        let text = edit("firmware.flip_rotate_time", "value = 0.3", "value = 2.0");
        assert!(matches!(
            Profile::from_toml_str(&text),
            Err(ProfileError::BadValue { key, .. }) if key == "firmware.flip_time"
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

    #[test]
    fn loads_the_m4_air_and_condition_parameters() {
        let p = Profile::cde_default();
        assert_eq!(p.air.jet_spread_round, 0.094);
        assert_eq!(p.air.jet_spread_plane, 0.10);
        assert_eq!(p.air.gust_duration, [1.0, 3.0]);
        assert!(p.air.turbulence_time > 0.0 && p.air.turbulence_length > 0.0);
        assert_eq!(p.condition.payload_offset, Vec3::new(0.0, 0.0, -0.015));
        assert_eq!(p.params["air.jet_spread_round"].source, Source::Estimated);
        assert_eq!(p.params["air.gust_interval"].source, Source::Assumed);
        let text = edit(
            "air.gust_duration",
            "value = [1.0, 3.0]",
            "value = [0.0, 3.0]",
        );
        assert!(matches!(
            Profile::from_toml_str(&text),
            Err(ProfileError::BadValue { key, .. }) if key == "air.gust_duration"
        ));
    }
}
