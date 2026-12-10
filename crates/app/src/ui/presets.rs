//! physics presets (assets/presets/*.toml): the file format, validation,
//! loading and saving. the form the panel edits is in `form`, Randomize in
//! `randomize`.
//!
//! a preset sets the realism switch, the air factors and the M4 factor
//! groups. a factor or group missing from the file is switched off (neutral:
//! standard air, no wind, the scene's light, ...; spec: each factor has its
//! own on/off switch). every number may carry a `range` that Randomize draws
//! from. control ranges are the spec's (SPEC "Environment and realism
//! controls") or, for the M4 groups, assets/ui/factors.toml.

use super::data::{Param, SOURCES};
use super::limits::{Limit, Limits, limits};
use serde::{Deserialize, Serialize};
use sim_core::Realism;
use sim_core::environment::{FloorSurface, MAX_SUN_PATCHES, MAX_VENTS, VentKind};

/// spec factor table: air temperature -10 to 45 C
pub const TEMPERATURE_RANGE_C: (f64, f64) = (-10.0, 45.0);
/// spec: relative humidity 0-100 %
pub const HUMIDITY_RANGE_PCT: (f64, f64) = (0.0, 100.0);
/// spec: air pressure 80-105 kPa
pub const PRESSURE_RANGE_KPA: (f64, f64) = (80.0, 105.0);
/// spec: or venue elevation -100 to 2,500 m
pub const ELEVATION_RANGE_M: (f64, f64) = (-100.0, 2500.0);
/// starting charge, %
pub const BATTERY_RANGE_PCT: (f64, f64) = (0.0, 100.0);
/// battery temperature: the spec gives no range, the air temperature's is used
pub const BATTERY_TEMPERATURE_RANGE_C: (f64, f64) = TEMPERATURE_RANGE_C;
/// directions (wind, vents): a full turn, counterclockwise from +x seen from above
pub const HEADING_RANGE_DEG: (f64, f64) = (0.0, 360.0);
/// vent tilt above the horizontal (negative blows downward)
pub const TILT_RANGE_DEG: (f64, f64) = (-90.0, 90.0);

/// the floor surfaces: sim-core value, file name, label
pub const SURFACES: [(FloorSurface, &str, &str); 5] = [
    (FloorSurface::GymHardwood, "gym_hardwood", "Gym hardwood"),
    (
        FloorSurface::CompetitionMat,
        "competition_mat",
        "Competition mat",
    ),
    (FloorSurface::DarkCarpet, "dark_carpet", "Dark carpet"),
    (FloorSurface::GlossyTile, "glossy_tile", "Glossy tile"),
    (
        FloorSurface::PlainConcrete,
        "plain_concrete",
        "Plain concrete",
    ),
];

/// placed air sources: sim-core value, file name, label
pub const VENT_KINDS: [(VentKind, &str, &str); 3] = [
    (VentKind::Vent, "vent", "Vent"),
    (VentKind::Fan, "fan", "Fan"),
    (VentKind::Doorway, "doorway", "Doorway"),
];

pub fn surface_name(s: FloorSurface) -> &'static str {
    SURFACES
        .iter()
        .find(|x| x.0 == s)
        .map_or("gym_hardwood", |x| x.1)
}

pub fn surface_label(s: FloorSurface) -> &'static str {
    SURFACES.iter().find(|x| x.0 == s).map_or("?", |x| x.2)
}

pub fn surface_from_name(name: &str) -> Option<FloorSurface> {
    SURFACES.iter().find(|x| x.1 == name).map(|x| x.0)
}

pub fn vent_kind_name(k: VentKind) -> &'static str {
    VENT_KINDS.iter().find(|x| x.0 == k).map_or("vent", |x| x.1)
}

pub fn vent_kind_label(k: VentKind) -> &'static str {
    VENT_KINDS.iter().find(|x| x.0 == k).map_or("?", |x| x.2)
}

pub fn vent_kind_from_name(name: &str) -> Option<VentKind> {
    VENT_KINDS.iter().find(|x| x.1 == name).map(|x| x.0)
}

/// what Randomize may draw: an inclusive number range (per component for
/// arrays) or a list of choices
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Range {
    Numbers([f64; 2]),
    Choices(Vec<String>),
}

/// one value in a preset: the `{ value, unit, source, note }` shape of every
/// data file, plus the optional range Randomize draws from
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Value<T> {
    pub value: T,
    #[serde(default)]
    pub unit: String,
    pub source: String,
    #[serde(default)]
    pub note: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub range: Option<Range>,
}

impl<T> Value<T> {
    pub fn new(value: T, unit: &str, source: &str, note: &str) -> Value<T> {
        Value {
            value,
            unit: unit.into(),
            source: source.into(),
            note: note.into(),
            range: None,
        }
    }

    fn check_meta(&self, what: &str, unit: &str) -> Result<(), String> {
        check_source(what, &self.source, &self.note)?;
        if self.unit != unit {
            return Err(format!("{what}: unit {:?}, expected {unit:?}", self.unit));
        }
        Ok(())
    }
}

fn check_source(what: &str, source: &str, note: &str) -> Result<(), String> {
    if !SOURCES.contains(&source) {
        return Err(format!(
            "{what}: source {source:?} is not one of {}",
            SOURCES.join(", ")
        ));
    }
    if source == "assumed" && note.trim().is_empty() {
        return Err(format!("{what}: assumed values need a note"));
    }
    Ok(())
}

/// a number or an array of numbers in a preset
pub trait Components {
    fn components(&self) -> Vec<f64>;
    fn set_components(&mut self, v: &[f64]);
}

impl Components for f64 {
    fn components(&self) -> Vec<f64> {
        vec![*self]
    }
    fn set_components(&mut self, v: &[f64]) {
        if let Some(x) = v.first() {
            *self = *x;
        }
    }
}

impl<const N: usize> Components for [f64; N] {
    fn components(&self) -> Vec<f64> {
        self.to_vec()
    }
    fn set_components(&mut self, v: &[f64]) {
        for (a, b) in self.iter_mut().zip(v) {
            *a = *b;
        }
    }
}

fn outside(what: &str, x: f64, unit: &str, l: &Limit) -> String {
    format!("{what}: {x} {unit} is outside {}..{} {unit}", l.min, l.max)
}

/// a numeric preset value Randomize can redraw
pub trait Slot {
    fn get(&self) -> Vec<f64>;
    fn set(&mut self, v: &[f64]);
    fn range(&self) -> Option<&Range>;
    fn unit(&self) -> &str;
}

impl<T: Components> Slot for Value<T> {
    fn get(&self) -> Vec<f64> {
        self.value.components()
    }
    fn set(&mut self, v: &[f64]) {
        self.value.set_components(v);
    }
    fn range(&self) -> Option<&Range> {
        self.range.as_ref()
    }
    fn unit(&self) -> &str {
        &self.unit
    }
}

/// a number checked against its control range: unit, source, every
/// component inside the limit, and the range (if any) inside the limit and
/// around the value
pub fn check_number(
    what: &str,
    v: &dyn Slot,
    source: (&str, &str),
    l: &Limit,
) -> Result<(), String> {
    check_source(what, source.0, source.1)?;
    if v.unit() != l.unit {
        return Err(format!(
            "{what}: unit {:?}, expected {:?}",
            v.unit(),
            l.unit
        ));
    }
    for x in v.get() {
        if !l.contains(x) {
            return Err(outside(what, x, &l.unit, l));
        }
    }
    match v.range() {
        None => Ok(()),
        Some(Range::Choices(_)) => Err(format!("{what}: range must be [low, high]")),
        Some(Range::Numbers([lo, hi])) => {
            if !(l.contains(*lo) && l.contains(*hi)) || lo > hi {
                return Err(format!(
                    "{what}: range {lo}..{hi} must be low..high inside {}..{} {}",
                    l.min, l.max, l.unit
                ));
            }
            match v.get().into_iter().find(|x| x < lo || x > hi) {
                Some(x) => Err(format!("{what}: value {x} is outside its range {lo}..{hi}")),
                None => Ok(()),
            }
        }
    }
}

/// steady wind, gusts, turbulence and placed sources. missing numbers are 0
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DraftsPreset {
    /// m/s
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wind_speed: Option<Value<f64>>,
    /// deg, the way the air moves, counterclockwise from +x (0 = away from
    /// the pilot, 90 = to the pilot's left)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wind_direction: Option<Value<f64>>,
    /// m/s, peak extra speed of a gust
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gust_strength: Option<Value<f64>>,
    /// m/s rms
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turbulence: Option<Value<f64>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub vents: Vec<VentPreset>,
}

/// a vent, fan or doorway. units: m, deg, m/s
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VentPreset {
    /// "vent", "fan" or "doorway"
    pub kind: String,
    /// outlet centre, sim frame (origin at the drone start, z up), m
    pub position: [f64; 3],
    /// blowing direction, deg counterclockwise from +x
    pub heading: f64,
    /// deg above the horizontal, negative blows downward
    #[serde(default)]
    pub tilt: f64,
    /// air speed at the outlet, m/s
    pub speed: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_range: Option<[f64; 2]>,
    /// outlet radius (half width for a doorway), m
    pub radius: f64,
    /// distance at which the jet has died out, m
    pub reach: f64,
    pub source: String,
    #[serde(default)]
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LightingPreset {
    /// lux on the floor
    pub illuminance: Value<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sun_patches: Vec<SunPatchPreset>,
}

/// a patch of sunlight on the floor. units: m, lux
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SunPatchPreset {
    /// centre on the floor, sim frame x, y, m
    pub center: [f64; 2],
    pub radius: f64,
    pub illuminance: f64,
    pub source: String,
    #[serde(default)]
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FloorPreset {
    /// one of SURFACES' file names; a range lists the choices
    pub surface: Value<String>,
}

/// extra radio trouble on top of the measured link. missing numbers are 0
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RadioPreset {
    /// ms, one way
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub extra_latency: Option<Value<f64>>,
    /// ms
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jitter: Option<Value<f64>>,
    /// %
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loss: Option<Value<f64>>,
    /// 1/min
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bursts_per_minute: Option<Value<f64>>,
    /// ms
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub burst_length: Option<Value<f64>>,
}

/// an aged battery. missing = as new
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HealthPreset {
    /// % of new
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capacity: Option<Value<f64>>,
    /// multiple of new
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resistance: Option<Value<f64>>,
}

/// wear and tear. missing = healthy
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConditionPreset {
    /// % of healthy per motor, FR RR RL FL
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor_thrust: Option<Value<[f64; 4]>>,
    /// 0..1
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vibration: Option<Value<f64>>,
    /// g
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub payload: Option<Value<f64>>,
    /// mm, body frame x y z
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub com_offset: Option<Value<[f64; 3]>>,
    /// deg, roll and pitch
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub trim_offset: Option<Value<[f64; 2]>>,
    /// deg/s, body x y z
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gyro_bias: Option<Value<[f64; 3]>>,
    /// m/s2, body x y z
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accel_bias: Option<Value<[f64; 3]>>,
    /// mm
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub range_bias: Option<Value<f64>>,
    /// Pa
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_bias: Option<Value<f64>>,
    /// %
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flow_scale: Option<Value<f64>>,
}

/// a preset file
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Preset {
    pub name: String,
    #[serde(default)]
    pub description: String,
    /// "ideal" or "realistic"
    pub realism: Param<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub air_temperature: Option<Value<f64>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relative_humidity: Option<Value<f64>>,
    /// kPa. at most one of pressure and elevation
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure: Option<Value<f64>>,
    /// m, ISA pressure at that elevation
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elevation: Option<Value<f64>>,
    /// C. missing = the drone profile's reference temperature (no effect)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery_temperature: Option<Value<f64>>,
    /// %
    pub battery_start: Value<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drafts: Option<DraftsPreset>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lighting: Option<LightingPreset>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor: Option<FloorPreset>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radio: Option<RadioPreset>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery_health: Option<HealthPreset>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub condition: Option<ConditionPreset>,
}

/// one numeric value of a preset with its key and control range
pub struct Entry<'a> {
    pub key: String,
    pub slot: &'a mut dyn Slot,
    pub source: (String, String),
    pub limit: Limit,
}

impl Preset {
    pub fn parse(text: &str) -> Result<Preset, String> {
        let p: Preset = toml::from_str(text).map_err(|e| e.to_string())?;
        p.validate()?;
        Ok(p)
    }

    /// every numeric value with a `range`-able slot, in file order (vents
    /// and sun patches are handled on their own)
    pub fn numbers(&mut self, l: &Limits) -> Vec<Entry<'_>> {
        let mut out = Vec::new();
        fn push<'a, T: Components + 'static>(
            out: &mut Vec<Entry<'a>>,
            key: &str,
            v: &'a mut Option<Value<T>>,
            limit: &Limit,
        ) {
            if let Some(v) = v {
                out.push(Entry {
                    key: key.into(),
                    source: (v.source.clone(), v.note.clone()),
                    slot: v,
                    limit: limit.clone(),
                });
            }
        }
        push(
            &mut out,
            "air_temperature",
            &mut self.air_temperature,
            &Limit::spec(TEMPERATURE_RANGE_C, "C"),
        );
        push(
            &mut out,
            "relative_humidity",
            &mut self.relative_humidity,
            &Limit::spec(HUMIDITY_RANGE_PCT, "%"),
        );
        push(
            &mut out,
            "pressure",
            &mut self.pressure,
            &Limit::spec(PRESSURE_RANGE_KPA, "kPa"),
        );
        push(
            &mut out,
            "elevation",
            &mut self.elevation,
            &Limit::spec(ELEVATION_RANGE_M, "m"),
        );
        push(
            &mut out,
            "battery_temperature",
            &mut self.battery_temperature,
            &Limit::spec(BATTERY_TEMPERATURE_RANGE_C, "C"),
        );
        out.push(Entry {
            key: "battery_start".into(),
            source: (
                self.battery_start.source.clone(),
                self.battery_start.note.clone(),
            ),
            slot: &mut self.battery_start,
            limit: Limit::spec(BATTERY_RANGE_PCT, "%"),
        });
        if let Some(d) = &mut self.drafts {
            push(
                &mut out,
                "drafts.wind_speed",
                &mut d.wind_speed,
                &l.wind_speed,
            );
            push(
                &mut out,
                "drafts.wind_direction",
                &mut d.wind_direction,
                &Limit::spec(HEADING_RANGE_DEG, "deg"),
            );
            push(
                &mut out,
                "drafts.gust_strength",
                &mut d.gust_strength,
                &l.gust_strength,
            );
            push(
                &mut out,
                "drafts.turbulence",
                &mut d.turbulence,
                &l.turbulence,
            );
        }
        if let Some(g) = &mut self.lighting {
            let v = &mut g.illuminance;
            out.push(Entry {
                key: "lighting.illuminance".into(),
                source: (v.source.clone(), v.note.clone()),
                slot: v,
                limit: l.illuminance.clone(),
            });
        }
        if let Some(r) = &mut self.radio {
            push(
                &mut out,
                "radio.extra_latency",
                &mut r.extra_latency,
                &l.extra_latency,
            );
            push(&mut out, "radio.jitter", &mut r.jitter, &l.jitter);
            push(&mut out, "radio.loss", &mut r.loss, &l.loss);
            push(
                &mut out,
                "radio.bursts_per_minute",
                &mut r.bursts_per_minute,
                &l.bursts,
            );
            push(
                &mut out,
                "radio.burst_length",
                &mut r.burst_length,
                &l.burst_length,
            );
        }
        if let Some(h) = &mut self.battery_health {
            push(
                &mut out,
                "battery_health.capacity",
                &mut h.capacity,
                &l.capacity,
            );
            push(
                &mut out,
                "battery_health.resistance",
                &mut h.resistance,
                &l.resistance,
            );
        }
        if let Some(c) = &mut self.condition {
            push(
                &mut out,
                "condition.motor_thrust",
                &mut c.motor_thrust,
                &l.motor_thrust,
            );
            push(
                &mut out,
                "condition.vibration",
                &mut c.vibration,
                &l.vibration,
            );
            push(&mut out, "condition.payload", &mut c.payload, &l.payload);
            push(
                &mut out,
                "condition.com_offset",
                &mut c.com_offset,
                &l.com_offset,
            );
            push(
                &mut out,
                "condition.trim_offset",
                &mut c.trim_offset,
                &l.trim_offset,
            );
            push(
                &mut out,
                "condition.gyro_bias",
                &mut c.gyro_bias,
                &l.gyro_bias,
            );
            push(
                &mut out,
                "condition.accel_bias",
                &mut c.accel_bias,
                &l.accel_bias,
            );
            push(
                &mut out,
                "condition.range_bias",
                &mut c.range_bias,
                &l.range_bias,
            );
            push(
                &mut out,
                "condition.pressure_bias",
                &mut c.pressure_bias,
                &l.pressure_bias,
            );
            push(
                &mut out,
                "condition.flow_scale",
                &mut c.flow_scale,
                &l.flow_scale,
            );
        }
        out
    }

    pub fn validate(&self) -> Result<(), String> {
        let l = limits();
        if self.name.trim().is_empty() {
            return Err("name is empty".into());
        }
        self.realism.check("realism", "")?;
        if !matches!(self.realism.value.as_str(), "ideal" | "realistic") {
            return Err(format!(
                "realism: {:?}, expected \"ideal\" or \"realistic\"",
                self.realism.value
            ));
        }
        if self.pressure.is_some() && self.elevation.is_some() {
            return Err("set pressure or elevation, not both".into());
        }
        let mut copy = self.clone();
        for e in copy.numbers(l) {
            check_number(&e.key, e.slot, (&e.source.0, &e.source.1), &e.limit)?;
        }
        if let Some(d) = &self.drafts {
            if d.vents.len() > MAX_VENTS {
                return Err(format!(
                    "drafts: at most {MAX_VENTS} vents, fans or doorways"
                ));
            }
            for (i, v) in d.vents.iter().enumerate() {
                v.validate(&format!("drafts.vents[{i}]"), l)?;
            }
        }
        if let Some(g) = &self.lighting {
            if g.sun_patches.len() > MAX_SUN_PATCHES {
                return Err(format!("lighting: at most {MAX_SUN_PATCHES} sun patches"));
            }
            for (i, s) in g.sun_patches.iter().enumerate() {
                s.validate(&format!("lighting.sun_patches[{i}]"), l)?;
            }
        }
        if let Some(f) = &self.floor {
            let s = &f.surface;
            s.check_meta("floor.surface", "")?;
            let known = |n: &str| surface_from_name(n).is_some();
            if !known(&s.value) {
                return Err(format!(
                    "floor.surface: {:?} is not one of {}",
                    s.value,
                    SURFACES.map(|x| x.1).join(", ")
                ));
            }
            match &s.range {
                None => {}
                Some(Range::Numbers(_)) => {
                    return Err("floor.surface: range must list surfaces".into());
                }
                Some(Range::Choices(c)) => {
                    if c.is_empty() || !c.iter().all(|n| known(n)) {
                        return Err(format!(
                            "floor.surface: range {c:?} must list known surfaces"
                        ));
                    }
                    if !c.contains(&s.value) {
                        return Err("floor.surface: the range must include the value".into());
                    }
                }
            }
        }
        Ok(())
    }

    pub fn realism(&self) -> Realism {
        if self.realism.value == "ideal" {
            Realism::Ideal
        } else {
            Realism::Realistic
        }
    }

    /// does Randomize change anything in this preset
    pub fn has_ranges(&self) -> bool {
        let mut copy = self.clone();
        let numbers = copy
            .numbers(limits())
            .iter()
            .any(|e| e.slot.range().is_some());
        numbers
            || self
                .drafts
                .as_ref()
                .is_some_and(|d| d.vents.iter().any(|v| v.speed_range.is_some()))
            || self
                .floor
                .as_ref()
                .is_some_and(|f| f.surface.range.is_some())
    }
}

fn check_in(what: &str, x: f64, unit: &str, l: &Limit) -> Result<(), String> {
    if l.contains(x) {
        Ok(())
    } else {
        Err(outside(what, x, unit, l))
    }
}

impl VentPreset {
    fn validate(&self, what: &str, l: &Limits) -> Result<(), String> {
        check_source(what, &self.source, &self.note)?;
        if vent_kind_from_name(&self.kind).is_none() {
            return Err(format!(
                "{what}: kind {:?} is not one of {}",
                self.kind,
                VENT_KINDS.map(|x| x.1).join(", ")
            ));
        }
        let [x, y, z] = self.position;
        check_in(&format!("{what}.position x"), x, "m", &l.position_xy)?;
        check_in(&format!("{what}.position y"), y, "m", &l.position_xy)?;
        check_in(&format!("{what}.position z"), z, "m", &l.position_z)?;
        check_in(
            &format!("{what}.heading"),
            self.heading,
            "deg",
            &Limit::spec(HEADING_RANGE_DEG, "deg"),
        )?;
        check_in(
            &format!("{what}.tilt"),
            self.tilt,
            "deg",
            &Limit::spec(TILT_RANGE_DEG, "deg"),
        )?;
        check_in(&format!("{what}.speed"), self.speed, "m/s", &l.vent_speed)?;
        check_in(&format!("{what}.radius"), self.radius, "m", &l.vent_radius)?;
        check_in(&format!("{what}.reach"), self.reach, "m", &l.vent_reach)?;
        if let Some([lo, hi]) = self.speed_range
            && (!(l.vent_speed.contains(lo) && l.vent_speed.contains(hi))
                || lo > hi
                || self.speed < lo
                || self.speed > hi)
        {
            return Err(format!(
                "{what}.speed_range: {lo}..{hi} must be low..high inside {}..{} m/s around the speed",
                l.vent_speed.min, l.vent_speed.max
            ));
        }
        Ok(())
    }
}

impl SunPatchPreset {
    fn validate(&self, what: &str, l: &Limits) -> Result<(), String> {
        check_source(what, &self.source, &self.note)?;
        check_in(
            &format!("{what}.center x"),
            self.center[0],
            "m",
            &l.position_xy,
        )?;
        check_in(
            &format!("{what}.center y"),
            self.center[1],
            "m",
            &l.position_xy,
        )?;
        check_in(&format!("{what}.radius"), self.radius, "m", &l.sun_radius)?;
        check_in(
            &format!("{what}.illuminance"),
            self.illuminance,
            "lux",
            &l.sun_illuminance,
        )
    }
}

/// the bundled presets, in menu order. the files in assets/presets are
/// read first; these copies are the fallback
pub const BUNDLED: [(&str, &str); 5] = [
    (
        "presets/ideal.toml",
        include_str!("../../../../assets/presets/ideal.toml"),
    ),
    (
        "presets/home-practice.toml",
        include_str!("../../../../assets/presets/home-practice.toml"),
    ),
    (
        "presets/tournament-gym.toml",
        include_str!("../../../../assets/presets/tournament-gym.toml"),
    ),
    (
        "presets/worst-case-venue.toml",
        include_str!("../../../../assets/presets/worst-case-venue.toml"),
    ),
    (
        "presets/worn-drone.toml",
        include_str!("../../../../assets/presets/worn-drone.toml"),
    ),
];

/// a loaded preset and where it came from
#[derive(Debug, Clone, PartialEq)]
pub struct LoadedPreset {
    pub preset: Preset,
    pub origin: String,
    pub user: bool,
}

/// the bundled presets plus user presets from `user_dir`. broken files are
/// reported in the error list, never fatal. names stay unique (first wins)
pub fn load_all(user_dir: Option<&std::path::Path>) -> (Vec<LoadedPreset>, Vec<String>) {
    let mut out: Vec<LoadedPreset> = Vec::new();
    let mut errors = Vec::new();
    fn add(
        text: &str,
        origin: String,
        user: bool,
        out: &mut Vec<LoadedPreset>,
        errors: &mut Vec<String>,
    ) {
        match Preset::parse(text) {
            Ok(preset) if out.iter().any(|l| l.preset.name == preset.name) => {
                errors.push(format!(
                    "{origin}: a preset named {:?} already exists",
                    preset.name
                ));
            }
            Ok(preset) => out.push(LoadedPreset {
                preset,
                origin,
                user,
            }),
            Err(e) => errors.push(format!("{origin}: {e}")),
        }
    }
    for (rel, bundled) in BUNDLED {
        let (text, origin) = super::data::read_asset(rel, bundled);
        add(&text, origin, false, &mut out, &mut errors);
    }
    if let Some(dir) = user_dir
        && let Ok(entries) = std::fs::read_dir(dir)
    {
        let mut paths: Vec<_> = entries
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "toml"))
            .collect();
        paths.sort();
        for path in paths {
            match std::fs::read_to_string(&path) {
                Ok(text) => add(
                    &text,
                    path.display().to_string(),
                    true,
                    &mut out,
                    &mut errors,
                ),
                Err(e) => errors.push(format!("{}: {e}", path.display())),
            }
        }
    }
    (out, errors)
}

/// a file name for a user preset: lowercase letters, digits and dashes
pub fn file_name(name: &str) -> String {
    let mut s: String = name
        .trim()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() {
                c.to_ascii_lowercase()
            } else {
                '-'
            }
        })
        .collect();
    while s.contains("--") {
        s = s.replace("--", "-");
    }
    let s = s.trim_matches('-');
    if s.is_empty() {
        "preset.toml".into()
    } else {
        format!("{s}.toml")
    }
}

/// write a user preset into `dir`, returns the path
pub fn save_user(dir: &std::path::Path, preset: &Preset) -> Result<std::path::PathBuf, String> {
    preset.validate()?;
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let path = dir.join(file_name(&preset.name));
    let text = toml::to_string_pretty(preset).map_err(|e| e.to_string())?;
    std::fs::write(&path, text).map_err(|e| e.to_string())?;
    Ok(path)
}

#[cfg(test)]
pub(crate) fn bundled() -> Vec<Preset> {
    BUNDLED
        .iter()
        .map(|(rel, text)| Preset::parse(text).unwrap_or_else(|e| panic!("{rel}: {e}")))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_presets_load_and_validate() {
        let names: Vec<String> = bundled().into_iter().map(|p| p.name).collect();
        assert_eq!(
            names,
            [
                "Ideal",
                "Home practice",
                "Typical tournament gym",
                "Worst-case venue",
                "Worn drone"
            ]
        );
    }

    #[test]
    fn the_files_on_disk_match_the_bundled_copies() {
        let dir = super::super::data::assets_dir().unwrap();
        for (rel, text) in BUNDLED {
            let disk = std::fs::read_to_string(dir.join(rel)).unwrap();
            assert_eq!(disk, text, "{rel}");
        }
    }

    #[test]
    fn every_preset_value_is_assumed_with_a_note_never_official() {
        for mut p in bundled() {
            let name = p.name.clone();
            let mut sources: Vec<(String, String, String)> = p
                .numbers(limits())
                .into_iter()
                .map(|e| (e.key, e.source.0, e.source.1))
                .collect();
            if let Some(d) = &p.drafts {
                sources.extend(
                    d.vents
                        .iter()
                        .map(|v| ("vent".into(), v.source.clone(), v.note.clone())),
                );
            }
            if let Some(g) = &p.lighting {
                sources.extend(
                    g.sun_patches
                        .iter()
                        .map(|s| ("sun".into(), s.source.clone(), s.note.clone())),
                );
            }
            if let Some(f) = &p.floor {
                sources.push((
                    "floor".into(),
                    f.surface.source.clone(),
                    f.surface.note.clone(),
                ));
            }
            assert!(!sources.is_empty());
            for (key, source, note) in sources {
                assert_eq!(source, "assumed", "{name}: {key}");
                assert!(!note.trim().is_empty(), "{name}: {key}");
            }
        }
    }

    #[test]
    fn realistic_presets_cover_every_m4_group_toward_the_worst_case() {
        let p = bundled();
        // ideal: nothing; home: calm air, a good floor and room light only
        assert!(p[0].drafts.is_none() && p[0].lighting.is_none() && p[0].floor.is_none());
        let home = &p[1];
        assert!(home.radio.is_none() && home.battery_health.is_none() && home.condition.is_none());
        let wind = |p: &Preset| {
            p.drafts
                .as_ref()
                .and_then(|d| d.wind_speed.as_ref())
                .map_or(0.0, |v| v.value)
        };
        let lux = |p: &Preset| p.lighting.as_ref().map(|l| l.illuminance.value).unwrap();
        let loss = |p: &Preset| {
            p.radio
                .as_ref()
                .and_then(|r| r.loss.as_ref())
                .map_or(0.0, |v| v.value)
        };
        let capacity = |p: &Preset| {
            p.battery_health
                .as_ref()
                .and_then(|h| h.capacity.as_ref())
                .map_or(100.0, |v| v.value)
        };
        let surface =
            |p: &Preset| surface_from_name(&p.floor.as_ref().unwrap().surface.value).unwrap();
        assert_eq!(wind(home), 0.0);
        assert_eq!(surface(home), FloorSurface::CompetitionMat);
        let (gym, worst, worn) = (&p[2], &p[3], &p[4]);
        assert!(wind(home) < wind(gym) && wind(gym) < wind(worst));
        assert!(lux(worst) < lux(home) && lux(home) <= lux(gym));
        assert!(loss(gym) < loss(worst));
        // venues keep the drone healthy at worst; wear has its own preset
        assert!(worst.battery_health.is_none() && worst.condition.is_none());
        assert!(capacity(worn) < capacity(gym));
        assert!(worn.condition.is_some() && worn.has_ranges());
        assert_eq!(surface(gym), FloorSurface::GymHardwood);
        assert_eq!(surface(worst), FloorSurface::GlossyTile);
        for preset in [gym, worst] {
            assert!(
                preset.drafts.as_ref().is_some_and(|d| !d.vents.is_empty()),
                "{}",
                preset.name
            );
            assert!(
                preset
                    .lighting
                    .as_ref()
                    .is_some_and(|l| !l.sun_patches.is_empty())
            );
            assert!(preset.radio.is_some());
            assert!(preset.has_ranges());
        }
        assert!(!p[0].has_ranges());
    }

    #[test]
    fn validation_rejects_bad_files() {
        let base = BUNDLED[2].1;
        assert!(Preset::parse(base).is_ok());
        let cases = [
            (base.replace("value = 24.0", "value = 60.0"), "outside"),
            (
                base.replace("source = \"assumed\"", "source = \"official\""),
                "source",
            ),
            (base.replace("unit = \"C\"", "unit = \"F\""), "unit"),
            (base.replace("\"realistic\"", "\"arcade\""), "realism"),
            (
                format!(
                    "{base}\n[pressure]\nvalue = 101.3\nunit = \"kPa\"\nsource = \"assumed\"\nnote = \"x\"\n"
                ),
                "not both",
            ),
            (format!("{base}\nwind = 3\n"), "unknown field"),
            // ranges: inside the control range, low..high, around the value
            (
                base.replace("range = [20.0, 28.0]", "range = [20.0, 60.0]"),
                "range",
            ),
            (
                base.replace("range = [20.0, 28.0]", "range = [28.0, 20.0]"),
                "range",
            ),
            (
                base.replace("range = [20.0, 28.0]", "range = [25.0, 28.0]"),
                "outside its range",
            ),
            (
                base.replace("range = [20.0, 28.0]", "range = [\"warm\"]"),
                "range",
            ),
            // the m4 groups
            (
                base.replace("value = 0.2\nunit = \"m/s\"", "value = 2.5\nunit = \"m/s\""),
                "outside",
            ),
            (base.replace("kind = \"vent\"", "kind = \"window\""), "kind"),
            (
                base.replace("speed_range = [2.0, 4.0]", "speed_range = [3.5, 4.0]"),
                "speed_range",
            ),
            (base.replace("tilt = -30.0", "tilt = -120.0"), "tilt"),
            (
                base.replace("illuminance = 20000.0", "illuminance = 200000.0"),
                "illuminance",
            ),
            (
                base.replace("value = \"gym_hardwood\"", "value = \"lava\""),
                "floor.surface",
            ),
            (
                base.replace(
                    "range = [\"gym_hardwood\", \"competition_mat\"]",
                    "range = [\"competition_mat\"]",
                ),
                "include the value",
            ),
            (
                base.replace("value = 90.0\nunit = \"%\"", "value = 101.0\nunit = \"%\""),
                "outside",
            ),
            (
                base.replace(
                    "value = [100.0, 100.0, 100.0, 100.0]",
                    "value = [100.0, 100.0, 40.0, 100.0]",
                ),
                "outside",
            ),
            (
                format!(
                    "{base}\n[condition.payload]\nvalue = 6.0\nunit = \"g\"\nsource = \"assumed\"\nnote = \"x\"\n"
                ),
                "outside",
            ),
        ];
        for (text, want) in cases {
            let err = Preset::parse(&text).expect_err(want);
            assert!(err.contains(want), "{want}: {err}");
        }
    }

    #[test]
    fn at_most_four_vents_and_sun_patches() {
        let base = BUNDLED[2].1;
        let vent = base
            .split("[[drafts.vents]]")
            .nth(1)
            .and_then(|s| s.split("\n[").next())
            .unwrap();
        let five = format!("{base}\n{}", format!("[[drafts.vents]]{vent}\n").repeat(4));
        let e = Preset::parse(&five).unwrap_err();
        assert!(e.contains("at most 4"), "{e}");
    }

    #[test]
    fn names_of_surfaces_and_vent_kinds_round_trip() {
        for (s, name, _) in SURFACES {
            assert_eq!(surface_from_name(surface_name(s)), Some(s));
            assert_eq!(surface_name(s), name);
        }
        for (k, name, _) in VENT_KINDS {
            assert_eq!(vent_kind_from_name(vent_kind_name(k)), Some(k));
            assert_eq!(vent_kind_name(k), name);
        }
        assert_eq!(surface_from_name("lava"), None);
    }

    #[test]
    fn user_presets_are_saved_and_loaded_after_the_bundled_ones() {
        use super::super::form::PhysicsForm;
        let dir = std::env::temp_dir().join(format!("b2-presets-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut form = PhysicsForm::from_preset(&bundled()[2]);
        form.temperature.value = 30.0;
        let path = save_user(&dir, &form.to_preset("Our gym, Feb!")).unwrap();
        assert_eq!(path.file_name().unwrap(), "our-gym-feb.toml");
        // a duplicate name and a broken file are reported, not fatal
        std::fs::write(
            dir.join("dup.toml"),
            toml::to_string(&bundled()[0]).unwrap(),
        )
        .unwrap();
        std::fs::write(dir.join("broken.toml"), "name = 3").unwrap();
        let (all, errors) = load_all(Some(&dir));
        assert_eq!(all.len(), 6);
        assert!(all[5].user && all[5].preset.name == "Our gym, Feb!");
        assert_eq!(errors.len(), 2, "{errors:?}");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
