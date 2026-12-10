//! assets/ui/factors.toml: the control ranges of the M4 factor groups. the
//! sliders use them and presets are validated against them.

use super::data::{SOURCES, read_asset};
use serde::Deserialize;
use std::sync::OnceLock;

pub const BUNDLED: &str = include_str!("../../../../assets/ui/factors.toml");

/// one control's range
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limit {
    pub min: f64,
    pub max: f64,
    /// where the control starts when switched on from neutral
    #[serde(default)]
    pub start: Option<f64>,
    pub unit: String,
    pub source: String,
    #[serde(default)]
    pub note: String,
}

impl Limit {
    /// a spec range given in code (the air factors)
    pub fn spec((min, max): (f64, f64), unit: &str) -> Limit {
        Limit {
            min,
            max,
            start: None,
            unit: unit.into(),
            source: "spec".into(),
            note: "SPEC factor table".into(),
        }
    }

    pub fn contains(&self, x: f64) -> bool {
        x.is_finite() && x >= self.min && x <= self.max
    }

    pub fn clamp(&self, x: f64) -> f64 {
        if x.is_finite() {
            x.clamp(self.min, self.max)
        } else {
            self.min
        }
    }

    /// the start value, or `neutral` clamped into the range
    pub fn start_or(&self, neutral: f64) -> f64 {
        self.clamp(self.start.unwrap_or(neutral))
    }

    pub fn range(&self) -> std::ops::RangeInclusive<f64> {
        self.min..=self.max
    }

    fn check(&self, what: &str) -> Result<(), String> {
        if self.source != "spec" && !SOURCES.contains(&self.source.as_str()) {
            return Err(format!(
                "{what}: source {:?} is not spec or one of {}",
                self.source,
                SOURCES.join(", ")
            ));
        }
        if self.note.trim().is_empty() {
            return Err(format!("{what}: needs a note"));
        }
        if !(self.min.is_finite() && self.max.is_finite() && self.min < self.max) {
            return Err(format!(
                "{what}: min {} must be below max {}",
                self.min, self.max
            ));
        }
        if let Some(s) = self.start
            && !self.contains(s)
        {
            return Err(format!(
                "{what}: start {s} is outside {}..{}",
                self.min, self.max
            ));
        }
        Ok(())
    }
}

/// every M4 control range
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    pub wind_speed: Limit,
    pub gust_strength: Limit,
    pub turbulence: Limit,
    pub vent_speed: Limit,
    pub vent_radius: Limit,
    pub vent_reach: Limit,
    pub position_xy: Limit,
    pub position_z: Limit,
    pub illuminance: Limit,
    pub sun_illuminance: Limit,
    pub sun_radius: Limit,
    pub extra_latency: Limit,
    pub jitter: Limit,
    pub loss: Limit,
    pub bursts: Limit,
    pub burst_length: Limit,
    pub capacity: Limit,
    pub resistance: Limit,
    pub motor_thrust: Limit,
    pub vibration: Limit,
    pub payload: Limit,
    pub com_offset: Limit,
    pub trim_offset: Limit,
    pub gyro_bias: Limit,
    pub accel_bias: Limit,
    pub range_bias: Limit,
    pub pressure_bias: Limit,
    pub flow_scale: Limit,
}

impl Limits {
    pub fn parse(text: &str) -> Result<Limits, String> {
        let l: Limits = toml::from_str(text).map_err(|e| e.to_string())?;
        let units = [
            ("wind_speed", &l.wind_speed, "m/s"),
            ("gust_strength", &l.gust_strength, "m/s"),
            ("turbulence", &l.turbulence, "m/s"),
            ("vent_speed", &l.vent_speed, "m/s"),
            ("vent_radius", &l.vent_radius, "m"),
            ("vent_reach", &l.vent_reach, "m"),
            ("position_xy", &l.position_xy, "m"),
            ("position_z", &l.position_z, "m"),
            ("illuminance", &l.illuminance, "lux"),
            ("sun_illuminance", &l.sun_illuminance, "lux"),
            ("sun_radius", &l.sun_radius, "m"),
            ("extra_latency", &l.extra_latency, "ms"),
            ("jitter", &l.jitter, "ms"),
            ("loss", &l.loss, "%"),
            ("bursts", &l.bursts, "1/min"),
            ("burst_length", &l.burst_length, "ms"),
            ("capacity", &l.capacity, "%"),
            ("resistance", &l.resistance, "1"),
            ("motor_thrust", &l.motor_thrust, "%"),
            ("vibration", &l.vibration, "1"),
            ("payload", &l.payload, "g"),
            ("com_offset", &l.com_offset, "mm"),
            ("trim_offset", &l.trim_offset, "deg"),
            ("gyro_bias", &l.gyro_bias, "deg/s"),
            ("accel_bias", &l.accel_bias, "m/s2"),
            ("range_bias", &l.range_bias, "mm"),
            ("pressure_bias", &l.pressure_bias, "Pa"),
            ("flow_scale", &l.flow_scale, "%"),
        ];
        for (what, limit, unit) in units {
            limit.check(what)?;
            if limit.unit != unit {
                return Err(format!("{what}: unit {:?}, expected {unit:?}", limit.unit));
            }
        }
        // neutral must be reachable: a group switched on at its neutral
        // values must change nothing
        for (what, limit, neutral) in [
            ("wind_speed", &l.wind_speed, 0.0),
            ("capacity", &l.capacity, 100.0),
            ("resistance", &l.resistance, 1.0),
            ("motor_thrust", &l.motor_thrust, 100.0),
            ("payload", &l.payload, 0.0),
            ("com_offset", &l.com_offset, 0.0),
            ("flow_scale", &l.flow_scale, 0.0),
        ] {
            if !limit.contains(neutral) {
                return Err(format!(
                    "{what}: the range must include the neutral value {neutral}"
                ));
            }
        }
        Ok(l)
    }
}

/// the limits from assets/ui/factors.toml (the bundled copy if the file is
/// missing or broken), loaded once
pub fn limits() -> &'static Limits {
    static LIMITS: OnceLock<Limits> = OnceLock::new();
    LIMITS.get_or_init(|| {
        let (text, origin) = read_asset("ui/factors.toml", BUNDLED);
        Limits::parse(&text).unwrap_or_else(|e| {
            bevy::log::warn!("[ui] {origin}: {e}; using the bundled factors.toml");
            Limits::parse(BUNDLED).expect("the bundled factors.toml is valid (tested)")
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_limits_parse_and_match_the_file_on_disk() {
        Limits::parse(BUNDLED).unwrap();
        let dir = super::super::data::assets_dir().unwrap();
        let disk = std::fs::read_to_string(dir.join("ui/factors.toml")).unwrap();
        assert_eq!(disk, BUNDLED);
    }

    #[test]
    fn spec_ranges_are_the_spec_and_payload_is_the_profiles() {
        let l = Limits::parse(BUNDLED).unwrap();
        // SPEC factor table: steady wind 0-2 m/s; payload up to 5 g
        assert_eq!((l.wind_speed.min, l.wind_speed.max), (0.0, 2.0));
        assert_eq!(l.wind_speed.source, "spec");
        let max_payload_g = sim_core::Profile::cde_default().airframe.max_payload * 1000.0;
        assert!(
            (l.payload.max - max_payload_g).abs() < 1e-9,
            "{max_payload_g}"
        );
        assert_eq!(l.payload.source, "published");
    }

    #[test]
    fn broken_limits_are_rejected() {
        let cases = [
            (BUNDLED.replacen("max = 2.0", "max = -2.0", 1), "below max"),
            (
                BUNDLED.replacen("source = \"assumed\"", "source = \"official\"", 1),
                "source",
            ),
            (
                BUNDLED.replacen("unit = \"lux\"", "unit = \"lx\"", 1),
                "unit",
            ),
            (
                BUNDLED.replacen("start = 500.0", "start = 5000.0", 1),
                "start",
            ),
            (
                BUNDLED.replacen("[payload]\nmin = 0.0", "[payload]\nmin = 1.0", 1),
                "neutral",
            ),
            (
                BUNDLED.replacen("[flow_scale]", "[flow_scales]", 1),
                "flow_scale",
            ),
        ];
        for (text, want) in cases {
            let e = Limits::parse(&text).expect_err(want);
            assert!(e.contains(want), "{want}: {e}");
        }
    }

    #[test]
    fn start_values_fall_back_to_neutral() {
        let l = Limits::parse(BUNDLED).unwrap();
        assert_eq!(l.illuminance.start_or(0.0), 500.0);
        assert_eq!(l.capacity.start_or(100.0), 100.0);
        assert_eq!(l.capacity.start_or(5.0), 30.0);
        assert_eq!(l.capacity.clamp(f64::NAN), 30.0);
    }
}
