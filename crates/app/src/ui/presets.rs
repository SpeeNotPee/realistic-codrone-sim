//! physics presets (assets/presets/*.toml) and the physics panel's form.
//!
//! a preset sets the realism switch and the environment factors sim-core
//! supports today. a factor missing from the file is switched off, which
//! means standard air for it (spec: each factor has its own on/off switch).
//! control ranges are the spec's (SPEC "Environment and realism controls").

use super::data::Param;
use serde::{Deserialize, Serialize};
use sim_core::environment::{
    STANDARD_PRESSURE, STANDARD_TEMPERATURE_C, pressure_altitude, pressure_at_elevation,
};
use sim_core::{Environment, Realism};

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

const PA_PER_KPA: f64 = 1000.0;
const PERCENT: f64 = 100.0;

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
    pub air_temperature: Option<Param<f64>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relative_humidity: Option<Param<f64>>,
    /// kPa. at most one of pressure and elevation
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure: Option<Param<f64>>,
    /// m, ISA pressure at that elevation
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elevation: Option<Param<f64>>,
    /// C. missing = the drone profile's reference temperature (no effect)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery_temperature: Option<Param<f64>>,
    /// %
    pub battery_start: Param<f64>,
}

fn check_range(what: &str, p: &Param<f64>, unit: &str, (lo, hi): (f64, f64)) -> Result<(), String> {
    p.check(what, unit)?;
    if !p.value.is_finite() || p.value < lo || p.value > hi {
        return Err(format!(
            "{what}: {} {unit} is outside {lo}..{hi} {unit}",
            p.value
        ));
    }
    Ok(())
}

impl Preset {
    pub fn parse(text: &str) -> Result<Preset, String> {
        let p: Preset = toml::from_str(text).map_err(|e| e.to_string())?;
        p.validate()?;
        Ok(p)
    }

    pub fn validate(&self) -> Result<(), String> {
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
        if let Some(t) = &self.air_temperature {
            check_range("air_temperature", t, "C", TEMPERATURE_RANGE_C)?;
        }
        if let Some(h) = &self.relative_humidity {
            check_range("relative_humidity", h, "%", HUMIDITY_RANGE_PCT)?;
        }
        if self.pressure.is_some() && self.elevation.is_some() {
            return Err("set pressure or elevation, not both".into());
        }
        if let Some(p) = &self.pressure {
            check_range("pressure", p, "kPa", PRESSURE_RANGE_KPA)?;
        }
        if let Some(e) = &self.elevation {
            check_range("elevation", e, "m", ELEVATION_RANGE_M)?;
        }
        if let Some(t) = &self.battery_temperature {
            check_range("battery_temperature", t, "C", BATTERY_TEMPERATURE_RANGE_C)?;
        }
        check_range("battery_start", &self.battery_start, "%", BATTERY_RANGE_PCT)
    }

    pub fn realism(&self) -> Realism {
        if self.realism.value == "ideal" {
            Realism::Ideal
        } else {
            Realism::Realistic
        }
    }
}

/// a factor with its own on/off switch. off = standard conditions
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Factor {
    pub on: bool,
    pub value: f64,
}

impl Factor {
    fn from_param(p: &Option<Param<f64>>, default: f64) -> Factor {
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
}

impl Default for PhysicsForm {
    fn default() -> PhysicsForm {
        PhysicsForm::from_environment(&Environment::ideal())
    }
}

impl PhysicsForm {
    pub fn from_preset(p: &Preset) -> PhysicsForm {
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
        PhysicsForm {
            realism: p.realism(),
            temperature: Factor::from_param(&p.air_temperature, STANDARD_TEMPERATURE_C),
            humidity: Factor::from_param(&p.relative_humidity, 0.0),
            air_on,
            air_by,
            pressure_kpa,
            elevation_m,
            battery_temperature: Factor::from_param(&p.battery_temperature, STANDARD_TEMPERATURE_C),
            battery_start_pct: p.battery_start.value,
        }
    }

    /// the form that reproduces an environment (factors at their standard
    /// values show as switched off)
    pub fn from_environment(env: &Environment) -> PhysicsForm {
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
            // the M4 groups aren't in the form yet: neutral
            ..std
        }
    }

    /// save the form as a user preset
    pub fn to_preset(&self, name: &str) -> Preset {
        let user = |v: f64, unit: &str| Param::new(v, unit, "user", "saved from the physics panel");
        Preset {
            name: name.into(),
            description: "saved from the physics panel".into(),
            realism: Param::new(
                match self.realism {
                    Realism::Ideal => "ideal".into(),
                    Realism::Realistic => "realistic".into(),
                },
                "",
                "user",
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
        }
    }
}

/// the bundled presets, in menu order. the files in assets/presets are
/// read first; these copies are the fallback
pub const BUNDLED: [(&str, &str); 4] = [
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
mod tests {
    use super::*;

    fn bundled() -> Vec<Preset> {
        BUNDLED
            .iter()
            .map(|(rel, text)| Preset::parse(text).unwrap_or_else(|e| panic!("{rel}: {e}")))
            .collect()
    }

    #[test]
    fn the_bundled_presets_load_and_validate() {
        let names: Vec<String> = bundled().into_iter().map(|p| p.name).collect();
        assert_eq!(
            names,
            [
                "Ideal",
                "Home practice",
                "Typical tournament gym",
                "Worst-case venue"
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
        for p in bundled() {
            let values: Vec<&Param<f64>> = [
                &p.air_temperature,
                &p.relative_humidity,
                &p.pressure,
                &p.elevation,
                &p.battery_temperature,
            ]
            .into_iter()
            .flatten()
            .chain([&p.battery_start])
            .collect();
            for v in values {
                assert_eq!(v.source, "assumed", "{}: {v:?}", p.name);
                assert!(!v.note.trim().is_empty(), "{}: {v:?}", p.name);
            }
        }
    }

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
        ];
        for (text, want) in cases {
            let err = Preset::parse(&text).expect_err(want);
            assert!(err.contains(want), "{want}: {err}");
        }
    }

    #[test]
    fn switched_off_factors_are_standard_air() {
        let mut f = PhysicsForm::from_preset(&bundled()[3]);
        f.temperature.on = false;
        f.humidity.on = false;
        f.air_on = false;
        let env = f.to_environment();
        assert_eq!(env.air_temperature_c, STANDARD_TEMPERATURE_C);
        assert_eq!(env.relative_humidity, 0.0);
        assert_eq!(env.pressure_pa, STANDARD_PRESSURE);
        assert_eq!(env.realism, Realism::Realistic);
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
    fn a_form_round_trips_through_an_environment_and_a_user_preset() {
        for p in bundled() {
            let form = PhysicsForm::from_preset(&p);
            let env = form.to_environment();
            let back = PhysicsForm::from_environment(&env).to_environment();
            assert!(
                (back.pressure_pa - env.pressure_pa).abs() < 1e-6,
                "{}",
                p.name
            );
            assert_eq!(back.air_temperature_c, env.air_temperature_c);
            assert_eq!(back.relative_humidity, env.relative_humidity);
            assert_eq!(back.realism, env.realism);
            let saved = form.to_preset("mine");
            saved.validate().unwrap();
            let text = toml::to_string_pretty(&saved).unwrap();
            let again = PhysicsForm::from_preset(&Preset::parse(&text).unwrap());
            assert_eq!(again.to_environment(), env, "{}", p.name);
        }
    }

    #[test]
    fn user_presets_are_saved_and_loaded_after_the_bundled_ones() {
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
        assert_eq!(all.len(), 5);
        assert!(all[4].user && all[4].preset.name == "Our gym, Feb!");
        assert_eq!(errors.len(), 2, "{errors:?}");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
