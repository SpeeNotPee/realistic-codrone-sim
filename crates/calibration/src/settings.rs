//! the fitting engine's settings: engine.toml (embedded at build time), the
//! numbers the engine itself chooses (filter windows, optimizer steps,
//! metric targets) and the parameter groups. none of it describes the drone,
//! so none of it is written into a profile.
//!
//! owner: fitting engine (M6 agent F).

use crate::groups::GroupId;
use serde::Deserialize;
use sim_core::Realism;
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// crates/calibration/src/engine.toml
pub const ENGINE_TOML: &str = include_str!("engine.toml");

/// one setting as written in engine.toml
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Setting {
    pub value: f64,
    pub unit: String,
    /// "spec", "measured" or "assumed"
    pub source: String,
    pub note: String,
}

/// which part of a segment a group compares
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Window {
    /// t_start .. t_end
    All,
    /// while the stick is held: t_start .. t_start + duration_s
    Pulse,
    /// after the stick centres: t_start + duration_s .. t_end
    Rest,
}

/// a compared signal or statistic (signals.rs)
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SignalId {
    Vx,
    Vy,
    Height,
    Yaw,
    BatteryV,
    LandingError,
    FlowNoise,
    BaroNoise,
}

impl SignalId {
    /// the overlay name and unit
    pub fn name(self) -> &'static str {
        match self {
            SignalId::Vx => "vx",
            SignalId::Vy => "vy",
            SignalId::Height => "height",
            SignalId::Yaw => "yaw",
            SignalId::BatteryV => "battery",
            SignalId::LandingError => "landing_error",
            SignalId::FlowNoise => "flow_noise",
            SignalId::BaroNoise => "baro_noise",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            SignalId::Vx | SignalId::Vy | SignalId::FlowNoise => "m/s",
            SignalId::Height | SignalId::LandingError => "m",
            SignalId::Yaw => "deg",
            SignalId::BatteryV => "V",
            SignalId::BaroNoise => "Pa",
        }
    }

    /// statistics are compared over a segment, not sample by sample
    pub fn is_statistic(self) -> bool {
        matches!(
            self,
            SignalId::LandingError | SignalId::FlowNoise | SignalId::BaroNoise
        )
    }
}

/// one parameter a group moves
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParamSpec {
    /// profile key "section.name"
    pub key: String,
    /// index into the key's value list
    pub index: usize,
    /// bounds, file units
    pub min: f64,
    pub max: f64,
    pub note: String,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawGroup {
    id: String,
    segments: Vec<String>,
    window: Window,
    signals: Vec<SignalId>,
    realism: String,
    note: String,
    #[serde(default)]
    param: Vec<ParamSpec>,
}

/// a parameter group: keys, bounds, segments, signals, realism
#[derive(Clone, Debug, PartialEq)]
pub struct GroupSpec {
    pub id: GroupId,
    /// segment kinds, "step:<axis>" for steps
    pub segments: Vec<String>,
    pub window: Window,
    pub signals: Vec<SignalId>,
    pub realism: Realism,
    pub note: String,
    pub params: Vec<ParamSpec>,
}

/// all of engine.toml
#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub values: BTreeMap<String, Setting>,
    pub groups: Vec<GroupSpec>,
}

impl Settings {
    /// parses an engine.toml text (tests use variants of the bundled one)
    pub fn parse(text: &str) -> Result<Settings, String> {
        let table: toml::Table = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut values = BTreeMap::new();
        let mut groups = Vec::new();
        for (section, body) in table {
            if section == "group" {
                let raw: Vec<RawGroup> = body
                    .try_into()
                    .map_err(|e| format!("engine.toml group: {e}"))?;
                for g in raw {
                    groups.push(group(g)?);
                }
                continue;
            }
            let toml::Value::Table(entries) = body else {
                return Err(format!("engine.toml: {section} should hold settings"));
            };
            for (name, raw) in entries {
                let s: Setting = raw
                    .try_into()
                    .map_err(|e| format!("engine.toml {section}.{name}: {e}"))?;
                if !["spec", "measured", "assumed"].contains(&s.source.as_str()) {
                    return Err(format!(
                        "engine.toml {section}.{name}: unknown source {}",
                        s.source
                    ));
                }
                values.insert(format!("{section}.{name}"), s);
            }
        }
        let ids: Vec<GroupId> = groups.iter().map(|g: &GroupSpec| g.id).collect();
        if ids != GroupId::ALL {
            return Err(format!(
                "engine.toml: groups must be {:?} in that order, got {ids:?}",
                GroupId::ALL
            ));
        }
        Ok(Settings { values, groups })
    }

    /// a setting's value. panics on a missing key: the bundled file is
    /// checked by a test, so this is a bug, not bad input
    pub fn get(&self, key: &str) -> f64 {
        match self.values.get(key) {
            Some(s) => s.value,
            None => panic!("engine.toml has no {key}"),
        }
    }

    /// a count setting (seeds, iterations, points)
    pub fn count(&self, key: &str) -> usize {
        self.get(key).max(0.0).round() as usize
    }

    pub fn group(&self, id: GroupId) -> &GroupSpec {
        self.groups
            .iter()
            .find(|g| g.id == id)
            .expect("every group is in engine.toml (checked on parse)")
    }
}

fn group(g: RawGroup) -> Result<GroupSpec, String> {
    let id =
        GroupId::from_id(&g.id).ok_or_else(|| format!("engine.toml: unknown group {}", g.id))?;
    let realism = match g.realism.as_str() {
        "ideal" => Realism::Ideal,
        "realistic" => Realism::Realistic,
        other => return Err(format!("engine.toml {}: realism {other}", g.id)),
    };
    for p in &g.param {
        if p.min.partial_cmp(&p.max) != Some(std::cmp::Ordering::Less) {
            return Err(format!("engine.toml {}: {} has min >= max", g.id, p.key));
        }
    }
    Ok(GroupSpec {
        id,
        segments: g.segments,
        window: g.window,
        signals: g.signals,
        realism,
        note: g.note,
        params: g.param,
    })
}

/// the bundled settings
pub fn settings() -> &'static Settings {
    static S: OnceLock<Settings> = OnceLock::new();
    S.get_or_init(|| Settings::parse(ENGINE_TOML).expect("bundled engine.toml is valid"))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// every key the engine reads, so a typo in engine.toml fails here and
    /// not halfway through a fit
    pub const KEYS: &[&str] = &[
        "venue.bright_lux",
        "venue.dim_lux",
        "signals.velocity_window",
        "signals.max_gap",
        "signals.successive_gap",
        "signals.state_timing_warn",
        "replay.stat_seeds",
        "replay.drift_floor",
        "optimizer.initial_step",
        "optimizer.sd_tolerance",
        "optimizer.iterations_base",
        "optimizer.iterations_per_param",
        "optimizer.bound_penalty",
        "uncertainty.jacobian_step",
        "uncertainty.max_condition",
        "overlays.max_points",
        "metrics.step_velocity_rmse",
        "metrics.hover_height_rmse",
        "metrics.turn_yaw_error",
        "metrics.battery_voltage_rmse",
        "metrics.move_landing_median",
        "metrics.move_distance",
    ];

    #[test]
    fn the_bundled_settings_have_every_key_the_engine_reads() {
        let s = settings();
        for k in KEYS {
            assert!(s.values.contains_key(*k), "{k}");
        }
        assert_eq!(s.groups.len(), GroupId::ALL.len());
    }

    #[test]
    fn every_group_param_is_a_profile_key_inside_its_bounds() {
        let p = sim_core::Profile::cde_default();
        for g in &settings().groups {
            assert!(!g.params.is_empty(), "{:?}", g.id);
            for spec in &g.params {
                let param = p
                    .params
                    .get(&spec.key)
                    .unwrap_or_else(|| panic!("{} not in the profile", spec.key));
                let v = param.value[spec.index];
                assert!(
                    (spec.min..=spec.max).contains(&v),
                    "{} = {v} outside {}..{}",
                    spec.key,
                    spec.min,
                    spec.max
                );
            }
        }
    }

    #[test]
    fn groups_out_of_order_are_refused() {
        let text = ENGINE_TOML.replacen("id = \"motor_thrust\"", "id = \"velocityx\"", 1);
        assert!(Settings::parse(&text).is_err());
    }
}
