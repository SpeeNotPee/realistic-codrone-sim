//! the game piece constants from profiles/game-pieces.toml: wake, balls,
//! plates, wire, blocks, bean bags, proxy contact, loading. same file shape
//! as the drone profile (every entry {value, unit, source, note}); loading
//! checks units and sources and that nothing is missing or misspelt.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

/// the bundled profiles/game-pieces.toml
pub const GAME_PIECES_TOML: &str = include_str!("../../../../profiles/game-pieces.toml");

#[derive(Clone, Debug, PartialEq)]
pub struct WakeParams {
    /// round jet half width growth, 1
    pub spread: f64,
    /// share of H where the floor starts to turn the jet
    pub impingement_height_share: f64,
    /// stagnation region radius as a share of H
    pub impingement_radius_share: f64,
    pub wall_velocity_coeff: f64,
    pub wall_velocity_exponent: f64,
    pub wall_thickness_coeff: f64,
    pub wall_thickness_exponent: f64,
    /// m/s
    pub cutoff_speed: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BallParams {
    pub rolling_resistance: f64,
    pub floor_rolling_resistance: f64,
    /// I / (m r^2)
    pub inertia_factor: f64,
    pub drag_coefficient: f64,
    pub channel_shield: f64,
    pub restitution: f64,
    pub wall_restitution: f64,
    /// m
    pub track_base: f64,
    /// m/s
    pub stop_speed: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PlateParams {
    /// kg/m2
    pub areal_density: f64,
    /// kg
    pub pipe_mass: f64,
    /// m
    pub thickness: f64,
    /// m
    pub com_above_pivot: f64,
    /// N m
    pub pivot_friction: f64,
    pub stop_restitution: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct HighSwitchParams {
    /// m from the pivot to the bean bag's start, on the +x end
    pub bag_offset: f64,
    /// m in from the -x end
    pub wire_inset: f64,
    /// N/m
    pub wire_stiffness: f64,
    /// N s/m
    pub wire_damping: f64,
    /// N
    pub wire_pretension: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FrictionParams {
    pub static_friction: f64,
    pub kinetic_friction: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BagParams {
    pub static_friction: f64,
    pub kinetic_friction: f64,
    pub drag_coefficient: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ContactParams {
    /// N/m
    pub stiffness: f64,
    /// N s/m
    pub damping: f64,
    pub friction: f64,
    /// m
    pub margin: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct LoadingParams {
    pub placement_share: f64,
}

/// every game piece constant, SI
#[derive(Clone, Debug, PartialEq)]
pub struct PieceParams {
    pub wake: WakeParams,
    pub ball: BallParams,
    pub plate: PlateParams,
    pub high_switch: HighSwitchParams,
    pub block: FrictionParams,
    pub bean_bag: BagParams,
    pub contact: ContactParams,
    pub loading: LoadingParams,
}

impl Default for PieceParams {
    fn default() -> Self {
        PieceParams::bundled()
    }
}

impl PieceParams {
    /// profiles/game-pieces.toml as built in (parsed once)
    pub fn bundled() -> PieceParams {
        static P: OnceLock<PieceParams> = OnceLock::new();
        P.get_or_init(|| {
            PieceParams::from_toml_str(GAME_PIECES_TOML).expect("bundled game-pieces.toml is valid")
        })
        .clone()
    }

    pub fn load(path: &std::path::Path) -> Result<PieceParams, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        PieceParams::from_toml_str(&text)
    }

    pub fn from_toml_str(text: &str) -> Result<PieceParams, String> {
        let mut l = Loader::parse(text)?;
        let wake = WakeParams {
            spread: l.positive("wake.spread", "1")?,
            impingement_height_share: l.fraction("wake.impingement_height_share")?,
            impingement_radius_share: l.positive("wake.impingement_radius_share", "1")?,
            wall_velocity_coeff: l.positive("wake.wall_velocity_coeff", "1")?,
            wall_velocity_exponent: l.positive("wake.wall_velocity_exponent", "1")?,
            wall_thickness_coeff: l.positive("wake.wall_thickness_coeff", "1")?,
            wall_thickness_exponent: l.positive("wake.wall_thickness_exponent", "1")?,
            cutoff_speed: l.positive("wake.cutoff_speed", "m/s")?,
        };
        let ball = BallParams {
            rolling_resistance: l.fraction("ball.rolling_resistance")?,
            floor_rolling_resistance: l.fraction("ball.floor_rolling_resistance")?,
            inertia_factor: l.fraction("ball.inertia_factor")?,
            drag_coefficient: l.positive("ball.drag_coefficient", "1")?,
            channel_shield: l.fraction("ball.channel_shield")?,
            restitution: l.fraction("ball.restitution")?,
            wall_restitution: l.fraction("ball.wall_restitution")?,
            track_base: l.non_negative("ball.track_base", "m")?,
            stop_speed: l.positive("ball.stop_speed", "m/s")?,
        };
        let plate = PlateParams {
            areal_density: l.positive("plate.areal_density", "kg/m^2")?,
            pipe_mass: l.non_negative("plate.pipe_mass", "kg")?,
            thickness: l.positive("plate.thickness", "m")?,
            com_above_pivot: l.non_negative("plate.com_above_pivot", "m")?,
            pivot_friction: l.non_negative("plate.pivot_friction", "N m")?,
            stop_restitution: l.fraction("plate.stop_restitution")?,
        };
        let high_switch = HighSwitchParams {
            bag_offset: l.non_negative("high_switch.bag_offset", "m")?,
            wire_inset: l.non_negative("high_switch.wire_inset", "m")?,
            wire_stiffness: l.positive("high_switch.wire_stiffness", "N/m")?,
            wire_damping: l.non_negative("high_switch.wire_damping", "N s/m")?,
            wire_pretension: l.non_negative("high_switch.wire_pretension", "N")?,
        };
        let block = FrictionParams {
            static_friction: l.non_negative("block.static_friction", "1")?,
            kinetic_friction: l.non_negative("block.kinetic_friction", "1")?,
        };
        let bean_bag = BagParams {
            static_friction: l.non_negative("bean_bag.static_friction", "1")?,
            kinetic_friction: l.non_negative("bean_bag.kinetic_friction", "1")?,
            drag_coefficient: l.positive("bean_bag.drag_coefficient", "1")?,
        };
        let contact = ContactParams {
            stiffness: l.positive("contact.stiffness", "N/m")?,
            damping: l.non_negative("contact.damping", "N s/m")?,
            friction: l.non_negative("contact.friction", "1")?,
            margin: l.positive("contact.margin", "m")?,
        };
        let loading = LoadingParams {
            placement_share: l.fraction("loading.placement_share")?,
        };
        l.finish()?;
        Ok(PieceParams {
            wake,
            ball,
            plate,
            high_switch,
            block,
            bean_bag,
            contact,
            loading,
        })
    }
}

const SOURCES: &[&str] = &[
    "official",
    "figure",
    "published",
    "measured",
    "estimated",
    "assumed",
];

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct RawParam {
    value: f64,
    unit: String,
    source: String,
    #[allow(dead_code)]
    note: String,
}

struct Loader {
    params: BTreeMap<String, RawParam>,
    used: BTreeSet<String>,
}

impl Loader {
    fn parse(text: &str) -> Result<Loader, String> {
        let table: toml::Table = toml::from_str(text).map_err(|e| format!("game pieces: {e}"))?;
        let mut params = BTreeMap::new();
        for (section, body) in table {
            if section == "meta" {
                continue;
            }
            let toml::Value::Table(entries) = body else {
                return Err(format!(
                    "game pieces: {section} should hold parameter tables"
                ));
            };
            for (name, raw) in entries {
                let key = format!("{section}.{name}");
                let raw: RawParam = raw
                    .try_into()
                    .map_err(|e| format!("game pieces: {key}: {e}"))?;
                if !SOURCES.contains(&raw.source.as_str()) {
                    return Err(format!(
                        "game pieces: {key} has source '{}', expected one of {}",
                        raw.source,
                        SOURCES.join(", ")
                    ));
                }
                if !raw.value.is_finite() {
                    return Err(format!("game pieces: {key} is not a finite number"));
                }
                params.insert(key, raw);
            }
        }
        Ok(Loader {
            params,
            used: BTreeSet::new(),
        })
    }

    fn num(&mut self, key: &str, unit: &str) -> Result<f64, String> {
        let p = self
            .params
            .get(key)
            .ok_or_else(|| format!("game pieces: missing parameter {key}"))?;
        if p.unit != unit {
            return Err(format!(
                "game pieces: {key} is in '{}', expected '{unit}'",
                p.unit
            ));
        }
        self.used.insert(key.to_string());
        Ok(p.value)
    }

    fn positive(&mut self, key: &str, unit: &str) -> Result<f64, String> {
        let v = self.num(key, unit)?;
        if v > 0.0 {
            Ok(v)
        } else {
            Err(format!("game pieces: {key} must be > 0"))
        }
    }

    fn non_negative(&mut self, key: &str, unit: &str) -> Result<f64, String> {
        let v = self.num(key, unit)?;
        if v >= 0.0 {
            Ok(v)
        } else {
            Err(format!("game pieces: {key} must be >= 0"))
        }
    }

    fn fraction(&mut self, key: &str) -> Result<f64, String> {
        let v = self.num(key, "1")?;
        if (0.0..=1.0).contains(&v) {
            Ok(v)
        } else {
            Err(format!("game pieces: {key} must be in 0..1"))
        }
    }

    fn finish(self) -> Result<(), String> {
        match self.params.keys().find(|k| !self.used.contains(*k)) {
            Some(k) => Err(format!("game pieces: unknown parameter {k}")),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_file_loads_in_si() {
        let p = PieceParams::bundled();
        assert_eq!(p.wake.wall_velocity_coeff, 1.32);
        assert_eq!(p.ball.drag_coefficient, 0.47);
        assert!(p.high_switch.bag_offset > 0.1 && p.high_switch.bag_offset < 0.2);
        assert_eq!(PieceParams::default(), p);
    }

    #[test]
    fn typos_units_and_sources_are_refused() {
        let good = GAME_PIECES_TOML;
        let typo = good.replace("[ball.restitution]", "[ball.restitutoin]");
        assert!(
            PieceParams::from_toml_str(&typo)
                .unwrap_err()
                .contains("restitut")
        );
        let unit = good.replacen("unit = \"m/s\"", "unit = \"km/h\"", 1);
        assert!(
            PieceParams::from_toml_str(&unit)
                .unwrap_err()
                .contains("expected 'm/s'")
        );
        let source = good.replacen("source = \"assumed\"", "source = \"guessed\"", 1);
        assert!(
            PieceParams::from_toml_str(&source)
                .unwrap_err()
                .contains("guessed")
        );
        let extra = format!(
            "{good}\n[ball.colour]\nvalue = 1.0\nunit = \"1\"\nsource = \"assumed\"\nnote = \"x\"\n"
        );
        assert!(
            PieceParams::from_toml_str(&extra)
                .unwrap_err()
                .contains("unknown parameter ball.colour")
        );
    }
}
