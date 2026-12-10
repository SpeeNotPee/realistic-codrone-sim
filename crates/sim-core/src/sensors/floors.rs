//! what the downward sensors see of each floor surface preset: optical flow
//! texture, infrared reflectivity and the colour background. the numbers live
//! in profiles/floors.toml (embedded at build time).

use crate::environment::{Environment, FloorSurface, Realism};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// profiles/floors.toml
pub const FLOORS_TOML: &str = include_str!("../../../../profiles/floors.toml");

/// one floor as the sensors see it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloorProperties {
    /// 0..1, trackable texture for the optical flow sensor in bright light
    pub flow_texture: f64,
    /// infrared return relative to the range sensors' reference target
    pub ir_reflectivity: f64,
    /// colour sensor reading on it, H S V L
    pub hsvl: [f64; 4],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawFloor {
    flow_texture: f64,
    ir_reflectivity: f64,
    hsvl: [f64; 4],
    #[allow(dead_code)]
    source: String,
    #[allow(dead_code)]
    note: String,
}

/// every surface plus the reference one
#[derive(Clone, Debug, PartialEq)]
pub struct FloorTable {
    pub reference: FloorProperties,
    surfaces: [FloorProperties; 5],
}

/// the table key of each surface
pub fn surface_key(s: FloorSurface) -> &'static str {
    match s {
        FloorSurface::GymHardwood => "gym_hardwood",
        FloorSurface::CompetitionMat => "competition_mat",
        FloorSurface::DarkCarpet => "dark_carpet",
        FloorSurface::GlossyTile => "glossy_tile",
        FloorSurface::PlainConcrete => "plain_concrete",
    }
}

const SURFACES: [FloorSurface; 5] = [
    FloorSurface::GymHardwood,
    FloorSurface::CompetitionMat,
    FloorSurface::DarkCarpet,
    FloorSurface::GlossyTile,
    FloorSurface::PlainConcrete,
];

fn index(s: FloorSurface) -> usize {
    SURFACES.iter().position(|x| *x == s).unwrap_or(0)
}

impl FloorTable {
    pub fn parse(text: &str) -> Result<FloorTable, String> {
        let raw: BTreeMap<String, RawFloor> = toml::from_str(text).map_err(|e| e.to_string())?;
        let get = |key: &str| -> Result<FloorProperties, String> {
            let r = raw
                .get(key)
                .ok_or_else(|| format!("floors: no '{key}' surface"))?;
            if !(0.0..=1.0).contains(&r.flow_texture) || r.ir_reflectivity < 0.0 {
                return Err(format!("floors: {key} has values out of range"));
            }
            Ok(FloorProperties {
                flow_texture: r.flow_texture,
                ir_reflectivity: r.ir_reflectivity,
                hsvl: r.hsvl,
            })
        };
        if let Some(k) = raw
            .keys()
            .find(|k| *k != "reference" && !SURFACES.iter().any(|s| surface_key(*s) == *k))
        {
            return Err(format!("floors: unknown surface '{k}'"));
        }
        Ok(FloorTable {
            reference: get("reference")?,
            surfaces: [
                get(surface_key(SURFACES[0]))?,
                get(surface_key(SURFACES[1]))?,
                get(surface_key(SURFACES[2]))?,
                get(surface_key(SURFACES[3]))?,
                get(surface_key(SURFACES[4]))?,
            ],
        })
    }

    /// the embedded table, parsed once
    pub fn bundled() -> &'static FloorTable {
        static TABLE: OnceLock<FloorTable> = OnceLock::new();
        TABLE.get_or_init(|| FloorTable::parse(FLOORS_TOML).expect("bundled floors.toml is valid"))
    }

    pub fn surface(&self, s: FloorSurface) -> FloorProperties {
        self.surfaces[index(s)]
    }

    /// the floor the sensors see in this environment: the chosen surface in
    /// Realistic mode with the Floor group on, the reference floor otherwise
    pub fn effective(&self, env: &Environment) -> FloorProperties {
        if env.realism == Realism::Realistic && env.floor.enabled {
            self.surface(env.floor.surface)
        } else {
            self.reference
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_table_has_every_surface() {
        let t = FloorTable::bundled();
        for s in SURFACES {
            let f = t.surface(s);
            assert!(f.flow_texture > 0.0 && f.flow_texture <= 1.0, "{s:?}");
        }
        // the reference floor is what a disabled group means
        let mut env = Environment::standard();
        assert_eq!(t.effective(&env), t.reference);
        env.floor.enabled = true;
        env.floor.surface = FloorSurface::DarkCarpet;
        assert_eq!(t.effective(&env), t.surface(FloorSurface::DarkCarpet));
        env.realism = Realism::Ideal;
        assert_eq!(t.effective(&env), t.reference);
    }

    #[test]
    fn unknown_or_missing_surfaces_are_refused() {
        let extra = format!(
            "{FLOORS_TOML}\n[lava]\nflow_texture = 0.5\nir_reflectivity = 1.0\nhsvl = [0, 0, 0, 0]\nsource = \"assumed\"\nnote = \"hot\"\n"
        );
        assert!(FloorTable::parse(&extra).is_err());
        let missing = FLOORS_TOML.replace("[dark_carpet]", "[dark_carpets]");
        assert!(FloorTable::parse(&missing).is_err());
    }
}
