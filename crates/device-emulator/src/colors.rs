//! the surface under the colour sensors and what CardColor reports for it.
//! the table lives in profiles/surface-colors.toml (embedded at build time).
//! the sensors only work while landed (SPEC "Sensors"); in the air the reply
//! has zero HSVL and the Unknown class (assumed: "inactive in flight").

use cde_protocol::enums::CardColorIndex;
use cde_protocol::packets::CardColor;
use serde::Deserialize;
use std::collections::BTreeMap;

/// profiles/surface-colors.toml
pub const SURFACE_COLORS_TOML: &str = include_str!("../../../profiles/surface-colors.toml");

/// the surface the drone starts on
pub const DEFAULT_SURFACE: &str = "unknown";

/// one surface as both colour sensors read it
#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    pub name: String,
    pub hsvl: [i16; 4],
    pub class: CardColorIndex,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawSurface {
    hsvl: [i16; 4],
    class: String,
    #[allow(dead_code)]
    source: String,
    #[allow(dead_code)]
    note: String,
}

/// every known surface by name
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceTable {
    surfaces: BTreeMap<String, Surface>,
}

fn class_index(name: &str) -> Option<CardColorIndex> {
    Some(match name {
        "unknown" => CardColorIndex::Unknown,
        "white" => CardColorIndex::White,
        "red" => CardColorIndex::Red,
        "yellow" => CardColorIndex::Yellow,
        "green" => CardColorIndex::Green,
        "light_blue" => CardColorIndex::Cyan,
        "blue" => CardColorIndex::Blue,
        "purple" => CardColorIndex::Magenta,
        "black" => CardColorIndex::Black,
        _ => return None,
    })
}

impl SurfaceTable {
    /// the embedded table
    pub fn bundled() -> SurfaceTable {
        SurfaceTable::parse(SURFACE_COLORS_TOML).expect("bundled surface table is valid")
    }

    pub fn parse(text: &str) -> Result<SurfaceTable, String> {
        let raw: BTreeMap<String, RawSurface> = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut surfaces = BTreeMap::new();
        for (name, r) in raw {
            let class = class_index(&r.class)
                .ok_or_else(|| format!("{name}: unknown colour class '{}'", r.class))?;
            let hsvl = r.hsvl;
            surfaces.insert(name.clone(), Surface { name, hsvl, class });
        }
        if !surfaces.contains_key(DEFAULT_SURFACE) {
            return Err(format!("no '{DEFAULT_SURFACE}' surface"));
        }
        Ok(SurfaceTable { surfaces })
    }

    /// look a surface up, accepting "light blue" / "lightblue" for light_blue
    pub fn get(&self, name: &str) -> Option<&Surface> {
        let key = name.trim().to_lowercase().replace([' ', '-'], "_");
        let key = if key == "lightblue" {
            "light_blue".to_string()
        } else {
            key
        };
        self.surfaces.get(&key)
    }

    pub fn names(&self) -> Vec<String> {
        self.surfaces.keys().cloned().collect()
    }
}

/// the CardColor reply. card is front * 16 + rear when both are real colours
pub fn card_color(surface: &Surface, landed: bool) -> CardColor {
    if !landed {
        return CardColor::default();
    }
    let c = surface.class.raw();
    let card = if (1..=8).contains(&c) { c * 16 + c } else { 0 };
    CardColor {
        hsvl: [surface.hsvl, surface.hsvl],
        color: [c, c],
        card,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_table_has_every_class_the_library_knows() {
        let t = SurfaceTable::bundled();
        let names = [
            "unknown",
            "white",
            "red",
            "yellow",
            "green",
            "light_blue",
            "blue",
            "purple",
            "black",
        ];
        for (i, n) in names.iter().enumerate() {
            assert_eq!(t.get(n).unwrap().class.raw() as usize, i, "{n}");
        }
        assert_eq!(t.get("Light Blue").unwrap().name, "light_blue");
        assert_eq!(t.get("lightblue").unwrap().name, "light_blue");
        assert!(t.get("pink").is_none());
    }

    #[test]
    fn landed_readings_carry_the_class_and_card() {
        let t = SurfaceTable::bundled();
        let red = card_color(t.get("red").unwrap(), true);
        assert_eq!(red.color, [2, 2]);
        assert_eq!(red.card, 0x22);
        assert_eq!(red.hsvl[0], t.get("red").unwrap().hsvl);
        let unknown = card_color(t.get("unknown").unwrap(), true);
        assert_eq!((unknown.color, unknown.card), ([0, 0], 0));
        // the 19 byte layout the library parses
        assert_eq!(cde_protocol::wire::Payload::encode(&red).len(), 19);
    }

    #[test]
    fn the_sensors_read_nothing_in_the_air() {
        let t = SurfaceTable::bundled();
        let c = card_color(t.get("blue").unwrap(), false);
        assert_eq!(c, CardColor::default());
    }

    #[test]
    fn a_bad_class_is_refused() {
        let bad = "[unknown]\nhsvl=[0,0,0,0]\nclass=\"pink\"\nsource=\"assumed\"\nnote=\"x\"\n";
        assert!(SurfaceTable::parse(bad).is_err());
    }
}
