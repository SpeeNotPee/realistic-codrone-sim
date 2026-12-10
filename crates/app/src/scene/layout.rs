//! the scene data file (assets/scenes/*.toml): parsing and validation. pure,
//! no bevy. every number carries its source; official ones must cite a
//! document and page, assumed ones must say why

use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Source {
    Official,
    Assumed,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Param {
    pub value: f64,
    pub unit: String,
    pub source: Source,
    pub doc: Option<String>,
    pub page: Option<u32>,
    pub as_written: Option<String>,
    #[serde(default)]
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct SceneFile {
    pub documents: BTreeMap<String, String>,
    #[serde(flatten)]
    pub sections: BTreeMap<String, BTreeMap<String, Param>>,
}

/// the free flight scene, resolved (metres, sim world frame, origin = drone start)
#[derive(Debug, Clone, PartialEq)]
pub struct Scene {
    pub field_length: f64,
    pub field_width: f64,
    pub flight_zone_height: f64,
    pub perimeter_line_width: f64,
    pub station_depth: f64,
    pub station_length: f64,
    pub station_offset_y: f64,
    pub eye_height: f64,
    pub start_from_edge: f64,
    pub start_strip_depth: f64,
    pub net_height: f64,
    pub net_mesh_size: f64,
    pub net_post_spacing: f64,
    pub net_post_diameter: f64,
    pub net_opacity: f64,
    /// chance an infrared range ray returns from the net (the rest pass)
    pub net_ir_hit_probability: f64,
    pub gym_length: f64,
    pub gym_width: f64,
    pub gym_height: f64,
    pub gym_field_offset_x: f64,
    pub plank_width: f64,
    pub plank_length: f64,
    pub bleacher_rows: u32,
    pub bleacher_row_depth: f64,
    pub bleacher_row_rise: f64,
    pub light_lux: f64,
    pub light_rows: u32,
    pub light_columns: u32,
    pub light_panel_size: f64,
    pub ambient: f64,
    pub exposure_ev100: f64,
    /// every parameter as written, keyed "section.name"
    pub params: BTreeMap<String, Param>,
}

/// (key, unit) of every parameter the scene needs
const REQUIRED: &[(&str, &str)] = &[
    ("field.length", "m"),
    ("field.width", "m"),
    ("field.boundary_tolerance", "m"),
    ("field.flight_zone_height", "m"),
    ("field.perimeter_line_width", "m"),
    ("pilot_station.depth", "m"),
    ("pilot_station.length", "m"),
    ("pilot_station.offset_y", "m"),
    ("pilot_station.eye_height", "m"),
    ("start.from_edge", "m"),
    ("start.strip_depth", "m"),
    ("net.height", "m"),
    ("net.mesh_size", "m"),
    ("net.post_spacing", "m"),
    ("net.post_diameter", "m"),
    ("net.opacity", "1"),
    ("net.ir_hit_probability", "1"),
    ("gym.length", "m"),
    ("gym.width", "m"),
    ("gym.height", "m"),
    ("gym.field_offset_x", "m"),
    ("gym.floor_plank_width", "m"),
    ("gym.floor_plank_length", "m"),
    ("gym.bleacher_rows", "1"),
    ("gym.bleacher_row_depth", "m"),
    ("gym.bleacher_row_rise", "m"),
    ("lights.illuminance", "lux"),
    ("lights.rows", "1"),
    ("lights.columns", "1"),
    ("lights.panel_size", "m"),
    ("lights.ambient", "1"),
    ("lights.exposure_ev100", "EV100"),
];

/// the copy built into the binary, used when assets/ isn't found
pub const FREE_FLIGHT_TOML: &str = include_str!("../../../../assets/scenes/free-flight.toml");

impl Scene {
    pub fn from_toml(text: &str) -> Result<Scene, String> {
        let file: SceneFile = toml::from_str(text).map_err(|e| e.to_string())?;
        Scene::from_file(&file)
    }

    pub fn from_file(file: &SceneFile) -> Result<Scene, String> {
        let mut params = BTreeMap::new();
        for (section, entries) in &file.sections {
            for (name, p) in entries {
                let key = format!("{section}.{name}");
                check_source(&key, p, &file.documents)?;
                if !p.value.is_finite() {
                    return Err(format!("{key}: value is not a number"));
                }
                params.insert(key, p.clone());
            }
        }
        for (key, unit) in REQUIRED {
            let p = params.get(*key).ok_or(format!("{key} is missing"))?;
            if p.unit != *unit {
                return Err(format!("{key}: unit must be {unit}, not {}", p.unit));
            }
        }
        for key in params.keys() {
            if !REQUIRED.iter().any(|(k, _)| k == key) {
                return Err(format!("{key} is not a scene parameter"));
            }
        }
        let v = |k: &str| params[k].value;
        let count = |k: &str| -> Result<u32, String> {
            let x = params[k].value;
            if x >= 0.0 && x.fract() == 0.0 && x <= f64::from(u16::MAX) {
                Ok(x as u32)
            } else {
                Err(format!("{k} must be a whole number"))
            }
        };
        let s = Scene {
            field_length: v("field.length"),
            field_width: v("field.width"),
            flight_zone_height: v("field.flight_zone_height"),
            perimeter_line_width: v("field.perimeter_line_width"),
            station_depth: v("pilot_station.depth"),
            station_length: v("pilot_station.length"),
            station_offset_y: v("pilot_station.offset_y"),
            eye_height: v("pilot_station.eye_height"),
            start_from_edge: v("start.from_edge"),
            start_strip_depth: v("start.strip_depth"),
            net_height: v("net.height"),
            net_mesh_size: v("net.mesh_size"),
            net_post_spacing: v("net.post_spacing"),
            net_post_diameter: v("net.post_diameter"),
            net_opacity: v("net.opacity"),
            net_ir_hit_probability: v("net.ir_hit_probability"),
            gym_length: v("gym.length"),
            gym_width: v("gym.width"),
            gym_height: v("gym.height"),
            gym_field_offset_x: v("gym.field_offset_x"),
            plank_width: v("gym.floor_plank_width"),
            plank_length: v("gym.floor_plank_length"),
            bleacher_rows: count("gym.bleacher_rows")?,
            bleacher_row_depth: v("gym.bleacher_row_depth"),
            bleacher_row_rise: v("gym.bleacher_row_rise"),
            light_lux: v("lights.illuminance"),
            light_rows: count("lights.rows")?,
            light_columns: count("lights.columns")?,
            light_panel_size: v("lights.panel_size"),
            ambient: v("lights.ambient"),
            exposure_ev100: v("lights.exposure_ev100"),
            params,
        };
        s.check_geometry()?;
        Ok(s)
    }

    fn check_geometry(&self) -> Result<(), String> {
        let positive = [
            ("field.length", self.field_length),
            ("field.width", self.field_width),
            ("field.flight_zone_height", self.flight_zone_height),
            ("field.perimeter_line_width", self.perimeter_line_width),
            ("pilot_station.depth", self.station_depth),
            ("pilot_station.length", self.station_length),
            ("pilot_station.eye_height", self.eye_height),
            ("start.strip_depth", self.start_strip_depth),
            ("net.height", self.net_height),
            ("net.mesh_size", self.net_mesh_size),
            ("net.post_spacing", self.net_post_spacing),
            ("net.post_diameter", self.net_post_diameter),
            ("gym.length", self.gym_length),
            ("gym.width", self.gym_width),
            ("gym.height", self.gym_height),
            ("gym.floor_plank_width", self.plank_width),
            ("gym.floor_plank_length", self.plank_length),
            ("lights.illuminance", self.light_lux),
            ("lights.panel_size", self.light_panel_size),
        ];
        for (k, x) in positive {
            if x <= 0.0 {
                return Err(format!("{k} must be positive"));
            }
        }
        for (k, x) in [
            ("net.opacity", self.net_opacity),
            ("net.ir_hit_probability", self.net_ir_hit_probability),
            ("lights.ambient", self.ambient),
        ] {
            if !(0.0..=1.0).contains(&x) {
                return Err(format!("{k} must be 0..1"));
            }
        }
        if !(0.0..self.field_length).contains(&self.start_from_edge) {
            return Err("start.from_edge must be inside the field".into());
        }
        if self.station_offset_y.abs() > self.field_width / 2.0 {
            return Err("pilot_station.offset_y puts the station beside the field".into());
        }
        let (gx0, gx1) = self.gym_x_range();
        let (fx0, fx1) = self.field_x_range();
        let (gy0, gy1) = self.gym_y_range();
        let (fy0, fy1) = self.field_y_range();
        let station_back = fx0 - self.station_depth;
        if station_back <= gx0 || fx1 >= gx1 || fy0 <= gy0 || fy1 >= gy1 {
            return Err("the field and pilot station must fit inside the gym".into());
        }
        if self.net_height > self.gym_height || self.flight_zone_height > self.gym_height {
            return Err("the net and the flight zone must fit under the gym ceiling".into());
        }
        if self.eye_height >= self.gym_height {
            return Err("pilot_station.eye_height must be under the ceiling".into());
        }
        let stands = f64::from(self.bleacher_rows) * self.bleacher_row_depth;
        if gy1 - stands <= fy1 {
            return Err("the bleachers overlap the field".into());
        }
        Ok(())
    }

    /// field perimeter along x (the edge at the pilot station first)
    pub fn field_x_range(&self) -> (f64, f64) {
        let x0 = -self.start_from_edge;
        (x0, x0 + self.field_length)
    }

    /// field perimeter along y. the drone starts in front of the station centre
    pub fn field_y_range(&self) -> (f64, f64) {
        let c = -self.station_offset_y;
        (c - self.field_width / 2.0, c + self.field_width / 2.0)
    }

    pub fn field_centre(&self) -> (f64, f64) {
        let (x0, x1) = self.field_x_range();
        let (y0, y1) = self.field_y_range();
        ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
    }

    pub fn gym_x_range(&self) -> (f64, f64) {
        let c = self.field_centre().0 + self.gym_field_offset_x;
        (c - self.gym_length / 2.0, c + self.gym_length / 2.0)
    }

    pub fn gym_y_range(&self) -> (f64, f64) {
        let c = self.field_centre().1;
        (c - self.gym_width / 2.0, c + self.gym_width / 2.0)
    }

    /// the pilot's eye (sim frame): middle of the station's depth, in line
    /// with the start point, at `eye_height`
    pub fn pilot_eye(&self, eye_height: Option<f64>) -> [f64; 3] {
        let x = self.field_x_range().0 - self.station_depth / 2.0;
        [x, 0.0, eye_height.unwrap_or(self.eye_height)]
    }

    /// every assumed parameter with its note
    #[cfg(test)]
    pub fn assumed(&self) -> Vec<(&str, &Param)> {
        self.params
            .iter()
            .filter(|(_, p)| p.source == Source::Assumed)
            .map(|(k, p)| (k.as_str(), p))
            .collect()
    }
}

fn check_source(key: &str, p: &Param, docs: &BTreeMap<String, String>) -> Result<(), String> {
    match p.source {
        Source::Official => {
            let doc = p
                .doc
                .as_deref()
                .ok_or(format!("{key}: official needs doc"))?;
            if !docs.contains_key(doc) {
                return Err(format!("{key}: unknown document '{doc}'"));
            }
            if p.page.is_none_or(|n| n == 0) {
                return Err(format!("{key}: official needs the page"));
            }
            if p.as_written.as_deref().is_none_or(str::is_empty) {
                return Err(format!("{key}: official needs as_written"));
            }
        }
        Source::Assumed => {
            if p.note.trim().is_empty() {
                return Err(format!("{key}: assumed needs a note saying why"));
            }
            if p.doc.is_some() || p.page.is_some() {
                return Err(format!("{key}: an assumed value can't cite a page"));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn real() -> Scene {
        Scene::from_toml(FREE_FLIGHT_TOML).expect("the shipped scene is valid")
    }

    fn edit(key: &str, field: &str, new: &str) -> String {
        // replace one line inside [key]
        let header = format!("[{key}]");
        let mut out = String::new();
        let mut inside = false;
        for line in FREE_FLIGHT_TOML.lines() {
            if line.starts_with('[') {
                inside = line == header;
            }
            if inside && line.starts_with(&format!("{field} =")) {
                if !new.is_empty() {
                    out.push_str(&format!("{field} = {new}\n"));
                }
            } else {
                out.push_str(line);
                out.push('\n');
            }
        }
        out
    }

    #[test]
    fn the_field_is_the_official_20_ft_square() {
        let s = real();
        assert!((s.field_length - 20.0 * 0.3048).abs() < 1e-9);
        assert!((s.field_width - 20.0 * 0.3048).abs() < 1e-9);
        let p = &s.params["field.length"];
        assert_eq!(p.source, Source::Official);
        assert_eq!((p.doc.as_deref(), p.page), (Some("setup"), Some(40)));
        let d = &s.params["pilot_station.depth"];
        assert!((d.value - 3.0 * 0.3048).abs() < 1e-9);
        assert_eq!((d.doc.as_deref(), d.page), (Some("manual"), Some(13)));
    }

    #[test]
    fn the_gym_and_net_are_marked_assumed() {
        let s = real();
        let assumed: Vec<&str> = s.assumed().iter().map(|(k, _)| *k).collect();
        for k in [
            "net.height",
            "gym.length",
            "gym.height",
            "lights.illuminance",
        ] {
            assert!(assumed.contains(&k), "{k}");
        }
        assert!(!assumed.contains(&"field.length"));
    }

    #[test]
    fn the_pilot_stands_behind_the_start_outside_the_field() {
        let s = real();
        let eye = s.pilot_eye(None);
        let (x0, x1) = s.field_x_range();
        assert!(eye[0] < x0 && x0 < 0.0 && x1 > 0.0);
        assert_eq!(eye[1], 0.0);
        assert!((eye[2] - 1.6).abs() < 1e-9);
        assert_eq!(s.pilot_eye(Some(1.4))[2], 1.4);
    }

    #[test]
    fn an_assumed_value_without_a_note_is_rejected() {
        let text = edit("net.height", "note", "");
        let e = Scene::from_toml(&text).unwrap_err();
        assert!(e.contains("net.height"), "{e}");
    }

    #[test]
    fn an_official_value_needs_a_known_document_and_page() {
        let e = Scene::from_toml(&edit("field.length", "page", "")).unwrap_err();
        assert!(e.contains("page"), "{e}");
        let e = Scene::from_toml(&edit("field.length", "doc", "\"rumour\"")).unwrap_err();
        assert!(e.contains("unknown document"), "{e}");
        let e = Scene::from_toml(&edit("field.length", "as_written", "")).unwrap_err();
        assert!(e.contains("as_written"), "{e}");
    }

    #[test]
    fn bad_units_sizes_and_layouts_are_rejected() {
        assert!(Scene::from_toml(&edit("field.width", "unit", "\"ft\"")).is_err());
        assert!(Scene::from_toml(&edit("field.width", "value", "-1.0")).is_err());
        assert!(Scene::from_toml(&edit("gym.width", "value", "5.0")).is_err());
        assert!(Scene::from_toml(&edit("net.height", "value", "9.0")).is_err());
        assert!(Scene::from_toml(&edit("net.opacity", "value", "1.5")).is_err());
        assert!(Scene::from_toml(&edit("lights.rows", "value", "2.5")).is_err());
        let missing = FREE_FLIGHT_TOML.replace("[net.mesh_size]", "[net.mesh_sise]");
        assert!(Scene::from_toml(&missing).is_err());
    }
}
