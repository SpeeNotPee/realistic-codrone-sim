//! the "Set by hand" page's state: the profile the values start from, the
//! measured values in screen units (calibration::hand::HAND_PARAMS order),
//! any other value typed by its key, and the save box. pure, so the page
//! logic is tested without egui
//!
//! saving goes through calibration::hand::edits (ranges, speed level order)
//! and profile_out::write_by_hand (notes, meta, load check)

use super::Message;
use calibration::hand::{self, HAND_PARAMS};
use calibration::profile_out::{HandMeta, write_by_hand};
use sim_core::Profile;
use std::collections::BTreeMap;
use std::path::PathBuf;

/// what the page keeps between frames
#[derive(Debug, Clone)]
pub struct HandForm {
    /// the profile file the values start from; None = the built-in default
    pub base: Option<PathBuf>,
    pub base_name: String,
    pub base_text: String,
    pub base_profile: Profile,
    /// screen values, one per HAND_PARAMS entry
    pub values: Vec<f64>,
    /// other values by key, as typed (only keys the user changed)
    pub advanced: BTreeMap<String, String>,
    /// the advanced list's search box
    pub filter: String,
    /// the advanced list starts open (the `advanced` hook)
    pub show_advanced: bool,
    pub name: String,
    pub drone: String,
    pub firmware: String,
    pub how: String,
    pub overwrite: bool,
    pub message: Message,
}

impl HandForm {
    /// a form on `text` (a drone profile), values as that profile has them
    pub fn new(base: Option<PathBuf>, text: String) -> Result<HandForm, String> {
        let profile = Profile::from_toml_str(&text).map_err(|e| e.to_string())?;
        let name = profile.meta.name.clone();
        let mut f = HandForm {
            base,
            base_name: name,
            base_text: text,
            base_profile: profile,
            values: Vec::new(),
            advanced: BTreeMap::new(),
            filter: String::new(),
            show_advanced: false,
            name: String::new(),
            drone: String::new(),
            firmware: String::new(),
            how: String::new(),
            overwrite: false,
            message: None,
        };
        f.reset();
        // a team's own profile is edited under its name (Overwrite needed);
        // from a bundled or reference profile, a new name
        let is_own = f.base_profile.meta.calibrated.is_some();
        f.name = if is_own {
            f.base_name.clone()
        } else {
            "my-drone".into()
        };
        f.drone = if is_own {
            f.base_profile.meta.drone.clone()
        } else {
            String::new()
        };
        f.firmware = f.base_profile.meta.firmware.clone();
        Ok(f)
    }

    /// the built-in default profile
    pub fn default_profile() -> HandForm {
        HandForm::new(None, sim_core::profile::DEFAULT_PROFILE_TOML.to_string())
            .expect("the bundled default profile loads")
    }

    /// every value back to the base profile's
    pub fn reset(&mut self) {
        self.values = HAND_PARAMS
            .iter()
            .map(|p| hand::read(&self.base_profile, p).unwrap_or(p.min))
            .collect();
        self.advanced.clear();
        self.message = None;
    }

    /// the base profile's value of HAND_PARAMS[i], screen units
    pub fn base_value(&self, i: usize) -> Option<f64> {
        hand::read(&self.base_profile, &HAND_PARAMS[i])
    }

    /// HAND_PARAMS[i] differs from the base at the shown decimals
    pub fn is_changed(&self, i: usize) -> bool {
        let p = &HAND_PARAMS[i];
        self.base_value(i)
            .is_none_or(|b| hand::shown(b, p.decimals) != hand::shown(self.values[i], p.decimals))
    }

    /// the base's value of `key` as the advanced list shows it
    pub fn base_text_of(&self, key: &str) -> String {
        self.base_profile
            .params
            .get(key)
            .map(|p| hand::format_values(&p.value))
            .unwrap_or_default()
    }

    /// the advanced list's text for `key`: as typed, else the base's
    pub fn advanced_text(&self, key: &str) -> String {
        self.advanced
            .get(key)
            .cloned()
            .unwrap_or_else(|| self.base_text_of(key))
    }

    /// the advanced list's text for `key` changed; text equal to the base's
    /// is no change
    pub fn set_advanced(&mut self, key: &str, text: String) {
        if text.trim() == self.base_text_of(key) {
            self.advanced.remove(key);
        } else {
            self.advanced.insert(key.to_string(), text);
        }
    }

    /// sets a value by hand id (screen units) or by profile key (profile
    /// units, list items split by ',' ' ' or '+'), for the hooks
    pub fn set(&mut self, id_or_key: &str, text: &str) -> Result<(), String> {
        if let Some(i) = HAND_PARAMS.iter().position(|p| p.id == id_or_key) {
            let x: f64 = text
                .trim()
                .parse()
                .map_err(|_| format!("{id_or_key}: {text:?} is not a number"))?;
            self.values[i] = x;
            return Ok(());
        }
        if !self.base_profile.params.contains_key(id_or_key) {
            return Err(format!("{id_or_key}: no such value"));
        }
        let text = text.replace('+', ", ");
        hand::parse_values(&text).map_err(|e| format!("{id_or_key}: {e}"))?;
        self.set_advanced(id_or_key, text);
        Ok(())
    }

    /// advanced keys whose text doesn't read as numbers, with the reason
    pub fn advanced_errors(&self) -> Vec<(String, String)> {
        self.advanced
            .iter()
            .filter_map(|(k, t)| hand::parse_values(t).err().map(|e| (k.clone(), e)))
            .collect()
    }

    /// how many values differ from the base
    pub fn changed_count(&self) -> usize {
        (0..HAND_PARAMS.len())
            .filter(|&i| self.is_changed(i))
            .count()
            + self.advanced.len()
    }

    /// every changed value as (key, profile values). a key set both in the
    /// measured list and in the advanced list is an error, as is advanced
    /// text that isn't numbers
    pub fn edits(&self) -> Result<Vec<(String, Vec<f64>)>, String> {
        let shown: Vec<(&str, f64)> = HAND_PARAMS
            .iter()
            .enumerate()
            .filter(|&(i, _)| self.is_changed(i))
            .map(|(i, p)| (p.id, self.values[i]))
            .collect();
        let mut out = hand::edits(&self.base_profile, &shown)?;
        for (key, text) in &self.advanced {
            let values = hand::parse_values(text).map_err(|e| format!("{key}: {e}"))?;
            if out.iter().any(|(k, _)| k == key) {
                let label = HAND_PARAMS
                    .iter()
                    .find(|p| p.key == key)
                    .map_or("", |p| p.label);
                return Err(format!(
                    "{key} is set both above ({label}) and in the list of other values; keep one"
                ));
            }
            let want = self.base_profile.params[key].value.len();
            if values.len() != want {
                return Err(format!(
                    "{key}: {} number(s) given, it takes {want}",
                    values.len()
                ));
            }
            out.push((key.clone(), values));
        }
        Ok(out)
    }

    /// the profile text the save button writes (`date` is rfc 3339)
    pub fn write(&self, date: &str) -> Result<String, String> {
        super::profiles::file_name_for(&self.name)?;
        let edits = self.edits()?;
        if edits.is_empty() {
            return Err("change at least one value first".into());
        }
        let meta = HandMeta {
            name: self.name.trim().to_string(),
            drone: self.drone.trim().to_string(),
            firmware: self.firmware.trim().to_string(),
            how: self.how.trim().to_string(),
            date: date.to_string(),
            base: self.base_name.clone(),
        };
        write_by_hand(&self.base_text, &edits, &meta)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn form() -> HandForm {
        HandForm::default_profile()
    }

    fn index(id: &str) -> usize {
        HAND_PARAMS.iter().position(|p| p.id == id).unwrap()
    }

    #[test]
    fn a_new_form_shows_the_base_values_and_nothing_changed() {
        let f = form();
        assert_eq!(f.base_name, "cde-default");
        assert_eq!(f.values.len(), HAND_PARAMS.len());
        assert_eq!(f.changed_count(), 0);
        assert!((f.values[index("hover_height")] - 75.0).abs() < 1e-9);
        assert_eq!(
            f.name, "my-drone",
            "the default isn't overwritten by default"
        );
        assert_eq!(f.firmware, "25.2.1");
        assert_eq!(f.edits().unwrap(), vec![]);
        let e = f.write("2026-12-18").unwrap_err();
        assert!(e.contains("change at least one"), "{e}");
    }

    #[test]
    fn measured_and_advanced_values_are_written() {
        let mut f = form();
        f.values[index("hover_height")] = 80.0;
        f.values[index("yaw_rate")] = 175.0;
        f.set_advanced("firmware.brake_decel", "1.4".into());
        assert_eq!(f.changed_count(), 3);
        f.name = "team-drone-b".into();
        f.drone = "team drone B".into();
        f.how = "tape measure".into();
        let text = f.write("2026-12-18T15:00:00-06:00").unwrap();
        let p = Profile::from_toml_str(&text).unwrap();
        assert_eq!(p.firmware.takeoff_height, 0.8);
        assert_eq!(p.firmware.brake_decel, 1.4);
        assert_eq!(p.meta.name, "team-drone-b");
        assert!(
            p.params["firmware.brake_decel"]
                .note
                .contains("tape measure")
        );
        // editing that profile again starts under its own name
        let again = HandForm::new(None, text).unwrap();
        assert_eq!(again.name, "team-drone-b");
        assert_eq!(again.drone, "team drone B");
        assert_eq!(again.changed_count(), 0);
        assert!((again.values[index("hover_height")] - 80.0).abs() < 1e-9);
    }

    #[test]
    fn advanced_text_equal_to_the_base_is_no_change() {
        let mut f = form();
        assert_eq!(f.advanced_text("firmware.speed_levels"), "0.3, 0.7, 1");
        f.set_advanced("firmware.speed_levels", " 0.3, 0.7, 1 ".into());
        assert!(f.advanced.is_empty());
        f.set_advanced("firmware.speed_levels", "0.4, 0.7, 1".into());
        assert_eq!(f.advanced_text("firmware.speed_levels"), "0.4, 0.7, 1");
        f.reset();
        assert!(f.advanced.is_empty());
    }

    #[test]
    fn conflicts_bad_text_and_bad_names_are_refused() {
        let mut f = form();
        f.values[index("speed_level_1")] = 40.0;
        f.set_advanced("firmware.speed_levels", "0.5, 0.7, 1".into());
        let e = f.edits().unwrap_err();
        assert!(e.contains("set both"), "{e}");
        let mut f = form();
        f.set_advanced("firmware.top_speed", "fast".into());
        assert_eq!(f.advanced_errors().len(), 1);
        assert!(f.edits().is_err());
        let mut f = form();
        f.set_advanced("firmware.speed_levels", "0.4, 1".into());
        let e = f.edits().unwrap_err();
        assert!(e.contains("it takes 3"), "{e}");
        let mut f = form();
        f.values[index("hover_height")] = 500.0;
        assert!(f.edits().unwrap_err().contains("Hover height"));
        let mut f = form();
        f.values[index("hover_height")] = 80.0;
        f.name = "My Drone".into();
        assert!(f.write("2026-12-18").unwrap_err().contains("lowercase"));
    }

    #[test]
    fn hooks_set_by_id_or_key() {
        let mut f = form();
        f.set("hover_height", "82").unwrap();
        f.set("firmware.speed_levels", "0.4+0.7+1").unwrap();
        assert_eq!(f.values[index("hover_height")], 82.0);
        assert_eq!(f.advanced["firmware.speed_levels"], "0.4, 0.7, 1");
        assert!(f.set("hover_height", "tall").is_err());
        assert!(f.set("firmware.nope", "1").is_err());
        assert!(f.set("firmware.top_speed", "x").is_err());
    }
}
