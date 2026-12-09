//! user settings, one toml file in the user data folder
//! (`~/.local/share/codrone-sim/settings.toml`, `%APPDATA%\CoDroneSim\settings.toml`).
//! each section's type lives in the module that owns it; every field has a
//! serde default so files from older builds still load. owner: core (B1)

use bevy::prelude::*;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Resource, Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Settings {
    pub camera: crate::camera::CameraSettings,
    pub audio: crate::sound::AudioSettings,
    pub ui: crate::ui::UiSettings,
}

pub fn data_dir() -> Option<PathBuf> {
    if cfg!(windows) {
        std::env::var_os("APPDATA").map(|d| PathBuf::from(d).join("CoDroneSim"))
    } else {
        std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share/codrone-sim"))
    }
}

impl Settings {
    pub fn path() -> Option<PathBuf> {
        data_dir().map(|d| d.join("settings.toml"))
    }

    /// a broken file is reported and ignored, never fatal
    pub fn load_or_default() -> Settings {
        let Some(path) = Settings::path() else {
            return Settings::default();
        };
        match std::fs::read_to_string(&path) {
            Ok(text) => toml::from_str(&text).unwrap_or_else(|e| {
                eprintln!("[app] ignoring {}: {e}", path.display());
                Settings::default()
            }),
            Err(_) => Settings::default(),
        }
    }

    pub fn save(&self) -> std::io::Result<()> {
        let Some(path) = Settings::path() else {
            return Ok(());
        };
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let text = toml::to_string_pretty(self).map_err(std::io::Error::other)?;
        std::fs::write(path, text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_survive_a_toml_round_trip_and_empty_files_load() {
        let s = Settings::default();
        let text = toml::to_string_pretty(&s).unwrap();
        assert_eq!(toml::from_str::<Settings>(&text).unwrap(), s);
        assert_eq!(toml::from_str::<Settings>("").unwrap(), s);
    }
}
