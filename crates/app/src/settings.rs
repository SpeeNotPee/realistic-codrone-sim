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
    /// quality preset, resolution scale, vsync, frame cap
    pub video: crate::perf::VideoSettings,
    /// remappable keyboard bindings (sim actions and keyboard flight)
    pub keys: crate::pilot_input::KeyBindings,
    /// which device flies the drone
    pub input: crate::pilot_input::InputSettings,
    /// realism and seed of the emulator the app starts
    pub sim: crate::sim_link::SimSettings,
    /// course editor: grid, snapping, view, last file, sandbox key (owner U2)
    pub editor: crate::editor::EditorSettings,
    /// calibration screen: added session folders, base profile, groups, seed
    pub calibration: crate::calib::CalibrationSettings,
    /// python setup: the first-run wizard ran (or was skipped), the python
    /// codrone-sim went into (owner W, M8)
    pub setup: crate::setup::SetupSettings,
}

/// the same folder the emulator writes its discovery file to
pub fn data_dir() -> Option<PathBuf> {
    device_emulator::args::data_dir()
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
            Ok(text) => Settings::from_toml(&text).unwrap_or_else(|e| {
                eprintln!("[app] ignoring {}: {e}", path.display());
                Settings::default()
            }),
            Err(_) => Settings::default(),
        }
    }

    /// parse a settings file. key bindings that collide or don't parse fall
    /// back to the defaults (reported), so a bad edit can't lock anyone out
    pub fn from_toml(text: &str) -> Result<Settings, toml::de::Error> {
        let mut s: Settings = toml::from_str(text)?;
        if let Err(e) = s.keys.validate() {
            eprintln!("[app] key bindings: {e}; using the defaults");
            s.keys = crate::pilot_input::KeyBindings::default();
        }
        Ok(s)
    }

    pub fn to_toml(&self) -> Result<String, toml::ser::Error> {
        toml::to_string_pretty(self)
    }

    pub fn save(&self) -> std::io::Result<()> {
        let Some(path) = Settings::path() else {
            return Ok(());
        };
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let text = self.to_toml().map_err(std::io::Error::other)?;
        std::fs::write(path, text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::perf::Quality;
    use crate::pilot_input::{Action, KeyBindings, PilotDevicePref};

    #[test]
    fn settings_survive_a_toml_round_trip_and_empty_files_load() {
        let s = Settings::default();
        let text = s.to_toml().unwrap();
        assert_eq!(Settings::from_toml(&text).unwrap(), s);
        assert_eq!(Settings::from_toml("").unwrap(), s);
    }

    #[test]
    fn changed_sections_round_trip() {
        let mut s = Settings::default();
        s.video.quality = Quality::High;
        s.video.fps_cap = Some(144);
        s.video.resolution_scale = 0.75;
        s.input.pilot_device = PilotDevicePref::Keyboard;
        s.keys.set(Action::Reset, "KeyN");
        s.camera.fov_deg = 72.0;
        s.sim.seed = 9;
        s.setup.done = true;
        s.setup.python =
            "C:\\Users\\ann\\AppData\\Local\\Programs\\Python\\Python312\\python.exe".into();
        let text = s.to_toml().unwrap();
        let back = Settings::from_toml(&text).unwrap();
        assert_eq!(back, s);
        assert_eq!(back.keys.key_name(Action::Reset), Some("KeyN"));
    }

    #[test]
    fn a_partial_file_keeps_the_other_defaults() {
        let s = Settings::from_toml("[video]\nquality = \"low\"\n").unwrap();
        assert_eq!(s.video.quality, Quality::Low);
        assert_eq!(s.keys, KeyBindings::default());
        assert_eq!(s.camera, crate::camera::CameraSettings::default());
    }

    #[test]
    fn colliding_bindings_fall_back_to_the_defaults() {
        let mut keys = KeyBindings::default();
        keys.set(Action::Reset, "Space");
        let mut s = Settings {
            keys,
            ..Settings::default()
        };
        let text = s.to_toml().unwrap();
        s.keys = KeyBindings::default();
        assert_eq!(Settings::from_toml(&text).unwrap(), s);
    }
}
