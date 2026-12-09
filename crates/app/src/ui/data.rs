//! the ui's data files (assets/ui/*.toml, assets/presets/*.toml): where to
//! find them, and the `{ value, unit, source, note }` shape every value uses,
//! the same one the drone profile uses.

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// sources a data value may cite. there is no "official": anything not
/// published by robolink or measured by the team is "assumed"
pub const SOURCES: [&str; 6] = [
    "published",
    "measured",
    "estimated",
    "assumed",
    "calibrated",
    "user",
];

/// one value in a data file
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Param<T> {
    pub value: T,
    #[serde(default)]
    pub unit: String,
    pub source: String,
    #[serde(default)]
    pub note: String,
}

impl<T> Param<T> {
    pub fn new(value: T, unit: &str, source: &str, note: &str) -> Param<T> {
        Param {
            value,
            unit: unit.into(),
            source: source.into(),
            note: note.into(),
        }
    }

    /// the source is a known one, and assumed values say why
    pub fn check(&self, what: &str, unit: &str) -> Result<(), String> {
        if !SOURCES.contains(&self.source.as_str()) {
            return Err(format!(
                "{what}: source {:?} is not one of {}",
                self.source,
                SOURCES.join(", ")
            ));
        }
        if self.source == "assumed" && self.note.trim().is_empty() {
            return Err(format!("{what}: assumed values need a note"));
        }
        if self.unit != unit {
            return Err(format!("{what}: unit {:?}, expected {unit:?}", self.unit));
        }
        Ok(())
    }
}

/// the repo's (or install's) assets folder. CODRONE_SIM_ASSETS wins, then an
/// `assets` folder next to the executable or in one of its parents (covers
/// target/debug inside the repo), then the working directory, then the
/// source tree this was built from
pub fn assets_dir() -> Option<PathBuf> {
    if let Some(dir) = std::env::var_os("CODRONE_SIM_ASSETS") {
        return Some(PathBuf::from(dir));
    }
    let mut starts: Vec<PathBuf> = Vec::new();
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        starts.push(dir.to_path_buf());
    }
    if let Ok(cwd) = std::env::current_dir() {
        starts.push(cwd);
    }
    for start in starts {
        if let Some(found) = start
            .ancestors()
            .map(|d| d.join("assets"))
            .find(|d| d.join("ui").is_dir() || d.join("presets").is_dir())
        {
            return Some(found);
        }
    }
    let built = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
    built.is_dir().then_some(built)
}

/// read assets/<rel>, falling back to the copy compiled into the binary so
/// a missing assets folder never breaks the app. returns the text and where
/// it came from
pub fn read_asset(rel: &str, bundled: &'static str) -> (String, String) {
    if let Some(dir) = assets_dir() {
        let path = dir.join(rel);
        if let Ok(text) = std::fs::read_to_string(&path) {
            return (text, path.display().to_string());
        }
    }
    (bundled.to_string(), format!("{rel} (bundled copy)"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn param_checks_source_unit_and_note() {
        let ok = Param::new(1.0, "m", "assumed", "because");
        assert!(ok.check("x", "m").is_ok());
        assert!(ok.check("x", "kPa").unwrap_err().contains("unit"));
        let official = Param::new(1.0, "m", "official", "");
        assert!(official.check("x", "m").unwrap_err().contains("source"));
        let bare = Param::new(1.0, "m", "assumed", " ");
        assert!(bare.check("x", "m").unwrap_err().contains("note"));
    }

    #[test]
    fn the_source_tree_has_an_assets_folder() {
        let dir = assets_dir().expect("assets folder");
        assert!(dir.join("presets").is_dir(), "{}", dir.display());
    }
}
