//! assets/ui/ui.toml: data for the panels.

use super::data::{Param, read_asset};
use super::extent::Expectation;
use serde::Deserialize;

pub const BUNDLED: &str = include_str!("../../../../assets/ui/ui.toml");

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    stick_check: StickCheck,
    stick_plot: StickPlot,
    console: Console,
    screen: Screen,
    ui_scale: UiScale,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct StickCheck {
    centre: Param<i8>,
    centre_tolerance: Param<i8>,
    min: Param<i8>,
    max: Param<i8>,
    centre_samples: Param<u32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct StickPlot {
    window: Param<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Console {
    max_lines: Param<usize>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Screen {
    dark: Param<[u8; 3]>,
    light: Param<[u8; 3]>,
    scale: Param<u32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct UiScale {
    min: Param<f32>,
    max: Param<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq, bevy::prelude::Resource)]
pub struct UiData {
    pub stick_check: Expectation,
    /// s
    pub plot_window: f64,
    pub console_lines: usize,
    pub screen_dark: [u8; 3],
    pub screen_light: [u8; 3],
    pub screen_scale: u32,
    pub ui_scale_min: f32,
    pub ui_scale_max: f32,
}

impl UiData {
    pub fn parse(text: &str) -> Result<UiData, String> {
        let f: File = toml::from_str(text).map_err(|e| e.to_string())?;
        let s = &f.stick_check;
        s.centre.check("stick_check.centre", "1")?;
        s.centre_tolerance
            .check("stick_check.centre_tolerance", "1")?;
        s.min.check("stick_check.min", "1")?;
        s.max.check("stick_check.max", "1")?;
        s.centre_samples.check("stick_check.centre_samples", "1")?;
        f.stick_plot.window.check("stick_plot.window", "s")?;
        f.console.max_lines.check("console.max_lines", "1")?;
        f.screen.dark.check("screen.dark", "rgb")?;
        f.screen.light.check("screen.light", "rgb")?;
        f.screen.scale.check("screen.scale", "1")?;
        f.ui_scale.min.check("ui_scale.min", "1")?;
        f.ui_scale.max.check("ui_scale.max", "1")?;
        if s.min.value >= s.centre.value || s.max.value <= s.centre.value {
            return Err("stick_check: min < centre < max".into());
        }
        let window = f.stick_plot.window.value;
        if window.is_nan() || window <= 0.0 {
            return Err("stick_plot.window must be > 0".into());
        }
        let (lo, hi) = (f.ui_scale.min.value, f.ui_scale.max.value);
        if !(lo > 0.0 && hi > lo) {
            return Err("ui_scale: 0 < min < max".into());
        }
        Ok(UiData {
            stick_check: Expectation {
                centre: s.centre.value,
                centre_tolerance: s.centre_tolerance.value,
                min: s.min.value,
                max: s.max.value,
                centre_samples: s.centre_samples.value.max(1),
            },
            plot_window: f.stick_plot.window.value,
            console_lines: f.console.max_lines.value.max(1),
            screen_dark: f.screen.dark.value,
            screen_light: f.screen.light.value,
            screen_scale: f.screen.scale.value.max(1),
            ui_scale_min: lo,
            ui_scale_max: hi,
        })
    }

    pub fn load() -> (UiData, Option<String>) {
        let (text, origin) = read_asset("ui/ui.toml", BUNDLED);
        match UiData::parse(&text) {
            Ok(d) => (d, None),
            Err(e) => (
                UiData::parse(BUNDLED).expect("bundled ui.toml is valid"),
                Some(format!("{origin}: {e}")),
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_file_parses_and_matches_the_one_on_disk() {
        let d = UiData::parse(BUNDLED).unwrap();
        assert_eq!((d.stick_check.min, d.stick_check.max), (-100, 100));
        assert_eq!(d.stick_check.centre, 0);
        let dir = super::super::data::assets_dir().unwrap();
        assert_eq!(
            std::fs::read_to_string(dir.join("ui/ui.toml")).unwrap(),
            BUNDLED
        );
    }

    #[test]
    fn the_stick_expectations_are_the_measured_ones() {
        let v: toml::Table = toml::from_str(BUNDLED).unwrap();
        let sc = v["stick_check"].as_table().unwrap();
        for k in ["centre", "centre_tolerance", "min", "max"] {
            let t = sc[k].as_table().unwrap();
            assert_eq!(t["source"].as_str(), Some("measured"), "{k}");
            assert!(
                t["note"].as_str().unwrap().contains("hardware-notes"),
                "{k}"
            );
        }
    }
}
