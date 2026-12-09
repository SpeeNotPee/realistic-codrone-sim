//! main menu, side panels (physics, controller, scripts), the settings page
//! and the copy of the controller screen. owner: ui + audio (B2)
//!
//! - `menu`, `settings_page`, `physics`, `controller`, `scripts`: the egui
//!   windows, drawn in bevy_egui's EguiPrimaryContextPass
//! - `presets`, `effects`, `extent`, `history`, `runner`, `screen`: the logic
//!   behind them, pure where possible and unit tested
//! - `bridge`: everything taken from SimLink / the emulator
//! - `data`, `config`: the data files under assets/ui and assets/presets
//!
//! panels are opened with F1..F3 in flight (B1's keys) or, for screenshots
//! and tests, with CODRONE_SIM_OPEN_PANELS (see docs/app-ui.md).

#![warn(dead_code)]

pub mod bridge;
mod config;
mod controller;
pub mod data;
mod effects;
mod extent;
mod history;
mod menu;
mod palette;
mod physics;
mod presets;
mod runner;
mod screen;
mod scripts;
mod settings_page;

use crate::settings::Settings;
use crate::shared::{AppState, OpenPanels};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, EguiPrimaryContextPass, egui};
pub use config::UiData;
pub use palette::Palette;

pub struct UiPlugin;

impl Plugin for UiPlugin {
    fn build(&self, app: &mut App) {
        let (data, error) = UiData::load();
        if let Some(e) = error {
            warn!("[ui] {e}; using the bundled ui.toml");
        }
        let last_script = app
            .world()
            .get_resource::<Settings>()
            .map(|s| s.ui.last_script.clone())
            .unwrap_or_default();
        app.init_resource::<MenuState>()
            .init_resource::<screen::ScreenUi>()
            .insert_resource(physics::PhysicsUi::load())
            .insert_resource(controller::ControllerUi::new(&data))
            .insert_resource(scripts::ScriptsUi::new(&data, &last_script))
            .insert_resource(data)
            .add_systems(Startup, open_from_env)
            .add_systems(Update, (controller::sample, scripts::poll))
            .add_systems(Last, scripts::stop_on_exit)
            .add_systems(
                EguiPrimaryContextPass,
                (
                    apply_style,
                    menu::draw,
                    settings_page::draw,
                    physics::draw,
                    controller::draw,
                    scripts::draw,
                    screen::draw_copy,
                )
                    .chain(),
            );
    }
}

/// ui section of the settings file
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct UiSettings {
    /// text and widget scale (Settings > Interface)
    pub scale: f32,
    /// okabe-ito interface colours (default) instead of traffic lights
    pub colorblind_safe: bool,
    /// show the copy of the controller screen when a script draws on it
    pub show_controller_screen: bool,
    /// the scripts panel's last script
    pub last_script: String,
}

impl Default for UiSettings {
    fn default() -> UiSettings {
        UiSettings {
            scale: 1.0,
            colorblind_safe: true,
            show_controller_screen: true,
            last_script: String::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SettingsTab {
    #[default]
    Video,
    Audio,
    Interface,
    Controls,
    Input,
}

/// the menu and settings page
#[derive(Resource, Debug, Default)]
pub struct MenuState {
    pub settings_open: bool,
    pub tab: SettingsTab,
    /// (is an error, text) after Save
    pub message: Option<(bool, String)>,
}

pub fn palette_of(settings: &Settings) -> Palette {
    Palette::for_settings(settings.ui.colorblind_safe)
}

/// ui scale (egui's zoom factor) and a lighter window shadow, set when they
/// change
fn apply_style(
    mut contexts: EguiContexts,
    settings: Res<Settings>,
    data: Res<UiData>,
    mut applied: Local<Option<f32>>,
) -> Result {
    let scale = settings
        .ui
        .scale
        .clamp(data.ui_scale_min, data.ui_scale_max);
    if *applied != Some(scale) {
        let ctx = contexts.ctx_mut()?;
        ctx.set_zoom_factor(scale);
        ctx.all_styles_mut(|s| {
            s.visuals.window_shadow = egui::Shadow {
                offset: [0, 4],
                blur: 12,
                spread: 0,
                color: egui::Color32::from_black_alpha(90),
            };
        });
        *applied = Some(scale);
    }
    Ok(())
}

/// what CODRONE_SIM_OPEN_PANELS asks for: panel names switch to flight with
/// those panels open, "settings" opens the settings page (optionally
/// "settings:audio" etc. for a tab), "preset:<file name>" fills the physics
/// form from that preset (not applied)
#[derive(Debug, Default, PartialEq)]
pub struct OpenRequest {
    pub panels: OpenPanels,
    pub flying: bool,
    pub settings: Option<SettingsTab>,
    pub preset: Option<String>,
    pub unknown: Vec<String>,
}

pub fn parse_open_request(text: &str) -> OpenRequest {
    let mut r = OpenRequest::default();
    for word in text.split(',').map(str::trim).filter(|w| !w.is_empty()) {
        let lower = word.to_ascii_lowercase();
        let (name, arg) = lower.split_once(':').unwrap_or((lower.as_str(), ""));
        match name {
            "physics" => r.panels.physics = true,
            "controller" => r.panels.controller = true,
            "scripts" => r.panels.scripts = true,
            "perf" => r.panels.perf = true,
            "flying" => {}
            "preset" => {
                r.preset = Some(arg.to_string());
                continue;
            }
            "settings" => {
                r.settings = Some(match arg {
                    "audio" => SettingsTab::Audio,
                    "interface" => SettingsTab::Interface,
                    "controls" => SettingsTab::Controls,
                    "input" => SettingsTab::Input,
                    _ => SettingsTab::Video,
                });
                continue;
            }
            _ => {
                r.unknown.push(word.to_string());
                continue;
            }
        }
        r.flying = true;
    }
    r
}

fn open_from_env(
    mut panels: ResMut<OpenPanels>,
    mut menu: ResMut<MenuState>,
    mut next: ResMut<NextState<AppState>>,
    mut physics: ResMut<physics::PhysicsUi>,
) {
    let Ok(text) = std::env::var("CODRONE_SIM_OPEN_PANELS") else {
        return;
    };
    let r = parse_open_request(&text);
    for w in &r.unknown {
        warn!("[ui] CODRONE_SIM_OPEN_PANELS: unknown entry {w:?}");
    }
    panels.physics |= r.panels.physics;
    panels.controller |= r.panels.controller;
    panels.scripts |= r.panels.scripts;
    panels.perf |= r.panels.perf;
    if r.flying {
        next.set(AppState::Flying);
    }
    if let Some(tab) = r.settings {
        menu.settings_open = true;
        menu.tab = tab;
    }
    if let Some(name) = r.preset
        && !physics.select_by_file(&name)
    {
        warn!("[ui] CODRONE_SIM_OPEN_PANELS: no preset file {name:?}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn open_requests_parse() {
        let r = parse_open_request("physics, Controller,scripts");
        assert!(r.flying && r.panels.physics && r.panels.controller && r.panels.scripts);
        assert!(!r.panels.perf && r.settings.is_none());
        let s = parse_open_request("settings:audio");
        assert!(!s.flying);
        assert_eq!(s.settings, Some(SettingsTab::Audio));
        assert!(parse_open_request("flying").flying);
        assert_eq!(parse_open_request("nope").unknown, ["nope"]);
        assert_eq!(
            parse_open_request("preset:worst-case-venue")
                .preset
                .as_deref(),
            Some("worst-case-venue")
        );
    }

    #[test]
    fn ui_settings_default_to_the_safe_palette_and_round_trip() {
        let s = UiSettings::default();
        assert!(s.colorblind_safe && s.scale == 1.0);
        let text = toml::to_string(&s).unwrap();
        assert_eq!(toml::from_str::<UiSettings>(&text).unwrap(), s);
        assert_eq!(toml::from_str::<UiSettings>("").unwrap(), s);
    }
}
