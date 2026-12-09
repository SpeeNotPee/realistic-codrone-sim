//! the main menu (AppState::Menu). Esc from flight comes back here (key
//! handling is B1's); this only reacts to the state.

use super::{MenuState, palette_of};
use crate::settings::Settings;
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

/// (label, milestone it arrives in). the spec's menu order
const LATER: [(&str, &str); 4] = [
    ("Practice", "M5"),
    ("Competition", "M5"),
    ("Calibration", "M6"),
    ("Course editor", "M5"),
];

const BUTTON_WIDTH: f32 = 300.0;
const BUTTON_HEIGHT: f32 = 36.0;
const TITLE_SIZE: f32 = 30.0;
const BUTTON_TEXT: f32 = 18.0;

#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut next: ResMut<NextState<AppState>>,
    mut menu: ResMut<MenuState>,
    mut panels: ResMut<OpenPanels>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    mut exit: MessageWriter<AppExit>,
) -> Result {
    if *state.get() != AppState::Menu || menu.settings_open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    let big = |text: &str| egui::RichText::new(text).size(BUTTON_TEXT);
    let size = egui::vec2(BUTTON_WIDTH, BUTTON_HEIGHT);
    egui::Window::new("main menu")
        .title_bar(false)
        .resizable(false)
        .collapsible(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(8.0);
                ui.label(
                    egui::RichText::new("Realistic CoDrone Sim")
                        .size(TITLE_SIZE)
                        .strong(),
                );
                ui.label("CoDrone EDU flight simulator");
                ui.add_space(12.0);
                if ui
                    .add_sized(size, egui::Button::new(big("Free flight")))
                    .clicked()
                {
                    next.set(AppState::Flying);
                }
                for (label, milestone) in LATER.iter().take(2) {
                    later_button(ui, size, label, milestone);
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Scripts")))
                    .on_hover_text("free flight with the Scripts panel open")
                    .clicked()
                {
                    panels.scripts = true;
                    next.set(AppState::Flying);
                }
                for (label, milestone) in LATER.iter().skip(2) {
                    later_button(ui, size, label, milestone);
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Settings")))
                    .clicked()
                {
                    menu.settings_open = true;
                }
                if ui.add_sized(size, egui::Button::new(big("Quit"))).clicked() {
                    exit.write(AppExit::Success);
                }
                ui.add_space(10.0);
                match &link.start_error {
                    Some(e) => {
                        ui.colored_label(pal.bad, format!("Simulator not running: {e}"));
                    }
                    None => {
                        let script = if link.script_connected() {
                            "a script is connected"
                        } else {
                            "no script connected"
                        };
                        ui.colored_label(pal.good, format!("Simulator running, {script}"));
                    }
                }
                ui.label(
                    egui::RichText::new(
                        "In flight: Esc menu, R reset, Space pause, C camera, F1-F3 panels",
                    )
                    .small(),
                );
                ui.add_space(4.0);
            });
        });
    Ok(())
}

fn later_button(ui: &mut egui::Ui, size: egui::Vec2, label: &str, milestone: &str) {
    let text = egui::RichText::new(format!("{label}   (coming in {milestone})")).size(BUTTON_TEXT);
    ui.add_enabled_ui(false, |ui| ui.add_sized(size, egui::Button::new(text)))
        .inner
        .on_disabled_hover_text(format!("{label} arrives in milestone {milestone}"));
}
