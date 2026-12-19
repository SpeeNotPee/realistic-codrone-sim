//! the main menu (AppState::Menu). Esc from flight comes back here (key
//! handling is B1's); this only reacts to the state. the game modes (M5):
//! free flight loads assets/courses/free-flight.json, Practice and
//! Competition open the course module's lists and match setup
//! (course::ui), Course editor enters AppState::Editor, Calibration opens
//! the calibration screen (calib, M6), Python setup the setup wizard
//! (setup, M8)

use super::{MenuState, palette_of};
use crate::calib::Calib;
use crate::course::{ActiveCourse, Catalog, Mode, Page, PlayMenu, Session, load_course};
use crate::settings::Settings;
use crate::setup::SetupWizard;
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

const BUTTON_WIDTH: f32 = 300.0;
const BUTTON_HEIGHT: f32 = 36.0;
const TITLE_SIZE: f32 = 30.0;
const BUTTON_TEXT: f32 = 18.0;

/// free flight: the free flight course (the scene file's field without it)
fn free_flight(catalog: &Catalog, active: &mut ActiveCourse, session: &mut Session) {
    session.mode = Mode::Free;
    let Some(entry) = &catalog.free_flight else {
        if active.course.is_some() {
            active.set(None, String::new());
        }
        return;
    };
    if active.key == entry.key && active.course.is_some() {
        return;
    }
    match load_course(&entry.path, &catalog.library) {
        Ok(c) => active.set(Some(c), entry.key.clone()),
        Err(e) => {
            warn!(
                "[menu] {}: {e}; free flight on the scene file's field",
                entry.key
            );
            active.set(None, String::new());
        }
    }
}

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
    mut play: ResMut<PlayMenu>,
    mut catalog: ResMut<Catalog>,
    mut active: ResMut<ActiveCourse>,
    mut session: ResMut<Session>,
    mut calib: ResMut<Calib>,
    mut wizard: ResMut<SetupWizard>,
) -> Result {
    if *state.get() != AppState::Menu
        || menu.settings_open
        || play.page != Page::Main
        || calib.open
        || wizard.open
    {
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
                    .on_hover_text("the competition field enclosure and pilot station in a gym")
                    .clicked()
                {
                    free_flight(&catalog, &mut active, &mut session);
                    next.set(AppState::Flying);
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Practice drills")))
                    .on_hover_text("drills with a timer, a score and personal bests")
                    .clicked()
                {
                    *catalog = Catalog::scan();
                    play.page = Page::Drills;
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Competition")))
                    .on_hover_text("Mission 2027 Fast Track: solo piloting, solo autonomous, alliance")
                    .clicked()
                {
                    *catalog = Catalog::scan();
                    play.page = Page::Competition;
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Scripts")))
                    .on_hover_text("free flight with the Scripts panel open")
                    .clicked()
                {
                    if active.course.is_none() {
                        free_flight(&catalog, &mut active, &mut session);
                    }
                    panels.scripts = true;
                    next.set(AppState::Flying);
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Calibration")))
                    .on_hover_text(
                        "fit a drone profile to recorded flights, and pick the profile the sim flies",
                    )
                    .clicked()
                {
                    calib.open_screen(&settings, &link);
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Course editor")))
                    .clicked()
                {
                    next.set(AppState::Editor);
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Settings")))
                    .clicked()
                {
                    menu.settings_open = true;
                }
                if ui
                    .add_sized(size, egui::Button::new(big("Python setup")))
                    .on_hover_text(
                        "install codrone-sim into a Python, so codrone_edu scripts fly the simulator",
                    )
                    .clicked()
                {
                    wizard.open_wizard();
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
                // the banner has the whole warning; this stays one short line
                match &link.profile_warning {
                    None => ui.label(format!("Drone profile: {}", link.profile.meta.name)),
                    Some(_) => ui.colored_label(
                        pal.warn,
                        format!(
                            "Drone profile: {} (the chosen one didn't load)",
                            link.profile.meta.name
                        ),
                    ),
                };
                if let Some(e) = &catalog.library_error {
                    ui.colored_label(pal.warn, format!("Element library: {e}"));
                }
                ui.label(
                    egui::RichText::new(
                        "In flight: Esc menu, R reset, Space pause, C camera, F1-F3 panels, Enter start a match",
                    )
                    .small(),
                );
                ui.add_space(4.0);
            });
        });
    Ok(())
}
