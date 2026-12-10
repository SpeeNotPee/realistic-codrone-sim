//! the settings page: video, audio, interface, controls, input. edits apply
//! live (each owner's plugin reacts to its section); Save writes the file.

use super::{MenuState, SettingsTab, UiData, palette_of};
use crate::perf::{Quality, VideoSettings};
use crate::pilot_input::PilotDevicePref;
use crate::settings::Settings;
use crate::sound::AudioSettings;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

const TABS: [(SettingsTab, &str); 5] = [
    (SettingsTab::Video, "Video"),
    (SettingsTab::Audio, "Audio"),
    (SettingsTab::Interface, "Interface"),
    (SettingsTab::Controls, "Controls"),
    (SettingsTab::Input, "Input"),
];

const WIDTH: f32 = 560.0;
const FPS_CAP_RANGE: std::ops::RangeInclusive<u32> = 30..=360;
const DEFAULT_FPS_CAP: u32 = 144;

pub fn draw(
    mut contexts: EguiContexts,
    mut menu: ResMut<MenuState>,
    mut settings: ResMut<Settings>,
    data: Res<UiData>,
) -> Result {
    if !menu.settings_open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    let mut open = true;
    egui::Window::new("Settings")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(WIDTH)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.set_min_width(WIDTH);
            ui.horizontal(|ui| {
                for (tab, name) in TABS {
                    ui.selectable_value(&mut menu.tab, tab, egui::RichText::new(name).size(16.0));
                }
            });
            ui.separator();
            match menu.tab {
                SettingsTab::Video => {
                    let mut v = settings.video.clone();
                    video(ui, &mut v);
                    if v != settings.video {
                        settings.video = v;
                    }
                }
                SettingsTab::Audio => {
                    let mut a = settings.audio.clone();
                    audio(ui, &mut a);
                    if a != settings.audio {
                        settings.audio = a;
                    }
                }
                SettingsTab::Interface => {
                    let mut u = settings.ui.clone();
                    interface(ui, &mut u, &data);
                    if u != settings.ui {
                        settings.ui = u;
                    }
                }
                SettingsTab::Controls => controls(ui, &settings),
                SettingsTab::Input => {
                    let mut pref = settings.input.pilot_device;
                    input(ui, &mut pref);
                    if pref != settings.input.pilot_device {
                        settings.input.pilot_device = pref;
                    }
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button(egui::RichText::new("Save").size(16.0)).clicked() {
                    menu.message = Some(match settings.save() {
                        Ok(()) => (
                            false,
                            match Settings::path() {
                                Some(p) => format!("saved to {}", p.display()),
                                None => "nowhere to save (no home folder)".into(),
                            },
                        ),
                        Err(e) => (true, format!("couldn't save: {e}")),
                    });
                }
                if ui.button(egui::RichText::new("Close").size(16.0)).clicked() {
                    menu.settings_open = false;
                }
                ui.label("changes apply at once; Save keeps them");
            });
            if let Some((error, text)) = &menu.message {
                ui.colored_label(if *error { pal.bad } else { pal.good }, text);
            }
        });
    if !open {
        menu.settings_open = false;
    }
    Ok(())
}

fn video(ui: &mut egui::Ui, v: &mut VideoSettings) {
    egui::Grid::new("video")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            ui.label("Quality preset");
            ui.horizontal(|ui| {
                ui.radio_value(&mut v.quality, Quality::Low, "Low");
                ui.radio_value(&mut v.quality, Quality::Medium, "Medium");
                ui.radio_value(&mut v.quality, Quality::High, "High");
            });
            ui.end_row();
            ui.label("Resolution scale");
            ui.add(egui::Slider::new(&mut v.resolution_scale, 0.5..=1.0).step_by(0.05));
            ui.end_row();
            ui.label("VSync");
            ui.checkbox(&mut v.vsync, "on (off is the lowest latency)");
            ui.end_row();
            ui.label("Frame rate cap");
            ui.horizontal(|ui| {
                let mut capped = v.fps_cap.is_some();
                ui.checkbox(&mut capped, "cap at");
                let mut fps = v.fps_cap.unwrap_or(DEFAULT_FPS_CAP);
                ui.add_enabled(
                    capped,
                    egui::DragValue::new(&mut fps)
                        .range(FPS_CAP_RANGE)
                        .suffix(" fps"),
                );
                v.fps_cap = capped.then_some(fps);
                if !capped {
                    ui.label("uncapped");
                }
            });
            ui.end_row();
        });
}

fn audio(ui: &mut egui::Ui, a: &mut AudioSettings) {
    egui::Grid::new("audio")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            ui.label("Master volume");
            ui.add(
                egui::Slider::new(&mut a.volume, 0.0..=1.0)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            );
            ui.end_row();
            ui.label("Mute");
            ui.checkbox(&mut a.muted, "all sound off");
            ui.end_row();
            ui.label("Propellers");
            ui.add(
                egui::Slider::new(&mut a.propellers, 0.0..=1.0)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            );
            ui.end_row();
            ui.label("Buzzers, beeps, impacts");
            ui.add(
                egui::Slider::new(&mut a.effects, 0.0..=1.0)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            );
            ui.end_row();
            ui.label("Low battery beeps");
            ui.checkbox(
                &mut a.low_battery_beep,
                "on (assumed behaviour, hardware check 10)",
            );
            ui.end_row();
        });
}

fn interface(ui: &mut egui::Ui, u: &mut super::UiSettings, data: &UiData) {
    egui::Grid::new("interface")
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            ui.label("UI scale");
            ui.add(
                egui::Slider::new(&mut u.scale, data.ui_scale_min..=data.ui_scale_max)
                    .step_by(0.05),
            );
            ui.end_row();
            ui.label("Colours");
            ui.checkbox(
                &mut u.colorblind_safe,
                "colourblind-safe palette (Okabe-Ito)",
            );
            ui.end_row();
            ui.label("Controller screen");
            ui.checkbox(
                &mut u.show_controller_screen,
                "show a copy when a script draws on it",
            );
            ui.end_row();
            ui.label("Range cone");
            ui.checkbox(
                &mut u.show_range_cone,
                "show the front range sensor's cone in the training view",
            );
            ui.end_row();
        });
    ui.label(
        egui::RichText::new(
            "Field elements always keep their real colours; this only changes the panels.",
        )
        .small(),
    );
}

fn controls(ui: &mut egui::Ui, settings: &Settings) {
    ui.label("Keyboard bindings. Editing them in the app comes later; the settings file can change them.");
    egui::ScrollArea::vertical()
        .max_height(360.0)
        .show(ui, |ui| {
            egui::Grid::new("keys")
                .num_columns(2)
                .striped(true)
                .spacing([24.0, 4.0])
                .show(ui, |ui| {
                    for (_, label, key) in settings.keys.list() {
                        ui.label(label);
                        ui.monospace(crate::pilot_input::key_label(&key));
                        ui.end_row();
                    }
                });
        });
}

fn input(ui: &mut egui::Ui, pref: &mut PilotDevicePref) {
    ui.label("Which device flies the drone:");
    ui.radio_value(
        pref,
        PilotDevicePref::Auto,
        "Automatic: the controller, else a gamepad, else the keyboard",
    );
    ui.radio_value(
        pref,
        PilotDevicePref::Controller,
        "CoDrone EDU controller (USB)",
    );
    ui.radio_value(pref, PilotDevicePref::Gamepad, "Gamepad");
    ui.radio_value(pref, PilotDevicePref::Keyboard, "Keyboard (last resort)");
    ui.label(
        egui::RichText::new("While the drone flies the device doesn't switch by itself; an unplug is a lost signal.")
            .small(),
    );
}
