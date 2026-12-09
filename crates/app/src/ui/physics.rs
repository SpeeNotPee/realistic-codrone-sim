//! the physics panel: realism toggle, presets, the environment factors with
//! their live effect sizes, and the time scale.

use super::bridge;
use super::effects::{self, percent_text};
use super::presets::{
    self, AirBy, BATTERY_RANGE_PCT, BATTERY_TEMPERATURE_RANGE_C, ELEVATION_RANGE_M,
    HUMIDITY_RANGE_PCT, LoadedPreset, PRESSURE_RANGE_KPA, PhysicsForm, TEMPERATURE_RANGE_C,
};
use super::{palette::Palette, palette_of};
use crate::settings::{Settings, data_dir};
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use sim_core::environment::pressure_altitude;
use sim_core::{Environment, Realism};

/// factors the spec lists that arrive later, with their milestone
const LATER: [(&str, &str, &str); 7] = [
    (
        "Drafts",
        "steady wind, gusts, turbulence, vents and fans",
        "M4",
    ),
    ("Lighting", "illuminance, sunlight patches", "M4"),
    (
        "Floor surface",
        "hardwood, mat, carpet, tile, concrete",
        "M4",
    ),
    (
        "Radio link",
        "latency, jitter, packet loss, interference",
        "M4",
    ),
    ("Battery health", "capacity %, resistance multiplier", "M4"),
    (
        "Drone condition",
        "chipped prop, vibration, payload, trim and sensor biases",
        "M4",
    ),
    (
        "Second drone",
        "downwash and collisions in alliance practice",
        "M7",
    ),
];

const PA_PER_KPA: f64 = 1000.0;

#[derive(Resource)]
pub struct PhysicsUi {
    pub form: PhysicsForm,
    pub presets: Vec<LoadedPreset>,
    pub errors: Vec<String>,
    pub selected: Option<usize>,
    /// the form was filled from the running sim once
    synced: bool,
    save_name: String,
    message: Option<(bool, String)>,
}

impl PhysicsUi {
    pub fn load() -> PhysicsUi {
        let (presets, errors) = presets::load_all(user_dir().as_deref());
        for e in &errors {
            warn!("[ui] preset: {e}");
        }
        PhysicsUi {
            form: PhysicsForm::default(),
            presets,
            errors,
            selected: None,
            synced: false,
            save_name: String::new(),
            message: None,
        }
    }
}

/// user presets live next to the settings file
pub fn user_dir() -> Option<std::path::PathBuf> {
    data_dir().map(|d| d.join("presets"))
}

impl PhysicsUi {
    /// fill the form from the preset loaded from `<stem>.toml` (not applied)
    pub fn select_by_file(&mut self, stem: &str) -> bool {
        let file = format!("{stem}.toml");
        let Some(i) = self.presets.iter().position(|p| {
            p.origin
                .split(['/', '\\'])
                .next_back()
                .is_some_and(|f| f.starts_with(&file))
        }) else {
            return false;
        };
        self.selected = Some(i);
        self.form = PhysicsForm::from_preset(&self.presets[i].preset);
        self.synced = true;
        true
    }
}

fn effect_label(ui: &mut egui::Ui, pal: &Palette, active: bool, fraction: f64, what: &str) {
    if !active {
        ui.colored_label(pal.off, "no effect");
        return;
    }
    let text = format!("{} {what}", percent_text(fraction));
    let colour = if fraction.abs() < 0.0005 {
        pal.off
    } else if fraction < 0.0 {
        pal.warn
    } else {
        pal.good
    };
    ui.colored_label(colour, text);
}

#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut panels: ResMut<OpenPanels>,
    mut ui_state: ResMut<PhysicsUi>,
    link: Res<SimLink>,
    settings: Res<Settings>,
) -> Result {
    if *state.get() != AppState::Flying || !panels.physics {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    let ui_state = &mut *ui_state;
    let running = bridge::environment(&link);
    if !ui_state.synced
        && let Some(env) = running
    {
        ui_state.form = PhysicsForm::from_environment(&env);
        ui_state.synced = true;
    }
    let mut open = panels.physics;
    let screen = ctx.content_rect();
    // right of the training hud (top left), which stays readable
    egui::Window::new("Physics")
        .open(&mut open)
        .default_pos([430.0, 10.0])
        .default_width(440.0)
        .default_height(screen.height() - 40.0)
        .resizable(true)
        .show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                body(ui, &pal, ui_state, &link, running);
            });
        });
    panels.physics = open;
    Ok(())
}

fn body(
    ui: &mut egui::Ui,
    pal: &Palette,
    st: &mut PhysicsUi,
    link: &SimLink,
    running: Option<Environment>,
) {
    let profile = &link.profile;
    // ---------------------------------------------------- realism
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("Physics").size(16.0).strong());
        let before = st.form.realism;
        ui.selectable_value(
            &mut st.form.realism,
            Realism::Ideal,
            egui::RichText::new("Ideal").size(16.0),
        );
        ui.selectable_value(
            &mut st.form.realism,
            Realism::Realistic,
            egui::RichText::new("Realistic").size(16.0),
        );
        if st.form.realism != before
            && let Some(mut env) = running
        {
            // the master toggle applies at once; the factors wait for Apply
            env.realism = st.form.realism;
            bridge::set_environment(link, env);
        }
    });
    ui.label(match st.form.realism {
        Realism::Ideal => "Ideal: no noise, drift, wind, battery sag or environment effects. Controls and limits stay as on the real drone.",
        Realism::Realistic => "Realistic: every modelled effect is on. Switch a factor off to isolate the others.",
    });
    ui.separator();

    // ---------------------------------------------------- presets
    ui.horizontal(|ui| {
        ui.label("Preset");
        let current = st
            .selected
            .and_then(|i| st.presets.get(i))
            .map_or("(custom)".to_string(), |p| p.preset.name.clone());
        let mut chosen = None;
        egui::ComboBox::from_id_salt("preset")
            .selected_text(current)
            .width(220.0)
            .show_ui(ui, |ui| {
                for (i, p) in st.presets.iter().enumerate() {
                    let name = if p.user {
                        format!("{} (yours)", p.preset.name)
                    } else {
                        p.preset.name.clone()
                    };
                    if ui.selectable_label(st.selected == Some(i), name).clicked() {
                        chosen = Some(i);
                    }
                }
            });
        if let Some(i) = chosen {
            st.selected = Some(i);
            st.form = PhysicsForm::from_preset(&st.presets[i].preset);
        }
    });
    if let Some(p) = st.selected.and_then(|i| st.presets.get(i)) {
        ui.label(egui::RichText::new(&p.preset.description).small());
        ui.label(
            egui::RichText::new(
                "preset values are assumed practice conditions, not measured venues",
            )
            .small()
            .italics(),
        );
    }
    for e in &st.errors {
        ui.colored_label(pal.bad, format!("preset not loaded: {e}"));
    }
    ui.separator();

    // ---------------------------------------------------- factors
    let env = st.form.to_environment();
    let fx = effects::air_effects(&env);
    let f = &mut st.form;
    egui::Grid::new("factors")
        .num_columns(4)
        .spacing([10.0, 6.0])
        .striped(true)
        .show(ui, |ui| {
            ui.label(egui::RichText::new("on").small());
            ui.label(egui::RichText::new("factor").small());
            ui.label(egui::RichText::new("value").small());
            ui.label(egui::RichText::new("effect").small());
            ui.end_row();

            ui.checkbox(&mut f.temperature.on, "");
            ui.label("Air temperature");
            ui.add_enabled(
                f.temperature.on,
                egui::Slider::new(&mut f.temperature.value, TEMPERATURE_RANGE_C.0..=TEMPERATURE_RANGE_C.1)
                    .step_by(0.5)
                    .suffix(" °C"),
            );
            effect_label(ui, pal, fx.active && f.temperature.on, fx.temperature, "thrust");
            ui.end_row();

            ui.checkbox(&mut f.humidity.on, "");
            ui.label("Relative humidity");
            ui.add_enabled(
                f.humidity.on,
                egui::Slider::new(&mut f.humidity.value, HUMIDITY_RANGE_PCT.0..=HUMIDITY_RANGE_PCT.1)
                    .step_by(1.0)
                    .suffix(" %"),
            );
            effect_label(ui, pal, fx.active && f.humidity.on, fx.humidity, "thrust");
            ui.end_row();

            ui.checkbox(&mut f.air_on, "");
            ui.horizontal(|ui| {
                ui.add_enabled_ui(f.air_on, |ui| {
                    ui.radio_value(&mut f.air_by, AirBy::Elevation, "Elevation");
                    ui.radio_value(&mut f.air_by, AirBy::Pressure, "Pressure");
                });
            });
            ui.vertical(|ui| {
                ui.add_enabled_ui(f.air_on, |ui| match f.air_by {
                    AirBy::Elevation => {
                        ui.add(
                            egui::Slider::new(&mut f.elevation_m, ELEVATION_RANGE_M.0..=ELEVATION_RANGE_M.1)
                                .step_by(10.0)
                                .suffix(" m"),
                        );
                        f.pressure_kpa = env.pressure_pa / PA_PER_KPA;
                        ui.label(egui::RichText::new(format!("= {:.2} kPa (ISA)", f.pressure_kpa)).small());
                    }
                    AirBy::Pressure => {
                        ui.add(
                            egui::Slider::new(&mut f.pressure_kpa, PRESSURE_RANGE_KPA.0..=PRESSURE_RANGE_KPA.1)
                                .step_by(0.1)
                                .suffix(" kPa"),
                        );
                        f.elevation_m = pressure_altitude(env.pressure_pa);
                        ui.label(egui::RichText::new(format!("about {:.0} m (pressure altitude)", f.elevation_m)).small());
                    }
                });
            });
            effect_label(ui, pal, fx.active && f.air_on, fx.pressure, "thrust");
            ui.end_row();

            let (cap, res) = effects::battery_temperature_effect(&profile.battery, &env);
            ui.checkbox(&mut f.battery_temperature.on, "");
            ui.label("Battery temperature");
            ui.add_enabled(
                f.battery_temperature.on,
                egui::Slider::new(
                    &mut f.battery_temperature.value,
                    BATTERY_TEMPERATURE_RANGE_C.0..=BATTERY_TEMPERATURE_RANGE_C.1,
                )
                .step_by(0.5)
                .suffix(" °C"),
            );
            if env.realism == Realism::Realistic && f.battery_temperature.on {
                ui.label(format!("capacity {}, resistance x{res:.2}", percent_text(cap - 1.0)))
                    .on_hover_text(format!(
                        "sim-core battery model; the profile's temperature coefficients are assumed. reference {:.0} °C",
                        profile.battery.reference_temperature
                    ));
            } else {
                ui.colored_label(pal.off, "no effect");
            }
            ui.end_row();

            let (thrust, volts) = effects::battery_thrust_change(&profile.battery, f.battery_start_pct / 100.0);
            ui.label("");
            ui.label("Starting battery");
            ui.add(
                egui::Slider::new(&mut f.battery_start_pct, BATTERY_RANGE_PCT.0..=BATTERY_RANGE_PCT.1)
                    .step_by(1.0)
                    .suffix(" %"),
            );
            ui.label(format!("max thrust {} ({volts:.2} V at rest)", percent_text(thrust)))
                .on_hover_text("full throttle vs a full battery, before load sag: max rotor speed goes with the battery voltage");
            ui.end_row();
        });

    // ---------------------------------------------------- totals
    ui.add_space(4.0);
    if fx.active {
        ui.label(format!(
            "Air density {:.3} kg/m³ (standard 1.225): thrust {} at the same rotor speed",
            fx.density,
            percent_text(fx.total)
        ));
    } else {
        ui.label(format!(
            "Ideal mode flies in standard air ({:.3} kg/m³); the air factors have no effect.",
            fx.density
        ));
    }
    ui.label(
        egui::RichText::new(
            "The firmware compensates as the real one does: in a hover this shows as throttle headroom, \
             climb rate and battery drain, not as the drone dropping.",
        )
        .small(),
    );

    // ---------------------------------------------------- apply
    let changed = running.is_some_and(|r| r != env);
    ui.horizontal(|ui| {
        let apply = ui.add_enabled(
            running.is_some(),
            egui::Button::new(egui::RichText::new("Apply").size(16.0)),
        );
        if apply.clicked() {
            bridge::set_environment(link, env);
            link.set_battery(st.form.battery_start_pct);
            st.message = Some((
                false,
                "applied: air from the next physics step, battery set now".into(),
            ));
        }
        if ui
            .add_enabled(running.is_some(), egui::Button::new("Revert"))
            .clicked()
            && let Some(r) = running
        {
            st.form = PhysicsForm::from_environment(&r);
            st.selected = None;
        }
        if changed {
            ui.colored_label(pal.warn, "not applied yet");
        } else if running.is_some() {
            ui.colored_label(pal.good, "matches the sim");
        } else {
            ui.colored_label(pal.bad, "simulator not running");
        }
    });
    if let Some((err, text)) = &st.message {
        ui.colored_label(if *err { pal.bad } else { pal.off }, text);
    }
    ui.horizontal(|ui| {
        ui.label("Save as preset");
        ui.add(
            egui::TextEdit::singleline(&mut st.save_name)
                .hint_text("name")
                .desired_width(150.0),
        );
        if ui
            .add_enabled(!st.save_name.trim().is_empty(), egui::Button::new("Save"))
            .clicked()
        {
            let preset = st.form.to_preset(st.save_name.trim());
            st.message = Some(match user_dir().map(|d| presets::save_user(&d, &preset)) {
                Some(Ok(path)) => {
                    let (all, errors) = presets::load_all(user_dir().as_deref());
                    st.presets = all;
                    st.errors = errors;
                    st.selected = st.presets.iter().position(|p| p.preset.name == preset.name);
                    (false, format!("saved {}", path.display()))
                }
                Some(Err(e)) => (true, format!("couldn't save: {e}")),
                None => (true, "no user folder to save in".into()),
            });
        }
    });
    ui.separator();

    // ---------------------------------------------------- time
    let scale = link.time_scale();
    let time = if scale <= 0.0 {
        "paused".to_string()
    } else if (scale - 1.0).abs() < 1e-9 {
        "real time (1x)".to_string()
    } else {
        format!("slow motion {scale}x")
    };
    ui.label(format!(
        "Time: {time}   (Space pauses, 1 / 2 / 3 pick 0.25x / 0.5x / 1x)"
    ));
    ui.separator();

    // ---------------------------------------------------- later
    ui.collapsing("More factors (coming later)", |ui| {
        ui.add_enabled_ui(false, |ui| {
            for (name, what, milestone) in LATER {
                ui.horizontal(|ui| {
                    let mut off = false;
                    ui.checkbox(&mut off, format!("{name}: {what}"));
                    ui.label(format!("({milestone})"));
                });
            }
        });
    });
}
