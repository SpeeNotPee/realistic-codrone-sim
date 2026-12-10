//! the physics panel: realism toggle, presets (with Randomize), the
//! environment factors with their live effect sizes, and the time scale.

use super::bridge;
use super::effects::{self, percent_text};
use super::factors::{self, EffectText, Group, Placement, effect_label, effect_text};
use super::form::{AirBy, PhysicsForm, same_environment};
use super::limits::limits;
use super::presets::{
    self, BATTERY_RANGE_PCT, BATTERY_TEMPERATURE_RANGE_C, ELEVATION_RANGE_M, HUMIDITY_RANGE_PCT,
    LoadedPreset, PRESSURE_RANGE_KPA, TEMPERATURE_RANGE_C,
};
use super::randomize::{Draw, log_line, randomize};
use super::{palette::Palette, palette_of};
use crate::scene::SceneLayout;
use crate::settings::{Settings, data_dir};
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use sim_core::effects::{Factor as Fx, FactorEffect};
use sim_core::environment::pressure_altitude;
use sim_core::{Environment, Realism};

/// factors the spec lists that arrive later, with their milestone
const LATER: [(&str, &str, &str); 1] = [(
    "Second drone",
    "downwash and collisions in alliance practice",
    "M7",
)];

const PA_PER_KPA: f64 = 1000.0;
/// new vents start this high, about where the drone flies
const NEW_VENT_HEIGHT_M: f64 = 1.0;
/// and this far outside the net
const NEW_VENT_OUTSIDE_M: f64 = 0.5;
/// frames the screenshot hook keeps scrolling to its group (layout settles)
const FOCUS_FRAMES: u32 = 30;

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
    /// sim-core's effect sizes for the environment they were computed for
    effects: Option<(Environment, Vec<FactorEffect>)>,
    /// draw the factors from the selected preset's ranges at every run start
    pub randomize: bool,
    /// runs drawn so far (the run number of the last draw)
    run: u64,
    last_draw: Option<(u64, String, Vec<Draw>)>,
    /// resets seen (SimLink::resets), each starts a run
    seen_resets: u64,
    /// screenshot hook: open and scroll to this group, or open all
    pub focus: Option<Group>,
    pub open_all: bool,
    focus_frames: u32,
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
            effects: None,
            randomize: false,
            run: 0,
            last_draw: None,
            seen_resets: 0,
            focus: None,
            open_all: false,
            focus_frames: 0,
        }
    }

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

    /// sim-core's effect sizes for `env`, recomputed only when it changes
    fn effects_for(&mut self, link: &SimLink, env: &Environment) -> &[FactorEffect] {
        if self.effects.as_ref().is_none_or(|(e, _)| e != env) {
            self.effects = Some((*env, sim_core::effects::all(&link.profile, env)));
        }
        self.effects
            .as_ref()
            .map_or(&[], |(_, list)| list.as_slice())
    }

    /// start a randomized run: draw from the selected preset, fill the form,
    /// apply it and log the draw. false without a preset
    fn new_run(&mut self, link: &SimLink) -> bool {
        let Some(p) = self.selected.and_then(|i| self.presets.get(i)) else {
            return false;
        };
        self.run += 1;
        let seed = link.emulator().map_or(0, |e| e.config().seed);
        let r = randomize(&p.preset, seed, self.run);
        info!(
            "[physics] {}",
            log_line(&p.preset.name, seed, self.run, &r.draws)
        );
        self.form = PhysicsForm::from_preset(&r.preset);
        bridge::set_environment(link, self.form.to_environment());
        link.set_battery(self.form.battery_start_pct);
        self.last_draw = Some((seed, p.preset.name.clone(), r.draws));
        true
    }
}

/// user presets live next to the settings file
pub fn user_dir() -> Option<std::path::PathBuf> {
    data_dir().map(|d| d.join("presets"))
}

/// every reset starts a run; with Randomize on it gets fresh draws
pub fn randomize_runs(link: Res<SimLink>, mut st: ResMut<PhysicsUi>) {
    let resets = link.resets();
    if st.seen_resets == resets {
        return;
    }
    st.seen_resets = resets;
    if st.randomize {
        st.new_run(&link);
    }
}

fn effect_label_air(ui: &mut egui::Ui, pal: &Palette, active: bool, fraction: f64, what: &str) {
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

/// sim-core's line for an air factor if it has one (the effects may move
/// there), else the app's own
fn air_effect(
    ui: &mut egui::Ui,
    pal: &Palette,
    fx: &[FactorEffect],
    factor: Fx,
    on: bool,
    realism: Realism,
    own: impl FnOnce(&mut egui::Ui),
) {
    match effect_text(fx, factor, on, realism) {
        t @ EffectText::Shown(_) => effect_label(ui, pal, &t),
        _ => own(ui),
    }
}

#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut panels: ResMut<OpenPanels>,
    mut ui_state: ResMut<PhysicsUi>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    layout: Res<SceneLayout>,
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
    let s = &layout.0;
    let (fx0, fx1) = s.field_x_range();
    let (fy0, _) = s.field_y_range();
    let (fcx, fcy) = s.field_centre();
    let place = Placement {
        vent: [
            (fx0 + fx1) / 2.0,
            fy0 - NEW_VENT_OUTSIDE_M,
            NEW_VENT_HEIGHT_M,
        ],
        vent_heading_deg: 90.0,
        patch: [fcx, fcy],
    };
    // right of the training hud (top left), which stays readable
    egui::Window::new("Physics")
        .open(&mut open)
        .default_pos([430.0, 10.0])
        .default_width(540.0)
        .default_height(screen.height() - 40.0)
        .resizable(true)
        .show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                body(ui, &pal, ui_state, &link, running, place);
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
    place: Placement,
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
    let has_ranges = st
        .selected
        .and_then(|i| st.presets.get(i))
        .is_some_and(|p| p.preset.has_ranges());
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
    let seed = link.emulator().map_or(0, |e| e.config().seed);
    ui.add_enabled(
        has_ranges,
        egui::Checkbox::new(&mut st.randomize, "Randomize every run"),
    )
    .on_hover_text(format!(
        "draw each factor from the preset's ranges at the start of every run (Apply, and every reset with R), \
         from the run seed {seed}; each draw is logged"
    ))
    .on_disabled_hover_text("choose a preset with ranges");
    if !has_ranges {
        st.randomize = false;
    }
    if let Some((seed, name, draws)) = &st.last_draw {
        egui::CollapsingHeader::new(format!("Run {} drawn from {name} (seed {seed})", st.run))
            .id_salt("last-draw")
            .show(ui, |ui| {
                for d in draws {
                    ui.label(
                        egui::RichText::new(format!("{}  {}", d.key, d.text))
                            .small()
                            .monospace(),
                    );
                }
            });
    }
    for e in &st.errors {
        ui.colored_label(pal.bad, format!("preset not loaded: {e}"));
    }
    ui.separator();

    // ---------------------------------------------------- air factors
    let env = st.form.to_environment();
    let fx_list = st.effects_for(link, &env).to_vec();
    let fx = effects::air_effects(&env);
    let realism = env.realism;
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
            let on = f.temperature.on;
            air_effect(ui, pal, &fx_list, Fx::AirTemperature, on, realism, |ui| {
                effect_label_air(ui, pal, fx.active && on, fx.temperature, "thrust");
            });
            ui.end_row();

            ui.checkbox(&mut f.humidity.on, "");
            ui.label("Relative humidity");
            ui.add_enabled(
                f.humidity.on,
                egui::Slider::new(&mut f.humidity.value, HUMIDITY_RANGE_PCT.0..=HUMIDITY_RANGE_PCT.1)
                    .step_by(1.0)
                    .suffix(" %"),
            );
            let on = f.humidity.on;
            air_effect(ui, pal, &fx_list, Fx::Humidity, on, realism, |ui| {
                effect_label_air(ui, pal, fx.active && on, fx.humidity, "thrust");
            });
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
            let on = f.air_on;
            air_effect(ui, pal, &fx_list, Fx::Pressure, on, realism, |ui| {
                effect_label_air(ui, pal, fx.active && on, fx.pressure, "thrust");
            });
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
            let on = f.battery_temperature.on;
            air_effect(ui, pal, &fx_list, Fx::BatteryTemperature, on, realism, |ui| {
                if realism == Realism::Realistic && on {
                    ui.label(format!("capacity {}, resistance x{res:.2}", percent_text(cap - 1.0)))
                        .on_hover_text(format!(
                            "sim-core battery model; the profile's temperature coefficients are assumed. reference {:.0} °C",
                            profile.battery.reference_temperature
                        ));
                } else {
                    ui.colored_label(pal.off, "no effect");
                }
            });
            ui.end_row();

            let (thrust, volts) = effects::battery_thrust_change(&profile.battery, f.battery_start_pct / 100.0);
            ui.label("");
            ui.label("Starting battery");
            ui.add(
                egui::Slider::new(&mut f.battery_start_pct, BATTERY_RANGE_PCT.0..=BATTERY_RANGE_PCT.1)
                    .step_by(1.0)
                    .suffix(" %"),
            );
            air_effect(ui, pal, &fx_list, Fx::BatteryStart, true, realism, |ui| {
                ui.label(format!("max thrust {} ({volts:.2} V at rest)", percent_text(thrust)))
                    .on_hover_text("full throttle vs a full battery, before load sag: max rotor speed goes with the battery voltage");
            });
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
    ui.separator();

    // ---------------------------------------------------- m4 groups
    let focus_scroll = st.focus.is_some() && st.focus_frames < FOCUS_FRAMES;
    if focus_scroll {
        st.focus_frames += 1;
    }
    let max_payload_g = profile.airframe.max_payload * 1000.0;
    let c = factors::Ctx {
        pal,
        limits: limits(),
        fx: &fx_list,
        realism,
        place,
        max_payload_g,
        focus: st.focus,
        open_all: st.open_all,
        scroll: focus_scroll,
    };
    factors::draw_groups(ui, &c, &mut st.form);
    ui.separator();

    // ---------------------------------------------------- apply
    let env = st.form.to_environment();
    let changed = running.is_some_and(|r| !same_environment(&r, &env));
    ui.horizontal(|ui| {
        let apply = ui.add_enabled(
            running.is_some(),
            egui::Button::new(egui::RichText::new("Apply").size(16.0)),
        );
        if apply.clicked() {
            if st.randomize && st.new_run(link) {
                st.message = Some((
                    false,
                    format!(
                        "applied run {}: fresh draws from the preset's ranges",
                        st.run
                    ),
                ));
            } else {
                bridge::set_environment(link, env);
                link.set_battery(st.form.battery_start_pct);
                st.message = Some((
                    false,
                    "applied: the environment from the next physics step, battery set now".into(),
                ));
            }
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
