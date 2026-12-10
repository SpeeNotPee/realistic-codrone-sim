//! the M4 factor groups of the physics panel: drafts (wind, gusts,
//! turbulence, up to four vents, fans or doorways), lighting (lux and sun
//! patches), floor surface, radio, battery health and drone condition. each
//! group has its on/off switch and shows its effect size from
//! `sim_core::effects::all` next to the name ("-" until sim-core computes one).

use super::form::{ConditionForm, DraftsForm, LightingForm, PhysicsForm, SunPatchForm, VentForm};
use super::limits::{Limit, Limits};
use super::palette::Palette;
use super::presets::{
    HEADING_RANGE_DEG, SURFACES, TILT_RANGE_DEG, VENT_KINDS, surface_label, vent_kind_label,
};
use bevy_egui::egui;
use sim_core::Realism;
use sim_core::effects::{Factor as Fx, FactorEffect};
use sim_core::environment::{MAX_SUN_PATCHES, MAX_VENTS};

/// the M4 groups, in panel order
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group {
    Drafts,
    Lighting,
    Floor,
    Radio,
    BatteryHealth,
    Condition,
}

impl Group {
    pub const ALL: [Group; 6] = [
        Group::Drafts,
        Group::Lighting,
        Group::Floor,
        Group::Radio,
        Group::BatteryHealth,
        Group::Condition,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Group::Drafts => "Drafts",
            Group::Lighting => "Lighting",
            Group::Floor => "Floor surface",
            Group::Radio => "Radio link",
            Group::BatteryHealth => "Battery health",
            Group::Condition => "Drone condition",
        }
    }

    /// the word CODRONE_SIM_OPEN_PANELS uses (group:<word>)
    pub fn key(self) -> &'static str {
        match self {
            Group::Drafts => "drafts",
            Group::Lighting => "lighting",
            Group::Floor => "floor",
            Group::Radio => "radio",
            Group::BatteryHealth => "battery",
            Group::Condition => "condition",
        }
    }

    pub fn from_key(key: &str) -> Option<Group> {
        Group::ALL.into_iter().find(|g| g.key() == key)
    }

    pub fn factor(self) -> Fx {
        match self {
            Group::Drafts => Fx::Drafts,
            Group::Lighting => Fx::Lighting,
            Group::Floor => Fx::Floor,
            Group::Radio => Fx::Radio,
            Group::BatteryHealth => Fx::BatteryHealth,
            Group::Condition => Fx::Condition,
        }
    }
}

/// how an effect line is shown
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EffectText {
    /// Ideal mode or the factor is off
    Off(&'static str),
    /// on, but sim-core reports no effect size for it (yet)
    Missing,
    Shown(String),
}

/// the effect line for one factor from sim-core's list
pub fn effect_text(fx: &[FactorEffect], factor: Fx, on: bool, realism: Realism) -> EffectText {
    if realism == Realism::Ideal {
        return EffectText::Off("no effect (Ideal)");
    }
    if !on {
        return EffectText::Off("off");
    }
    let lines: Vec<&str> = fx
        .iter()
        .filter(|e| e.factor == factor)
        .map(|e| e.summary.as_str())
        .collect();
    if lines.is_empty() {
        EffectText::Missing
    } else {
        EffectText::Shown(lines.join("; "))
    }
}

pub fn effect_label(ui: &mut egui::Ui, pal: &Palette, t: &EffectText) {
    match t {
        EffectText::Off(s) => {
            ui.colored_label(pal.off, *s);
        }
        EffectText::Missing => {
            ui.colored_label(pal.off, "-")
                .on_hover_text("sim-core doesn't report an effect size for this factor yet");
        }
        EffectText::Shown(s) => {
            // one line; the full text is in the tooltip and the group's body
            ui.add(egui::Label::new(egui::RichText::new(s).color(pal.info)).truncate())
                .on_hover_text(format!("{s}\n(sim_core::effects, the model the sim runs)"));
        }
    }
}

/// scene positions new vents and sun patches start at
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// a vent just outside the net on the right, blowing across the field
    pub vent: [f64; 3],
    pub vent_heading_deg: f64,
    /// a sun patch in the middle of the field
    pub patch: [f64; 2],
}

/// what the group editors need besides the form
pub struct Ctx<'a> {
    pub pal: &'a Palette,
    pub limits: &'a Limits,
    pub fx: &'a [FactorEffect],
    pub realism: Realism,
    pub place: Placement,
    /// grams, the profile's published maximum
    pub max_payload_g: f64,
    /// open (and scroll to) this group, for screenshots
    pub focus: Option<Group>,
    pub open_all: bool,
    pub scroll: bool,
}

fn slider(ui: &mut egui::Ui, label: &str, v: &mut f64, l: &Limit, step: f64, suffix: &str) {
    ui.label(label);
    ui.add(egui::Slider::new(v, l.range()).step_by(step).suffix(suffix))
        .on_hover_text(format!("{} ({})", l.note, l.source));
    ui.end_row();
}

fn log_slider(ui: &mut egui::Ui, label: &str, v: &mut f64, l: &Limit, suffix: &str) {
    ui.label(label);
    ui.add(
        egui::Slider::new(v, l.range())
            .logarithmic(true)
            .suffix(suffix),
    )
    .on_hover_text(format!("{} ({})", l.note, l.source));
    ui.end_row();
}

fn plain_slider(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut f64,
    (lo, hi): (f64, f64),
    step: f64,
    suffix: &str,
) {
    ui.label(label);
    ui.add(egui::Slider::new(v, lo..=hi).step_by(step).suffix(suffix));
    ui.end_row();
}

fn drags(
    ui: &mut egui::Ui,
    label: &str,
    names: &[&str],
    v: &mut [f64],
    l: &Limit,
    speed: f64,
    suffix: &str,
) {
    ui.label(label);
    ui.horizontal(|ui| {
        for (name, x) in names.iter().zip(v.iter_mut()) {
            ui.label(egui::RichText::new(*name).small());
            ui.add(
                egui::DragValue::new(x)
                    .speed(speed)
                    .range(l.range())
                    .suffix(suffix),
            );
        }
    })
    .response
    .on_hover_text(format!("{} ({})", l.note, l.source));
    ui.end_row();
}

/// draw one group: header with switch, name and effect, then the controls
fn group(ui: &mut egui::Ui, c: &Ctx, g: Group, on: &mut bool, body: impl FnOnce(&mut egui::Ui)) {
    let id = ui.make_persistent_id(("physics-group", g.key()));
    let mut state =
        egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, false);
    let focused = c.focus == Some(g);
    if focused || c.open_all {
        state.set_open(true);
    }
    let text = effect_text(c.fx, g.factor(), *on, c.realism);
    let header = state.show_header(ui, |ui| {
        ui.checkbox(on, "");
        ui.label(egui::RichText::new(g.name()).strong());
        effect_label(ui, c.pal, &text);
    });
    let enabled = *on;
    let lines: Vec<&str> = match text {
        EffectText::Shown(_) => {
            c.fx.iter()
                .filter(|e| e.factor == g.factor())
                .map(|e| e.summary.as_str())
                .collect()
        }
        _ => Vec::new(),
    };
    let (_, head, _) = header.body(|ui| {
        for line in lines {
            ui.add(
                egui::Label::new(egui::RichText::new(format!("effect: {line}")).color(c.pal.info))
                    .wrap(),
            );
        }
        ui.add_enabled_ui(enabled, body);
    });
    if focused && c.scroll {
        head.response.scroll_to_me(Some(egui::Align::TOP));
    }
}

/// every M4 group of the form
pub fn draw_groups(ui: &mut egui::Ui, c: &Ctx, f: &mut PhysicsForm) {
    let l = c.limits;
    // the switch is copied out so the body can borrow the rest of the group
    let mut on = f.drafts.on;
    group(ui, c, Group::Drafts, &mut on, |ui| {
        drafts(ui, c, &mut f.drafts, l)
    });
    f.drafts.on = on;
    let mut on = f.lighting.on;
    group(ui, c, Group::Lighting, &mut on, |ui| {
        lighting(ui, c, &mut f.lighting, l)
    });
    f.lighting.on = on;
    let mut on = f.floor.on;
    let floor = &mut f.floor.surface;
    group(ui, c, Group::Floor, &mut on, |ui| {
        ui.horizontal_wrapped(|ui| {
            for (s, _, _) in SURFACES {
                ui.selectable_value(floor, s, surface_label(s));
            }
        });
        ui.label(
            egui::RichText::new(
                "changes optical-flow quality, range return strength and the colour sensors' background",
            )
            .small(),
        );
    });
    f.floor.on = on;
    let mut on = f.radio.on;
    let r = &mut f.radio;
    group(ui, c, Group::Radio, &mut on, |ui| {
        ui.label(egui::RichText::new("on top of the measured link").small());
        egui::Grid::new("radio").num_columns(2).show(ui, |ui| {
            slider(
                ui,
                "Extra latency",
                &mut r.latency_ms,
                &l.extra_latency,
                1.0,
                " ms",
            );
            slider(ui, "Jitter", &mut r.jitter_ms, &l.jitter, 1.0, " ms");
            slider(ui, "Packet loss", &mut r.loss_pct, &l.loss, 0.5, " %");
            slider(
                ui,
                "Interference bursts",
                &mut r.bursts_per_min,
                &l.bursts,
                0.5,
                " /min",
            );
            slider(
                ui,
                "Burst length",
                &mut r.burst_ms,
                &l.burst_length,
                10.0,
                " ms",
            );
        });
    });
    f.radio.on = on;
    let mut on = f.health.on;
    let h = &mut f.health;
    group(ui, c, Group::BatteryHealth, &mut on, |ui| {
        egui::Grid::new("health").num_columns(2).show(ui, |ui| {
            slider(
                ui,
                "Capacity",
                &mut h.capacity_pct,
                &l.capacity,
                1.0,
                " % of new",
            );
            slider(
                ui,
                "Internal resistance",
                &mut h.resistance,
                &l.resistance,
                0.05,
                " x new",
            );
        });
    });
    f.health.on = on;
    let mut on = f.condition.on;
    group(ui, c, Group::Condition, &mut on, |ui| {
        condition(ui, c, &mut f.condition, l)
    });
    f.condition.on = on;
}

fn drafts(ui: &mut egui::Ui, c: &Ctx, d: &mut DraftsForm, l: &Limits) {
    egui::Grid::new("drafts").num_columns(2).show(ui, |ui| {
        slider(
            ui,
            "Steady wind",
            &mut d.wind_speed,
            &l.wind_speed,
            0.05,
            " m/s",
        );
        plain_slider(
            ui,
            "  blowing toward",
            &mut d.wind_direction_deg,
            HEADING_RANGE_DEG,
            5.0,
            "°",
        );
        slider(
            ui,
            "Gust strength",
            &mut d.gust_strength,
            &l.gust_strength,
            0.05,
            " m/s",
        );
        slider(
            ui,
            "Turbulence",
            &mut d.turbulence,
            &l.turbulence,
            0.01,
            " m/s rms",
        );
    });
    ui.label(
        egui::RichText::new("directions: 0° = away from the pilot, 90° = to the pilot's left")
            .small(),
    );
    let mut remove = None;
    for (i, v) in d.vents.iter_mut().enumerate() {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt(("vent-kind", i))
                    .selected_text(vent_kind_label(v.kind))
                    .width(90.0)
                    .show_ui(ui, |ui| {
                        for (k, _, label) in VENT_KINDS {
                            ui.selectable_value(&mut v.kind, k, label);
                        }
                    });
                ui.label(format!("#{}", i + 1));
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
            });
            egui::Grid::new(("vent", i)).num_columns(2).show(ui, |ui| {
                ui.label("Position");
                ui.horizontal(|ui| {
                    for (j, (name, lim)) in [
                        ("x", &l.position_xy),
                        ("y", &l.position_xy),
                        ("z", &l.position_z),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        ui.label(egui::RichText::new(name).small());
                        ui.add(
                            egui::DragValue::new(&mut v.position[j])
                                .speed(0.05)
                                .range(lim.range())
                                .suffix(" m"),
                        );
                    }
                });
                ui.end_row();
                plain_slider(
                    ui,
                    "Blowing toward",
                    &mut v.heading_deg,
                    HEADING_RANGE_DEG,
                    5.0,
                    "°",
                );
                plain_slider(ui, "Tilt", &mut v.tilt_deg, TILT_RANGE_DEG, 5.0, "°");
                slider(ui, "Outlet speed", &mut v.speed, &l.vent_speed, 0.1, " m/s");
                let what = if v.kind == sim_core::environment::VentKind::Doorway {
                    "Half width"
                } else {
                    "Radius"
                };
                slider(ui, what, &mut v.radius, &l.vent_radius, 0.05, " m");
                slider(ui, "Reach", &mut v.reach, &l.vent_reach, 0.5, " m");
            });
        });
    }
    if let Some(i) = remove {
        d.vents.remove(i);
    }
    if ui
        .add_enabled(
            d.vents.len() < MAX_VENTS,
            egui::Button::new("Add vent, fan or doorway"),
        )
        .on_hover_text(format!(
            "up to {MAX_VENTS}; set the position in metres, origin at the drone's start"
        ))
        .clicked()
    {
        d.vents
            .push(VentForm::new(c.place.vent, c.place.vent_heading_deg, l));
    }
}

fn lighting(ui: &mut egui::Ui, c: &Ctx, g: &mut LightingForm, l: &Limits) {
    egui::Grid::new("lighting").num_columns(2).show(ui, |ui| {
        log_slider(ui, "Illuminance", &mut g.lux, &l.illuminance, " lux");
    });
    let mut remove = None;
    for (i, p) in g.patches.iter_mut().enumerate() {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(format!("Sun patch #{}", i + 1));
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
            });
            egui::Grid::new(("sun", i)).num_columns(2).show(ui, |ui| {
                drags(
                    ui,
                    "Centre",
                    &["x", "y"],
                    &mut p.center,
                    &l.position_xy,
                    0.05,
                    " m",
                );
                slider(ui, "Radius", &mut p.radius, &l.sun_radius, 0.05, " m");
                log_slider(ui, "Illuminance", &mut p.lux, &l.sun_illuminance, " lux");
            });
        });
    }
    if let Some(i) = remove {
        g.patches.remove(i);
    }
    if ui
        .add_enabled(
            g.patches.len() < MAX_SUN_PATCHES,
            egui::Button::new("Add sun patch"),
        )
        .on_hover_text(format!("up to {MAX_SUN_PATCHES}, drawn on the floor"))
        .clicked()
    {
        g.patches.push(SunPatchForm::new(c.place.patch, l));
    }
}

fn condition(ui: &mut egui::Ui, c: &Ctx, k: &mut ConditionForm, l: &Limits) {
    let payload = Limit {
        max: l.payload.max.min(c.max_payload_g),
        ..l.payload.clone()
    };
    egui::Grid::new("condition").num_columns(2).show(ui, |ui| {
        for (i, name) in ["Motor FR", "Motor RR", "Motor RL", "Motor FL"]
            .into_iter()
            .enumerate()
        {
            slider(
                ui,
                name,
                &mut k.motor_pct[i],
                &l.motor_thrust,
                0.5,
                " % thrust",
            );
        }
        slider(ui, "Vibration", &mut k.vibration, &l.vibration, 0.01, "");
        slider(ui, "Payload", &mut k.payload_g, &payload, 0.1, " g");
        drags(
            ui,
            "Centre of mass",
            &["x", "y", "z"],
            &mut k.com_mm,
            &l.com_offset,
            0.2,
            " mm",
        );
        drags(
            ui,
            "Trim offset",
            &["roll", "pitch"],
            &mut k.trim_deg,
            &l.trim_offset,
            0.05,
            "°",
        );
    });
    egui::CollapsingHeader::new("Sensor biases")
        .default_open(c.open_all || c.focus == Some(Group::Condition))
        .show(ui, |ui| {
            egui::Grid::new("biases").num_columns(2).show(ui, |ui| {
                drags(
                    ui,
                    "Gyro",
                    &["x", "y", "z"],
                    &mut k.gyro_dps,
                    &l.gyro_bias,
                    0.02,
                    " °/s",
                );
                drags(
                    ui,
                    "Accelerometer",
                    &["x", "y", "z"],
                    &mut k.accel_ms2,
                    &l.accel_bias,
                    0.01,
                    " m/s²",
                );
                slider(
                    ui,
                    "Range sensors",
                    &mut k.range_mm,
                    &l.range_bias,
                    1.0,
                    " mm",
                );
                slider(
                    ui,
                    "Barometer",
                    &mut k.pressure_pa,
                    &l.pressure_bias,
                    1.0,
                    " Pa",
                );
                slider(
                    ui,
                    "Optical flow scale",
                    &mut k.flow_scale_pct,
                    &l.flow_scale,
                    0.5,
                    " %",
                );
            });
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fx(factor: Fx, s: &str) -> FactorEffect {
        FactorEffect {
            factor,
            summary: s.into(),
            value: None,
            unit: "",
        }
    }

    #[test]
    fn effect_lines_come_from_sim_core_or_show_a_dash() {
        let list = [
            fx(Fx::Drafts, "drift at hover 12 cm/s"),
            fx(Fx::Drafts, "+4 % power"),
            fx(Fx::Radio, "+25 ms, 6 % lost"),
        ];
        assert_eq!(
            effect_text(&list, Fx::Drafts, true, Realism::Realistic),
            EffectText::Shown("drift at hover 12 cm/s; +4 % power".into())
        );
        assert_eq!(
            effect_text(&list, Fx::Floor, true, Realism::Realistic),
            EffectText::Missing
        );
        assert_eq!(
            effect_text(&list, Fx::Radio, false, Realism::Realistic),
            EffectText::Off("off")
        );
        assert!(matches!(
            effect_text(&list, Fx::Radio, true, Realism::Ideal),
            EffectText::Off(_)
        ));
    }

    #[test]
    fn groups_map_to_sim_core_factors_and_hook_words() {
        for g in Group::ALL {
            assert_eq!(Group::from_key(g.key()), Some(g));
        }
        assert_eq!(Group::Condition.factor(), Fx::Condition);
        assert_eq!(Group::from_key("nope"), None);
    }

    #[test]
    fn the_running_effects_list_is_empty_in_ideal_and_never_panics() {
        // whatever sim-core computes for the presets, the panel can show it
        let p = sim_core::Profile::cde_default();
        for preset in super::super::presets::bundled() {
            let env = PhysicsForm::from_preset(&preset).to_environment();
            let list = sim_core::effects::all(&p, &env);
            if env.realism == Realism::Ideal {
                assert!(list.is_empty());
            }
            for g in Group::ALL {
                let _ = effect_text(&list, g.factor(), true, env.realism);
            }
        }
    }
}
