//! the controller panel: devices, a danger line if a real drone answers,
//! live sticks, button lights, raw values, latency, the centre-and-extent
//! check and the emulated controller firmware's pilot status.

use super::bridge;
use super::extent::{AXIS_NAMES, ExtentCheck, Phase};
use super::history::StickHistory;
use super::{UiData, palette::Palette, palette_of};
use crate::pilot_input::PilotDevicePref;
use crate::settings::Settings;
use crate::shared::{AppState, OpenPanels};
use crate::sim_link::{DeviceStatus, InputSource, PilotInput, SimLink, buttons};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui_plot::{Line, Plot, PlotPoints};
use std::time::Instant;

/// the 11 buttons with codes (docs/hardware-notes.md), laid out like the
/// controller: shoulders, then the d-pad, then the face buttons
const SHOULDERS: [(u16, &str); 4] = [
    (buttons::L2, "L2"),
    (buttons::L1, "L1"),
    (buttons::R1, "R1"),
    (buttons::R2, "R2"),
];
const DPAD: [(u16, &str); 4] = [
    (buttons::UP, "Up"),
    (buttons::LEFT, "Left"),
    (buttons::RIGHT, "Right"),
    (buttons::DOWN, "Down"),
];
const FACE: [(u16, &str); 3] = [(buttons::H, "H"), (buttons::S, "S"), (buttons::P, "P")];

const STICK_BOX: f32 = 80.0;
const STICK_RANGE: f32 = 100.0;

#[derive(Resource)]
pub struct ControllerUi {
    pub history: StickHistory,
    pub check: ExtentCheck,
    /// the device the plot and check follow; None = the one flying the drone
    pub selected: Option<InputSource>,
    last_at: Option<Instant>,
    epoch: Instant,
}

impl ControllerUi {
    pub fn new(data: &UiData) -> ControllerUi {
        ControllerUi {
            history: StickHistory::new(data.plot_window),
            check: ExtentCheck::new(data.stick_check),
            selected: None,
            last_at: None,
            epoch: Instant::now(),
        }
    }
}

pub fn sticks_array(p: &PilotInput) -> [i8; 4] {
    [
        p.sticks.left_x,
        p.sticks.left_y,
        p.sticks.right_x,
        p.sticks.right_y,
    ]
}

pub fn source_label(s: &InputSource) -> String {
    match s {
        InputSource::Controller { port } => format!("Controller {port}"),
        InputSource::Gamepad { id, name } => format!("Gamepad {id}: {name}"),
        InputSource::Keyboard => "Keyboard".into(),
    }
}

/// the device to follow: the chosen one, else the pilot's, else the first
fn followed<'a>(
    devices: &'a [DeviceStatus],
    selected: &Option<InputSource>,
    pilot: &Option<InputSource>,
) -> Option<&'a DeviceStatus> {
    let find = |s: &InputSource| devices.iter().find(|d| &d.source == s);
    selected
        .as_ref()
        .and_then(find)
        .or_else(|| pilot.as_ref().and_then(find))
        .or_else(|| devices.first())
}

/// every frame while the panel is open: feed new samples to the plot and
/// the check. without a device sample (keyboard flight) the plot shows what
/// the emulated controller firmware got last
pub fn sample(mut st: ResMut<ControllerUi>, link: Res<SimLink>, panels: Res<OpenPanels>) {
    if !panels.controller {
        return;
    }
    let devices = link.devices();
    let pilot = link.active_pilot();
    let st = &mut *st;
    let now = st.epoch.elapsed().as_secs_f64();
    st.history.prune(now);
    match followed(&devices, &st.selected, &pilot).and_then(|d| d.last.as_ref()) {
        Some(last) => {
            if st.last_at == Some(last.at) {
                return;
            }
            st.last_at = Some(last.at);
            let t = last.at.saturating_duration_since(st.epoch).as_secs_f64();
            let s = sticks_array(last);
            st.history.push(t, s);
            st.check.feed(s);
        }
        None => {
            if let Some(p) = bridge::pilot_status(&link) {
                let s = p.sticks;
                st.history
                    .push(now, [s.left_x, s.left_y, s.right_x, s.right_y]);
            }
        }
    }
}

fn light(ui: &mut egui::Ui, pal: &Palette, on: bool, label: &str) {
    let text = egui::RichText::new(format!(" {label} "))
        .monospace()
        .strong();
    let (fill, fg) = if on {
        (pal.good, egui::Color32::BLACK)
    } else {
        (egui::Color32::from_gray(45), pal.off)
    };
    egui::Frame::new()
        .fill(fill)
        .corner_radius(4.0)
        .inner_margin(egui::Margin::symmetric(4, 2))
        .show(ui, |ui| {
            ui.label(text.color(fg));
        });
}

fn stick_box(ui: &mut egui::Ui, pal: &Palette, x: i8, y: i8, label: &str) {
    ui.vertical(|ui| {
        ui.label(label);
        let (rect, _) =
            ui.allocate_exact_size(egui::vec2(STICK_BOX, STICK_BOX), egui::Sense::hover());
        let p = ui.painter();
        p.rect_stroke(
            rect,
            2.0,
            egui::Stroke::new(1.0, pal.off),
            egui::StrokeKind::Inside,
        );
        p.line_segment(
            [rect.center_top(), rect.center_bottom()],
            egui::Stroke::new(0.5, pal.off),
        );
        p.line_segment(
            [rect.left_center(), rect.right_center()],
            egui::Stroke::new(0.5, pal.off),
        );
        let half = STICK_BOX / 2.0;
        let pos = rect.center()
            + egui::vec2(
                f32::from(x) / STICK_RANGE * half,
                -f32::from(y) / STICK_RANGE * half,
            );
        p.circle_filled(pos, 5.0, pal.info);
        ui.monospace(format!("x {x:+4} y {y:+4}"));
    });
}

#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut panels: ResMut<OpenPanels>,
    mut st: ResMut<ControllerUi>,
    link: Res<SimLink>,
    mut settings: ResMut<Settings>,
) -> Result {
    if *state.get() != AppState::Flying || !panels.controller {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    let devices = link.devices();
    let pilot = link.active_pilot();
    let mut pref = settings.input.pilot_device;
    let mut open = panels.controller;
    let screen = ctx.content_rect();
    egui::Window::new("Controller")
        .open(&mut open)
        .default_pos([screen.right() - 470.0, 10.0])
        .default_width(450.0)
        .default_height(screen.height() - 40.0)
        .show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                body(ui, &pal, &mut st, &link, &devices, &pilot, &mut pref);
            });
        });
    panels.controller = open;
    if pref != settings.input.pilot_device {
        settings.input.pilot_device = pref;
    }
    Ok(())
}

fn body(
    ui: &mut egui::Ui,
    pal: &Palette,
    st: &mut ControllerUi,
    link: &SimLink,
    devices: &[DeviceStatus],
    pilot: &Option<InputSource>,
    pref: &mut PilotDevicePref,
) {
    // ---------------------------------------------------- danger first
    if devices.iter().any(|d| d.drone_detected) {
        egui::Frame::new().fill(pal.bad).inner_margin(6).show(ui, |ui| {
            ui.label(
                egui::RichText::new(
                    "DANGER: a real CoDrone answered the controller. Switch the real drone OFF now.",
                )
                .size(18.0)
                .strong()
                .color(egui::Color32::BLACK),
            );
        });
    }

    // ---------------------------------------------------- pilot device
    ui.horizontal_wrapped(|ui| {
        ui.label("Pilot device:");
        ui.radio_value(pref, PilotDevicePref::Auto, "auto");
        ui.radio_value(pref, PilotDevicePref::Controller, "controller");
        ui.radio_value(pref, PilotDevicePref::Gamepad, "gamepad");
        ui.radio_value(pref, PilotDevicePref::Keyboard, "keyboard");
    });
    match pilot {
        Some(s) => ui.label(format!("Flying the drone now: {}", source_label(s))),
        None => ui.colored_label(pal.warn, "No pilot device: nothing flies the drone"),
    };
    ui.separator();

    // ---------------------------------------------------- devices
    ui.label(egui::RichText::new("Devices").strong());
    if devices.is_empty() {
        ui.colored_label(
            pal.off,
            "no controller or gamepad found (the keyboard always works)",
        );
    } else {
        egui::Grid::new("devices")
            .striped(true)
            .num_columns(7)
            .spacing([8.0, 3.0])
            .show(ui, |ui| {
                for h in [
                    "device",
                    "state",
                    "LINK",
                    "firmware",
                    "samples/s",
                    "round trip",
                    "last error",
                ] {
                    ui.label(egui::RichText::new(h).small());
                }
                ui.end_row();
                for d in devices {
                    let follow = st.selected.as_ref() == Some(&d.source);
                    if ui
                        .selectable_label(follow, source_label(&d.source))
                        .on_hover_text("plot and check this device")
                        .clicked()
                    {
                        st.selected = if follow { None } else { Some(d.source.clone()) };
                        st.history.clear();
                    }
                    if d.connected {
                        ui.colored_label(pal.good, "connected");
                    } else {
                        ui.colored_label(pal.bad, "unplugged");
                    }
                    match d.link_mode {
                        Some(true) => ui.colored_label(pal.good, "yes"),
                        Some(false) => ui.colored_label(pal.warn, "no"),
                        None => ui.colored_label(pal.off, "-"),
                    };
                    ui.label(d.firmware.as_deref().unwrap_or("-"));
                    ui.label(format!("{:.0}", d.samples_per_s));
                    ui.label(
                        d.round_trip_ms
                            .map_or("-".into(), |ms| format!("{ms:.1} ms")),
                    );
                    match &d.last_error {
                        Some(e) => ui.colored_label(pal.bad, e),
                        None => ui.label("-"),
                    };
                    ui.end_row();
                }
            });
    }
    ui.separator();

    // ---------------------------------------------------- live sticks
    let dev = followed(devices, &st.selected, pilot);
    let last = dev.and_then(|d| d.last.clone());
    let status = bridge::pilot_status(link);
    // no device sample: show what the controller firmware got (keyboard flight)
    let (s, held, from) = match (&last, &status) {
        (Some(l), _) => (
            sticks_array(l),
            l.buttons,
            dev.map(|d| source_label(&d.source)),
        ),
        (None, Some(p)) => (
            [
                p.sticks.left_x,
                p.sticks.left_y,
                p.sticks.right_x,
                p.sticks.right_y,
            ],
            p.buttons,
            Some("controller firmware input".to_string()),
        ),
        (None, None) => ([0; 4], 0, None),
    };
    ui.label(
        egui::RichText::new(format!(
            "Live sticks{}",
            from.map_or(String::new(), |f| format!(": {f}"))
        ))
        .strong(),
    );
    let now = st.epoch.elapsed().as_secs_f64();
    let window = -st.history.window();
    Plot::new("sticks")
        .height(140.0)
        .include_y(-100.0)
        .include_y(100.0)
        .include_x(window)
        .include_x(0.0)
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .legend(egui_plot::Legend::default())
        .show(ui, |plot| {
            for (axis, name) in AXIS_NAMES.iter().enumerate() {
                let pts = PlotPoints::from(st.history.axis_points(axis, now));
                plot.line(Line::new(*name, pts).color(pal.axes[axis]).width(2.0));
            }
        });
    ui.horizontal(|ui| {
        stick_box(ui, pal, s[0], s[1], "left: throttle, yaw");
        ui.add_space(8.0);
        stick_box(ui, pal, s[2], s[3], "right: pitch, roll");
        ui.add_space(8.0);
        ui.vertical(|ui| {
            ui.label("Buttons");
            for row in [&SHOULDERS[..], &DPAD[..], &FACE[..]] {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    for &(bit, name) in row {
                        light(ui, pal, held & bit != 0, name);
                    }
                });
            }
            ui.monospace(format!("raw 0x{held:04X}"));
        });
    });

    // ---------------------------------------------------- latency
    ui.label(egui::RichText::new("Latency").strong());
    let radio = bridge::link_stats(link);
    let age = last.as_ref().map(|l| l.at.elapsed().as_secs_f64() * 1000.0);
    let ms = |v: Option<f64>| v.map_or("-".to_string(), |v| format!("{v:.1} ms"));
    egui::Grid::new("latency")
        .num_columns(2)
        .spacing([12.0, 2.0])
        .show(ui, |ui| {
            ui.label("sample age (device read to this frame)");
            ui.label(ms(age));
            ui.end_row();
            ui.label("controller round trip (USB request to reply)");
            ui.label(ms(dev.and_then(|d| d.round_trip_ms)));
            ui.end_row();
            ui.label("input to radio (controller firmware)");
            ui.label(ms(status.as_ref().and_then(|p| p.input_to_radio_ms)));
            ui.end_row();
            ui.label("emulated radio: command delay");
            ui.label(ms(radio.as_ref().map(|r| r.command_delay_ms)));
            ui.end_row();
        });
    ui.label(
        egui::RichText::new(
            "samples go to the physics on the device thread, without waiting for a frame",
        )
        .small(),
    );
    ui.separator();

    // ---------------------------------------------------- centre and extent
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("Centre-and-extent check").strong());
        match st.check.phase {
            Phase::Idle => {
                if ui
                    .add_enabled(dev.is_some(), egui::Button::new("Start"))
                    .clicked()
                {
                    st.check.start();
                }
            }
            _ => {
                if ui.button("Stop").clicked() {
                    st.check.stop();
                }
                if ui.button("Restart").clicked() {
                    st.check.start();
                }
            }
        }
    });
    let e = st.check.expect;
    ui.label(match st.check.phase {
        Phase::Idle => format!(
            "Hands off the sticks, then Start. Passes when every axis rests at {} and reaches {} and {} \
             (the real controller does, docs/hardware-notes.md).",
            e.centre, e.min, e.max
        ),
        Phase::Centring => "Hands off: recording the centre...".into(),
        Phase::Travel => "Now move both sticks all the way round, to every edge.".into(),
    });
    if st.check.axes[0].rest_n > 0 {
        if st.check.passed() {
            ui.colored_label(
                pal.good,
                format!(
                    "PASS: every axis rests at {} and reaches {} and {}",
                    e.centre, e.min, e.max
                ),
            );
        } else if st.check.phase == Phase::Idle {
            ui.colored_label(pal.bad, "FAIL: see the axes below");
        }
    }
    egui::Grid::new("extent")
        .num_columns(6)
        .striped(true)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            for h in ["axis", "centre", "jitter", "min", "max", "result"] {
                ui.label(egui::RichText::new(h).small());
            }
            ui.end_row();
            for (i, name) in AXIS_NAMES.iter().enumerate() {
                let a = st.check.axes[i];
                let v = st.check.verdict(i);
                ui.label(*name);
                ui.label(a.centre().map_or("-".into(), |c| format!("{c:+.1}")));
                ui.label(a.jitter().map_or("-".into(), |j| j.to_string()));
                ui.label(if a.rest_n > 0 {
                    a.min.to_string()
                } else {
                    "-".into()
                });
                ui.label(if a.rest_n > 0 {
                    a.max.to_string()
                } else {
                    "-".into()
                });
                if a.rest_n == 0 {
                    ui.colored_label(pal.off, "-");
                } else if v.pass() {
                    ui.colored_label(pal.good, "PASS");
                } else {
                    let mut why = Vec::new();
                    if !v.centre_ok {
                        why.push("centre");
                    }
                    if !v.reaches_min {
                        why.push("min");
                    }
                    if !v.reaches_max {
                        why.push("max");
                    }
                    let colour = if st.check.phase == Phase::Idle {
                        pal.bad
                    } else {
                        pal.warn
                    };
                    ui.colored_label(colour, format!("not yet: {}", why.join(", ")));
                }
                ui.end_row();
            }
        });
    ui.separator();

    // ---------------------------------------------------- pilot status
    ui.label(egui::RichText::new("Controller firmware (emulated)").strong());
    let snap = link.latest;
    egui::Grid::new("pilot")
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.label("speed level");
            ui.label(
                status
                    .as_ref()
                    .map(|p| p.speed_level)
                    .or(snap.map(|s| s.speed_level))
                    .map_or("-".into(), |l| format!("S{l}")),
            );
            ui.end_row();
            ui.label("trim (roll, pitch)");
            ui.label(
                status
                    .as_ref()
                    .map(|p| p.trim)
                    .or(snap.map(|s| (s.trim.roll, s.trim.pitch)))
                    .map_or("-".into(), |(r, p)| format!("{r:+}, {p:+}")),
            );
            ui.end_row();
            ui.label("gesture");
            ui.label(
                status
                    .as_ref()
                    .and_then(|p| p.gesture.clone())
                    .unwrap_or("-".into()),
            );
            ui.end_row();
            ui.label("last action");
            ui.label(
                status
                    .as_ref()
                    .and_then(|p| p.last_action.clone())
                    .unwrap_or("-".into()),
            );
            ui.end_row();
            ui.label("fed by");
            ui.label(
                status
                    .as_ref()
                    .and_then(|p| p.source.as_ref())
                    .map_or("-".into(), |s| format!("{s:?}")),
            );
            ui.end_row();
            ui.label("inputs/s");
            ui.label(
                status
                    .as_ref()
                    .map_or("-".into(), |p| format!("{:.0}", p.inputs_per_s)),
            );
            ui.end_row();
            ui.label("sending Control packets");
            ui.label(
                status
                    .as_ref()
                    .map_or("-", |p| if p.transmitting { "yes" } else { "no" }),
            );
            ui.end_row();
            ui.label("signal");
            if status.as_ref().is_some_and(|p| p.lost_signal) {
                ui.colored_label(pal.bad, "LOST (pilot device went away in flight)");
            } else {
                ui.label("ok");
            }
            ui.end_row();
        });
    if status.as_ref().is_some_and(|p| p.link_mode) {
        ui.colored_label(
            pal.info,
            "the emulated controller is in LINK mode: a script flies, not the pilot",
        );
    }
}
