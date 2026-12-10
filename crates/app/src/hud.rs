//! match view and training view overlays, and the banners. owner: core (B1)
//!
//! match view: only the timer and the score, like a real match (both are
//! placeholders until M5 brings the match flow). training view: everything a
//! pilot practising wants to see. banners sit on top in every state.

use crate::camera::CameraRig;
use crate::pilot_input::{PilotEcho, SimClock};
use crate::shared::{AppState, Banners, FlightView, Severity};
use crate::sim_link::{InputSource, SimLink};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, EguiPrimaryContextPass, egui};
use sim_core::{FlightState, Snapshot};

pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            EguiPrimaryContextPass,
            (
                draw_flight_hud.run_if(in_state(AppState::Flying)),
                draw_banners,
            )
                .chain(),
        );
    }
}

/// what the slow motion indicator says, None at normal speed
pub fn time_label(clock: &SimClock) -> Option<String> {
    if clock.paused {
        Some("PAUSED".into())
    } else if (clock.speed - 1.0).abs() > 1e-9 {
        Some(format!("SLOW MOTION {}x", clock.speed))
    } else {
        None
    }
}

/// estimated minus true position, m (sim frame x, y, z)
pub fn drift(s: &Snapshot) -> [f64; 3] {
    let e = s.estimate.position;
    let t = s.truth.position;
    [e.x - t.x, e.y - t.y, e.z - t.z]
}

/// horizontal and vertical speed, m/s
pub fn speeds(s: &Snapshot) -> (f64, f64) {
    let v = s.truth.velocity;
    (v.x.hypot(v.y), v.z)
}

pub fn flight_state_name(f: FlightState) -> &'static str {
    match f {
        FlightState::Ready => "Ready",
        FlightState::Start => "Start",
        FlightState::TakeOff => "Take off",
        FlightState::Flight => "Flight",
        FlightState::Landing => "Landing",
        FlightState::Flip => "Flip",
        FlightState::Reverse => "Reverse",
        FlightState::Stop => "Stop",
        FlightState::Accident => "Accident",
        FlightState::Error => "Error",
    }
}

/// a range sensor reading from Snapshot::sensors: metres, or the timeout
/// (the drone reports 9999 mm)
pub fn range_reading_text(m: Option<f64>, timeout_mm: f64) -> String {
    match m {
        Some(d) => format!("{d:.2} m"),
        None => format!("timeout ({timeout_mm:.0} mm)"),
    }
}

/// air moving past the drone below this is shown as still, m/s
const STILL_AIR: f64 = 0.005;

/// the sensor rows of the training view, from what the sensors read last
pub fn sensor_rows(s: &Snapshot, timeout_mm: f64) -> Vec<(&'static str, String)> {
    let r = &s.sensors;
    let landed = s.flight_state == FlightState::Ready;
    let bottom = match r.bottom_range_m {
        Some(d) if landed && d == 0.0 => "0.00 m (off while landed)".to_string(),
        other => range_reading_text(other, timeout_mm),
    };
    let flow = r.flow_velocity;
    let mut rows = vec![
        (
            "Front range",
            range_reading_text(r.front_range_m, timeout_mm),
        ),
        ("Bottom range", bottom),
        (
            "Optical flow",
            format!(
                "quality {:.0} %  ({:.2} m/s)",
                r.flow_quality * 100.0,
                flow.x.hypot(flow.y)
            ),
        ),
        ("Pressure", format!("{:.3} kPa", r.pressure_pa / 1000.0)),
        ("Drone temp", format!("{:.1} °C", r.drone_temperature_c)),
    ];
    let w = s.wind;
    if w.norm() > STILL_AIR {
        let toward = w.y.atan2(w.x).to_degrees().rem_euclid(360.0);
        rows.push((
            "Air at drone",
            format!("{:.2} m/s toward {toward:.0}°", w.norm()),
        ));
    }
    if let Some(c) = &r.colors {
        rows.push((
            "Colours",
            format!("front {}, back {}", c.class[0].name(), c.class[1].name()),
        ));
    }
    rows
}

/// packets that got through, % (None before any)
pub fn delivered_percent(sent: u64, lost: u64) -> Option<f64> {
    (sent > 0).then(|| 100.0 * sent.saturating_sub(lost) as f64 / sent as f64)
}

/// the link quality line: commands through, replies through, delays
pub fn link_text(l: &crate::sim_link::LinkStats) -> String {
    let pct = |v: Option<f64>| v.map_or("--".to_string(), |p| format!("{p:.0} %"));
    let mut s = format!(
        "commands {}  replies {}  delay {:.1} ms",
        pct(delivered_percent(l.packets, l.drops)),
        pct(delivered_percent(l.answered, l.lost_replies)),
        l.command_delay_ms
    );
    if let Some(rt) = l.recent_round_trip_ms {
        s.push_str(&format!("  rtt {rt:.1} ms"));
    }
    s
}

fn severity_style(s: Severity) -> (egui::Color32, egui::Color32, &'static str) {
    // colourblind-safe: the word says it too, colours from the okabe-ito set
    match s {
        Severity::Danger => (
            egui::Color32::from_rgb(213, 94, 0),
            egui::Color32::WHITE,
            "DANGER",
        ),
        Severity::Warning => (
            egui::Color32::from_rgb(230, 159, 0),
            egui::Color32::BLACK,
            "WARNING",
        ),
        Severity::Info => (
            egui::Color32::from_rgb(0, 114, 178),
            egui::Color32::WHITE,
            "INFO",
        ),
    }
}

fn draw_banners(mut contexts: EguiContexts, banners: Res<Banners>) -> Result {
    if banners.active.is_empty() {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    egui::Area::new(egui::Id::new("banners"))
        .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 8.0))
        .order(egui::Order::Foreground)
        .interactable(false)
        .show(ctx, |ui| {
            // danger first
            let mut list: Vec<_> = banners.active.iter().collect();
            list.sort_by_key(|b| match b.severity {
                Severity::Danger => 0,
                Severity::Warning => 1,
                Severity::Info => 2,
            });
            for b in list {
                let (fill, text, word) = severity_style(b.severity);
                egui::Frame::new()
                    .fill(fill)
                    .corner_radius(6.0)
                    .inner_margin(egui::Margin::symmetric(14, 8))
                    .show(ui, |ui| {
                        ui.set_max_width(720.0);
                        ui.label(
                            egui::RichText::new(format!("{word}: {}", b.text))
                                .color(text)
                                .strong()
                                .size(17.0),
                        );
                    });
                ui.add_space(4.0);
            }
        });
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn draw_flight_hud(
    mut contexts: EguiContexts,
    view: Res<FlightView>,
    link: Res<SimLink>,
    clock: Res<SimClock>,
    rig: Res<CameraRig>,
    echo: Res<PilotEcho>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let panel = egui::Frame::new()
        .fill(egui::Color32::from_black_alpha(170))
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(10));
    match *view {
        FlightView::Match => {
            egui::Area::new(egui::Id::new("match"))
                .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 70.0))
                .interactable(false)
                .show(ctx, |ui| {
                    panel.show(ui, |ui| {
                        ui.horizontal(|ui| {
                            // M5 brings the match timer and scoring
                            ui.label(
                                egui::RichText::new("1:30")
                                    .monospace()
                                    .size(40.0)
                                    .color(egui::Color32::WHITE),
                            );
                            ui.add_space(24.0);
                            ui.label(
                                egui::RichText::new("Score 0")
                                    .size(28.0)
                                    .color(egui::Color32::WHITE),
                            );
                        });
                    });
                });
        }
        FlightView::Training => {
            egui::Area::new(egui::Id::new("training"))
                .anchor(egui::Align2::LEFT_TOP, egui::vec2(10.0, 10.0))
                .interactable(false)
                .show(ctx, |ui| {
                    panel.show(ui, |ui| training_panel(ui, &link, &echo));
                });
        }
    }
    // bottom left: camera, pilot device, time
    egui::Area::new(egui::Id::new("status"))
        .anchor(egui::Align2::LEFT_BOTTOM, egui::vec2(10.0, -10.0))
        .interactable(false)
        .show(ctx, |ui| {
            panel.show(ui, |ui| {
                let dev = link
                    .active_pilot()
                    .map_or("none".to_string(), |s| source_label(&s));
                let mut line = format!("{}  |  pilot: {dev}", rig.kind.label());
                if link.script_connected() {
                    line.push_str("  |  script connected");
                }
                ui.label(egui::RichText::new(line).color(egui::Color32::LIGHT_GRAY));
            });
        });
    if let Some(t) = time_label(&clock) {
        egui::Area::new(egui::Id::new("time"))
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, -120.0))
            .interactable(false)
            .show(ctx, |ui| {
                panel.show(ui, |ui| {
                    ui.label(
                        egui::RichText::new(t)
                            .size(30.0)
                            .strong()
                            .color(egui::Color32::from_rgb(240, 228, 66)),
                    );
                });
            });
    }
    Ok(())
}

fn source_label(s: &InputSource) -> String {
    match s {
        InputSource::Controller { port } => format!("controller {port}"),
        InputSource::Gamepad { id, name } => format!("gamepad {id} ({name})"),
        InputSource::Keyboard => "keyboard".into(),
    }
}

fn training_panel(ui: &mut egui::Ui, link: &SimLink, echo: &PilotEcho) {
    let white = egui::Color32::WHITE;
    let Some(s) = &link.latest else {
        ui.label(egui::RichText::new("simulator not running").color(white));
        return;
    };
    let status = link.pilot_status();
    let timeout_mm = link.profile.sensors.range_timeout_reading;
    let (h_speed, v_speed) = speeds(s);
    let d = drift(s);
    let e = s.estimate.position;
    let t = s.truth.position;
    let link_text = link
        .link_stats()
        .map_or("n/a".to_string(), |l| link_text(&l));
    let mut rows: Vec<(&str, String)> = vec![
        (
            "Battery",
            format!("{:.0} %  ({:.2} V)", s.battery.percent, s.battery.voltage),
        ),
        ("Speed level", format!("S{}", s.speed_level)),
        (
            "Flight state",
            flight_state_name(s.flight_state).to_string(),
        ),
        (
            "Height",
            format!("{:.2} m  (estimate {:.2} m)", s.height, s.estimate.height),
        ),
        (
            "Speed",
            format!("{h_speed:.2} m/s  (vertical {v_speed:+.2} m/s)"),
        ),
        ("Link", link_text),
        (
            "True position",
            format!("x {:+.2}  y {:+.2}  z {:.2}", t.x, t.y, t.z),
        ),
        (
            "Estimated",
            format!("x {:+.2}  y {:+.2}  z {:.2}", e.x, e.y, e.z),
        ),
        (
            "Drift",
            format!(
                "{:.1} cm",
                100.0 * (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
            ),
        ),
    ];
    // what the sensors read (what a script sees), after the flight rows
    let at = rows
        .iter()
        .position(|r| r.0 == "Link")
        .unwrap_or(rows.len());
    rows.splice(at..at, sensor_rows(s, timeout_mm));
    egui::Grid::new("training-grid")
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            for (k, v) in rows {
                ui.label(egui::RichText::new(k).color(egui::Color32::LIGHT_GRAY));
                ui.label(egui::RichText::new(v).color(white).monospace());
                ui.end_row();
            }
            if let Some(p) = &status {
                if let Some(g) = &p.gesture {
                    ui.label(egui::RichText::new("Gesture").color(egui::Color32::LIGHT_GRAY));
                    ui.label(egui::RichText::new(g).color(white));
                    ui.end_row();
                }
                if let Some(a) = &p.last_action {
                    ui.label(egui::RichText::new("Last action").color(egui::Color32::LIGHT_GRAY));
                    ui.label(egui::RichText::new(a).color(white));
                    ui.end_row();
                }
            }
        });
    ui.add_space(6.0);
    ui.horizontal(|ui| {
        stick_box(ui, echo.sticks.left_x, echo.sticks.left_y, "throttle / yaw");
        ui.add_space(8.0);
        stick_box(ui, echo.sticks.right_x, echo.sticks.right_y, "pitch / roll");
    });
    ui.label(
        egui::RichText::new(format!(
            "buttons: {}",
            crate::sim_link::buttons::describe(echo.buttons)
        ))
        .color(egui::Color32::LIGHT_GRAY),
    );
}

const STICK_BOX_PX: f32 = 70.0;
const STICK_MAX: f32 = 100.0;

fn stick_box(ui: &mut egui::Ui, x: i8, y: i8, label: &str) {
    ui.vertical(|ui| {
        let (rect, painter) = {
            let (resp, painter) =
                ui.allocate_painter(egui::vec2(STICK_BOX_PX, STICK_BOX_PX), egui::Sense::hover());
            (resp.rect, painter)
        };
        painter.rect_filled(rect, 4.0, egui::Color32::from_black_alpha(120));
        painter.rect_stroke(
            rect,
            4.0,
            egui::Stroke::new(1.0, egui::Color32::GRAY),
            egui::StrokeKind::Inside,
        );
        let c = rect.center();
        painter.line_segment(
            [egui::pos2(rect.left(), c.y), egui::pos2(rect.right(), c.y)],
            egui::Stroke::new(1.0, egui::Color32::DARK_GRAY),
        );
        painter.line_segment(
            [egui::pos2(c.x, rect.top()), egui::pos2(c.x, rect.bottom())],
            egui::Stroke::new(1.0, egui::Color32::DARK_GRAY),
        );
        let half = STICK_BOX_PX / 2.0 - 5.0;
        let p = egui::pos2(
            c.x + f32::from(x) / STICK_MAX * half,
            c.y - f32::from(y) / STICK_MAX * half,
        );
        painter.circle_filled(p, 5.0, egui::Color32::from_rgb(86, 180, 233));
        ui.label(
            egui::RichText::new(label)
                .small()
                .color(egui::Color32::LIGHT_GRAY),
        );
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_time_label_shows_pause_and_slow_motion_only() {
        let mut c = SimClock::default();
        assert_eq!(time_label(&c), None);
        c.speed = 0.25;
        assert_eq!(time_label(&c).as_deref(), Some("SLOW MOTION 0.25x"));
        c.paused = true;
        assert_eq!(time_label(&c).as_deref(), Some("PAUSED"));
    }

    #[test]
    fn drift_and_speed_come_from_the_snapshot() {
        let mut s = sim_core::Sim::new(
            &sim_core::Profile::cde_default(),
            sim_core::Environment::ideal(),
            1,
        )
        .snapshot();
        s.truth.position = sim_core::Vec3::new(1.0, 2.0, 0.5);
        s.estimate.position = sim_core::Vec3::new(1.1, 1.9, 0.5);
        s.truth.velocity = sim_core::Vec3::new(3.0, 4.0, -1.0);
        let d = drift(&s);
        assert!((d[0] - 0.1).abs() < 1e-9 && (d[1] + 0.1).abs() < 1e-9);
        assert_eq!(speeds(&s), (5.0, -1.0));
    }

    #[test]
    fn delivered_share() {
        assert_eq!(delivered_percent(0, 0), None);
        assert_eq!(delivered_percent(200, 50), Some(75.0));
        assert_eq!(delivered_percent(10, 20), Some(0.0));
    }

    fn snapshot() -> Snapshot {
        sim_core::Sim::new(
            &sim_core::Profile::cde_default(),
            sim_core::Environment::ideal(),
            1,
        )
        .snapshot()
    }

    #[test]
    fn range_readings_show_the_timeout() {
        assert_eq!(range_reading_text(Some(0.534), 9999.0), "0.53 m");
        assert_eq!(range_reading_text(None, 9999.0), "timeout (9999 mm)");
        assert_eq!(range_reading_text(Some(0.0), 9999.0), "0.00 m");
    }

    #[test]
    fn sensor_rows_come_from_the_sensor_readings() {
        let mut s = snapshot();
        s.sensors.front_range_m = None;
        s.sensors.bottom_range_m = Some(0.0);
        s.sensors.flow_quality = 0.823;
        s.sensors.pressure_pa = 101_325.0;
        s.sensors.drone_temperature_c = 27.34;
        s.flight_state = FlightState::Ready;
        let rows = sensor_rows(&s, 9999.0);
        let get = |k: &str| {
            rows.iter()
                .find(|r| r.0 == k)
                .map(|r| r.1.clone())
                .unwrap_or_default()
        };
        assert_eq!(get("Front range"), "timeout (9999 mm)");
        assert!(
            get("Bottom range").starts_with("0.00 m") && get("Bottom range").contains("landed")
        );
        assert!(
            get("Optical flow").contains("82 %"),
            "{}",
            get("Optical flow")
        );
        assert_eq!(get("Pressure"), "101.325 kPa");
        assert_eq!(get("Drone temp"), "27.3 °C");
        // in the air the bottom range is a plain reading and colours go away
        s.flight_state = FlightState::Flight;
        s.sensors.bottom_range_m = Some(0.5);
        s.sensors.colors = None;
        let rows = sensor_rows(&s, 9999.0);
        assert!(
            rows.iter()
                .any(|r| r.0 == "Bottom range" && r.1 == "0.50 m")
        );
        assert!(rows.iter().all(|r| r.0 != "Colours"));
    }

    #[test]
    fn landed_colour_readings_name_both_sensors() {
        let mut s = snapshot();
        s.flight_state = FlightState::Ready;
        s.sensors.colors = Some(sim_core::ColorReading {
            hsvl: [[0, 0, 0, 0]; 2],
            class: [sim_core::ColorClass::Red, sim_core::ColorClass::Blue],
        });
        let rows = sensor_rows(&s, 9999.0);
        let c = rows.iter().find(|r| r.0 == "Colours").unwrap();
        assert!(c.1.contains("front") && c.1.contains("back"), "{}", c.1);
    }
}
