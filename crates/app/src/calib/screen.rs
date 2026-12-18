//! the calibration screen's egui: four pages in one window over the main
//! menu. "Sessions and fit": the session list, a session's details, the
//! base profile, groups and seed, Fit with a progress bar and Cancel.
//! "Results": metrics with pass or fail, group costs, the parameter table,
//! captures, warnings, the overlay plot with a segment picker (holdout
//! segments marked) and saving. "Set by hand": values the team measured
//! typed in over a base profile, any other value by key, saving. "Drone
//! profile": the picker the sim flies with, import and export, the team
//! average and the firmware checks

use super::results::{self, OverlayFilter, Verdict};
use super::{Calib, Message, ResultsView, Tab, sessions, worker};
use crate::settings::Settings;
use crate::shared::AppState;
use crate::sim_link::SimLink;
use crate::ui::{Palette, palette_of};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use calibration::groups::GroupId;
use calibration::hand::HAND_PARAMS;
use calibration::profile_out::firmware_mismatch;
use sim_core::profile::Source;

/// space kept free around the window, points
const MARGIN: f32 = 24.0;
const MIN_SIZE: egui::Vec2 = egui::vec2(900.0, 560.0);
const TAB_TEXT: f32 = 17.0;
/// share of the page height the session list may take
const LIST_SHARE: f32 = 0.40;
/// share of the results' right column the plot takes
const PLOT_SHARE: f32 = 0.55;
const PATH_BOX_WIDTH: f32 = 460.0;
const NAME_BOX_WIDTH: f32 = 240.0;
/// the base profile's trace: a neutral grey, dashed, light enough to show on
/// the plot's dark background (the palette's `off` grey doesn't)
const SIM_BEFORE: egui::Color32 = egui::Color32::from_gray(165);
/// the profile list's drone description column, points (longer text is
/// cut, the whole text shows on hover)
const DRONE_COLUMN: f32 = 360.0;
/// the advanced value list's height on the "Set by hand" page, points
const ADVANCED_HEIGHT: f32 = 240.0;
/// the advanced list's value boxes, points (wide enough for the 21-number
/// voltage curve to show most of it; the box scrolls for the rest)
const VALUE_BOX_WIDTH: f32 = 360.0;
/// drag steps per full range of a measured value
const DRAG_STEPS: f64 = 400.0;

pub fn draw(
    mut contexts: EguiContexts,
    state: Res<State<AppState>>,
    mut calib: ResMut<Calib>,
    mut settings: ResMut<Settings>,
    link: Res<SimLink>,
) -> Result {
    if *state.get() != AppState::Menu || !calib.open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let pal = palette_of(&settings);
    let rect = ctx.content_rect();
    let size = (rect.size() - egui::vec2(2.0 * MARGIN, 2.0 * MARGIN + 30.0)).max(MIN_SIZE);
    let c = &mut *calib;
    egui::Window::new("Calibration")
        .id(egui::Id::new("calibration-screen"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .fixed_size(size)
        .show(ctx, |ui| {
            // a whole screen, not a box that grows with its content
            ui.set_min_size(size);
            ui.horizontal(|ui| {
                for (tab, label) in [
                    (Tab::Sessions, "Sessions and fit"),
                    (Tab::Results, "Results"),
                    (Tab::Hand, "Set by hand"),
                    (Tab::Profiles, "Drone profile"),
                ] {
                    ui.selectable_value(&mut c.tab, tab, egui::RichText::new(label).size(TAB_TEXT));
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Back to the menu (Esc)").clicked() {
                        c.open = false;
                    }
                    ui.label(format!("The simulator flies: {}", link.profile.meta.name));
                });
            });
            ui.separator();
            match c.tab {
                Tab::Sessions => sessions_page(ui, c, &mut settings, &link, &pal),
                Tab::Results => results_page(ui, c, &pal),
                Tab::Hand => hand_page(ui, c, &pal),
                Tab::Profiles => profiles_page(ui, c, &settings, &link, &pal),
            }
        });
    Ok(())
}

fn message(ui: &mut egui::Ui, m: &Message, pal: &Palette) {
    if let Some((bad, text)) = m {
        let colour = if *bad { pal.bad } else { pal.good };
        ui.add(egui::Label::new(egui::RichText::new(sentence(text)).color(colour)).wrap());
    }
}

/// messages are built lowercase (they're logged too); shown as a sentence
fn sentence(text: &str) -> String {
    let mut c = text.chars();
    match c.next() {
        Some(first) => first.to_uppercase().chain(c).collect(),
        None => String::new(),
    }
}

fn heading(ui: &mut egui::Ui, text: &str) {
    ui.add_space(4.0);
    ui.label(egui::RichText::new(text).strong().size(16.0));
}

fn verdict_text(v: Verdict, pal: &Palette) -> egui::RichText {
    let colour = match v {
        Verdict::Pass => pal.good,
        Verdict::Fail => pal.bad,
        Verdict::NoData => pal.off,
    };
    egui::RichText::new(v.word()).strong().color(colour)
}

// ---------------------------------------------------------------- sessions

fn sessions_page(
    ui: &mut egui::Ui,
    c: &mut Calib,
    settings: &mut Settings,
    link: &SimLink,
    pal: &Palette,
) {
    ui.horizontal_wrapped(|ui| {
        ui.label("Session folders:");
        for (dir, origin) in c.roots(settings) {
            ui.label(
                egui::RichText::new(format!("{} ({})", dir.display(), origin.label())).small(),
            );
        }
    });
    let mut add = false;
    let mut rescan = false;
    ui.horizontal(|ui| {
        ui.label("Add a folder:");
        let r = ui.add(
            egui::TextEdit::singleline(&mut c.path_box)
                .desired_width(PATH_BOX_WIDTH)
                .hint_text("a session folder, or a folder of sessions"),
        );
        add = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        add |= ui.button("Add").clicked();
        rescan = ui.button("Rescan").clicked();
        ui.label(format!(
            "{} sessions, {} ticked for the fit",
            c.sessions.len(),
            c.selected.len()
        ));
    });
    if add {
        c.add_path(settings);
    }
    if rescan {
        c.refresh(settings);
    }
    message(ui, &c.sessions_message, pal);

    let list_h = (ui.available_height() * LIST_SHARE).max(120.0);
    let mut toggles: Vec<(std::path::PathBuf, bool)> = Vec::new();
    let mut show = None;
    egui::ScrollArea::vertical()
        .id_salt("calib-sessions")
        .max_height(list_h)
        .auto_shrink([false, true])
        .show(ui, |ui| {
            if c.sessions.is_empty() {
                ui.label(
                    "No sessions yet. Record one with `codrone-sim record` (docs/recording.md), \
                     or add a folder above.",
                );
                return;
            }
            egui::Grid::new("calib-session-grid")
                .striped(true)
                .num_columns(10)
                .show(ui, |ui| {
                    for h in [
                        "Fit", "Drone", "Date", "Source", "Firmware", "Phases", "Segments",
                        "Captures", "Truth", "Found in",
                    ] {
                        ui.label(egui::RichText::new(h).strong());
                    }
                    ui.end_row();
                    for e in &c.sessions {
                        let mut on = c.selected.contains(&e.dir);
                        let usable = e.error.is_none();
                        if ui
                            .add_enabled(usable, egui::Checkbox::without_text(&mut on))
                            .changed()
                        {
                            toggles.push((e.dir.clone(), on));
                        }
                        let s = e.summary();
                        let shown = c.shown.as_ref() == Some(&e.dir);
                        if ui
                            .selectable_label(shown, &s.drone)
                            .on_hover_text(e.dir.display().to_string())
                            .clicked()
                        {
                            show = Some(e.dir.clone());
                        }
                        match &e.error {
                            Some(err) => {
                                ui.colored_label(pal.bad, "doesn't load")
                                    .on_hover_text(err.as_str());
                                // the rest of the summary columns stay empty
                                for _ in 0..6 {
                                    ui.label("");
                                }
                            }
                            None => {
                                ui.label(s.date);
                                ui.label(s.source);
                                let mismatch = e
                                    .meta
                                    .as_ref()
                                    .and_then(|m| firmware_mismatch(&link.profile, m));
                                match mismatch {
                                    Some(w) => {
                                        ui.colored_label(
                                            pal.warn,
                                            format!("{} (differs)", s.firmware),
                                        )
                                        .on_hover_text(w);
                                    }
                                    None => {
                                        ui.label(s.firmware);
                                    }
                                }
                                ui.label(s.phases);
                                ui.label(s.segments);
                                ui.label(s.captures);
                                ui.label(s.truth);
                            }
                        }
                        ui.label(e.origin.label());
                        ui.end_row();
                    }
                });
        });
    for (dir, on) in toggles {
        if on {
            c.selected.insert(dir);
        } else {
            c.selected.remove(&dir);
        }
    }
    if let Some(d) = show {
        c.shown = Some(d);
    }
    ui.separator();
    ui.columns(2, |cols| {
        session_details(&mut cols[0], c, link, pal);
        fit_setup(&mut cols[1], c, settings, pal);
    });
}

fn session_details(ui: &mut egui::Ui, c: &Calib, link: &SimLink, pal: &Palette) {
    heading(ui, "Session");
    let Some(e) = c
        .shown
        .as_ref()
        .and_then(|d| c.sessions.iter().find(|e| &e.dir == d))
    else {
        ui.label("Click a drone name in the list for the session's details.");
        return;
    };
    egui::ScrollArea::vertical()
        .id_salt("calib-session-details")
        .auto_shrink([false, true])
        .show(ui, |ui| {
            ui.add(egui::Label::new(e.dir.display().to_string()).wrap());
            if let Some(err) = &e.error {
                ui.colored_label(pal.bad, err);
                return;
            }
            let Some(m) = &e.meta else { return };
            let s = e.summary();
            egui::Grid::new("calib-session-meta")
                .num_columns(2)
                .show(ui, |ui| {
                    let mut row = |k: &str, v: String| {
                        ui.label(egui::RichText::new(k).strong());
                        ui.add(egui::Label::new(v).wrap());
                        ui.end_row();
                    };
                    let mut drone = vec![m.drone.name.clone()];
                    if !m.drone.edition.is_empty() {
                        drone.push(format!("{} edition", m.drone.edition));
                    }
                    if !m.drone.battery_id.is_empty() {
                        drone.push(format!("battery {}", m.drone.battery_id));
                    }
                    row("Drone", drone.join(", "));
                    row("Recorded", format!("{} ({})", s.date, s.source));
                    if let Some(sim) = &m.sim {
                        row(
                            "Simulated with",
                            format!("{}, {}, seed {}", sim.profile, sim.realism, sim.seed),
                        );
                    }
                    row(
                        "Firmware",
                        format!(
                            "drone {}, controller {}",
                            s.firmware,
                            sessions::firmware_text(m.drone.controller_firmware)
                        ),
                    );
                    let v = &m.venue;
                    let mut venue = vec![format!("floor {}", v.floor)];
                    if !v.lighting.is_empty() {
                        venue.push(format!("lighting {}", v.lighting));
                    }
                    if let Some(t) = v.temperature_c {
                        venue.push(format!("{t} °C"));
                    }
                    if let Some(e) = v.elevation_m {
                        venue.push(format!("{e} m elevation"));
                    }
                    row("Venue", venue.join(", "));
                    if let Some(r) = &m.routine {
                        row("Routine", format!("{} (format {})", r.name, r.format));
                    }
                    let phases: Vec<String> = m
                        .phases
                        .iter()
                        .map(|p| format!("{} ({})", p.id, p.ended))
                        .collect();
                    row("Phases", phases.join(", "));
                    row("Segments", s.segments);
                    let kinds = ["color", "range", "controller"].map(|k| {
                        format!("{k} {}", m.captures.iter().filter(|c| c.kind == k).count())
                    });
                    row("Captures", kinds.join(", "));
                    row("Truth", s.truth);
                    if !m.notes.is_empty() {
                        row("Notes", m.notes.clone());
                    }
                });
            if let Some(w) = firmware_mismatch(&link.profile, m) {
                ui.colored_label(pal.warn, w);
            }
        });
}

fn fit_setup(ui: &mut egui::Ui, c: &mut Calib, settings: &mut Settings, pal: &Palette) {
    heading(ui, "Fit");
    let running = c.worker.is_some();
    ui.add_enabled_ui(!running, |ui| {
        ui.horizontal(|ui| {
            ui.label("Base profile:");
            let mut base = c.base.clone();
            egui::ComboBox::from_id_salt("calib-base")
                .selected_text(c.base_label())
                .width(NAME_BOX_WIDTH)
                .show_ui(ui, |ui| {
                    for p in c.profiles.iter().filter(|p| p.error.is_none()) {
                        let label = format!("{} ({})", p.name, p.origin.label());
                        ui.selectable_value(&mut base, Some(p.path.clone()), label);
                    }
                });
            c.base = base;
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Groups:");
            for g in GroupId::ALL {
                let mut on = c.groups.contains(&g);
                if ui.checkbox(&mut on, g.title()).changed() {
                    if on {
                        c.groups.insert(g);
                    } else {
                        c.groups.remove(&g);
                    }
                }
            }
        });
        ui.horizontal(|ui| {
            ui.label("Seed:");
            ui.add(egui::DragValue::new(&mut c.seed).speed(1));
            ui.label("Holdout: 20 % of the segments, kept out of the fit for validation (spec).");
        });
    });
    let n = c
        .sessions
        .iter()
        .filter(|e| e.error.is_none() && c.selected.contains(&e.dir))
        .count();
    ui.horizontal(|ui| {
        let label = format!("Fit {n} session{}", if n == 1 { "" } else { "s" });
        let can = !running && n > 0 && !c.groups.is_empty();
        if ui
            .add_enabled(can, egui::Button::new(egui::RichText::new(label).strong()))
            .on_hover_text("replays the sessions through the simulator, fits the groups in order and reads the captures")
            .clicked()
            && let Err(e) = c.start_fit(settings)
        {
            c.fit_message = Some((true, e));
        }
        if let Some(w) = &c.worker {
            let text = if w.cancelling() { "Cancelling..." } else { "Cancel" };
            if ui.add_enabled(!w.cancelling(), egui::Button::new(text)).clicked() {
                w.cancel();
            }
        }
        if c.outcome.is_some() && !running && ui.button("Show results").clicked() {
            c.tab = Tab::Results;
        }
    });
    if let Some(w) = &c.worker {
        let stage = w.stage();
        ui.add(
            egui::ProgressBar::new(worker::fraction(&stage))
                .show_percentage()
                .animate(true),
        );
        ui.add(
            egui::Label::new(format!(
                "{} ({:.0} s)",
                worker::stage_text(&stage),
                w.elapsed_s()
            ))
            .wrap(),
        );
    }
    message(ui, &c.fit_message, pal);
}

// ---------------------------------------------------------------- results

/// what the results page asks for (done after drawing, which borrows the
/// outcome)
enum ResultsAction {
    SaveProfile,
    SaveReport,
}

fn results_page(ui: &mut egui::Ui, c: &mut Calib, pal: &Palette) {
    let Some(o) = &c.outcome else {
        ui.label("No results yet. Tick sessions on the first page and press Fit.");
        if let Some(w) = &c.worker {
            ui.add(egui::ProgressBar::new(worker::fraction(&w.stage())).show_percentage());
        }
        return;
    };
    let mut action = None;
    let view = &mut c.view;
    ui.columns(2, |cols| {
        egui::ScrollArea::vertical()
            .id_salt("calib-results-left")
            .auto_shrink([false, false])
            .show(&mut cols[0], |ui| results_tables(ui, o, pal));
        let ui = &mut cols[1];
        match &o.fit {
            Ok(fit) => overlays(ui, fit, view, pal),
            Err(e) => {
                heading(ui, "Overlays");
                ui.colored_label(pal.warn, format!("No flight fit: {e}"));
            }
        }
        ui.separator();
        action = save_box(ui, o, view, pal);
    });
    match action {
        Some(ResultsAction::SaveProfile) => c.save_profile(),
        Some(ResultsAction::SaveReport) => c.save_report(),
        None => {}
    }
}

fn results_tables(ui: &mut egui::Ui, o: &worker::Outcome, pal: &Palette) {
    heading(ui, "Summary");
    ui.label(format!(
        "{} session(s) from the base profile {}, {:.1} s",
        o.session_names.len(),
        o.request.base_name,
        o.seconds
    ));
    for s in &o.folders {
        ui.label(egui::RichText::new(s).small());
    }
    let (_, fw_warning) = results::sessions_firmware(&o.metas);
    if let Ok(fit) = &o.fit {
        ui.label(egui::RichText::new(results::fit_quality(fit)).strong());
        heading(ui, "Fidelity on the holdout segments");
        egui::Grid::new("calib-metrics")
            .striped(true)
            .num_columns(6)
            .show(ui, |ui| {
                for h in ["Metric", "Value", "Target", "Result", "Segments", "Note"] {
                    ui.label(egui::RichText::new(h).strong());
                }
                ui.end_row();
                for m in &fit.metrics {
                    let r = results::metric_row(m);
                    ui.label(r.name);
                    ui.label(r.value);
                    ui.label(r.target);
                    ui.label(verdict_text(r.verdict, pal));
                    ui.label(r.segments);
                    ui.add(egui::Label::new(egui::RichText::new(r.note).small()).wrap());
                    ui.end_row();
                }
            });
        heading(ui, "Groups");
        egui::Grid::new("calib-groups")
            .striped(true)
            .num_columns(5)
            .show(ui, |ui| {
                for h in [
                    "Group",
                    "Segments",
                    "Cost before -> after",
                    "Iterations",
                    "Status",
                ] {
                    ui.label(egui::RichText::new(h).strong());
                }
                ui.end_row();
                for g in &fit.groups {
                    let r = results::group_row(g);
                    ui.label(r.title);
                    ui.label(r.segments);
                    ui.label(r.cost);
                    ui.label(r.iterations);
                    if r.fitted {
                        ui.label(r.status);
                    } else {
                        ui.colored_label(pal.warn, r.status);
                    }
                    ui.end_row();
                }
            });
        heading(ui, "Parameters");
        param_grid(ui, "calib-params", &fit.params, pal);
    }
    if let Some(caps) = &o.captures {
        heading(ui, "Captures");
        if caps.checks.is_empty() && caps.params.is_empty() && caps.colors_toml.is_none() {
            ui.label("No capture windows in these sessions.");
        }
        if !caps.checks.is_empty() {
            egui::Grid::new("calib-capture-checks")
                .striped(true)
                .num_columns(4)
                .show(ui, |ui| {
                    for h in ["Check", "Value", "Result", "Note"] {
                        ui.label(egui::RichText::new(h).strong());
                    }
                    ui.end_row();
                    for m in &caps.checks {
                        let r = results::metric_row(m);
                        ui.label(r.name);
                        ui.label(r.value);
                        ui.label(verdict_text(r.verdict, pal));
                        ui.add(egui::Label::new(egui::RichText::new(r.note).small()).wrap());
                        ui.end_row();
                    }
                });
        }
        if !caps.params.is_empty() {
            ui.label("Measured parameters (saved with the profile):");
            param_grid(ui, "calib-capture-params", &caps.params, pal);
        }
        if caps.colors_toml.is_some() {
            ui.label("A colour table for this drone and lighting (saved with the report as surface-colors.toml).");
        }
    }
    let mut warnings: Vec<&str> = Vec::new();
    if let Ok(fit) = &o.fit {
        warnings.extend(fit.warnings.iter().map(String::as_str));
    }
    if let Some(caps) = &o.captures {
        warnings.extend(caps.warnings.iter().map(String::as_str));
    }
    if let Some(w) = &fw_warning {
        warnings.push(w);
    }
    heading(ui, "Warnings");
    if warnings.is_empty() {
        ui.label("None.");
    }
    for w in warnings {
        ui.add(egui::Label::new(egui::RichText::new(format!("- {w}")).color(pal.warn)).wrap());
    }
}

fn param_grid(
    ui: &mut egui::Ui,
    id: &str,
    params: &[calibration::fit::FittedParam],
    pal: &Palette,
) {
    if params.is_empty() {
        ui.label("None.");
        return;
    }
    egui::Grid::new(id)
        .striped(true)
        .num_columns(6)
        .show(ui, |ui| {
            for h in [
                "Parameter",
                "Group",
                "Before",
                "After ± σ",
                "Unit",
                "Change",
            ] {
                ui.label(egui::RichText::new(h).strong());
            }
            ui.end_row();
            for p in params {
                let r = results::param_row(p);
                ui.label(r.key).on_hover_text(&p.note);
                ui.label(egui::RichText::new(r.group).small());
                ui.label(r.before);
                if r.unidentified {
                    ui.colored_label(pal.warn, r.after).on_hover_text(
                        "? = the data doesn't pin this value down (no uncertainty estimate)",
                    );
                } else {
                    ui.label(r.after);
                }
                ui.label(r.unit);
                ui.label(r.change);
                ui.end_row();
            }
        });
}

fn overlays(
    ui: &mut egui::Ui,
    fit: &calibration::fit::FitResult,
    view: &mut ResultsView,
    pal: &Palette,
) {
    heading(ui, "Overlays: measured and simulated");
    if fit.overlays.is_empty() {
        ui.label("The fit returned no overlays.");
        return;
    }
    ui.horizontal(|ui| {
        for (f, label) in [
            (OverlayFilter::All, "all"),
            (OverlayFilter::Fit, "fit segments"),
            (OverlayFilter::Holdout, "holdout"),
        ] {
            let n = results::overlay_indices(&fit.overlays, f).len();
            ui.radio_value(&mut view.filter, f, format!("{label} ({n})"));
        }
    });
    let shown = results::overlay_indices(&fit.overlays, view.filter);
    if view.overlay.is_none_or(|i| !shown.contains(&i)) {
        view.overlay = shown.first().copied();
    }
    let selected = view
        .overlay
        .and_then(|i| fit.overlays.get(i))
        .map_or_else(|| "-".to_string(), results::overlay_label);
    egui::ComboBox::from_id_salt("calib-overlay-pick")
        .selected_text(selected)
        .width(ui.available_width() - 20.0)
        .height(400.0)
        .show_ui(ui, |ui| {
            for i in &shown {
                let o = &fit.overlays[*i];
                let text = egui::RichText::new(results::overlay_label(o));
                let text = if o.holdout {
                    text.color(pal.info)
                } else {
                    text
                };
                ui.selectable_value(&mut view.overlay, Some(*i), text);
            }
        });
    let Some(o) = view.overlay.and_then(|i| fit.overlays.get(i)) else {
        return;
    };
    if o.holdout {
        ui.colored_label(
            pal.info,
            "HOLDOUT segment: validation only, the fit never saw it.",
        );
    } else {
        ui.label("Fit segment: the fit tuned the parameters on it.");
    }
    let h = (ui.available_height() * PLOT_SHARE).max(160.0);
    let line = |name: &str, pts: &[[f64; 2]]| {
        egui_plot::Line::new(name.to_string(), egui_plot::PlotPoints::from(pts.to_vec()))
    };
    egui_plot::Plot::new("calib-overlay-plot")
        .height(h)
        .legend(egui_plot::Legend::default())
        .x_axis_label("s from the segment start")
        .y_axis_label(format!("{} ({})", o.signal, o.unit))
        .show(ui, |plot| {
            plot.line(
                line("sim before", &o.sim_before)
                    .color(SIM_BEFORE)
                    .style(egui_plot::LineStyle::dashed_loose()),
            );
            plot.line(line("measured", &o.real).color(pal.axes[1]).width(2.0));
            plot.line(
                line("sim after", &o.sim_after)
                    .color(pal.axes[0])
                    .width(2.0),
            );
        });
}

fn save_box(
    ui: &mut egui::Ui,
    o: &worker::Outcome,
    view: &mut ResultsView,
    pal: &Palette,
) -> Option<ResultsAction> {
    heading(ui, "Save");
    let mut action = None;
    egui::Grid::new("calib-save").num_columns(2).show(ui, |ui| {
        ui.label("Profile name:");
        ui.add(egui::TextEdit::singleline(&mut view.save_name).desired_width(NAME_BOX_WIDTH));
        ui.end_row();
        ui.label("Drone:");
        ui.add(egui::TextEdit::singleline(&mut view.save_drone).desired_width(PATH_BOX_WIDTH));
        ui.end_row();
    });
    ui.horizontal(|ui| {
        if ui.button("Save profile").clicked() {
            action = Some(ResultsAction::SaveProfile);
        }
        if ui
            .add_enabled(o.fit.is_ok(), egui::Button::new("Save report"))
            .clicked()
        {
            action = Some(ResultsAction::SaveReport);
        }
        ui.checkbox(&mut view.overwrite, "Overwrite an existing profile");
    });
    match &view.saved_profile {
        Some(Ok(p)) => {
            ui.colored_label(pal.good, format!("Profile saved: {}", p.display()));
        }
        Some(Err(e)) => {
            ui.colored_label(pal.bad, format!("Profile not saved: {e}"));
        }
        None => {}
    }
    match &view.saved_report {
        Some(Ok(r)) => {
            ui.colored_label(pal.good, format!("Report saved: {}", r.html.display()));
            ui.label(egui::RichText::new(r.json.display().to_string()).small());
            if let Some(c) = &r.colors {
                ui.label(egui::RichText::new(c.display().to_string()).small());
            }
        }
        Some(Err(e)) => {
            ui.colored_label(pal.bad, format!("Report not saved: {e}"));
        }
        None => {}
    }
    ui.label(
        egui::RichText::new(
            "Profiles go to <data>/profiles/<name>.toml, reports to \
             <data>/reports/<session>/<profile>/. Pick a saved profile on the Drone profile page.",
        )
        .small(),
    );
    action
}

// ---------------------------------------------------------------- profiles

fn profiles_page(
    ui: &mut egui::Ui,
    c: &mut Calib,
    settings: &Settings,
    link: &SimLink,
    pal: &Palette,
) {
    let flown = c.flown_entry(link).map(|e| e.path.clone());
    ui.label(format!(
        "The simulator flies {} (firmware {}) from {}.",
        link.profile.meta.name, link.profile.meta.firmware, link.profile_source
    ));
    if let Some(w) = &link.profile_warning {
        ui.colored_label(pal.warn, w);
    }
    heading(ui, "Drone profiles");
    let mut pick = None;
    let mut ticks: Vec<(std::path::PathBuf, bool)> = Vec::new();
    egui::ScrollArea::vertical()
        .id_salt("calib-profiles")
        .max_height(ui.available_height() * LIST_SHARE)
        .auto_shrink([false, true])
        .show(ui, |ui| {
            egui::Grid::new("calib-profile-grid")
                .striped(true)
                .num_columns(8)
                .show(ui, |ui| {
                    for h in [
                        "Fly",
                        "Average",
                        "Name",
                        "Kind",
                        "Drone",
                        "Firmware",
                        "Calibrated",
                        "File",
                    ] {
                        ui.label(egui::RichText::new(h).strong());
                    }
                    ui.end_row();
                    for p in &c.profiles {
                        let usable = p.error.is_none();
                        let picked = c.picked.as_ref() == Some(&p.path);
                        if ui
                            .add_enabled(usable, egui::RadioButton::new(picked, ""))
                            .clicked()
                        {
                            pick = Some(p.path.clone());
                        }
                        let mut on = c.ticked.contains(&p.path);
                        if ui
                            .add_enabled(usable, egui::Checkbox::without_text(&mut on))
                            .changed()
                        {
                            ticks.push((p.path.clone(), on));
                        }
                        let name = if flown.as_ref() == Some(&p.path) {
                            egui::RichText::new(format!("{} (flying)", p.name)).strong()
                        } else {
                            egui::RichText::new(&p.name)
                        };
                        ui.label(name);
                        ui.label(p.origin.label());
                        match &p.error {
                            Some(e) => {
                                ui.colored_label(pal.bad, "doesn't load").on_hover_text(e);
                                ui.label("");
                                ui.label("");
                            }
                            None => {
                                ui.allocate_ui(
                                    egui::vec2(DRONE_COLUMN, ui.spacing().interact_size.y),
                                    |ui| {
                                        ui.add(egui::Label::new(&p.drone).truncate())
                                            .on_hover_text(&p.drone);
                                    },
                                );
                                ui.label(&p.firmware);
                                let cal = p.calibrated.clone().unwrap_or_else(|| "no".into());
                                let r = ui.label(cal);
                                if let Some(q) = &p.fit_quality {
                                    r.on_hover_text(q);
                                }
                            }
                        }
                        ui.label(egui::RichText::new(p.path.display().to_string()).small());
                        ui.end_row();
                    }
                });
        });
    if let Some(p) = pick {
        c.picked = Some(p);
    }
    for (p, on) in ticks {
        if on {
            c.ticked.insert(p);
        } else {
            c.ticked.remove(&p);
        }
    }
    ui.horizontal(|ui| {
        let changes = c.picked.is_some() && c.picked != flown;
        if ui
            .add_enabled(
                changes,
                egui::Button::new(egui::RichText::new("Fly the selected profile").strong()),
            )
            .clicked()
        {
            c.fly_request = true;
        }
        if ui
            .add_enabled(c.picked.is_some(), egui::Button::new("Edit by hand"))
            .on_hover_text("open the selected profile on the \"Set by hand\" page")
            .clicked()
        {
            let picked = c.picked.clone();
            c.start_hand(picked);
            c.tab = Tab::Hand;
        }
        if ui.button("Rescan").clicked() {
            c.refresh(settings);
        }
    });
    let script = if link.script_connected() {
        " The connected script loses its connection and has to start again."
    } else {
        ""
    };
    ui.label(
        egui::RichText::new(format!(
            "Flying another profile restarts the simulator: the drone goes back to its start, \
             landed, with a full battery; the venue and course stay.{script}"
        ))
        .small(),
    );
    message(ui, &c.profiles_message, pal);

    heading(ui, "Import or export a profile file");
    ui.horizontal(|ui| {
        ui.label("Import:");
        ui.add(
            egui::TextEdit::singleline(&mut c.import_box)
                .desired_width(PATH_BOX_WIDTH)
                .hint_text("path of a drone profile (.toml), e.g. a teammate's"),
        );
        if ui.button("Import").clicked() {
            c.import_profile();
        }
    });
    ui.horizontal(|ui| {
        ui.label("Export the selected profile to:");
        ui.add(
            egui::TextEdit::singleline(&mut c.export_box)
                .desired_width(PATH_BOX_WIDTH)
                .hint_text("a folder or a file path"),
        );
        if ui
            .add_enabled(c.picked.is_some(), egui::Button::new("Export"))
            .clicked()
        {
            c.export_profile();
        }
        ui.checkbox(&mut c.files_overwrite, "Overwrite");
    });
    ui.label(
        egui::RichText::new(
            "An imported profile is copied into your profiles folder under its name and listed above.",
        )
        .small(),
    );
    message(ui, &c.files_message, pal);

    heading(ui, "Team average");
    ui.horizontal(|ui| {
        ui.label("Name:");
        ui.add(egui::TextEdit::singleline(&mut c.average_name).desired_width(NAME_BOX_WIDTH));
        let n = c.ticked.len();
        if ui
            .add_enabled(
                n >= 2,
                egui::Button::new(format!("Write the average of {n} ticked profiles")),
            )
            .clicked()
        {
            c.write_average();
        }
    });
    ui.label(
        egui::RichText::new(
            "Calibrated values are averaged; everything else comes from the first ticked profile.",
        )
        .small(),
    );

    heading(ui, "Firmware check");
    let metas: Vec<(String, calibration::session::SessionMeta)> = c
        .sessions
        .iter()
        .filter_map(|e| e.meta.clone().map(|m| (e.folder.clone(), m)))
        .collect();
    let Some(profile) = c.picked_profile() else {
        ui.label("Select a profile to compare its firmware with the sessions.");
        return;
    };
    let name = profile.meta.name.clone();
    let mismatches: Vec<(String, String)> = metas
        .iter()
        .filter_map(|(folder, m)| firmware_mismatch(profile, m).map(|w| (folder.clone(), w)))
        .collect();
    if metas.is_empty() {
        ui.label("No sessions listed to compare with.");
    } else if mismatches.is_empty() {
        ui.colored_label(
            pal.good,
            format!(
                "{name}: same firmware as all {} listed sessions.",
                metas.len()
            ),
        );
    } else {
        for (folder, w) in mismatches {
            ui.add(
                egui::Label::new(egui::RichText::new(format!("{folder}: {w}")).color(pal.warn))
                    .wrap(),
            );
        }
    }
}

// ---------------------------------------------------------------- set by hand

fn source_word(s: Source) -> &'static str {
    match s {
        Source::Published => "published",
        Source::Measured => "measured",
        Source::Estimated => "estimated",
        Source::Assumed => "assumed",
        Source::Calibrated => "calibrated",
    }
}

fn hand_page(ui: &mut egui::Ui, c: &mut Calib, pal: &Palette) {
    egui::ScrollArea::vertical()
        .id_salt("calib-hand")
        .auto_shrink([false, false])
        .show(ui, |ui| hand_page_inner(ui, c, pal));
}

fn hand_page_inner(ui: &mut egui::Ui, c: &mut Calib, pal: &Palette) {
    ui.add(
        egui::Label::new(
            "Type in what you measured on your own drone. Values you leave alone stay as the \
             profile you start from has them. Saving writes a new drone profile, which the Drone \
             profile page can fly. Hover a value's name for how to measure it.",
        )
        .wrap(),
    );
    let mut start: Option<Option<std::path::PathBuf>> = None;
    ui.horizontal(|ui| {
        ui.label("Start from:");
        let default_path = c
            .profiles
            .iter()
            .find(|p| {
                p.origin == super::profiles::ProfileOrigin::Bundled
                    && p.path
                        .file_name()
                        .is_some_and(|n| n == super::profiles::DEFAULT_FILE)
            })
            .map(|p| p.path.clone());
        let current = c.hand.base.clone().or(default_path);
        egui::ComboBox::from_id_salt("calib-hand-base")
            .selected_text(c.hand.base_name.clone())
            .width(NAME_BOX_WIDTH)
            .show_ui(ui, |ui| {
                for p in c.profiles.iter().filter(|p| p.error.is_none()) {
                    let on = current.as_ref() == Some(&p.path);
                    if ui
                        .selectable_label(on, format!("{} ({})", p.name, p.origin.label()))
                        .clicked()
                        && !on
                    {
                        start = Some(Some(p.path.clone()));
                    }
                }
            });
        if ui
            .add_enabled(
                c.hand.changed_count() > 0,
                egui::Button::new("Reset to its values"),
            )
            .clicked()
        {
            c.hand.reset();
        }
        ui.label(
            egui::RichText::new("(picking another profile starts over from its values)").small(),
        );
    });
    if let Some(s) = start {
        c.start_hand(s);
    }

    heading(ui, "Measured values");
    let f = &mut c.hand;
    egui::Grid::new("calib-hand-grid")
        .striped(true)
        .num_columns(4)
        .show(ui, |ui| {
            for h in ["Value", "Yours", "Start profile", "Its source"] {
                ui.label(egui::RichText::new(h).strong());
            }
            ui.end_row();
            for (i, p) in HAND_PARAMS.iter().enumerate() {
                let changed = f.is_changed(i);
                let label = if changed {
                    egui::RichText::new(format!("{} *", p.label)).strong()
                } else {
                    egui::RichText::new(p.label)
                };
                ui.label(label).on_hover_text(p.help);
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut f.values[i])
                            .range(p.min..=p.max)
                            .fixed_decimals(p.decimals)
                            .speed((p.max - p.min) / DRAG_STEPS),
                    )
                    .on_hover_text(p.help);
                    ui.label(p.unit);
                });
                match f.base_value(i) {
                    Some(b) => ui.label(format!(
                        "{} {}",
                        calibration::hand::shown(b, p.decimals),
                        p.unit
                    )),
                    None => ui.label("-"),
                };
                let source = f
                    .base_profile
                    .params
                    .get(p.key)
                    .map_or("-", |x| source_word(x.source));
                ui.label(source);
                ui.end_row();
            }
        });

    egui::CollapsingHeader::new("Every other value (advanced)")
        .id_salt("calib-hand-advanced")
        .default_open(f.show_advanced)
        .show(ui, |ui| {
            ui.add(
                egui::Label::new(
                    "Any value of the profile by its key, in the profile's units. A list takes its \
                     numbers separated by commas. The loader checks them when you save.",
                )
                .wrap(),
            );
            ui.horizontal(|ui| {
                ui.label("Search:");
                ui.add(
                    egui::TextEdit::singleline(&mut f.filter)
                        .desired_width(NAME_BOX_WIDTH)
                        .hint_text("e.g. brake or battery"),
                );
                if !f.advanced.is_empty() {
                    ui.label(format!("{} changed", f.advanced.len()));
                }
            });
            let filter = f.filter.trim().to_ascii_lowercase();
            let keys: Vec<String> = f
                .base_profile
                .params
                .keys()
                .filter(|k| filter.is_empty() || k.to_ascii_lowercase().contains(&filter))
                .cloned()
                .collect();
            let errors: std::collections::BTreeMap<String, String> =
                f.advanced_errors().into_iter().collect();
            egui::ScrollArea::vertical()
                .id_salt("calib-hand-advanced-list")
                .max_height(ADVANCED_HEIGHT)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    egui::Grid::new("calib-hand-advanced-grid")
                        .striped(true)
                        .num_columns(4)
                        .show(ui, |ui| {
                            for key in &keys {
                                let changed = f.advanced.contains_key(key);
                                let name = if changed {
                                    egui::RichText::new(format!("{key} *")).strong()
                                } else {
                                    egui::RichText::new(key)
                                };
                                let note = f
                                    .base_profile
                                    .params
                                    .get(key)
                                    .map(|p| p.note.clone())
                                    .unwrap_or_default();
                                ui.label(name).on_hover_text(note);
                                let mut text = f.advanced_text(key);
                                let mut edit = egui::TextEdit::singleline(&mut text);
                                if errors.contains_key(key) {
                                    edit = edit.text_color(pal.bad);
                                }
                                // add_sized: inside the grid a desired width is cut to the
                                // column's width of the frame before
                                let r = ui.add_sized(
                                    egui::vec2(VALUE_BOX_WIDTH, ui.spacing().interact_size.y),
                                    edit,
                                );
                                if let Some(e) = errors.get(key) {
                                    r.clone().on_hover_text(e);
                                }
                                if r.changed() {
                                    f.set_advanced(key, text);
                                }
                                let (unit, source) =
                                    f.base_profile.params.get(key).map_or(("", "-"), |p| {
                                        (p.unit.as_str(), source_word(p.source))
                                    });
                                ui.label(unit);
                                ui.label(source);
                                ui.end_row();
                            }
                        });
                });
        });

    heading(ui, "Save");
    egui::Grid::new("calib-hand-save")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label("Profile name:");
            ui.add(
                egui::TextEdit::singleline(&mut f.name)
                    .desired_width(NAME_BOX_WIDTH)
                    .hint_text("e.g. team-drone-b"),
            );
            ui.end_row();
            ui.label("Drone:");
            ui.add(
                egui::TextEdit::singleline(&mut f.drone)
                    .desired_width(PATH_BOX_WIDTH)
                    .hint_text("e.g. CoDrone EDU, team drone B"),
            );
            ui.end_row();
            ui.label("Drone firmware:");
            ui.add(
                egui::TextEdit::singleline(&mut f.firmware)
                    .desired_width(NAME_BOX_WIDTH)
                    .hint_text("e.g. 25.2.1"),
            );
            ui.end_row();
            ui.label("How you measured:");
            ui.add(
                egui::TextEdit::singleline(&mut f.how)
                    .desired_width(PATH_BOX_WIDTH)
                    .hint_text("e.g. tape measure and stopwatch, gym floor"),
            );
            ui.end_row();
        });
    let n = f.changed_count();
    let mut save = false;
    let mut save_and_fly = false;
    ui.horizontal(|ui| {
        ui.checkbox(&mut f.overwrite, "Overwrite");
        save = ui
            .add_enabled(
                n > 0,
                egui::Button::new(egui::RichText::new("Save profile").strong()),
            )
            .clicked();
        save_and_fly = ui
            .add_enabled(n > 0, egui::Button::new("Save and fly it"))
            .clicked();
        let what = match n {
            0 => format!("nothing changed from {} yet", f.base_name),
            1 => format!("1 value changed from {}", f.base_name),
            n => format!("{n} values changed from {}", f.base_name),
        };
        ui.label(what);
    });
    ui.label(
        egui::RichText::new(
            "Saved values are marked calibrated, with a note that says they were set by hand, \
             when and how. The profile goes to your profiles folder.",
        )
        .small(),
    );
    if (save || save_and_fly)
        && let Some(p) = c.save_hand()
        && save_and_fly
    {
        // the profile page says whether the simulator took it
        c.picked = Some(p);
        c.fly_request = true;
        c.tab = Tab::Profiles;
    }
    message(ui, &c.hand.message, pal);
}
