//! the editor's egui windows: toolbar, palette, inspector (element params
//! with their unit, default, source and citation; stations; starts; the
//! course and its field), the scoring rules form, the problems list, open
//! and save as, the confirm dialogs, labels on the floor and a status line

use super::files::{self, Template};
use super::form;
use super::json::{self, Value};
use super::model::{EditorDoc, Sel, ops};
use super::params;
use super::view::{self, bevy_at};
use super::{Confirm, Editor, FileDialog, FileMode, Tool, ViewMode, adapter};
use crate::camera::MainCamera;
use crate::settings::Settings;
use crate::shared::AppState;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use courses::library::{Kit, ParamKind, ParamSpec};
use courses::scoring::Rules;
use courses::validate::Severity;
use courses::{Cite, Course, CourseKind, RulesRef, StationKind};
use std::path::{Path, PathBuf};

const PALETTE_W: f32 = 210.0;
const INSPECTOR_W: f32 = 360.0;
const TOP: f32 = 52.0;
const ERROR: egui::Color32 = egui::Color32::from_rgb(230, 97, 60);
const WARN: egui::Color32 = egui::Color32::from_rgb(230, 159, 0);
const OK: egui::Color32 = egui::Color32::from_rgb(86, 180, 233);

pub fn open_file_dialog(ed: &mut Editor, mode: FileMode) {
    let mut dirs: Vec<PathBuf> = files::find_dir(adapter::COURSES_DIR).into_iter().collect();
    dirs.extend(files::user_dir().filter(|d| d.is_dir()));
    let path = match (&ed.doc, mode) {
        (Some(d), _) if d.path.is_some() => d
            .path
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_default(),
        (Some(d), FileMode::SaveAs) => files::user_dir()
            .map(|u| {
                u.join(format!("{}.json", files::slug(&d.course.meta.name)))
                    .display()
                    .to_string()
            })
            .unwrap_or_default(),
        _ => String::new(),
    };
    ed.file = Some(FileDialog {
        mode,
        path,
        files: files::course_files(&dirs),
        embed_rules: false,
    });
}

/// every editor window, in the editor state
#[allow(clippy::too_many_arguments)]
pub fn draw(
    mut contexts: EguiContexts,
    mut ed: ResMut<Editor>,
    mut settings: ResMut<Settings>,
    mut next: ResMut<NextState<AppState>>,
    cams: Query<(&Camera, &GlobalTransform), With<MainCamera>>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let ed = &mut *ed;
    let mut settings_changed = false;
    toolbar(ctx, ed, &mut settings, &mut settings_changed);
    palette(ctx, ed);
    inspector(ctx, ed, &settings);
    if ed.show_problems {
        problems(ctx, ed);
    }
    if ed.show_rules {
        rules(ctx, ed);
    }
    file_dialog(ctx, ed, &mut settings, &mut settings_changed, &mut next);
    confirm(ctx, ed, &mut settings, &mut settings_changed, &mut next);
    if let Ok((camera, gt)) = cams.single() {
        labels(ctx, ed, camera, gt);
    }
    status_line(ctx, ed);
    if settings_changed && let Err(e) = settings.save() {
        warn!("[editor] couldn't save the settings: {e}");
    }
    Ok(())
}

fn toolbar(ctx: &egui::Context, ed: &mut Editor, settings: &mut Settings, changed: &mut bool) {
    egui::Area::new(egui::Id::new("editor-toolbar"))
        .anchor(egui::Align2::LEFT_TOP, [8.0, 8.0])
        .show(ctx, |ui| {
            egui::Frame::window(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.strong("Course editor");
                    ui.separator();
                    ui.menu_button("New", |ui| {
                        for t in Template::ALL {
                            if ui.button(t.label()).clicked() {
                                if ed.dirty() {
                                    ed.confirm = Some(Confirm::New(t));
                                } else {
                                    ed.new_course(t);
                                }
                                ui.close();
                            }
                        }
                    });
                    if ui.button("Open...").on_hover_text("Ctrl+O").clicked() {
                        open_file_dialog(ed, FileMode::Open);
                    }
                    let has_path = ed.doc.as_ref().is_some_and(|d| d.path.is_some());
                    if ui
                        .add_enabled(ed.doc.is_some(), egui::Button::new("Save"))
                        .on_hover_text("Ctrl+S")
                        .clicked()
                    {
                        if has_path {
                            save_now(ed, None, false, settings, changed);
                        } else {
                            open_file_dialog(ed, FileMode::SaveAs);
                        }
                    }
                    if ui
                        .add_enabled(ed.doc.is_some(), egui::Button::new("Save as..."))
                        .on_hover_text("Ctrl+Shift+S")
                        .clicked()
                    {
                        open_file_dialog(ed, FileMode::SaveAs);
                    }
                    ui.separator();
                    let (u, r) = ed
                        .doc
                        .as_ref()
                        .map_or((false, false), |d| (d.can_undo(), d.can_redo()));
                    if ui
                        .add_enabled(u, egui::Button::new("Undo"))
                        .on_hover_text("Ctrl+Z")
                        .clicked()
                    {
                        ed.undo();
                    }
                    if ui
                        .add_enabled(r, egui::Button::new("Redo"))
                        .on_hover_text("Ctrl+Y")
                        .clicked()
                    {
                        ed.redo();
                    }
                    ui.separator();
                    ui.selectable_value(&mut ed.view, ViewMode::TopDown, "Top-down")
                        .on_hover_text("V switches");
                    ui.selectable_value(&mut ed.view, ViewMode::Orbit, "3D")
                        .on_hover_text("V switches");
                    if ui
                        .button("Fit")
                        .on_hover_text("F: the whole course in view")
                        .clicked()
                    {
                        ed.frame_request = true;
                    }
                    ui.separator();
                    let es = &mut settings.editor;
                    *changed |= ui
                        .checkbox(&mut es.snap_grid, "Grid")
                        .on_hover_text("snap to the grid (hold Alt to place freely)")
                        .changed();
                    if let Some(d) = &ed.doc {
                        let m = d.course.meta.units.length.metres();
                        let mut g = es.grid_m / m;
                        let r = ui.add(
                            egui::DragValue::new(&mut g)
                                .speed(0.1)
                                .range(0.01 / m..=2.0 / m)
                                .max_decimals(3)
                                .suffix(format!(" {}", d.course.meta.units.length.name())),
                        );
                        if r.changed() {
                            es.grid_m = g * m;
                            *changed = true;
                        }
                    }
                    *changed |= ui.checkbox(&mut es.show_grid, "show").changed();
                    egui::ComboBox::from_id_salt("angle-step")
                        .selected_text(if es.angle_step_deg > 0.0 {
                            format!("{}\u{b0}", es.angle_step_deg)
                        } else {
                            "free".into()
                        })
                        .width(60.0)
                        .show_ui(ui, |ui| {
                            for a in [15.0, 45.0, 90.0, 0.0] {
                                let label = if a > 0.0 {
                                    format!("{a}\u{b0}")
                                } else {
                                    "free".into()
                                };
                                *changed |= ui
                                    .selectable_value(&mut es.angle_step_deg, a, label)
                                    .changed();
                            }
                        })
                        .response
                        .on_hover_text(
                            "rotation step (Q / E turn by one step, Shift+Q / Shift+E by 90\u{b0})",
                        );
                    *changed |= ui
                        .checkbox(&mut es.snap_connectors, "Track connectors")
                        .on_hover_text(
                            "a track's start snaps onto another track's free end, lined up",
                        )
                        .changed();
                    ui.separator();
                    let (n_err, n_warn) = counts(ed);
                    let label = if n_err + n_warn == 0 {
                        "Validate".to_string()
                    } else {
                        format!(
                            "Validate ({}, {})",
                            plural(n_err, "error"),
                            plural(n_warn, "warning")
                        )
                    };
                    if ui.button(label).clicked() {
                        ed.revalidate();
                        ed.show_problems = true;
                    }
                    if ui
                        .selectable_label(ed.show_rules, "Scoring rules")
                        .clicked()
                    {
                        ed.show_rules = !ed.show_rules;
                    }
                    ui.separator();
                    // `confirm` leaves at once when nothing is unsaved
                    if ui.button("Menu").on_hover_text("Esc").clicked() {
                        ed.confirm = Some(Confirm::Leave);
                    }
                });
                if let Some(d) = &ed.doc {
                    ui.horizontal(|ui| {
                        let star = if d.dirty() { " *" } else { "" };
                        ui.label(
                            egui::RichText::new(format!("{}{star}", d.course.meta.name)).strong(),
                        );
                        let where_ = d
                            .path
                            .as_ref()
                            .map_or("not saved yet".to_string(), |p| p.display().to_string());
                        ui.weak(where_);
                        ui.weak(format!(
                            "{} elements, {} stations, {} starts, units {} / {}",
                            d.course.elements.len(),
                            d.course.field.stations.len(),
                            d.course.start.len(),
                            d.course.meta.units.length.name(),
                            d.course.meta.units.angle.name()
                        ));
                    });
                }
            });
        });
}

fn counts(ed: &Editor) -> (usize, usize) {
    let e = ed
        .problems
        .iter()
        .filter(|p| p.severity == Severity::Error)
        .count();
    (e, ed.problems.len() - e)
}

fn save_now(
    ed: &mut Editor,
    target: Option<PathBuf>,
    embed: bool,
    settings: &mut Settings,
    changed: &mut bool,
) -> bool {
    match ed.save(target, embed) {
        Ok(p) => {
            settings.editor.last_file = Some(p.display().to_string());
            *changed = true;
            true
        }
        Err(e) => {
            ed.status = Some((true, format!("not saved: {e}")));
            false
        }
    }
}

fn palette(ctx: &egui::Context, ed: &mut Editor) {
    egui::Window::new("Elements")
        .anchor(egui::Align2::LEFT_TOP, [8.0, TOP + 24.0])
        .default_width(PALETTE_W)
        .resizable(false)
        .collapsible(true)
        .show(ctx, |ui| {
            ui.weak("click one, then click the floor (Shift keeps it)");
            let h = ui.ctx().content_rect().height() - 260.0;
            egui::ScrollArea::vertical()
                .max_height(h)
                .min_scrolled_height(h.min(640.0))
                .show(ui, |ui| {
                    for (kit, title) in [
                        (Kit::Field, "Field kit"),
                        (Kit::Game, "Game elements"),
                        (Kit::Marker, "Markers"),
                    ] {
                        let mut types: Vec<(&String, &courses::library::ElementType)> = ed
                            .library
                            .types
                            .iter()
                            .filter(|(_, t)| t.kit == kit)
                            .collect();
                        types.sort_by(|a, b| a.1.label.cmp(&b.1.label));
                        if types.is_empty() {
                            continue;
                        }
                        ui.label(egui::RichText::new(title).strong());
                        for (key, t) in types {
                            let armed = ed.tool == Tool::Place(key.clone());
                            let mut r = ui.add_sized(
                                [PALETTE_W - 16.0, 20.0],
                                egui::Button::new(&t.label).selected(armed),
                            );
                            if !t.description.is_empty() {
                                r = r.on_hover_text(format!("{key}\n{}", t.description));
                            }
                            if r.clicked() {
                                ed.tool = if armed {
                                    Tool::Select
                                } else {
                                    Tool::Place(key.clone())
                                };
                            }
                        }
                        ui.add_space(4.0);
                    }
                    if ed.library.types.is_empty() {
                        ui.colored_label(
                            WARN,
                            "the element library is empty (assets/courses/elements.json missing)",
                        );
                    }
                    ui.label(egui::RichText::new("Field").strong());
                    for (kind, label) in view::station_kinds() {
                        let armed = ed.tool == Tool::Station(kind);
                        if ui
                            .add_sized(
                                [PALETTE_W - 16.0, 20.0],
                                egui::Button::new(label).selected(armed),
                            )
                            .clicked()
                        {
                            ed.tool = if armed {
                                Tool::Select
                            } else {
                                Tool::Station(kind)
                            };
                        }
                    }
                    let armed = ed.tool == Tool::Start;
                    if ui
                        .add_sized(
                            [PALETTE_W - 16.0, 20.0],
                            egui::Button::new("Start spot").selected(armed),
                        )
                        .on_hover_text("where a drone starts a match (the next drone number)")
                        .clicked()
                    {
                        ed.tool = if armed { Tool::Select } else { Tool::Start };
                    }
                });
        });
}

/// a cite as one line: "setup p40 5.1 fig 5-1: "20' x 20'" (note)"
pub fn cite_line(c: &Cite) -> String {
    let mut s = format!("{} p{}", c.doc, c.page);
    if let Some(x) = &c.section {
        s.push_str(&format!(" {x}"));
    }
    if let Some(x) = &c.figure {
        s.push_str(&format!(" fig {x}"));
    }
    if let Some(x) = &c.as_written {
        s.push_str(&format!(": \"{x}\""));
    }
    if let Some(x) = &c.note {
        s.push_str(&format!(" ({x})"));
    }
    s
}

/// hover text of a library param: default, source, citations, note
fn param_hover(name: &str, spec: &ParamSpec, default: &Value, unit: &str) -> String {
    let mut s = format!(
        "{name} ({:?})\ndefault: {} {unit}",
        spec.kind,
        json::brief(default)
    );
    if let (Some(a), Some(b)) = (spec.min, spec.max) {
        s.push_str(&format!("\nrange: {a} to {b} (library units)"));
    }
    if !spec.choices.is_empty() {
        s.push_str(&format!("\nchoices: {}", spec.choices.join(", ")));
    }
    if let Some(f) = &spec.follows {
        s.push_str(&format!("\ndefault follows: {f}"));
    }
    match spec.source {
        Some(src) => s.push_str(&format!("\nsource: {}", format!("{src:?}").to_lowercase())),
        None => s.push_str("\nsource: not given"),
    }
    for c in &spec.cite {
        s.push_str(&format!("\ncite: {}", cite_line(c)));
    }
    if let Some(n) = &spec.note {
        s.push_str(&format!("\nnote: {n}"));
    }
    s
}

/// a number field bound to the course: drags are one undo step
#[allow(clippy::too_many_arguments)]
fn number(
    ui: &mut egui::Ui,
    doc: &mut EditorDoc,
    value: f64,
    speed: f64,
    unit: &str,
    range: Option<(f64, f64)>,
    whole: bool,
    apply: impl FnOnce(&mut Course, &courses::ElementLibrary, f64) -> Result<(), String>,
) -> Option<String> {
    let mut x = value;
    let mut dv = egui::DragValue::new(&mut x).speed(speed);
    dv = if whole {
        dv.fixed_decimals(0)
    } else {
        dv.max_decimals(4)
    };
    if !unit.is_empty() {
        dv = dv.suffix(format!(" {unit}"));
    }
    if let Some((a, b)) = range {
        dv = dv.range(a..=b);
    }
    let r = ui.add(dv);
    if r.drag_started() {
        doc.begin_gesture();
    }
    let mut err = None;
    if r.changed()
        && x != value
        && let Err(e) = doc.edit(|c, l| apply(c, l, x))
    {
        err = Some(e);
    }
    if r.drag_stopped() {
        doc.end_gesture();
    }
    err
}

/// a text field that applies on Enter or when it loses focus
fn text_commit(ui: &mut egui::Ui, key: egui::Id, current: &str, width: f32) -> Option<String> {
    let mut buf = ui
        .data_mut(|d| d.get_temp::<(String, String)>(key))
        .filter(|(orig, _)| orig == current)
        .map(|(_, b)| b)
        .unwrap_or_else(|| current.to_string());
    let r = ui.add(egui::TextEdit::singleline(&mut buf).desired_width(width));
    let done = r.lost_focus() && buf != current;
    ui.data_mut(|d| d.insert_temp(key, (current.to_string(), buf.clone())));
    done.then_some(buf)
}

fn inspector(ctx: &egui::Context, ed: &mut Editor, settings: &Settings) {
    let title = match ed.sel {
        Some(Sel::Element(_)) => "Element",
        Some(Sel::Station(_)) => "Station",
        Some(Sel::Start(_)) => "Start spot",
        None => "Course",
    };
    egui::Window::new("Inspector")
        .id(egui::Id::new("editor-inspector"))
        .title_bar(true)
        .anchor(egui::Align2::RIGHT_TOP, [-8.0, TOP + 24.0])
        .default_width(INSPECTOR_W)
        .min_width(INSPECTOR_W)
        .resizable(false)
        .collapsible(true)
        .show(ctx, |ui| {
            ui.heading(title);
            let h = ui.ctx().content_rect().height() - 200.0;
            // an auto-sized window: grow to the content, scroll past `h`
            egui::ScrollArea::vertical()
                .max_height(h)
                .min_scrolled_height(h)
                .show(ui, |ui| {
                    let err = match ed.sel {
                        Some(Sel::Element(i)) => element_inspector(ui, ed, settings, i),
                        Some(Sel::Station(i)) => station_inspector(ui, ed, i),
                        Some(Sel::Start(i)) => start_inspector(ui, ed, i),
                        None => course_inspector(ui, ed),
                    };
                    if let Some(e) = err {
                        ed.status = Some((true, e));
                    }
                });
        });
}

fn element_inspector(
    ui: &mut egui::Ui,
    ed: &mut Editor,
    settings: &Settings,
    i: usize,
) -> Option<String> {
    let doc = ed.doc.as_mut()?;
    let e = doc.course.elements.get(i).cloned()?;
    let mut err = None;
    let units = doc.course.meta.units;
    let lu = units.length.name();
    let au = units.angle.name();
    let lib = doc.library.clone();
    let t = lib.types.get(&e.kind);
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(t.map_or(e.kind.as_str(), |t| t.label.as_str())).strong());
        ui.weak(format!("({})", e.kind));
    });
    if t.is_none() {
        ui.colored_label(ERROR, "this type isn't in the element library");
    }
    egui::Grid::new("el-pose").num_columns(2).show(ui, |ui| {
        ui.label("id")
            .on_hover_text("rules name triggers as <id>.<trigger>");
        if let Some(new) = text_commit(ui, egui::Id::new(("el-id", i)), &e.id, 180.0) {
            err = doc.edit(|c, _| ops::rename_element(c, i, &new)).err();
        }
        ui.end_row();
        let step = view::snap_of(&settings.editor, doc, false).grid.max(0.1);
        for (label, v, k) in [
            ("x", e.pose.x, 0),
            ("y", e.pose.y, 1),
            ("z (stacked)", e.pose.z, 2),
        ] {
            ui.label(label);
            err = err.take().or(number(
                ui,
                doc,
                v,
                step / 6.0,
                lu,
                None,
                false,
                |c, _, x| {
                    let p = &mut c.elements[i].pose;
                    match k {
                        0 => p.x = x,
                        1 => p.y = x,
                        _ => p.z = x,
                    }
                    Ok(())
                },
            ));
            ui.end_row();
        }
        ui.label("yaw")
            .on_hover_text("turns the element's x (its pass direction) left from the course's x");
        err = err.take().or(number(
            ui,
            doc,
            e.pose.yaw,
            1.0,
            au,
            None,
            false,
            |c, _, x| {
                c.elements[i].pose.yaw = x;
                Ok(())
            },
        ));
        ui.end_row();
    });
    // colour swatches
    if let Some(cp) = t.and_then(params::color_param) {
        let spec = t
            .and_then(|t| t.params.get(cp))
            .cloned()
            .unwrap_or_default();
        let current = params::resolved(&doc.course, &lib, &e, cp)
            .and_then(|v| v.as_str().map(str::to_string));
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("{cp}:"));
            for choice in &spec.choices {
                let c = view::named_color(choice).to_srgba();
                let fill = egui::Color32::from_rgb(
                    (c.red * 255.0) as u8,
                    (c.green * 255.0) as u8,
                    (c.blue * 255.0) as u8,
                );
                let text = egui::RichText::new(choice).color(if c.red + c.green + c.blue > 1.6 {
                    egui::Color32::BLACK
                } else {
                    egui::Color32::WHITE
                });
                let sel = current.as_deref() == Some(choice.as_str());
                if ui
                    .add(egui::Button::new(text).fill(fill).selected(sel))
                    .clicked()
                {
                    err = doc.edit(|c, l| ops::set_color(c, l, i, choice)).err();
                }
            }
        });
    }
    ui.separator();
    ui.label(egui::RichText::new("Parameters").strong())
        .on_hover_text("bold = set in this course; the rest are the library's defaults. hover a name for its source");
    if let Some(t) = t {
        egui::Grid::new("el-params")
            .num_columns(3)
            .striped(true)
            .show(ui, |ui| {
                for (name, spec) in &t.params {
                    if spec.kind == ParamKind::List {
                        continue;
                    }
                    let unit = params::unit_label(spec, &units);
                    let default = params::default_in_course(&doc.course, &lib, &e, name)
                        .unwrap_or(Value::Null);
                    let set = e.params.get(name);
                    let value = set.cloned().unwrap_or_else(|| default.clone());
                    let name_text = if set.is_some() {
                        egui::RichText::new(name).strong()
                    } else {
                        egui::RichText::new(name)
                    };
                    ui.label(name_text)
                        .on_hover_text(param_hover(name, spec, &default, &unit));
                    ui.horizontal(|ui| {
                        err = err
                            .take()
                            .or(param_widget(ui, doc, i, name, spec, &value, &unit, &e));
                    });
                    if set.is_some() {
                        if ui
                            .small_button("reset")
                            .on_hover_text(format!("back to the default {}", json::brief(&default)))
                            .clicked()
                        {
                            err = doc.edit(|c, _| ops::reset_param(c, i, name)).err();
                        }
                    } else {
                        ui.weak("default");
                    }
                    ui.end_row();
                }
            });
        // where each default comes from, in full
        ui.checkbox(&mut ed.show_sources, "Show sources")
            .on_hover_text("each parameter's source and citations (also on hover)");
        if ed.show_sources {
            for (name, spec) in &t.params {
                let mut line = format!(
                    "{name}: {}",
                    spec.source
                        .map_or("no source".to_string(), |s| format!("{s:?}").to_lowercase())
                );
                for c in &spec.cite {
                    line.push_str(&format!("; {}", cite_line(c)));
                }
                if let Some(n) = &spec.note {
                    line.push_str(&format!(" ({n})"));
                }
                ui.add(egui::Label::new(egui::RichText::new(line).small().weak()).wrap());
            }
        }
        // lists: track segments, spiral rings
        for (name, spec) in t.params.iter().filter(|(_, s)| s.kind == ParamKind::List) {
            let default =
                params::default_in_course(&doc.course, &lib, &e, name).unwrap_or(Value::Null);
            let mut value = e
                .params
                .get(name)
                .cloned()
                .unwrap_or_else(|| default.clone());
            let n = value.as_array().map_or(0, Vec::len);
            let head = egui::CollapsingHeader::new(format!("{name} ({n})"))
                .id_salt(("el-list", i, name))
                .default_open(true)
                .show(ui, |ui| {
                    let choices = form::list_choices(&e.kind, name);
                    if form::edit(
                        ui,
                        egui::Id::new(("el-list-form", i, name)),
                        name,
                        &mut value,
                        &choices,
                    ) {
                        err = doc
                            .edit(|c, l| ops::set_param(c, l, i, name, value.clone()))
                            .err();
                    }
                    if e.params.contains_key(name)
                        && ui.small_button("reset to the default").clicked()
                    {
                        err = doc.edit(|c, _| ops::reset_param(c, i, name)).err();
                    }
                });
            head.header_response
                .on_hover_text(param_hover(name, spec, &default, ""));
        }
    }
    // the placement's own source
    if e.source.is_some() || !e.cite.is_empty() || e.note.is_some() {
        ui.separator();
        if let Some(s) = e.source {
            ui.weak(format!(
                "placement source: {}",
                format!("{s:?}").to_lowercase()
            ));
        }
        for c in &e.cite {
            ui.weak(format!("cite: {}", cite_line(c)));
        }
        if let Some(n) = &e.note {
            ui.weak(format!("note: {n}"));
        }
    }
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button("Duplicate").on_hover_text("Ctrl+D").clicked() {
            ed.duplicate_selection(&settings.editor);
        }
        if ui.button("Delete").on_hover_text("Del").clicked() {
            ed.delete_selection();
        }
        if ui.button("Rotate left").on_hover_text("Q").clicked() {
            ed.rotate_selection(&settings.editor, 1.0);
        }
        if ui.button("Rotate right").on_hover_text("E").clicked() {
            ed.rotate_selection(&settings.editor, -1.0);
        }
    });
    err
}

/// one param's widget by its kind
#[allow(clippy::too_many_arguments)]
fn param_widget(
    ui: &mut egui::Ui,
    doc: &mut EditorDoc,
    i: usize,
    name: &str,
    spec: &ParamSpec,
    value: &Value,
    unit: &str,
    e: &courses::Element,
) -> Option<String> {
    let scale = doc.scale();
    let range = |f: f64| match (spec.min, spec.max) {
        (Some(a), Some(b)) => Some((a * f, b * f)),
        (Some(a), None) => Some((a * f, f64::MAX)),
        (None, Some(b)) => Some((f64::MIN, b * f)),
        _ => None,
    };
    match spec.kind {
        ParamKind::Length | ParamKind::Angle | ParamKind::Number | ParamKind::Count => {
            let f = match spec.kind {
                ParamKind::Length => scale.length,
                ParamKind::Angle => scale.angle,
                _ => 1.0,
            };
            let whole = spec.kind == ParamKind::Count;
            let x = value.as_f64().unwrap_or(0.0);
            let speed = if whole {
                1.0
            } else {
                (x.abs() / 100.0).max(0.01)
            };
            number(ui, doc, x, speed, unit, range(f), whole, |c, l, x| {
                ops::set_param(c, l, i, name, json::num(x))
            })
        }
        ParamKind::Bool => {
            let mut b = value.as_bool().unwrap_or(false);
            if ui.checkbox(&mut b, "").changed() {
                return doc
                    .edit(|c, l| ops::set_param(c, l, i, name, json::boolean(b)))
                    .err();
            }
            None
        }
        ParamKind::Choice if !spec.choices.is_empty() => {
            let cur = value.as_str().unwrap_or("").to_string();
            let mut pick = None;
            egui::ComboBox::from_id_salt(("param", i, name))
                .selected_text(cur.as_str())
                .show_ui(ui, |ui| {
                    for c in &spec.choices {
                        if ui.selectable_label(*c == cur, c).clicked() {
                            pick = Some(c.clone());
                        }
                    }
                });
            pick.filter(|p| *p != cur).and_then(|p| {
                doc.edit(|c, l| ops::set_param(c, l, i, name, json::string(&p)))
                    .err()
            })
        }
        _ => {
            // text and open choices (element ids: `on`, `wire_to`)
            let cur = value.as_str().unwrap_or("").to_string();
            let ids: Vec<String> = doc
                .course
                .elements
                .iter()
                .filter(|x| x.id != e.id)
                .map(|x| x.id.clone())
                .collect();
            let mut pick = text_commit(ui, egui::Id::new(("param-text", i, name)), &cur, 120.0);
            egui::ComboBox::from_id_salt(("param-ids", i, name))
                .selected_text("")
                .width(24.0)
                .show_ui(ui, |ui| {
                    if ui.selectable_label(cur.is_empty(), "(none)").clicked() {
                        pick = Some(String::new());
                    }
                    for id in &ids {
                        if ui.selectable_label(*id == cur, id).clicked() {
                            pick = Some(id.clone());
                        }
                    }
                })
                .response
                .on_hover_text("an element id");
            pick.filter(|p| *p != cur).and_then(|p| {
                doc.edit(|c, l| ops::set_param(c, l, i, name, json::string(&p)))
                    .err()
            })
        }
    }
}

fn station_inspector(ui: &mut egui::Ui, ed: &mut Editor, i: usize) -> Option<String> {
    let doc = ed.doc.as_mut()?;
    let s = doc.course.field.stations.get(i)?.clone();
    let units = doc.course.meta.units;
    let (lu, au) = (units.length.name(), units.angle.name());
    let mut err = None;
    egui::Grid::new("station").num_columns(2).show(ui, |ui| {
        ui.label("id");
        if let Some(new) = text_commit(ui, egui::Id::new(("st-id", i)), &s.id, 180.0) {
            err = doc.edit(|c, _| ops::rename_station(c, i, &new)).err();
        }
        ui.end_row();
        ui.label("kind");
        let mut kind = s.kind;
        egui::ComboBox::from_id_salt(("st-kind", i))
            .selected_text(format!("{kind:?}").to_lowercase())
            .show_ui(ui, |ui| {
                for k in [
                    StationKind::Pilot,
                    StationKind::Observer,
                    StationKind::Loading,
                ] {
                    ui.selectable_value(&mut kind, k, format!("{k:?}").to_lowercase());
                }
            });
        if kind != s.kind {
            err = doc
                .edit(|c, _| {
                    c.field.stations[i].kind = kind;
                    Ok(())
                })
                .err();
        }
        ui.end_row();
        for (label, v, k) in [
            ("centre x", s.center[0], 0),
            ("centre y", s.center[1], 1),
            ("depth (own x)", s.size[0], 2),
            ("length (own y)", s.size[1], 3),
        ] {
            ui.label(label);
            err = err
                .take()
                .or(number(ui, doc, v, 1.0, lu, None, false, |c, _, x| {
                    let st = &mut c.field.stations[i];
                    match k {
                        0 => st.center[0] = x,
                        1 => st.center[1] = x,
                        2 => st.size[0] = x.max(0.0),
                        _ => st.size[1] = x.max(0.0),
                    }
                    Ok(())
                }));
            ui.end_row();
        }
        ui.label("yaw");
        err = err
            .take()
            .or(number(ui, doc, s.yaw, 1.0, au, None, false, |c, _, x| {
                c.field.stations[i].yaw = x;
                Ok(())
            }));
        ui.end_row();
        ui.label("eye height")
            .on_hover_text("pilots: the pilot camera's height");
        ui.horizontal(|ui| {
            let mut on = s.eye_height.is_some();
            if ui.checkbox(&mut on, "").changed() {
                let v = on.then(|| 1.6 / units.length.metres());
                err = doc
                    .edit(|c, _| {
                        c.field.stations[i].eye_height = v;
                        Ok(())
                    })
                    .err();
            }
            if let Some(h) = s.eye_height {
                err = err.take().or(number(
                    ui,
                    doc,
                    h,
                    0.5,
                    lu,
                    Some((0.0, f64::MAX)),
                    false,
                    |c, _, x| {
                        c.field.stations[i].eye_height = Some(x);
                        Ok(())
                    },
                ));
            }
        });
        ui.end_row();
        ui.label("team");
        let mut team = s.team.clone().unwrap_or_default();
        egui::ComboBox::from_id_salt(("st-team", i))
            .selected_text(if team.is_empty() {
                "none"
            } else {
                team.as_str()
            })
            .show_ui(ui, |ui| {
                for t in ["", "red", "blue"] {
                    ui.selectable_value(
                        &mut team,
                        t.to_string(),
                        if t.is_empty() { "none" } else { t },
                    );
                }
            });
        if team != s.team.clone().unwrap_or_default() {
            err = doc
                .edit(|c, _| {
                    c.field.stations[i].team = (!team.is_empty()).then_some(team.clone());
                    Ok(())
                })
                .err();
        }
        ui.end_row();
        if s.kind == StationKind::Loading {
            ui.label("balls at the start");
            let v = f64::from(s.supply.unwrap_or(0));
            err = err.take().or(number(
                ui,
                doc,
                v,
                1.0,
                "",
                Some((0.0, 1000.0)),
                true,
                |c, _, x| {
                    c.field.stations[i].supply = Some(x as u32);
                    Ok(())
                },
            ));
            ui.end_row();
            ui.label("serves")
                .on_hover_text("track ids, comma separated");
            let cur = s.serves.join(", ");
            if let Some(new) = text_commit(ui, egui::Id::new(("st-serves", i)), &cur, 180.0) {
                let list: Vec<String> = new
                    .split(',')
                    .map(str::trim)
                    .filter(|x| !x.is_empty())
                    .map(String::from)
                    .collect();
                err = doc
                    .edit(|c, _| {
                        c.field.stations[i].serves = list;
                        Ok(())
                    })
                    .err();
            }
            ui.end_row();
        }
    });
    source_lines(ui, s.source, &s.cite, s.note.as_deref());
    if ui.button("Delete station").clicked() {
        ed.delete_selection();
    }
    err
}

fn source_lines(
    ui: &mut egui::Ui,
    source: Option<courses::Source>,
    cite: &[Cite],
    note: Option<&str>,
) {
    if let Some(s) = source {
        ui.weak(format!("source: {}", format!("{s:?}").to_lowercase()));
    }
    for c in cite {
        ui.weak(format!("cite: {}", cite_line(c)));
    }
    if let Some(n) = note {
        ui.weak(format!("note: {n}"));
    }
}

fn start_inspector(ui: &mut egui::Ui, ed: &mut Editor, i: usize) -> Option<String> {
    let doc = ed.doc.as_mut()?;
    let s = doc.course.start.get(i)?.clone();
    let units = doc.course.meta.units;
    let (lu, au) = (units.length.name(), units.angle.name());
    let mut err = None;
    egui::Grid::new("start").num_columns(2).show(ui, |ui| {
        ui.label("drone");
        err = err.take().or(number(
            ui,
            doc,
            f64::from(s.drone),
            1.0,
            "",
            Some((1.0, 8.0)),
            true,
            |c, _, x| {
                c.start[i].drone = x as u32;
                Ok(())
            },
        ));
        ui.end_row();
        for (label, v, k) in [("x", s.pose.x, 0), ("y", s.pose.y, 1)] {
            ui.label(label);
            err = err
                .take()
                .or(number(ui, doc, v, 1.0, lu, None, false, |c, _, x| {
                    if k == 0 {
                        c.start[i].pose.x = x
                    } else {
                        c.start[i].pose.y = x
                    }
                    Ok(())
                }));
            ui.end_row();
        }
        ui.label("yaw");
        err = err.take().or(number(
            ui,
            doc,
            s.pose.yaw,
            1.0,
            au,
            None,
            false,
            |c, _, x| {
                c.start[i].pose.yaw = x;
                Ok(())
            },
        ));
        ui.end_row();
        ui.label("battery")
            .on_hover_text("starting charge; off = the environment's");
        ui.horizontal(|ui| {
            let mut on = s.battery.is_some();
            if ui.checkbox(&mut on, "").changed() {
                err = doc
                    .edit(|c, _| {
                        c.start[i].battery = on.then_some(100.0);
                        Ok(())
                    })
                    .err();
            }
            if let Some(b) = s.battery {
                err = err.take().or(number(
                    ui,
                    doc,
                    b,
                    1.0,
                    "%",
                    Some((0.0, 100.0)),
                    false,
                    |c, _, x| {
                        c.start[i].battery = Some(x);
                        Ok(())
                    },
                ));
            }
        });
        ui.end_row();
    });
    source_lines(ui, s.source, &s.cite, s.note.as_deref());
    if ui.button("Delete start spot").clicked() {
        ed.delete_selection();
    }
    err
}

fn course_inspector(ui: &mut egui::Ui, ed: &mut Editor) -> Option<String> {
    let doc = ed.doc.as_mut()?;
    let c = doc.course.clone();
    let units = c.meta.units;
    let lu = units.length.name();
    let mut err = None;
    ui.weak(
        "nothing selected: the course itself. click an element, station or start spot to edit it",
    );
    egui::Grid::new("course").num_columns(2).show(ui, |ui| {
        ui.label("name");
        if let Some(v) = text_commit(ui, egui::Id::new("meta-name"), &c.meta.name, 200.0) {
            err = doc
                .edit(|c, _| {
                    c.meta.name = v;
                    Ok(())
                })
                .err();
        }
        ui.end_row();
        ui.label("kind");
        let mut kind = c.meta.kind;
        egui::ComboBox::from_id_salt("meta-kind")
            .selected_text(format!("{kind:?}"))
            .show_ui(ui, |ui| {
                for k in [
                    CourseKind::Competition,
                    CourseKind::Drill,
                    CourseKind::FreeFlight,
                    CourseKind::Custom,
                ] {
                    ui.selectable_value(&mut kind, k, format!("{k:?}"));
                }
            });
        if kind != c.meta.kind {
            err = doc
                .edit(|c, _| {
                    c.meta.kind = kind;
                    Ok(())
                })
                .err();
        }
        ui.end_row();
        ui.label("mission");
        let cur = c.meta.mission.clone().unwrap_or_default();
        if let Some(v) = text_commit(ui, egui::Id::new("meta-mission"), &cur, 200.0) {
            err = doc
                .edit(|c, _| {
                    c.meta.mission = (!v.is_empty()).then_some(v);
                    Ok(())
                })
                .err();
        }
        ui.end_row();
        ui.label("version");
        if let Some(v) = text_commit(ui, egui::Id::new("meta-version"), &c.meta.version, 200.0) {
            err = doc
                .edit(|c, _| {
                    c.meta.version = v;
                    Ok(())
                })
                .err();
        }
        ui.end_row();
        ui.label("units")
            .on_hover_text("set in the file; every length and angle is in these");
        ui.label(format!("{} / {}", lu, units.angle.name()));
        ui.end_row();
        if let Some(p) = &c.field.perimeter {
            for (label, v, k) in [
                ("perimeter x", p.size[0], 0),
                ("perimeter y", p.size[1], 1),
                ("centre x", p.center[0], 2),
                ("centre y", p.center[1], 3),
            ] {
                ui.label(label);
                err = err
                    .take()
                    .or(number(ui, doc, v, 1.0, lu, None, false, |c, _, x| {
                        if let Some(p) = &mut c.field.perimeter {
                            match k {
                                0 => p.size[0] = x.max(0.0),
                                1 => p.size[1] = x.max(0.0),
                                2 => p.center[0] = x,
                                _ => p.center[1] = x,
                            }
                        }
                        Ok(())
                    }));
                ui.end_row();
            }
        }
        if let Some(n) = &c.field.net {
            ui.label("net height");
            err = err.take().or(number(
                ui,
                doc,
                n.height,
                1.0,
                lu,
                Some((0.0, f64::MAX)),
                false,
                |c, _, x| {
                    if let Some(n) = &mut c.field.net {
                        n.height = x;
                    }
                    Ok(())
                },
            ));
            ui.end_row();
        }
        ui.label("flight zone height");
        let fz = c.field.flight_zone_height.unwrap_or(0.0);
        err = err.take().or(number(
            ui,
            doc,
            fz,
            1.0,
            lu,
            Some((0.0, f64::MAX)),
            false,
            |c, _, x| {
                c.field.flight_zone_height = (x > 0.0).then_some(x);
                Ok(())
            },
        ));
        ui.end_row();
        ui.label("floor")
            .on_hover_text("a surface of profiles/floors.toml; empty = the environment's");
        let cur = c.field.floor.clone().unwrap_or_default();
        if let Some(v) = text_commit(ui, egui::Id::new("field-floor"), &cur, 200.0) {
            err = doc
                .edit(|c, _| {
                    c.field.floor = (!v.is_empty()).then_some(v);
                    Ok(())
                })
                .err();
        }
        ui.end_row();
    });
    ui.label("description");
    let mut d = c.meta.description.clone();
    let r = ui.add(
        egui::TextEdit::multiline(&mut d)
            .desired_rows(3)
            .desired_width(INSPECTOR_W - 20.0),
    );
    if r.lost_focus() && d != c.meta.description {
        err = doc
            .edit(|c, _| {
                c.meta.description = d;
                Ok(())
            })
            .err();
    }
    if !c.meta.sources.is_empty() {
        ui.separator();
        ui.label(egui::RichText::new("Sources").strong());
        for (k, s) in &c.meta.sources {
            ui.weak(format!(
                "{k}: {} {}",
                s.title,
                s.version.as_deref().unwrap_or("")
            ));
        }
    }
    err
}

fn problems(ctx: &egui::Context, ed: &mut Editor) {
    let mut open = true;
    let mut pick = None;
    egui::Window::new("Problems")
        .id(egui::Id::new("editor-problems"))
        .open(&mut open)
        .anchor(egui::Align2::LEFT_BOTTOM, [PALETTE_W + 24.0, -40.0])
        .default_width(720.0)
        .max_width(720.0)
        .resizable(false)
        .show(ctx, |ui| {
            let (e, w) = counts(ed);
            ui.horizontal(|ui| {
                if e + w == 0 {
                    ui.colored_label(OK, "no problems found");
                } else {
                    ui.label(format!(
                        "{}, {}. click one to select what it's about",
                        plural(e, "error"),
                        plural(w, "warning")
                    ));
                }
                if ui.button("Check again").clicked() {
                    ed.revalidate();
                }
            });
            if e > 0 {
                ui.colored_label(
                    ERROR,
                    "the loader refuses a course with errors: fix them before flying it",
                );
            }
            egui::ScrollArea::vertical()
                .max_height(260.0)
                .min_scrolled_height(260.0)
                .show(ui, |ui| {
                    let mut list: Vec<_> = ed.problems.iter().enumerate().collect();
                    list.sort_by_key(|(_, p)| p.severity != Severity::Error);
                    for (k, p) in list {
                        let (word, col) = match p.severity {
                            Severity::Error => ("error", ERROR),
                            Severity::Warning => ("warning", WARN),
                        };
                        ui.horizontal_top(|ui| {
                            ui.colored_label(col, word);
                            let r = ui
                                .add(
                                    egui::Label::new(format!("{}: {}", p.at, p.message))
                                        .wrap()
                                        .sense(egui::Sense::click()),
                                )
                                .on_hover_cursor(egui::CursorIcon::PointingHand);
                            if r.hovered() {
                                ui.painter().rect_stroke(
                                    r.rect.expand(1.0),
                                    2.0,
                                    egui::Stroke::new(1.0, egui::Color32::from_gray(140)),
                                    egui::StrokeKind::Outside,
                                );
                            }
                            if r.clicked() {
                                pick = Some(k);
                            }
                        });
                    }
                });
        });
    if !open {
        ed.show_problems = false;
    }
    if let Some(k) = pick
        && let Some(target) = super::model::problem_target(&ed.problems[k].at)
    {
        ed.sel = Some(target);
        ed.clamp_selection();
        if let (Some(d), Some(s)) = (&ed.doc, ed.sel)
            && let Some((p, _)) = ops::pose_of(&d.course, s)
        {
            let m = d.course.meta.units.length.metres();
            ed.cam.center = [p[0] * m, p[1] * m];
        }
    }
}

fn rules_files() -> Vec<PathBuf> {
    let Some(dir) = files::find_dir("assets/courses/rules") else {
        return Vec::new();
    };
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
        .map(|rd| {
            rd.flatten()
                .map(|e| e.path())
                .filter(|p| p.extension().is_some_and(|x| x == "json"))
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}

fn rules(ctx: &egui::Context, ed: &mut Editor) {
    let mut open = true;
    egui::Window::new("Scoring rules")
        .id(egui::Id::new("editor-rules"))
        .open(&mut open)
        .anchor(egui::Align2::RIGHT_TOP, [-(INSPECTOR_W + 28.0), TOP + 24.0])
        .default_width(440.0)
        .resizable(true)
        .show(ctx, |ui| {
            let Some(doc) = ed.doc.as_mut() else {
                return;
            };
            match &doc.course.rules {
                Some(RulesRef::Path(p)) => {
                    let full = doc
                        .rules_file()
                        .map_or(p.clone(), |f| f.display().to_string());
                    ui.label(format!("Rules file: {p}")).on_hover_text(full);
                    ui.colored_label(
                        WARN,
                        "Save writes this file too: every course that names it gets the change",
                    );
                    if ui
                        .button("Put a copy into this course")
                        .on_hover_text("inline rules: only this course changes")
                        .clicked()
                        && let Some(r) = doc.rules.clone()
                    {
                        doc.set_rules_ref(Some(RulesRef::Inline(Box::new(r.clone()))), Some(r));
                        ed.rules_draft = None;
                    }
                }
                Some(RulesRef::Inline(_)) => {
                    ui.label("Inline rules (inside this course file)");
                }
                None => {
                    ui.label("This course has no scoring rules.");
                    let base = doc
                        .path
                        .as_ref()
                        .and_then(|p| p.parent().map(Path::to_path_buf));
                    for f in rules_files() {
                        ui.horizontal(|ui| {
                            ui.label(
                                f.file_name()
                                    .map(|n| n.to_string_lossy().into_owned())
                                    .unwrap_or_default(),
                            );
                            let loaded = std::fs::read_to_string(&f)
                                .ok()
                                .and_then(|t| Rules::parse(&t).ok());
                            if ui
                                .add_enabled(
                                    base.is_some() && loaded.is_some(),
                                    egui::Button::new("Use this file"),
                                )
                                .on_hover_text("name it from the course (save the course first)")
                                .clicked()
                                && let Some(b) = &base
                            {
                                let rel = super::model::relative_path(&f, b);
                                doc.set_rules_ref(Some(RulesRef::Path(rel)), loaded.clone());
                                ed.rules_draft = None;
                            }
                            if ui
                                .add_enabled(loaded.is_some(), egui::Button::new("Copy in"))
                                .clicked()
                                && let Some(r) = loaded
                            {
                                doc.set_rules_ref(
                                    Some(RulesRef::Inline(Box::new(r.clone()))),
                                    Some(r),
                                );
                                ed.rules_draft = None;
                            }
                        });
                    }
                    return;
                }
            }
            if ui
                .small_button("Remove the rules from this course")
                .clicked()
            {
                doc.set_rules_ref(None, None);
                ed.rules_draft = None;
                return;
            }
            ui.separator();
            if ed.rules_draft.is_none() {
                ed.rules_draft = doc.rules.as_ref().and_then(|r| json::to_value(r).ok());
            }
            let Some(draft) = ed.rules_draft.as_mut() else {
                ui.colored_label(ERROR, "the rules couldn't be read");
                return;
            };
            let h = ui.ctx().content_rect().height() - 260.0;
            egui::ScrollArea::vertical()
                .max_height(h)
                .min_scrolled_height(h)
                .show(ui, |ui| {
                    if form::edit(
                        ui,
                        egui::Id::new("rules-form"),
                        "",
                        draft,
                        &form::no_choices,
                    ) {
                        match json::from_value::<Rules>(draft.clone()) {
                            Ok(r) => {
                                doc.set_rules(r);
                                ed.rules_error = None;
                            }
                            Err(e) => ed.rules_error = Some(e.to_string()),
                        }
                    }
                });
            if let Some(e) = &ed.rules_error {
                ui.colored_label(ERROR, format!("not applied: {e}"));
                if ui.small_button("back to the rules in effect").clicked() {
                    ed.rules_draft = None;
                    ed.rules_error = None;
                }
            }
        });
    if !open {
        ed.show_rules = false;
    }
}

fn file_dialog(
    ctx: &egui::Context,
    ed: &mut Editor,
    settings: &mut Settings,
    changed: &mut bool,
    next: &mut NextState<AppState>,
) {
    let Some(mut fd) = ed.file.take() else {
        return;
    };
    let title = match fd.mode {
        FileMode::Open => "Open course",
        FileMode::SaveAs => "Save course as",
    };
    let mut close = false;
    let mut go = false;
    let bundled = files::find_dir(adapter::COURSES_DIR);
    let user = files::user_dir();
    egui::Window::new(title)
        .id(egui::Id::new("editor-file"))
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .default_width(620.0)
        .resizable(false)
        .collapsible(false)
        .show(ctx, |ui| {
            ui.label("File");
            let r = ui.add(egui::TextEdit::singleline(&mut fd.path).desired_width(600.0));
            if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                go = true;
            }
            if let Some(u) = &user {
                ui.weak(format!("a bare file name goes into your courses folder: {}", u.display()));
            }
            ui.separator();
            egui::ScrollArea::vertical().max_height(300.0).min_scrolled_height(300.0).show(ui, |ui| {
                for (title, base) in [("Bundled courses (assets/courses)", bundled.as_deref()), ("Your courses", user.as_deref())] {
                    let Some(base) = base else {
                        continue;
                    };
                    ui.label(egui::RichText::new(title).strong());
                    let mut any = false;
                    for f in fd.files.iter().filter(|f| f.starts_with(base)) {
                        any = true;
                        let r = ui.selectable_label(fd.path == f.display().to_string(), files::short(f, Some(base)));
                        if r.clicked() {
                            fd.path = f.display().to_string();
                        }
                        if r.double_clicked() {
                            fd.path = f.display().to_string();
                            go = true;
                        }
                    }
                    if !any {
                        ui.weak("(none yet)");
                    }
                }
            });
            if fd.mode == FileMode::SaveAs {
                let has_file_rules = ed.doc.as_ref().is_some_and(|d| matches!(d.course.rules, Some(RulesRef::Path(_))));
                ui.add_enabled(has_file_rules, egui::Checkbox::new(&mut fd.embed_rules, "Put the rules into the course file"))
                    .on_hover_text("self-contained: the course no longer names the rules file (otherwise the path is rewritten for the new folder)");
            }
            ui.horizontal(|ui| {
                let label = if fd.mode == FileMode::Open { "Open" } else { "Save" };
                if ui.button(label).clicked() {
                    go = true;
                }
                if ui.button("Cancel").clicked() {
                    close = true;
                }
            });
        });
    if go {
        let path = resolve_target(&fd.path, fd.mode, user.as_deref());
        match fd.mode {
            FileMode::Open => {
                if ed.dirty() {
                    ed.confirm = Some(Confirm::Open(path));
                    close = true;
                } else {
                    match ed.open(&path) {
                        Ok(()) => {
                            settings.editor.last_file = Some(path.display().to_string());
                            *changed = true;
                            close = true;
                        }
                        Err(e) => ed.status = Some((true, e)),
                    }
                }
            }
            FileMode::SaveAs => {
                if save_now(ed, Some(path), fd.embed_rules, settings, changed) {
                    close = true;
                    if ed.leave_after_save {
                        ed.leave_after_save = false;
                        next.set(AppState::Menu);
                    }
                }
            }
        }
    }
    if !close {
        ed.file = Some(fd);
    } else {
        ed.leave_after_save = false;
    }
}

/// a typed path: `~` expanded, a bare name into the user's folder, .json added
pub fn resolve_target(text: &str, mode: FileMode, user: Option<&Path>) -> PathBuf {
    let t = text.trim();
    let mut p = match (t.strip_prefix("~/"), std::env::var_os("HOME")) {
        (Some(rest), Some(home)) => PathBuf::from(home).join(rest),
        _ => PathBuf::from(t),
    };
    let bare = p.parent().is_none_or(|d| d.as_os_str().is_empty());
    if bare
        && let Some(u) = user
        && (mode == FileMode::SaveAs || !p.is_file())
    {
        p = u.join(p);
    }
    if p.extension().is_none() {
        p.set_extension("json");
    }
    p
}

fn confirm(
    ctx: &egui::Context,
    ed: &mut Editor,
    settings: &mut Settings,
    changed: &mut bool,
    next: &mut NextState<AppState>,
) {
    let Some(c) = ed.confirm.clone() else {
        return;
    };
    // leaving with nothing to lose doesn't ask
    if c == Confirm::Leave && !ed.dirty() {
        ed.confirm = None;
        next.set(AppState::Menu);
        return;
    }
    let name = ed
        .doc
        .as_ref()
        .map_or(String::new(), |d| d.course.meta.name.clone());
    let mut done = false;
    egui::Modal::new(egui::Id::new("editor-confirm")).show(ctx, |ui| {
        ui.set_max_width(460.0);
        match &c {
            Confirm::Leave => {
                ui.heading("Unsaved changes");
                ui.label(format!("\"{name}\" has changes that aren't saved."));
                ui.horizontal(|ui| {
                    if ui.button("Save and leave").clicked() {
                        done = true;
                        let has_path = ed.doc.as_ref().is_some_and(|d| d.path.is_some());
                        if has_path {
                            if save_now(ed, None, false, settings, changed) {
                                next.set(AppState::Menu);
                            }
                        } else {
                            open_file_dialog(ed, FileMode::SaveAs);
                            ed.leave_after_save = true;
                        }
                    }
                    if ui.button("Discard and leave").clicked() {
                        done = true;
                        ed.doc = None;
                        next.set(AppState::Menu);
                    }
                    if ui.button("Cancel").clicked() {
                        done = true;
                    }
                });
            }
            Confirm::Open(_) | Confirm::New(_) => {
                ui.heading("Unsaved changes");
                ui.label(format!("\"{name}\" has changes that aren't saved. Discard them?"));
                ui.horizontal(|ui| {
                    if ui.button("Discard").clicked() {
                        done = true;
                        match &c {
                            Confirm::Open(p) => {
                                if let Err(e) = ed.open(p) {
                                    ed.status = Some((true, e));
                                } else {
                                    settings.editor.last_file = Some(p.display().to_string());
                                    *changed = true;
                                }
                            }
                            Confirm::New(t) => ed.new_course(*t),
                            _ => {}
                        }
                    }
                    if ui.button("Cancel").clicked() {
                        done = true;
                    }
                });
            }
            Confirm::Reload => {
                ui.heading("Changed on disk");
                ui.label(format!(
                    "The file of \"{name}\" (or its rules file) was changed outside the editor, and you have unsaved edits."
                ));
                ui.horizontal(|ui| {
                    if ui.button("Reload (lose my edits)").clicked() {
                        done = true;
                        super::reload(ed);
                    }
                    if ui.button("Keep my edits").clicked() {
                        done = true;
                        ed.status = Some((false, "kept your edits; saving overwrites the file".into()));
                    }
                });
            }
        }
    });
    if done && ed.confirm.as_ref() == Some(&c) {
        ed.confirm = None;
    }
}

/// element and station ids on the floor
fn labels(ctx: &egui::Context, ed: &Editor, camera: &Camera, gt: &GlobalTransform) {
    let Some(doc) = &ed.doc else {
        return;
    };
    let c = &doc.course;
    let rect = ctx.content_rect();
    let painter = ctx.layer_painter(egui::LayerId::background());
    let font = egui::FontId::proportional(12.0);
    let to_screen = |p: [f64; 2]| -> Option<egui::Pos2> {
        let ndc = camera.world_to_ndc(gt, bevy_at(c, p, 0.0))?;
        if ndc.x.abs() > 1.0 || ndc.y.abs() > 1.0 || ndc.z < 0.0 {
            return None;
        }
        Some(egui::pos2(
            rect.min.x + (ndc.x + 1.0) / 2.0 * rect.width(),
            rect.min.y + (1.0 - ndc.y) / 2.0 * rect.height(),
        ))
    };
    let put = |p: [f64; 2], text: &str, color: egui::Color32| {
        if let Some(s) = to_screen(p) {
            let at = s + egui::vec2(0.0, 6.0);
            painter.text(
                at + egui::vec2(1.0, 1.0),
                egui::Align2::CENTER_TOP,
                text,
                font.clone(),
                egui::Color32::from_black_alpha(200),
            );
            painter.text(at, egui::Align2::CENTER_TOP, text, font.clone(), color);
        }
    };
    if c.elements.len() <= 200 {
        for (i, e) in c.elements.iter().enumerate() {
            let col = if ed.sel == Some(Sel::Element(i)) {
                egui::Color32::from_rgb(255, 220, 40)
            } else {
                egui::Color32::from_gray(235)
            };
            put([e.pose.x, e.pose.y], &e.id, col);
        }
    }
    for s in &c.field.stations {
        put(s.center, &s.id, egui::Color32::from_rgb(170, 200, 255));
    }
    for s in &c.start {
        put(
            [s.pose.x, s.pose.y],
            &format!("start {}", s.drone),
            egui::Color32::from_rgb(120, 230, 200),
        );
    }
}

fn status_line(ctx: &egui::Context, ed: &Editor) {
    egui::Area::new(egui::Id::new("editor-status"))
        .anchor(egui::Align2::LEFT_BOTTOM, [8.0, -8.0])
        .show(ctx, |ui| {
            egui::Frame::window(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    if let Some((is_err, text)) = &ed.status {
                        ui.colored_label(if *is_err { ERROR } else { OK }, text);
                        ui.separator();
                    }
                    if let (Some(h), Some(d)) = (ed.hover, &ed.doc) {
                        let m = d.course.meta.units.length.metres();
                        let u = d.course.meta.units.length.name();
                        ui.monospace(format!("x {:>7.1} y {:>7.1} {u}", h[0] / m, h[1] / m));
                        ui.separator();
                    }
                    let tool = match &ed.tool {
                        Tool::Select => String::new(),
                        Tool::Place(k) => format!("placing {k}: click the floor (Esc cancels)  "),
                        Tool::Station(k) => format!("placing a {k:?} station: click the floor  ").to_lowercase(),
                        Tool::Start => "placing a start spot: click the floor  ".into(),
                    };
                    ui.weak(format!(
                        "{tool}left drag move, handle rotates; right / middle drag pan; wheel zoom; Q/E rotate; arrows nudge; Del delete; Ctrl+D duplicate; Ctrl+Z/Y undo/redo; Alt no snap; V view; Esc menu"
                    ));
                });
            });
        });
}

/// "1 error", "2 errors"
fn plural(n: usize, word: &str) -> String {
    if n == 1 {
        format!("1 {word}")
    } else {
        format!("{n} {word}s")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_paths_resolve() {
        let user = Path::new("/u/courses");
        assert_eq!(
            resolve_target("mine", FileMode::SaveAs, Some(user)),
            PathBuf::from("/u/courses/mine.json")
        );
        assert_eq!(
            resolve_target(" /a/b.json ", FileMode::SaveAs, Some(user)),
            PathBuf::from("/a/b.json")
        );
        assert_eq!(
            resolve_target("/a/b", FileMode::Open, Some(user)),
            PathBuf::from("/a/b.json")
        );
        assert_eq!(
            resolve_target("x/y.json", FileMode::SaveAs, Some(user)),
            PathBuf::from("x/y.json")
        );
    }

    #[test]
    fn cites_read_as_one_line() {
        let c = Cite {
            doc: "setup".into(),
            page: 40,
            section: Some("5.1".into()),
            figure: None,
            as_written: Some("20' x 20'".into()),
            note: None,
        };
        assert_eq!(cite_line(&c), "setup p40 5.1: \"20' x 20'\"");
    }
}
