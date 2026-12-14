//! the free flight sandbox: a panel (F6, or the button on the panel's
//! title) to drop library elements into the live course in front of the
//! drone or at a clicked floor point, move, turn and delete them, apply the
//! result to the sim, save it as a custom course or open it in the editor.
//! nothing reaches the sim until Apply; pending elements are previewed

use super::files;
use super::geometry::Frame2;
use super::model::{self, EditorDoc, Sel, ops};
use super::view::{self, EditorGizmos};
use super::{Editor, adapter};
use crate::camera::MainCamera;
use crate::course::ActiveCourse;
use crate::settings::Settings;
use crate::shared::AppState;
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::input::EguiWantsInput;
use bevy_egui::{EguiContexts, egui};
use courses::{Course, CourseKind, Element, LoadedCourse, RulesRef};

/// how far in front of the drone a dropped element lands, m
const AHEAD_M: f64 = 1.0;
/// side by side spacing of several drops at once, m
const SIDE_M: f64 = 0.8;
/// room under the panel for the hud's bottom line, px
const BOTTOM_GAP: f32 = 40.0;

#[derive(Resource, Default)]
pub struct Sandbox {
    pub open: bool,
    /// the working copy of the live course
    pub doc: Option<EditorDoc>,
    /// the course the sim flies as the sandbox sees it (to tell what's pending)
    pub base: Option<Course>,
    /// the live course when it was copied (None: there was none)
    live_at_copy: Option<Course>,
    /// the library type to drop
    pub kind: String,
    /// the next floor click drops `kind`
    pub armed: bool,
    pub sel: Option<usize>,
    /// dragging the selection: grab offset and press point (course units),
    /// and whether the pointer left the press point yet
    pub drag: Option<([f64; 2], [f64; 2], bool)>,
    /// CODRONE_SIM_EDITOR drops waiting for the drone
    pub pending_drops: Vec<String>,
    /// CODRONE_SIM_EDITOR: apply right after the drops
    pub apply_after_drops: bool,
    pub save_path: String,
    pub status: Option<(bool, String)>,
    /// the preview of pending elements
    preview: Option<Entity>,
    previewed: Option<Course>,
}

impl Sandbox {
    /// elements not (or not like this) in the live course
    fn pending(&self) -> Vec<usize> {
        let (Some(doc), Some(base)) = (&self.doc, &self.base) else {
            return Vec::new();
        };
        doc.course
            .elements
            .iter()
            .enumerate()
            .filter(|(_, e)| !base.elements.iter().any(|b| b == *e))
            .map(|(i, _)| i)
            .collect()
    }

    /// live elements the sandbox removed
    fn removed<'a>(&self, base: &'a Course) -> Vec<&'a Element> {
        let Some(doc) = &self.doc else {
            return Vec::new();
        };
        base.elements
            .iter()
            .filter(|b| !doc.course.elements.iter().any(|e| e.id == b.id))
            .collect()
    }

    fn unapplied(&self) -> bool {
        match (&self.doc, &self.base) {
            (Some(d), Some(b)) => d.course != *b,
            _ => false,
        }
    }
}

/// copy the live course (or the free flight enclosure when none is loaded)
fn take_live(sb: &mut Sandbox, ed: &Editor, active: &ActiveCourse, link: &SimLink) {
    sb.live_at_copy = active.course.as_ref().map(|c| c.course.clone());
    let loaded = adapter::live_course(active, link).unwrap_or_else(|| {
        let c = files::new_course(files::Template::FreeFlight, &ed.library);
        LoadedCourse::new(c, &ed.library)
    });
    sb.base = Some(loaded.course.clone());
    let mut doc = EditorDoc::new(loaded, None, None);
    // the copy has no file: a rules file it names comes inline, so a saved
    // sandbox course stands on its own
    if matches!(doc.course.rules, Some(RulesRef::Path(_)))
        && let Some(r) = doc.rules.clone()
    {
        doc.course.rules = Some(RulesRef::Inline(Box::new(r)));
    }
    sb.doc = Some(doc);
    sb.sel = None;
    sb.drag = None;
    if sb.kind.is_empty() {
        sb.kind = ed
            .library
            .types
            .keys()
            .find(|k| *k == "arch_gate")
            .or_else(|| ed.library.types.keys().next())
            .cloned()
            .unwrap_or_default();
    }
}

/// the drone's floor point and heading (sim frame)
fn drone_frame(link: &SimLink) -> Option<Frame2> {
    let s = link.latest.as_ref()?;
    let (_, _, yaw) = s.truth.attitude.to_euler();
    Some(Frame2::new(s.truth.position.x, s.truth.position.y, yaw))
}

/// drop an element `ahead` m in front of the drone (and `side` m to its
/// left), facing the way the drone faces
fn drop_ahead(sb: &mut Sandbox, settings: &Settings, link: &SimLink, kind: &str, side: f64) {
    let (Some(doc), Some(f)) = (sb.doc.as_mut(), drone_frame(link)) else {
        sb.status = Some((true, "no drone position yet".into()));
        return;
    };
    let units = doc.course.meta.units;
    let m = units.length.metres();
    let p = f.apply([AHEAD_M, side]);
    let yaw = units.angle_from_si(f.yaw);
    let snap = view::snap_of(&settings.editor, doc, false);
    match doc.edit(|c, l| ops::place(c, l, kind, [p[0] / m, p[1] / m], yaw, &snap)) {
        Ok(i) => {
            sb.sel = Some(i);
            sb.status = Some((
                false,
                format!(
                    "dropped {} (Apply sends it to the sim)",
                    doc.course.elements[i].id
                ),
            ));
        }
        Err(e) => sb.status = Some((true, e)),
    }
}

fn apply(sb: &mut Sandbox, active: &mut ActiveCourse) {
    let Some(doc) = &sb.doc else {
        return;
    };
    let loaded = doc.loaded();
    adapter::apply_course(active, loaded);
    sb.base = Some(doc.course.clone());
    sb.live_at_copy = Some(doc.course.clone());
    sb.status = Some((false, "applied: the sim flies this course now".into()));
}

/// F6 (or the settings' key) opens and closes the panel; Delete removes
/// the selected element; pending CODRONE_SIM_EDITOR drops happen here
#[allow(clippy::too_many_arguments)]
pub fn keys(
    keys: Res<ButtonInput<KeyCode>>,
    egui: Option<Res<EguiWantsInput>>,
    settings: Res<Settings>,
    link: Res<SimLink>,
    ed: Res<Editor>,
    mut active: ResMut<ActiveCourse>,
    mut sb: ResMut<Sandbox>,
) {
    let sb = &mut *sb;
    let typing = egui.is_some_and(|e| e.wants_keyboard_input());
    let key =
        crate::pilot_input::key_from_name(&settings.editor.sandbox_key).unwrap_or(KeyCode::F6);
    if !typing && keys.just_pressed(key) {
        sb.open = !sb.open;
    }
    if !sb.open {
        return;
    }
    // follow the live course while nothing is pending
    let live_moved = active.course.as_ref().map(|c| &c.course) != sb.live_at_copy.as_ref();
    if sb.doc.is_none() || (!sb.unapplied() && live_moved) {
        take_live(sb, &ed, &active, &link);
    }
    if !sb.pending_drops.is_empty() && link.latest.is_some() {
        let drops = std::mem::take(&mut sb.pending_drops);
        let n = drops.len() as f64;
        for (k, kind) in drops.iter().enumerate() {
            let side = (k as f64 - (n - 1.0) / 2.0) * SIDE_M;
            drop_ahead(sb, &settings, &link, kind, side);
        }
        if sb.apply_after_drops {
            apply(sb, &mut active);
        }
    }
    if !typing
        && keys.just_pressed(KeyCode::Delete)
        && let (Some(doc), Some(i)) = (sb.doc.as_mut(), sb.sel)
    {
        let _ = doc.edit(|c, _| ops::delete(c, Sel::Element(i)));
        sb.sel = None;
    }
}

/// with the panel open: a click drops the armed type, or picks an element
/// of the course and drags it along the floor
#[allow(clippy::too_many_arguments)]
pub fn pointer(
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Option<Res<EguiWantsInput>>,
    settings: Res<Settings>,
    windows: Query<&Window, With<PrimaryWindow>>,
    cams: Query<(&Camera, &GlobalTransform), With<MainCamera>>,
    mut sb: ResMut<Sandbox>,
) {
    let sb = &mut *sb;
    if !sb.open {
        sb.drag = None;
        return;
    }
    // the button up ends a drag (also a press and release in one frame)
    if !buttons.pressed(MouseButton::Left)
        && sb.drag.take().is_some()
        && let Some(d) = sb.doc.as_mut()
    {
        d.end_gesture();
    }
    let over_ui = egui.is_some_and(|e| e.wants_any_pointer_input());
    let (Ok(window), Ok((camera, gt))) = (windows.single(), cams.single()) else {
        return;
    };
    let Some(floor) = view::cursor_floor(window, camera, gt) else {
        return;
    };
    let Some(doc) = sb.doc.as_mut() else {
        return;
    };
    let m = doc.course.meta.units.length.metres();
    let q = [floor[0] / m, floor[1] / m];
    let alt = keys.any_pressed([KeyCode::AltLeft, KeyCode::AltRight]);
    let snap = view::snap_of(&settings.editor, doc, alt);
    if buttons.just_pressed(MouseButton::Left) && !over_ui {
        if sb.armed {
            let kind = sb.kind.clone();
            match doc.edit(|c, l| ops::place(c, l, &kind, q, 0.0, &snap)) {
                Ok(i) => sb.sel = Some(i),
                Err(e) => sb.status = Some((true, e)),
            }
            sb.armed = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        } else if let Some(Sel::Element(i)) = model::pick(&doc.course, &doc.library, q) {
            sb.sel = Some(i);
            let p = &doc.course.elements[i].pose;
            sb.drag = Some(([q[0] - p.x, q[1] - p.y], q, false));
            doc.begin_gesture();
        }
    }
    // a click only selects: nothing moves before the pointer does
    if let Some((_, from, live)) = &mut sb.drag
        && !*live
        && super::geometry::dist(*from, q) * m > 0.02
    {
        *live = true;
    }
    if buttons.pressed(MouseButton::Left)
        && let (Some((grab, _, true)), Some(i)) = (sb.drag, sb.sel)
    {
        let to = [q[0] - grab[0], q[1] - grab[1]];
        let _ = doc.edit(|c, l| ops::move_to(c, l, Sel::Element(i), to, &snap));
    }
}

/// preview the pending elements (the live ones are the course plugin's)
pub fn sync(
    mut commands: Commands,
    mut sb: ResMut<Sandbox>,
    mut assets: crate::course::scene::PartAssets,
) {
    let sb = &mut *sb;
    let want = if sb.open && sb.unapplied() {
        sb.doc.as_ref().map(|d| d.course.clone())
    } else {
        None
    };
    if want == sb.previewed {
        return;
    }
    if let Some(e) = sb.preview.take() {
        commands.entity(e).despawn();
    }
    sb.previewed = want.clone();
    let (Some(_), Some(doc)) = (want, &sb.doc) else {
        return;
    };
    let root = commands
        .spawn((
            Name::new("sandbox preview"),
            Transform::default(),
            Visibility::default(),
        ))
        .id();
    let loaded = doc.loaded();
    for i in sb.pending() {
        view::spawn_element(&mut commands, &mut assets, doc, &loaded, i, root);
    }
    sb.preview = Some(root);
}

/// leaving flight hides the panel's preview
pub fn leave_flight(mut commands: Commands, mut sb: ResMut<Sandbox>) {
    if let Some(e) = sb.preview.take() {
        commands.entity(e).despawn();
    }
    sb.previewed = None;
    sb.drag = None;
}

/// outlines of the course's elements (pending ones brighter), the
/// selection, and a cross where a live element was removed
pub fn draw_gizmos(sb: Res<Sandbox>, mut g: Gizmos<EditorGizmos>) {
    if !sb.open {
        return;
    }
    let Some(doc) = &sb.doc else {
        return;
    };
    let c = &doc.course;
    let pending = sb.pending();
    for (i, e) in c.elements.iter().enumerate() {
        let frame = model::pose_frame(c, &e.pose);
        let shape = model::element_shape(c, &doc.library, e);
        let col = if sb.sel == Some(i) {
            Color::srgb(1.0, 0.85, 0.1)
        } else if pending.contains(&i) {
            Color::srgb(0.3, 0.9, 1.0)
        } else {
            Color::srgba(1.0, 1.0, 1.0, 0.25)
        };
        g.linestrip(
            shape
                .outline()
                .iter()
                .map(|p| view::bevy_at(c, frame.apply(*p), 0.004)),
            col,
        );
    }
    if let Some(base) = &sb.base {
        let m = c.meta.units.length.metres();
        for e in sb.removed(base) {
            let f = model::pose_frame(c, &e.pose);
            let r = 0.15 / m;
            let col = Color::srgb(0.95, 0.3, 0.2);
            g.line(
                view::bevy_at(c, f.apply([-r, -r]), 0.004),
                view::bevy_at(c, f.apply([r, r]), 0.004),
                col,
            );
            g.line(
                view::bevy_at(c, f.apply([-r, r]), 0.004),
                view::bevy_at(c, f.apply([r, -r]), 0.004),
                col,
            );
        }
    }
}

/// the sandbox window (in flight)
#[allow(clippy::too_many_arguments)]
pub fn draw_panel(
    mut contexts: EguiContexts,
    mut sb: ResMut<Sandbox>,
    mut ed: ResMut<Editor>,
    mut active: ResMut<ActiveCourse>,
    link: Res<SimLink>,
    mut settings: ResMut<Settings>,
    mut next: ResMut<NextState<AppState>>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let sb = &mut *sb;
    let key = settings.editor.sandbox_key.clone();
    if !sb.open {
        egui::Area::new(egui::Id::new("sandbox-button"))
            .anchor(egui::Align2::LEFT_BOTTOM, [8.0, -BOTTOM_GAP])
            .show(ctx, |ui| {
                if ui
                    .button(format!("Sandbox ({key})"))
                    .on_hover_text("drop field elements into free flight")
                    .clicked()
                {
                    sb.open = true;
                }
            });
        return Ok(());
    }
    let mut open = true;
    let mut to_editor = false;
    let mut settings_changed = false;
    egui::Window::new("Sandbox")
        .id(egui::Id::new("sandbox-window"))
        .open(&mut open)
        .anchor(egui::Align2::LEFT_BOTTOM, [8.0, -BOTTOM_GAP])
        .default_width(330.0)
        .resizable(false)
        .show(ctx, |ui| {
            let Some(doc) = sb.doc.as_ref() else {
                ui.label("loading the course...");
                return;
            };
            ui.weak(format!("course: {}", doc.course.meta.name));
            ui.horizontal(|ui| {
                ui.label("Element");
                let label = ed
                    .library
                    .types
                    .get(&sb.kind)
                    .map_or(sb.kind.clone(), |t| t.label.clone());
                egui::ComboBox::from_id_salt("sandbox-kind")
                    .selected_text(label)
                    .width(190.0)
                    .show_ui(ui, |ui| {
                        for (kit, title) in [
                            (courses::library::Kit::Field, "field kit"),
                            (courses::library::Kit::Game, "game"),
                            (courses::library::Kit::Marker, "markers"),
                        ] {
                            ui.weak(title);
                            for (k, t) in ed.library.types.iter().filter(|(_, t)| t.kit == kit) {
                                ui.selectable_value(&mut sb.kind, k.clone(), &t.label);
                            }
                        }
                    });
            });
            ui.horizontal(|ui| {
                if ui.button("Drop in front of the drone").clicked() {
                    let kind = sb.kind.clone();
                    drop_ahead(sb, &settings, &link, &kind, 0.0);
                }
                ui.toggle_value(&mut sb.armed, "Click the floor")
                    .on_hover_text("the next click on the floor drops it (Shift keeps dropping)");
            });
            ui.separator();
            let pending = sb.pending();
            let Some(doc) = sb.doc.as_mut() else {
                return;
            };
            let units = doc.course.meta.units;
            ui.label(format!(
                "{} elements, {} new or changed (not in the sim until Apply)",
                doc.course.elements.len(),
                pending.len()
            ));
            egui::ScrollArea::vertical()
                .max_height(160.0)
                .show(ui, |ui| {
                    for (i, e) in doc.course.elements.iter().enumerate() {
                        let mark = if pending.contains(&i) { " (new)" } else { "" };
                        if ui
                            .selectable_label(sb.sel == Some(i), format!("{}{mark}", e.id))
                            .clicked()
                        {
                            sb.sel = Some(i);
                        }
                    }
                });
            if let Some(i) = sb.sel.filter(|i| *i < doc.course.elements.len()) {
                let snap = view::snap_of(&settings.editor, doc, false);
                let step = if snap.angle > 0.0 {
                    snap.angle
                } else {
                    15f64.to_radians() / units.angle.radians()
                };
                let quarter = 90f64.to_radians() / units.angle.radians();
                ui.horizontal(|ui| {
                    ui.label(&doc.course.elements[i].id);
                    for (label, d) in [
                        ("left 90", quarter),
                        ("left", step),
                        ("right", -step),
                        ("right 90", -quarter),
                    ] {
                        if ui.button(label).clicked() {
                            let _ = doc.edit(|c, _| ops::rotate_by(c, Sel::Element(i), d, &snap));
                        }
                    }
                    if ui.button("Delete").on_hover_text("Del").clicked() {
                        let _ = doc.edit(|c, _| ops::delete(c, Sel::Element(i)));
                        sb.sel = None;
                    }
                });
                ui.weak("drag it on the floor to move it (Alt: off the grid)");
            }
            ui.separator();
            let unapplied = sb.unapplied();
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(unapplied, egui::Button::new("Apply to the sim"))
                    .clicked()
                {
                    apply(sb, &mut active);
                }
                if ui
                    .add_enabled(unapplied, egui::Button::new("Revert"))
                    .on_hover_text("back to the course the sim flies")
                    .clicked()
                {
                    take_live(sb, &ed, &active, &link);
                }
                if ui.button("Open in the editor").clicked() {
                    to_editor = true;
                }
            });
            ui.horizontal(|ui| {
                if sb.save_path.is_empty() {
                    sb.save_path = files::user_dir()
                        .map(|d| d.join("sandbox.json").display().to_string())
                        .unwrap_or_else(|| "sandbox.json".into());
                }
                ui.add(egui::TextEdit::singleline(&mut sb.save_path).desired_width(220.0));
                if ui
                    .button("Save as course")
                    .on_hover_text("a custom course file, rules included")
                    .clicked()
                    && let Some(doc) = sb.doc.as_mut()
                {
                    let target = super::panels::resolve_target(
                        &sb.save_path,
                        super::FileMode::SaveAs,
                        files::user_dir().as_deref(),
                    );
                    let _ = doc.edit(|c, _| {
                        c.meta.kind = CourseKind::Custom;
                        if !c.meta.name.ends_with("(sandbox)") {
                            c.meta.name = format!("{} (sandbox)", c.meta.name);
                        }
                        Ok(())
                    });
                    sb.status = Some(match doc.save(&target, true) {
                        Ok(()) => {
                            settings.editor.last_file = Some(target.display().to_string());
                            settings_changed = true;
                            (false, format!("saved {}", target.display()))
                        }
                        Err(e) => (true, e),
                    });
                }
            });
            if let Some((bad, text)) = &sb.status {
                let col = if *bad {
                    egui::Color32::from_rgb(230, 97, 60)
                } else {
                    egui::Color32::from_rgb(86, 180, 233)
                };
                ui.colored_label(col, text);
            }
            ui.weak(format!("{key} closes this panel"));
        });
    if !open {
        sb.open = false;
    }
    if to_editor && let Some(doc) = &sb.doc {
        let mut d = doc.clone();
        if d.path.is_none() {
            // an unsaved copy in the editor: Save asks for a file
            d = EditorDoc::untitled(d.course.clone(), &ed.library);
        }
        ed.set_doc(d);
        sb.open = false;
        next.set(AppState::Editor);
    }
    if settings_changed && let Err(e) = settings.save() {
        warn!("[sandbox] couldn't save the settings: {e}");
    }
    Ok(())
}
