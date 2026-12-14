//! the course editor (top-down and 3d views, grid and snapping, place,
//! rotate, duplicate, delete, colours, start spots, pilot stations, rules
//! form, validate, save, hot reload) and the free flight sandbox. M5, owner U2
//!
//! - `model`: the editing model and its operations (pure, tested)
//! - `geometry`, `params`: snapping, track paths, footprints; parameter
//!   defaults, units and checks (pure, tested)
//! - `files`: where course files live, templates, recovery copies
//! - `form`: a generic json form (rules, list params)
//! - `view`: camera, picking and dragging, visuals, gizmos
//! - `panels`: the egui windows
//! - `sandbox`: dropping elements into free flight
//! - `adapter`: the one place other owners' apis are called
//!
//! see docs/editor.md

mod adapter;
mod files;
mod form;
mod geometry;
mod json;
mod model;
mod panels;
mod params;
mod sandbox;
mod view;

use crate::shared::AppState;
use bevy::prelude::*;
use bevy_egui::EguiPrimaryContextPass;
use bevy_egui::input::EguiWantsInput;
use courses::{ElementLibrary, StationKind};
use model::{EditorDoc, Sel, ops};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

pub use view::EditorGizmos;

pub struct EditorPlugin;

impl Plugin for EditorPlugin {
    fn build(&self, app: &mut App) {
        let (library, library_path) = adapter::library();
        app.insert_resource(Editor::new(library, library_path))
            .init_resource::<view::Shown>()
            .init_resource::<sandbox::Sandbox>()
            .init_gizmo_group::<EditorGizmos>()
            .add_systems(Startup, (view::configure_gizmos, open_from_env))
            .add_systems(OnEnter(AppState::Editor), enter)
            .add_systems(OnExit(AppState::Editor), leave)
            .add_systems(
                Update,
                (
                    keys,
                    view::pointer,
                    poll_files,
                    view::sync_rig,
                    view::sync_visuals,
                    view::sync_ghost,
                    view::draw_gizmos,
                )
                    .chain()
                    .run_if(in_state(AppState::Editor)),
            )
            .add_systems(
                Update,
                (
                    sandbox::keys,
                    sandbox::pointer,
                    sandbox::sync,
                    sandbox::draw_gizmos,
                )
                    .chain()
                    .run_if(in_state(AppState::Flying)),
            )
            .add_systems(
                PostUpdate,
                view::place_camera
                    .before(bevy::transform::TransformSystems::Propagate)
                    .before(bevy::camera::CameraUpdateSystems)
                    .run_if(in_state(AppState::Editor)),
            )
            .add_systems(
                EguiPrimaryContextPass,
                (
                    panels::draw.run_if(in_state(AppState::Editor)),
                    sandbox::draw_panel.run_if(in_state(AppState::Flying)),
                ),
            )
            .add_systems(OnExit(AppState::Flying), sandbox::leave_flight)
            .add_systems(Last, save_recovery_on_exit);
    }
}

/// editor section of the settings file
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EditorSettings {
    /// grid size, m; the editor shows it in the open course's unit
    /// (0.1524 m = 6 in)
    pub grid_m: f64,
    /// a heavier grid line every this many cells
    pub major_every: u32,
    pub show_grid: bool,
    pub snap_grid: bool,
    /// rotation step, deg (15, 45 or 90; 0 = free)
    pub angle_step_deg: f64,
    /// a track's start snaps to another track's free end
    pub snap_connectors: bool,
    /// how near a track end must come to snap, m
    pub connector_radius_m: f64,
    /// open in the top-down view (else the 3d view)
    pub top_down: bool,
    /// the course file opened or saved last
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_file: Option<String>,
    /// opens the sandbox panel in free flight (a key name like "F6")
    pub sandbox_key: String,
}

impl Default for EditorSettings {
    fn default() -> EditorSettings {
        EditorSettings {
            grid_m: 0.1524,
            major_every: 4,
            show_grid: true,
            snap_grid: true,
            angle_step_deg: 15.0,
            snap_connectors: true,
            connector_radius_m: 0.1,
            top_down: true,
            last_file: None,
            sandbox_key: "F6".into(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Tool {
    Select,
    /// the next floor click places an element of this library type
    Place(String),
    Station(StationKind),
    Start,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViewMode {
    TopDown,
    Orbit,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drag {
    pub sel: Sel,
    /// where the pointer held the selection, from its origin (course units)
    pub grab: [f64; 2],
    /// dragging the rotate handle
    pub rotate: bool,
    /// where the press was (course units): nothing moves until the pointer
    /// leaves it, so a click only selects
    pub from: [f64; 2],
    pub live: bool,
}

/// something that throws away unsaved edits, waiting for a yes
#[derive(Clone, Debug, PartialEq)]
pub enum Confirm {
    /// back to the main menu
    Leave,
    Open(PathBuf),
    New(files::Template),
    /// the open file changed on disk
    Reload,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FileMode {
    Open,
    SaveAs,
}

/// the open / save as window
#[derive(Clone, Debug)]
pub struct FileDialog {
    pub mode: FileMode,
    pub path: String,
    pub files: Vec<PathBuf>,
    /// save as: put the rules into the course file
    pub embed_rules: bool,
}

/// the editor's state
#[derive(Resource)]
pub struct Editor {
    pub library: ElementLibrary,
    pub library_path: Option<PathBuf>,
    pub doc: Option<EditorDoc>,
    pub sel: Option<Sel>,
    pub tool: Tool,
    pub view: ViewMode,
    pub cam: view::EditorCam,
    pub drag: Option<Drag>,
    /// the floor point under the pointer (sim, m)
    pub hover: Option<[f64; 2]>,
    pub problems: Vec<courses::validate::Problem>,
    pub show_problems: bool,
    pub show_rules: bool,
    /// the inspector lists every parameter's source and citations
    pub show_sources: bool,
    pub file: Option<FileDialog>,
    pub confirm: Option<Confirm>,
    /// (is an error, text) shown in the status line
    pub status: Option<(bool, String)>,
    /// the rules being edited in the form, and why they don't fit yet
    pub rules_draft: Option<json::Value>,
    pub rules_error: Option<String>,
    /// bumped when what the visuals depend on changes wholesale
    pub generation: u64,
    /// fit the camera to the course next frame
    pub frame_request: bool,
    /// leave for the menu once the pending save is done
    pub leave_after_save: bool,
    watcher: Option<adapter::Watcher>,
    poll_timer: f32,
    /// the doc revision `problems` belong to
    validated: Option<u64>,
    /// the main camera's mode (and orbit follow) before the editor took it
    saved_rig: Option<(crate::camera::CameraKind, bool)>,
}

impl Editor {
    fn new(library: ElementLibrary, library_path: Option<PathBuf>) -> Editor {
        Editor {
            library,
            library_path,
            doc: None,
            sel: None,
            tool: Tool::Select,
            view: ViewMode::TopDown,
            cam: view::EditorCam::default(),
            drag: None,
            hover: None,
            problems: Vec::new(),
            show_problems: false,
            show_rules: false,
            show_sources: false,
            file: None,
            confirm: None,
            status: None,
            rules_draft: None,
            rules_error: None,
            generation: 0,
            frame_request: true,
            leave_after_save: false,
            watcher: None,
            poll_timer: 0.0,
            validated: None,
            saved_rig: None,
        }
    }

    /// make `doc` the open course
    pub fn set_doc(&mut self, doc: EditorDoc) {
        self.watcher = Some(watcher_for(&doc, self.library_path.clone()));
        self.doc = Some(doc);
        self.sel = None;
        self.drag = None;
        self.tool = Tool::Select;
        self.rules_draft = None;
        self.rules_error = None;
        self.generation += 1;
        self.frame_request = true;
        self.revalidate();
    }

    pub fn open(&mut self, path: &std::path::Path) -> Result<(), String> {
        let doc = EditorDoc::open(path, &self.library)?;
        self.set_doc(doc);
        self.status = Some((false, format!("opened {}", path.display())));
        Ok(())
    }

    pub fn new_course(&mut self, t: files::Template) {
        let c = files::new_course(t, &self.library);
        self.set_doc(EditorDoc::untitled(c, &self.library));
        self.status = Some((false, format!("new course from \"{}\"", t.label())));
    }

    /// save to `target` (the doc's own file when None)
    pub fn save(&mut self, target: Option<PathBuf>, embed_rules: bool) -> Result<PathBuf, String> {
        let doc = self.doc.as_mut().ok_or("no course open")?;
        let target = target
            .or_else(|| doc.path.clone())
            .ok_or("save as: no file yet")?;
        doc.save(&target, embed_rules)?;
        // our own write isn't an outside change
        self.watcher = Some(watcher_for(doc, self.library_path.clone()));
        self.status = Some((false, format!("saved {}", target.display())));
        self.revalidate();
        Ok(target)
    }

    pub fn revalidate(&mut self) {
        self.problems = self
            .doc
            .as_ref()
            .map(|d| adapter::validate(&d.loaded()))
            .unwrap_or_default();
        self.validated = self.doc.as_ref().map(EditorDoc::revision);
    }

    pub fn undo(&mut self) {
        if let Some(d) = &mut self.doc
            && d.undo()
        {
            self.after_history();
        }
    }

    pub fn redo(&mut self) {
        if let Some(d) = &mut self.doc
            && d.redo()
        {
            self.after_history();
        }
    }

    fn after_history(&mut self) {
        self.rules_draft = None;
        self.rules_error = None;
        self.clamp_selection();
    }

    /// drop a selection that points past the end after an undo or reload
    pub fn clamp_selection(&mut self) {
        let Some(d) = &self.doc else {
            self.sel = None;
            return;
        };
        let ok = match self.sel {
            Some(Sel::Element(i)) => i < d.course.elements.len(),
            Some(Sel::Station(i)) => i < d.course.field.stations.len(),
            Some(Sel::Start(i)) => i < d.course.start.len(),
            None => true,
        };
        if !ok {
            self.sel = None;
        }
    }

    pub fn delete_selection(&mut self) {
        if let (Some(d), Some(s)) = (&mut self.doc, self.sel) {
            match d.edit(|c, _| ops::delete(c, s)) {
                Ok(()) => self.sel = None,
                Err(e) => self.status = Some((true, e)),
            }
        }
    }

    pub fn duplicate_selection(&mut self, settings: &EditorSettings) {
        let (Some(d), Some(Sel::Element(i))) = (&mut self.doc, self.sel) else {
            return;
        };
        let snap = view::snap_of(settings, d, false);
        // one grid step and a bit, so the copy is plainly separate
        let offset = (0.3 / d.course.meta.units.length.metres()).max(snap.grid);
        match d.edit(|c, l| ops::duplicate(c, l, i, offset, &snap)) {
            Ok(j) => self.sel = Some(Sel::Element(j)),
            Err(e) => self.status = Some((true, e)),
        }
    }

    /// turn the selection by `steps` angle steps (left positive)
    pub fn rotate_selection(&mut self, settings: &EditorSettings, steps: f64) {
        let (Some(d), Some(s)) = (&mut self.doc, self.sel) else {
            return;
        };
        let snap = view::snap_of(settings, d, false);
        let step = if snap.angle > 0.0 {
            snap.angle
        } else {
            15f64.to_radians() / d.course.meta.units.angle.radians()
        };
        if let Err(e) = d.edit(|c, _| ops::rotate_by(c, s, steps * step, &snap)) {
            self.status = Some((true, e));
        }
    }

    pub fn nudge_selection(&mut self, settings: &EditorSettings, dx: f64, dy: f64) {
        let (Some(d), Some(s)) = (&mut self.doc, self.sel) else {
            return;
        };
        let snap = view::snap_of(settings, d, false);
        let step = if snap.grid > 0.0 {
            snap.grid
        } else {
            settings.grid_m / d.course.meta.units.length.metres()
        };
        if let Some((p, _)) = ops::pose_of(&d.course, s) {
            let to = [p[0] + dx * step, p[1] + dy * step];
            // no connector pull for a nudge
            let snap = model::Snap {
                connector: 0.0,
                ..snap
            };
            if let Err(e) = d.edit(|c, l| ops::move_to(c, l, s, to, &snap)) {
                self.status = Some((true, e));
            }
        }
    }

    pub fn dirty(&self) -> bool {
        self.doc.as_ref().is_some_and(EditorDoc::dirty)
    }
}

fn watcher_for(doc: &EditorDoc, library: Option<PathBuf>) -> adapter::Watcher {
    let mut paths: Vec<PathBuf> = doc.path.iter().cloned().collect();
    paths.extend(doc.rules_file());
    paths.extend(library);
    adapter::watcher(paths)
}

/// into the editor: open the last course (or the course being flown, or a
/// new one) if nothing is open; take over the main camera
fn enter(
    mut ed: ResMut<Editor>,
    settings: Res<crate::settings::Settings>,
    active: Res<crate::course::ActiveCourse>,
    mut rig: ResMut<crate::camera::CameraRig>,
) {
    ed.saved_rig = Some((rig.kind, rig.orbit.follow));
    rig.orbit.follow = false;
    if ed.doc.is_none() {
        let last = settings
            .editor
            .last_file
            .as_ref()
            .map(PathBuf::from)
            .filter(|p| p.is_file());
        let flown = active
            .course
            .as_ref()
            .and_then(|c| c.path.clone())
            .filter(|p| p.is_file());
        let opened = match last.or(flown) {
            Some(p) => match ed.open(&p) {
                Ok(()) => true,
                Err(e) => {
                    ed.status = Some((true, e));
                    false
                }
            },
            None => false,
        };
        if !opened {
            ed.new_course(files::Template::EmptyField);
        }
        ed.view = if settings.editor.top_down {
            ViewMode::TopDown
        } else {
            ViewMode::Orbit
        };
    }
    ed.frame_request = true;
}

fn leave(
    mut commands: Commands,
    mut ed: ResMut<Editor>,
    mut shown: ResMut<view::Shown>,
    mut rig: ResMut<crate::camera::CameraRig>,
) {
    view::clear(&mut commands, &mut shown);
    if let Some((kind, follow)) = ed.saved_rig.take() {
        rig.kind = kind;
        rig.orbit.follow = follow;
    }
    ed.drag = None;
}

/// editor keys (ignored while a text field has the keyboard)
fn keys(
    keys: Res<ButtonInput<KeyCode>>,
    egui: Option<Res<EguiWantsInput>>,
    mut ed: ResMut<Editor>,
    settings: Res<crate::settings::Settings>,
    mut next: ResMut<NextState<AppState>>,
    windows: Query<&Window, With<bevy::window::PrimaryWindow>>,
) {
    if ed.frame_request
        && let Some(doc) = &ed.doc
    {
        let aspect = windows
            .single()
            .map_or(16.0 / 9.0, |w| w.width() / w.height().max(1.0));
        let course = doc.course.clone();
        view::frame_course(&course, &mut ed.cam, aspect);
        ed.frame_request = false;
    }
    // Esc closes a dialog first
    if keys.just_pressed(KeyCode::Escape) && (ed.confirm.is_some() || ed.file.is_some()) {
        ed.confirm = None;
        ed.file = None;
        ed.leave_after_save = false;
        return;
    }
    if egui.is_some_and(|e| e.wants_keyboard_input()) || ed.confirm.is_some() || ed.file.is_some() {
        return;
    }
    let ctrl = keys.any_pressed([
        KeyCode::ControlLeft,
        KeyCode::ControlRight,
        KeyCode::SuperLeft,
    ]);
    let shift = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
    let es = &settings.editor;
    let hit = |k| keys.just_pressed(k);
    if hit(KeyCode::Escape) {
        if ed.tool != Tool::Select {
            ed.tool = Tool::Select;
        } else if ed.dirty() {
            ed.confirm = Some(Confirm::Leave);
        } else {
            next.set(AppState::Menu);
        }
    }
    if ctrl {
        if hit(KeyCode::KeyZ) {
            if shift { ed.redo() } else { ed.undo() }
        }
        if hit(KeyCode::KeyY) {
            ed.redo();
        }
        if hit(KeyCode::KeyD) {
            ed.duplicate_selection(es);
        }
        if hit(KeyCode::KeyS) {
            let untitled = ed.doc.as_ref().is_some_and(|d| d.path.is_none());
            if shift || untitled {
                panels::open_file_dialog(&mut ed, FileMode::SaveAs);
            } else if let Err(e) = ed.save(None, false) {
                ed.status = Some((true, e));
            }
        }
        if hit(KeyCode::KeyO) {
            panels::open_file_dialog(&mut ed, FileMode::Open);
        }
        if hit(KeyCode::KeyN) {
            if ed.dirty() {
                ed.confirm = Some(Confirm::New(files::Template::EmptyField));
            } else {
                ed.new_course(files::Template::EmptyField);
            }
        }
        return;
    }
    if hit(KeyCode::Delete) || hit(KeyCode::Backspace) {
        ed.delete_selection();
    }
    for (k, sign) in [(KeyCode::KeyQ, 1.0), (KeyCode::KeyE, -1.0)] {
        if !hit(k) {
            continue;
        }
        if shift {
            // a quarter turn whatever the step
            let sel = ed.sel;
            if let (Some(d), Some(s)) = (&mut ed.doc, sel) {
                let q = 90f64.to_radians() / d.course.meta.units.angle.radians();
                let snap = view::snap_of(es, d, false);
                let _ = d.edit(|c, _| ops::rotate_by(c, s, sign * q, &snap));
            }
        } else {
            ed.rotate_selection(es, sign);
        }
    }
    // arrows nudge one grid step; up is +x (away from the pilot), left +y
    for (k, dx, dy) in [
        (KeyCode::ArrowUp, 1.0, 0.0),
        (KeyCode::ArrowDown, -1.0, 0.0),
        (KeyCode::ArrowLeft, 0.0, 1.0),
        (KeyCode::ArrowRight, 0.0, -1.0),
    ] {
        if hit(k) {
            ed.nudge_selection(es, dx, dy);
        }
    }
    if hit(KeyCode::KeyV) {
        ed.view = match ed.view {
            ViewMode::TopDown => ViewMode::Orbit,
            ViewMode::Orbit => ViewMode::TopDown,
        };
    }
    if hit(KeyCode::KeyF) {
        ed.frame_request = true;
    }
}

/// hot reload: poll the open file, its rules file and the library twice a
/// second. an unedited course reloads at once; edits ask first
fn poll_files(mut ed: ResMut<Editor>, time: Res<Time>) {
    ed.poll_timer += time.delta_secs();
    if ed.poll_timer < 0.5 {
        return;
    }
    ed.poll_timer = 0.0;
    // keep the problem count current, not during a drag
    if ed.drag.is_none() && ed.doc.as_ref().map(EditorDoc::revision) != ed.validated {
        ed.revalidate();
    }
    let changed = match &mut ed.watcher {
        Some(w) => w.changed_files(),
        None => return,
    };
    files_changed(&mut ed, &changed);
}

/// react to files changed on disk: the library reloads; the open course
/// (or its rules file) reloads when unedited, else the user is asked
pub fn files_changed(ed: &mut Editor, changed: &[PathBuf]) {
    if changed.is_empty() {
        return;
    }
    if ed
        .library_path
        .as_ref()
        .is_some_and(|l| changed.contains(l))
    {
        let (lib, path) = adapter::library();
        ed.library = lib.clone();
        ed.library_path = path;
        if let Some(d) = &mut ed.doc {
            d.library = lib;
        }
        ed.generation += 1;
        ed.revalidate();
        ed.status = Some((false, "element library reloaded (changed on disk)".into()));
    }
    let doc_files: Vec<PathBuf> = ed
        .doc
        .as_ref()
        .map(|d| d.path.iter().cloned().chain(d.rules_file()).collect())
        .unwrap_or_default();
    if changed.iter().any(|c| doc_files.contains(c)) {
        if ed.dirty() {
            ed.confirm = Some(Confirm::Reload);
        } else {
            reload(ed);
        }
    }
}

/// reopen the course from disk, keeping the selection and the camera
pub fn reload(ed: &mut Editor) {
    let Some(path) = ed.doc.as_ref().and_then(|d| d.path.clone()) else {
        return;
    };
    let (sel, cam, view) = (ed.sel, ed.cam.clone(), ed.view);
    match EditorDoc::open(&path, &ed.library) {
        Ok(doc) => {
            ed.set_doc(doc);
            ed.sel = sel;
            ed.clamp_selection();
            ed.cam = cam;
            ed.view = view;
            ed.frame_request = false;
            ed.status = Some((
                false,
                format!("reloaded {} (changed on disk)", path.display()),
            ));
        }
        Err(e) => {
            // keep what's open; poll again on the next change
            let lib = ed.library_path.clone();
            ed.watcher = ed.doc.as_ref().map(|d| watcher_for(d, lib));
            ed.status = Some((true, format!("not reloaded: {e}")));
        }
    }
}

/// the app closing with unsaved edits: keep them in a recovery file
fn save_recovery_on_exit(mut exits: MessageReader<AppExit>, ed: Res<Editor>) {
    if exits.read().next().is_none() {
        return;
    }
    let Some(doc) = ed.doc.as_ref().filter(|d| d.dirty()) else {
        return;
    };
    let Some(path) = files::recovery_path(doc.path.as_deref(), &doc.course.meta.name) else {
        return;
    };
    let text = adapter::course_to_json(&doc.loaded());
    let written = path
        .parent()
        .map_or(Ok(()), std::fs::create_dir_all)
        .and_then(|()| std::fs::write(&path, text));
    match written {
        Ok(()) => warn!("[editor] unsaved edits kept in {}", path.display()),
        Err(e) => error!("[editor] unsaved edits lost: {}: {e}", path.display()),
    }
}

/// what CODRONE_SIM_EDITOR asks for at startup (screenshots and tests)
#[derive(Debug, Default, PartialEq)]
pub struct EnvRequest {
    pub open: Option<String>,
    pub new: Option<files::Template>,
    pub orbit: bool,
    pub select: Option<String>,
    pub problems: bool,
    pub rules: bool,
    pub sources: bool,
    pub files: bool,
    /// free flight with the sandbox open
    pub sandbox: bool,
    /// sandbox: drop these types in front of the drone
    pub drop: Vec<String>,
    /// sandbox: apply the drops to the sim
    pub apply: bool,
    pub unknown: Vec<String>,
}

/// "open:assets/courses/x.json,view:3d,select:arch_red,problems,rules,
/// sources,files,new[:free-flight],sandbox,drop:arch_gate,apply"
pub fn parse_env_request(text: &str) -> EnvRequest {
    let mut r = EnvRequest::default();
    for word in text.split(',').map(str::trim).filter(|w| !w.is_empty()) {
        let (name, arg) = word.split_once(':').unwrap_or((word, ""));
        match name {
            "open" => r.open = Some(arg.to_string()),
            "new" => {
                r.new = Some(if arg == "free-flight" {
                    files::Template::FreeFlight
                } else {
                    files::Template::EmptyField
                })
            }
            "view" => r.orbit = arg == "3d" || arg == "orbit",
            "select" => r.select = Some(arg.to_string()),
            "problems" | "validate" => r.problems = true,
            "rules" => r.rules = true,
            "sources" => r.sources = true,
            "files" => r.files = true,
            "sandbox" => r.sandbox = true,
            "drop" => r.drop.push(arg.to_string()),
            "apply" => r.apply = true,
            _ => r.unknown.push(word.to_string()),
        }
    }
    r
}

fn open_from_env(
    mut ed: ResMut<Editor>,
    mut sb: ResMut<sandbox::Sandbox>,
    mut next: ResMut<NextState<AppState>>,
) {
    let Ok(text) = std::env::var("CODRONE_SIM_EDITOR") else {
        return;
    };
    let r = parse_env_request(&text);
    for w in &r.unknown {
        warn!("[editor] CODRONE_SIM_EDITOR: unknown entry {w:?}");
    }
    if r.sandbox {
        sb.open = true;
        sb.pending_drops = r.drop.clone();
        sb.apply_after_drops = r.apply;
        next.set(AppState::Flying);
        return;
    }
    if let Some(t) = r.new {
        ed.new_course(t);
    }
    if let Some(p) = &r.open
        && let Err(e) = ed.open(std::path::Path::new(p))
    {
        error!("[editor] CODRONE_SIM_EDITOR: {e}");
        ed.status = Some((true, e));
    }
    if r.orbit {
        ed.view = ViewMode::Orbit;
    }
    if let Some(id) = &r.select
        && let Some(d) = &ed.doc
    {
        ed.sel = d
            .course
            .element(id)
            .map(|(i, _)| Sel::Element(i))
            .or_else(|| {
                d.course
                    .field
                    .stations
                    .iter()
                    .position(|s| s.id == *id)
                    .map(Sel::Station)
            });
    }
    ed.show_problems = r.problems;
    ed.show_rules = r.rules;
    ed.show_sources = r.sources;
    if r.files {
        panels::open_file_dialog(&mut ed, FileMode::Open);
    }
    next.set(AppState::Editor);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn env_requests_parse() {
        let r = parse_env_request(
            "open:assets/courses/x.json, view:3d,select:arch_red,problems,rules,bogus",
        );
        assert_eq!(r.open.as_deref(), Some("assets/courses/x.json"));
        assert!(r.orbit && r.problems && r.rules && !r.sandbox);
        assert_eq!(r.select.as_deref(), Some("arch_red"));
        assert_eq!(r.unknown, ["bogus"]);
        let s = parse_env_request("sandbox,drop:arch_gate,drop:landing_pad,apply");
        assert!(s.sandbox && s.apply);
        assert_eq!(s.drop, ["arch_gate", "landing_pad"]);
        assert_eq!(
            parse_env_request("new:free-flight").new,
            Some(files::Template::FreeFlight)
        );
        assert_eq!(
            parse_env_request("new").new,
            Some(files::Template::EmptyField)
        );
    }

    #[test]
    fn files_changed_outside_reload_or_ask() {
        let dir = std::env::temp_dir().join(format!("editor-reload-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("c.json");
        std::fs::write(&path, model::tests::COURSE).unwrap();
        let lib = model::tests::lib();
        let mut ed = Editor::new(lib, None);
        ed.open(&path).unwrap();
        ed.sel = Some(Sel::Element(1));
        // edited outside: one more element. the watcher sees it
        let mut course: courses::Course = json::from_str(model::tests::COURSE).unwrap();
        let mut extra = course.elements[0].clone();
        extra.id = "arch_extra".into();
        course.elements.push(extra);
        std::fs::write(&path, course.to_json()).unwrap();
        let changed = ed.watcher.as_mut().unwrap().changed_files();
        assert_eq!(changed, std::slice::from_ref(&path));
        files_changed(&mut ed, &changed);
        let doc = ed.doc.as_ref().unwrap();
        assert_eq!(doc.course.elements.len(), 3, "reloaded");
        assert!(!doc.dirty());
        assert_eq!(ed.sel, Some(Sel::Element(1)), "selection kept");
        assert_eq!(ed.confirm, None);
        // with unsaved edits it asks instead
        ed.delete_selection();
        assert!(ed.dirty());
        files_changed(&mut ed, std::slice::from_ref(&path));
        assert_eq!(ed.confirm, Some(Confirm::Reload));
        assert_eq!(
            ed.doc.as_ref().unwrap().course.elements.len(),
            2,
            "edits kept until asked"
        );
        // our own save is no outside change
        ed.confirm = None;
        ed.save(None, false).unwrap();
        assert!(ed.watcher.as_mut().unwrap().changed_files().is_empty());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn editor_settings_round_trip_and_default() {
        let s = EditorSettings::default();
        let text = toml::to_string(&s).unwrap();
        assert_eq!(toml::from_str::<EditorSettings>(&text).unwrap(), s);
        assert_eq!(toml::from_str::<EditorSettings>("").unwrap(), s);
        assert!((s.grid_m - 6.0 * 0.0254).abs() < 1e-12, "a 6 in grid");
    }
}
