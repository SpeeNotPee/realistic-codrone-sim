//! courses in the app (M5, owner U1): the course scene (`scene`, meshes in
//! `meshes`), the game modes behind the main menu, the match flow (setup,
//! countdown, timer, live score, events, manual entries, ball loading, end
//! of match summary; drawn in `ui`), practice drills with personal bests
//! (`bests`), hot reload (courses::watch::CourseWatcher, polled once a
//! second) and the one adapter to the emulator's course and match api
//! (`emu`).
//!
//! - `Catalog`: the course files under assets/courses (free flight, drills,
//!   the competition fields), scanned at start and when a menu page opens
//! - `ActiveCourse`: the course the scene and the sim run. setting it bumps a
//!   revision; `apply_active_course` then respawns the scene, moves the gym,
//!   hands the course to the sim and puts the drone on its start
//! - `Session`: the mode and the match as last polled from the sim

pub mod bests;
pub mod emu;
pub mod flow;
pub mod meshes;
pub mod scene;
mod ui;

use crate::scene::{ActiveField, SceneLayout};
use crate::shared::{AppState, Banners, FlightView, Severity};
use crate::sim_link::{RealismPref, SimLink};
use bevy::prelude::*;
use bevy_egui::EguiPrimaryContextPass;
use courses::matchflow::MatchPhase;
use courses::{CourseKind, ElementLibrary, LoadedCourse, StationKind};
use emu::{MatchStart, MatchView};
use std::path::{Path, PathBuf};

pub struct CoursePlugin;

impl Plugin for CoursePlugin {
    fn build(&self, app: &mut App) {
        let catalog = Catalog::scan();
        let (bests, error) = match bests::Bests::path() {
            Some(p) => bests::Bests::load_from(&p),
            None => (bests::Bests::default(), None),
        };
        if let Some(e) = error {
            warn!("[course] personal bests: {e}; starting a new list");
        }
        app.insert_resource(catalog)
            .insert_resource(Bests(bests))
            .init_resource::<ActiveCourse>()
            .init_resource::<Session>()
            .init_resource::<PlayMenu>()
            .init_resource::<Watching>()
            .init_resource::<scene::PartMaterials>()
            .add_systems(Startup, startup_course)
            .add_systems(
                Update,
                (
                    apply_active_course,
                    start_pending_match,
                    poll_match,
                    match_keys,
                    hot_reload,
                    scene::follow_pieces,
                    scene::end_glows,
                    hide_in_editor,
                )
                    .chain(),
            )
            .add_systems(
                EguiPrimaryContextPass,
                (
                    ui::play_menu,
                    ui::match_overlay,
                    ui::training_panel,
                    ui::summary,
                )
                    .chain(),
            );
    }
}

/// the element library file, relative to the assets folder
pub const LIBRARY_FILE: &str = "courses/elements.json";
pub const FREE_FLIGHT_FILE: &str = "courses/free-flight.json";
pub const DRILLS_DIR: &str = "courses/drills";
pub const COMPETITION_DIR: &str = "courses/fast-track";
/// the countdown before a match, s (the drones wait on their starts; the
/// manual's start is a referee's signal, so 3 s is assumed)
pub const COUNTDOWN_S: f64 = 3.0;
/// competition missions in menu order
const MISSIONS: [&str; 3] = ["solo_piloting", "solo_autonomous", "alliance"];

/// a course file the menus list
#[derive(Debug, Clone, PartialEq)]
pub struct CourseEntry {
    pub path: PathBuf,
    /// the personal bests' key (path under assets/courses)
    pub key: String,
    pub name: String,
    pub kind: Option<CourseKind>,
    pub mission: Option<String>,
    pub description: String,
    /// why it didn't load, if it didn't
    pub error: Option<String>,
    /// rules of the validator it breaks (it loads anyway)
    pub problems: Option<String>,
}

/// the course files and the element library
#[derive(Resource, Debug, Clone)]
pub struct Catalog {
    /// assets/courses
    pub dir: Option<PathBuf>,
    pub library: ElementLibrary,
    pub library_path: Option<PathBuf>,
    pub library_error: Option<String>,
    pub free_flight: Option<CourseEntry>,
    pub drills: Vec<CourseEntry>,
    pub competition: Vec<CourseEntry>,
}

/// the element library from assets/ (so edits show without a rebuild), else
/// the copy built into the binary; the error says why the file wasn't used
fn load_library(assets: Option<&Path>) -> (ElementLibrary, Option<PathBuf>, Option<String>) {
    let Some(path) = assets.map(|a| a.join(LIBRARY_FILE)).filter(|p| p.is_file()) else {
        return (
            ElementLibrary::bundled(),
            None,
            Some(format!(
                "{LIBRARY_FILE} not found, using the built-in library"
            )),
        );
    };
    match ElementLibrary::load(&path) {
        Ok(lib) => (lib, Some(path), None),
        Err(e) => (
            ElementLibrary::bundled(),
            Some(path.clone()),
            Some(format!("{e}; using the built-in library")),
        ),
    }
}

/// read a course file against the library. a course that breaks one of the
/// validator's rules (`CourseError::Invalid`) still loads, with the problems
/// (they're listed and logged; the editor fixes them), so a small slip in a
/// data file doesn't lock a field away. a file that doesn't parse doesn't load
pub fn load_course_checked(
    path: &Path,
    library: &ElementLibrary,
) -> Result<(LoadedCourse, Option<String>), String> {
    match LoadedCourse::load(path, library) {
        Ok(c) => Ok((c, None)),
        Err(courses::CourseError::Invalid(problems)) => {
            let c = LoadedCourse::load_unchecked(path, library).map_err(|e| e.to_string())?;
            Ok((c, Some(problems.join("; "))))
        }
        Err(e) => Err(e.to_string()),
    }
}

/// `load_course_checked`, the problems logged
pub fn load_course(path: &Path, library: &ElementLibrary) -> Result<LoadedCourse, String> {
    let (c, problems) = load_course_checked(path, library)?;
    if let Some(p) = problems {
        warn!("[course] {} has problems: {p}", path.display());
    }
    Ok(c)
}

impl Catalog {
    pub fn scan() -> Catalog {
        let assets = crate::ui::data::assets_dir();
        let (library, library_path, library_error) = load_library(assets.as_deref());
        if let Some(e) = &library_error {
            warn!("[course] element library: {e}");
        }
        let dir = assets.as_ref().map(|a| a.join("courses"));
        let mut c = Catalog {
            dir: dir.clone(),
            library,
            library_path,
            library_error,
            free_flight: None,
            drills: Vec::new(),
            competition: Vec::new(),
        };
        if let Some(a) = &assets {
            let ff = a.join(FREE_FLIGHT_FILE);
            if ff.is_file() {
                c.free_flight = Some(c.entry(&ff));
            }
            c.drills = c.folder(&a.join(DRILLS_DIR));
            c.competition = c.folder(&a.join(COMPETITION_DIR));
            c.competition.sort_by_key(|e| {
                let m = e.mission.as_deref().unwrap_or("");
                (
                    MISSIONS
                        .iter()
                        .position(|x| *x == m)
                        .unwrap_or(MISSIONS.len()),
                    e.key.clone(),
                )
            });
        }
        info!(
            "[course] {} drills, {} competition courses, free flight {}",
            c.drills.len(),
            c.competition.len(),
            if c.free_flight.is_some() {
                "found"
            } else {
                "missing"
            }
        );
        c
    }

    fn folder(&self, dir: &Path) -> Vec<CourseEntry> {
        let Ok(read) = std::fs::read_dir(dir) else {
            return Vec::new();
        };
        let mut paths: Vec<PathBuf> = read
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "json"))
            .collect();
        paths.sort();
        paths.iter().map(|p| self.entry(p)).collect()
    }

    pub fn key_of(&self, path: Option<&Path>, name: &str) -> String {
        flow::course_key(self.dir.as_deref(), path, name)
    }

    /// a menu entry for a course file (loaded once for its name and mission)
    pub fn entry(&self, path: &Path) -> CourseEntry {
        let name = path
            .file_stem()
            .map_or(String::new(), |s| s.to_string_lossy().into_owned());
        let mut e = CourseEntry {
            path: path.to_path_buf(),
            key: self.key_of(Some(path), &name),
            name,
            kind: None,
            mission: None,
            description: String::new(),
            error: None,
            problems: None,
        };
        match load_course_checked(path, &self.library) {
            Ok((c, problems)) => {
                if let Some(p) = &problems {
                    warn!("[course] {}: {p}", e.key);
                }
                e.problems = problems;
                e.name = c.course.meta.name.clone();
                e.kind = Some(c.course.meta.kind);
                e.mission = c.course.meta.mission.clone();
                e.description = c.course.meta.description.clone();
            }
            Err(err) => {
                warn!("[course] {}: {err}", e.key);
                e.error = Some(err);
            }
        }
        e
    }

    /// a catalog course by mission or drill id
    pub fn by_mission(&self, mission: &str) -> Option<&CourseEntry> {
        self.competition
            .iter()
            .chain(&self.drills)
            .chain(&self.free_flight)
            .find(|e| e.mission.as_deref() == Some(mission))
    }
}

/// the game mode of the active course
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    #[default]
    Free,
    Drill,
    Competition,
}

impl Mode {
    pub fn of(kind: CourseKind) -> Mode {
        match kind {
            CourseKind::Competition => Mode::Competition,
            CourseKind::Drill | CourseKind::Custom => Mode::Drill,
            CourseKind::FreeFlight => Mode::Free,
        }
    }
}

/// the course the scene and the sim run
#[derive(Resource, Debug, Default)]
pub struct ActiveCourse {
    pub course: Option<LoadedCourse>,
    /// the personal bests' key
    pub key: String,
    revision: u64,
    applied: u64,
    /// a new course, not a hot reload of the same one (the match state starts
    /// over)
    place_drone: bool,
}

impl ActiveCourse {
    /// switch to a course (or none: the scene file's field); applied in the
    /// next update
    pub fn set(&mut self, course: Option<LoadedCourse>, key: String) {
        self.course = course;
        self.key = key;
        self.revision += 1;
        self.place_drone = true;
    }

    /// the same course, edited (hot reload): the drone stays where it is
    pub fn reload(&mut self, course: LoadedCourse) {
        self.course = Some(course);
        self.revision += 1;
        self.place_drone = false;
    }

    /// the loading stations of the active course, in order (0-based index
    /// = the station number the sim takes)
    pub fn loading_stations(&self) -> Vec<String> {
        self.course.as_ref().map_or(Vec::new(), |c| {
            c.course
                .field
                .stations
                .iter()
                .filter(|s| s.kind == StationKind::Loading)
                .map(|s| s.id.clone())
                .collect()
        })
    }

    pub fn has_rules(&self) -> bool {
        self.course
            .as_ref()
            .is_some_and(|c| c.rules.is_some() || c.course.rules.is_some())
    }
}

/// the personal bests file
#[derive(Resource, Debug, Default)]
pub struct Bests(pub bests::Bests);

/// the end of a match, as the summary shows it
#[derive(Debug, Clone, PartialEq)]
pub struct Summary {
    pub course: String,
    pub mission: String,
    pub realism: String,
    pub view: MatchView,
    pub recorded: Option<bests::Recorded>,
    pub open: bool,
}

/// the mode and the match
#[derive(Resource, Debug, Default)]
pub struct Session {
    pub mode: Mode,
    /// realism the match runs at ("ideal" / "realistic")
    pub realism: String,
    /// a match to start once the course is applied
    pending: Option<MatchStart>,
    /// a battery charge to set once the course is applied (no match)
    pub battery_after_load: Option<f64>,
    /// the match as last polled
    pub view: Option<MatchView>,
    last_phase: Option<MatchPhase>,
    pub summary: Option<Summary>,
    /// events already glowed
    seen_events: usize,
    /// sim resets seen, so R restarts a match
    resets: u64,
    /// stop the match at this much match time (CODRONE_SIM_MATCH=stop:N)
    stop_at_s: Option<f64>,
}

impl Session {
    /// start a match on the active course (after it's applied)
    pub fn start_match(&mut self, battery: Option<f64>) {
        self.pending = Some(MatchStart {
            countdown_s: COUNTDOWN_S,
            battery,
        });
        self.summary = None;
    }

    pub fn running(&self) -> bool {
        self.view
            .as_ref()
            .is_some_and(|v| matches!(v.phase, MatchPhase::Countdown | MatchPhase::Running))
    }
}

/// which menu page is open
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Page {
    #[default]
    Main,
    Drills,
    Competition,
    Setup,
}

/// the match setup form
#[derive(Debug, Clone)]
pub struct Setup {
    pub entry: CourseEntry,
    /// the list it came from (drills or competition)
    pub from: Page,
    pub course: Option<LoadedCourse>,
    pub battery: f64,
    pub realism: RealismPref,
}

#[derive(Resource, Debug, Default)]
pub struct PlayMenu {
    pub page: Page,
    pub setup: Option<Setup>,
}

/// how often the course's files are looked at, s
const WATCH_POLL_S: f64 = 1.0;

/// the active course's files, polled for hot reload
#[derive(Resource, Debug, Default)]
struct Watching {
    watch: Option<courses::watch::CourseWatcher>,
    next_poll: f64,
}

/// what CODRONE_SIM_COURSE / CODRONE_SIM_MATCH / CODRONE_SIM_MENU and
/// --course / --mission ask
#[allow(clippy::too_many_arguments)]
fn startup_course(
    args: Res<crate::args::AppArgs>,
    catalog: Res<Catalog>,
    link: Res<SimLink>,
    mut active: ResMut<ActiveCourse>,
    mut session: ResMut<Session>,
    mut menu: ResMut<PlayMenu>,
    mut banners: ResMut<Banners>,
) {
    let hooks = crate::automation::course_hooks();
    if let Some(m) = &hooks.menu {
        let (page, arg) = m.split_once(':').unwrap_or((m.as_str(), ""));
        match page {
            "drills" => menu.page = Page::Drills,
            "competition" => menu.page = Page::Competition,
            "setup" => {
                let entry = catalog
                    .drills
                    .iter()
                    .chain(&catalog.competition)
                    .find(|e| e.key == arg || e.mission.as_deref() == Some(arg));
                match entry {
                    Some(e) => {
                        let from = if catalog.drills.contains(e) {
                            Page::Drills
                        } else {
                            Page::Competition
                        };
                        ui::open_setup(&mut menu, &e.clone(), from, &catalog, &link);
                    }
                    None => warn!("[course] CODRONE_SIM_MENU: no course {arg:?}"),
                }
            }
            other => warn!("[course] CODRONE_SIM_MENU: unknown page {other:?}"),
        }
    }
    let want = args
        .course
        .clone()
        .or(hooks.course.clone())
        .or(args.mission.clone());
    let entry = match &want {
        Some(w) => {
            let p = PathBuf::from(w);
            let in_assets = catalog.dir.as_ref().map(|d| d.join(w));
            if p.is_file() {
                Some(catalog.entry(&p))
            } else if let Some(p) = in_assets.filter(|p| p.is_file()) {
                Some(catalog.entry(&p))
            } else if let Some(e) = catalog.by_mission(w) {
                Some(e.clone())
            } else {
                warn!("[course] no course file or mission {w:?}");
                banners.set(
                    "course",
                    Severity::Warning,
                    format!("No course file or mission '{w}'."),
                );
                None
            }
        }
        None => catalog.free_flight.clone(),
    };
    let Some(entry) = entry else {
        active.set(None, String::new());
        return;
    };
    match load_course(&entry.path, &catalog.library) {
        Ok(c) => {
            info!("[course] {} ({})", c.course.meta.name, entry.key);
            session.mode = Mode::of(c.course.meta.kind);
            let mission_ok = args
                .mission
                .as_ref()
                .is_none_or(|m| c.course.meta.mission.as_deref() == Some(m.as_str()));
            if !mission_ok {
                warn!(
                    "[course] --mission {:?} but the course's mission is {:?}",
                    args.mission, c.course.meta.mission
                );
            }
            let battery = c.course.start.first().and_then(|s| s.battery);
            active.set(Some(c), entry.key.clone());
            if hooks.start_match {
                session.start_match(battery);
                session.stop_at_s = hooks.stop_after_s;
            }
        }
        Err(e) => {
            error!("[course] {}: {e}", entry.path.display());
            banners.set(
                "course",
                Severity::Warning,
                format!("The course {} didn't load: {e}", entry.key),
            );
            active.set(None, String::new());
        }
    }
}

/// the active course into the scene and the sim when it changed
#[allow(clippy::too_many_arguments)]
fn apply_active_course(
    mut commands: Commands,
    mut active: ResMut<ActiveCourse>,
    mut assets: scene::PartAssets,
    layout: Res<SceneLayout>,
    view: Res<FlightView>,
    mut field: ResMut<ActiveField>,
    link: Res<SimLink>,
    catalog: Res<Catalog>,
    mut watching: ResMut<Watching>,
    mut session: ResMut<Session>,
    roots: Query<Entity, With<PlayCourse>>,
) {
    if active.applied == active.revision {
        return;
    }
    active.applied = active.revision;
    for r in &roots {
        commands.entity(r).despawn();
    }
    let s = &layout.0;
    match &active.course {
        Some(c) => {
            let started = std::time::Instant::now();
            let root = scene::spawn_course(&mut commands, &mut assets, c, s, *view);
            commands.entity(root).insert(PlayCourse);
            let f = ActiveField::for_course(s, c);
            if !f.fits_gym(s) {
                warn!(
                    "[course] {} doesn't fit the gym of the scene file",
                    c.course.meta.name
                );
            }
            *field = f;
            // the sim puts the drone on the course's start
            link.set_course(c.clone());
            if active.place_drone {
                session.view = None;
                session.last_phase = None;
                session.seen_events = 0;
                session.summary = None;
            }
            watching.watch = Some(courses::watch::CourseWatcher::new(
                c,
                catalog.library_path.as_deref(),
            ));
            info!(
                "[course] scene for {} built in {:?}",
                c.course.meta.name,
                started.elapsed()
            );
        }
        None => {
            *field = ActiveField::from_scene(s);
            link.clear_course();
            watching.watch = None;
        }
    }
    session.resets = link.resets();
}

/// marks the course root this plugin spawned (the editor spawns its own)
#[derive(Component)]
pub struct PlayCourse;

/// realism the sim runs now
fn realism_now(link: &SimLink) -> RealismPref {
    match crate::ui::bridge::environment(link).map(|e| e.realism) {
        Some(sim_core::Realism::Realistic) => RealismPref::Realistic,
        _ => RealismPref::Ideal,
    }
}

pub fn realism_name(r: RealismPref) -> &'static str {
    match r {
        RealismPref::Ideal => "ideal",
        RealismPref::Realistic => "realistic",
    }
}

fn start_pending_match(
    mut session: ResMut<Session>,
    active: Res<ActiveCourse>,
    link: Res<SimLink>,
) {
    if active.applied != active.revision {
        return;
    }
    if let Some(b) = session.battery_after_load.take() {
        link.set_battery(b);
    }
    let Some(start) = session.pending.take() else {
        return;
    };
    session.realism = realism_name(realism_now(&link)).to_string();
    session.view = None;
    session.last_phase = None;
    session.seen_events = 0;
    session.summary = None;
    session.resets = link.resets();
    info!("[match] start on {} ({})", active.key, session.realism);
    link.match_start(start);
}

/// poll the match: glow scored elements, R restarts, record the end
#[allow(clippy::too_many_arguments)]
fn poll_match(
    mut commands: Commands,
    mut session: ResMut<Session>,
    active: Res<ActiveCourse>,
    link: Res<SimLink>,
    view: Res<FlightView>,
    time: Res<Time>,
    mut bests: ResMut<Bests>,
    mut assets: scene::PartAssets,
    parts: Query<(
        Entity,
        &scene::CoursePart,
        &MeshMaterial3d<StandardMaterial>,
        Option<&scene::Glow>,
    )>,
) {
    let v = link.match_state();
    // R puts the drone back on its start (the match is told, it goes on)
    if link.resets() != session.resets {
        session.resets = link.resets();
        if let Some(s) = &mut session.summary {
            s.open = false;
        }
    }
    let Some(v) = v else {
        session.view = None;
        return;
    };
    if *view == FlightView::Training {
        let now = time.elapsed_secs_f64();
        for e in flow::new_events(&v, session.seen_events) {
            if let Some(el) = &e.element {
                scene::start_glow(&mut commands, &mut assets, el, now, &parts);
            }
        }
    }
    session.seen_events = v.events.len();
    if let Some(stop) = session.stop_at_s
        && v.phase == MatchPhase::Running
        && v.elapsed_s() >= stop
    {
        session.stop_at_s = None;
        link.match_stop();
    }
    let phase = Some(v.phase);
    if flow::just_ended(session.last_phase, phase) {
        let course = active
            .course
            .as_ref()
            .map_or(String::new(), |c| c.course.meta.name.clone());
        let mission = active
            .course
            .as_ref()
            .and_then(|c| c.course.meta.mission.clone())
            .unwrap_or_default();
        // a run stopped by hand isn't a result: only timer and drill-done ends
        // can set a personal best
        let counts = session.mode != Mode::Free && !v.stopped;
        let recorded = counts.then(|| {
            let r = bests.0.record(bests::Best {
                course: active.key.clone(),
                mission: mission.clone(),
                realism: session.realism.clone(),
                score: v.score.total,
                elapsed_s: v.elapsed_s(),
                at: bests::now_unix(),
                time_s: v
                    .result
                    .as_ref()
                    .filter(|r| r.by_time)
                    .and_then(|r| r.value),
                by_time: v.result.as_ref().is_some_and(|r| r.by_time),
            });
            if let Some(path) = bests::Bests::path()
                && let Err(e) = bests.0.save_to(&path)
            {
                warn!("[course] couldn't save {}: {e}", path.display());
            }
            r
        });
        info!(
            "[match] ended: {} points in {:.1} s{}",
            v.score.total,
            v.elapsed_s(),
            if recorded.as_ref().is_some_and(bests::Recorded::is_best) {
                " (personal best)"
            } else {
                ""
            }
        );
        session.summary = Some(Summary {
            course,
            mission,
            realism: session.realism.clone(),
            view: v.clone(),
            recorded,
            open: true,
        });
    }
    session.last_phase = phase;
    session.view = Some(v);
}

/// Enter starts a match, B / N load a ball at loading station 1 / 2
fn match_keys(
    keys: Res<ButtonInput<KeyCode>>,
    state: Res<State<AppState>>,
    egui: Option<Res<bevy_egui::input::EguiWantsInput>>,
    active: Res<ActiveCourse>,
    link: Res<SimLink>,
    mut session: ResMut<Session>,
) {
    if *state.get() != AppState::Flying || egui.is_some_and(|e| e.wants_keyboard_input()) {
        return;
    }
    if keys.just_pressed(KeyCode::Enter) && active.has_rules() && !session.running() {
        let battery = active
            .course
            .as_ref()
            .and_then(|c| c.course.start.first().and_then(|s| s.battery));
        session.start_match(battery);
    }
    for (i, key) in ui::LOAD_KEYS.iter().enumerate() {
        if keys.just_pressed(*key) && i < active.loading_stations().len() {
            let ok = link.load_ball(i as u8);
            info!(
                "[match] load a ball at station {}: {}",
                i + 1,
                if ok { "loaded" } else { "refused" }
            );
        }
    }
}

fn hot_reload(
    time: Res<Time>,
    catalog: Res<Catalog>,
    mut watching: ResMut<Watching>,
    mut active: ResMut<ActiveCourse>,
    mut banners: ResMut<Banners>,
) {
    let now = time.elapsed_secs_f64();
    if now < watching.next_poll {
        return;
    }
    watching.next_poll = now + WATCH_POLL_S;
    if !watching.watch.as_mut().is_some_and(|w| w.changed()) {
        return;
    }
    let Some(path) = active.course.as_ref().and_then(|c| c.path.clone()) else {
        return;
    };
    // the library may have changed too
    let (library, _, error) = load_library(crate::ui::data::assets_dir().as_deref());
    let library = if error.is_none() {
        library
    } else {
        catalog.library.clone()
    };
    match load_course(&path, &library) {
        Ok(c) => {
            info!("[course] {} changed on disk: reloaded", path.display());
            banners.clear("course");
            active.reload(c);
        }
        Err(e) => {
            warn!("[course] {} changed but doesn't load: {e}", path.display());
            banners.set(
                "course",
                Severity::Warning,
                format!("The course file changed but doesn't load (the old one stays): {e}"),
            );
        }
    }
}

/// the editor draws its own course
fn hide_in_editor(
    state: Res<State<AppState>>,
    mut roots: Query<&mut Visibility, With<PlayCourse>>,
) {
    let v = if *state.get() == AppState::Editor {
        Visibility::Hidden
    } else {
        Visibility::Inherited
    };
    for mut vis in &mut roots {
        vis.set_if_neq(v);
    }
}
