//! the calibration screen (M6): session list, fit setup, the fit on a
//! worker thread with progress and cancel, results with metrics, parameters
//! and overlays, saving the profile and the report; calibrating by hand
//! (values the team measured, typed in); and the drone profile picker the
//! sim flies with, with profile import and export. see docs/app-ui.md,
//! "Calibration"
//!
//! - `sessions`, `profiles`: what's on disk (pure, tested)
//! - `hand_form`: the "Set by hand" page's state (pure, tested)
//! - `worker`: the fit and the captures on their own thread
//! - `results`, `save`: what the results page shows and what saving writes
//! - `hooks`: CODRONE_SIM_CALIBRATION, for screenshots and tests
//! - `screen`: the egui pages
//!
//! the screen is a page of the main menu (AppState::Menu, like the drills
//! and competition pages): the sim keeps running behind it and a fit keeps
//! running when the screen is closed

pub mod hand_form;
pub mod hooks;
pub mod profiles;
pub mod results;
pub mod save;
mod screen;
pub mod sessions;
pub mod worker;

use crate::args::AppArgs;
use crate::settings::{Settings, data_dir};
use crate::shared::AppState;
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::EguiPrimaryContextPass;
use calibration::groups::GroupId;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

pub struct CalibPlugin;

impl Plugin for CalibPlugin {
    fn build(&self, app: &mut App) {
        let settings = app
            .world()
            .get_resource::<Settings>()
            .cloned()
            .unwrap_or_default();
        app.insert_resource(Calib::new(&settings.calibration))
            .add_systems(Startup, startup_hooks)
            .add_systems(Update, (poll_worker, fly_requested, close_on_esc).chain())
            .add_systems(EguiPrimaryContextPass, screen::draw);
    }
}

/// the screen's pages
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Tab {
    #[default]
    Sessions,
    Results,
    Hand,
    Profiles,
}

/// calibration section of the settings file
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CalibrationSettings {
    /// session folders added by path (kept for next time)
    pub paths: Vec<String>,
    /// the fit's base profile file; empty = the bundled default
    pub base_profile: String,
    /// groups to fit by id (motor_thrust, velocity, ...); empty = all
    pub groups: Vec<String>,
    /// holdout split and replay noise seed
    pub seed: u64,
}

impl Default for CalibrationSettings {
    fn default() -> CalibrationSettings {
        CalibrationSettings {
            paths: Vec::new(),
            base_profile: String::new(),
            groups: Vec::new(),
            seed: 1,
        }
    }
}

/// the settings file's text with `update` applied: the rest as it is on
/// disk (None = no file yet), so unsaved changes on the settings page
/// aren't written behind the user's back
pub fn settings_file_with(
    file_text: Option<&str>,
    update: impl FnOnce(&mut Settings),
) -> Result<String, String> {
    let mut s = match file_text {
        Some(text) => Settings::from_toml(text).map_err(|e| e.to_string())?,
        None => Settings::default(),
    };
    update(&mut s);
    s.to_toml().map_err(|e| e.to_string())
}

/// applies `update` to the settings file on disk (a broken file is left
/// alone and reported)
fn persist(update: impl FnOnce(&mut Settings)) -> Result<(), String> {
    let Some(path) = Settings::path() else {
        return Ok(());
    };
    let text = std::fs::read_to_string(&path).ok();
    let new = settings_file_with(text.as_deref(), update)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(&path, new).map_err(|e| format!("{}: {e}", path.display()))
}

/// `<data>/sessions`, where the recorder writes
pub fn sessions_dir() -> Option<PathBuf> {
    data_dir().map(|d| d.join("sessions"))
}

/// `<data>/profiles`, where fits and team averages go
pub fn user_profiles_dir() -> Option<PathBuf> {
    data_dir().map(|d| d.join("profiles"))
}

/// `<data>/reports`
pub fn reports_dir() -> Option<PathBuf> {
    data_dir().map(|d| d.join("reports"))
}

/// a path of the repo checkout: above the executable, in the working
/// directory, else the source tree this was built from
fn repo_path(relative: &str) -> Option<PathBuf> {
    let mut starts: Vec<PathBuf> = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        starts.extend(exe.ancestors().skip(1).map(Path::to_path_buf));
    }
    if let Ok(cwd) = std::env::current_dir() {
        starts.push(cwd);
    }
    starts.push(Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."));
    starts
        .into_iter()
        .map(|d| d.join(relative))
        .find(|p| p.exists())
}

/// the repo's profiles/ folder
pub fn bundled_profiles_dir() -> Option<PathBuf> {
    repo_path(&format!("profiles/{}", profiles::DEFAULT_FILE))
        .and_then(|p| p.parent().map(Path::to_path_buf))
}

/// the repo's tests/fidelity (sessions the fidelity ci checks)
pub fn fidelity_dir() -> Option<PathBuf> {
    repo_path("tests/fidelity")
}

fn same_path(a: &Path, b: &Path) -> bool {
    let canon = |p: &Path| p.canonicalize().unwrap_or_else(|_| p.to_path_buf());
    canon(a) == canon(b)
}

/// (is an error, text) under a button
pub type Message = Option<(bool, String)>;

/// what the results page keeps between frames
#[derive(Debug, Default)]
pub struct ResultsView {
    pub overlay: Option<usize>,
    pub filter: results::OverlayFilter,
    pub save_name: String,
    pub save_drone: String,
    pub overwrite: bool,
    pub saved_profile: Option<Result<PathBuf, String>>,
    pub saved_report: Option<Result<save::SavedReport, String>>,
}

/// the calibration screen's state
#[derive(Resource)]
pub struct Calib {
    pub open: bool,
    pub tab: Tab,
    /// session folders added for this run only (the automation hook)
    pub run_paths: Vec<PathBuf>,
    pub sessions: Vec<sessions::SessionEntry>,
    /// ticked for the fit
    pub selected: BTreeSet<PathBuf>,
    /// the session whose details show
    pub shown: Option<PathBuf>,
    pub path_box: String,
    pub sessions_message: Message,
    pub profiles: Vec<profiles::ProfileEntry>,
    /// the fit's base profile file; None = the bundled default
    pub base: Option<PathBuf>,
    pub groups: BTreeSet<GroupId>,
    pub seed: u64,
    pub worker: Option<worker::FitWorker>,
    pub fit_message: Message,
    pub outcome: Option<worker::Outcome>,
    pub view: ResultsView,
    /// the picker's selection, and that profile loaded (firmware checks)
    pub picked: Option<PathBuf>,
    pub picked_profile: Option<(PathBuf, sim_core::Profile)>,
    /// ticked for the team average
    pub ticked: BTreeSet<PathBuf>,
    pub average_name: String,
    pub profiles_message: Message,
    /// Fly was pressed: `fly_requested` rebuilds the sim (it needs SimLink
    /// mutably, the screen doesn't)
    pub fly_request: bool,
    /// the "Set by hand" page
    pub hand: hand_form::HandForm,
    /// the profile page's import and export boxes
    pub import_box: String,
    pub export_box: String,
    pub files_overwrite: bool,
    pub files_message: Message,
    /// hooks that wait for the fit
    pending: hooks::Hooks,
}

impl Calib {
    pub fn new(s: &CalibrationSettings) -> Calib {
        let groups: BTreeSet<GroupId> = s
            .groups
            .iter()
            .filter_map(|g| GroupId::from_id(g))
            .collect();
        Calib {
            open: false,
            tab: Tab::Sessions,
            run_paths: Vec::new(),
            sessions: Vec::new(),
            selected: BTreeSet::new(),
            shown: None,
            path_box: String::new(),
            sessions_message: None,
            profiles: Vec::new(),
            base: (!s.base_profile.is_empty()).then(|| PathBuf::from(&s.base_profile)),
            groups: if groups.is_empty() {
                GroupId::ALL.into_iter().collect()
            } else {
                groups
            },
            seed: s.seed,
            worker: None,
            fit_message: None,
            outcome: None,
            view: ResultsView::default(),
            picked: None,
            picked_profile: None,
            ticked: BTreeSet::new(),
            average_name: "team-average".into(),
            profiles_message: None,
            fly_request: false,
            hand: hand_form::HandForm::default_profile(),
            import_box: String::new(),
            export_box: String::new(),
            files_overwrite: false,
            files_message: None,
            pending: hooks::Hooks::default(),
        }
    }

    /// where sessions are looked for
    pub fn roots(&self, settings: &Settings) -> Vec<(PathBuf, sessions::Origin)> {
        let mut roots = Vec::new();
        for p in &self.run_paths {
            roots.push((p.clone(), sessions::Origin::Added));
        }
        for p in &settings.calibration.paths {
            roots.push((PathBuf::from(p), sessions::Origin::Added));
        }
        if let Some(d) = sessions_dir() {
            roots.push((d, sessions::Origin::Data));
        }
        if let Some(d) = fidelity_dir() {
            roots.push((d, sessions::Origin::Fidelity));
        }
        roots
    }

    /// opens the screen with fresh lists; the picker and the "Set by hand"
    /// page start on the profile the sim flies
    pub fn open_screen(&mut self, settings: &Settings, link: &SimLink) {
        self.open = true;
        self.refresh(settings);
        if self.picked.is_none() {
            self.picked = self.flown_entry(link).map(|e| e.path.clone());
            let flown = self.picked.clone();
            if self.hand.changed_count() == 0 && flown != self.hand.base {
                self.start_hand(flown);
            }
        }
    }

    /// the "Set by hand" page starts over from this profile file (None =
    /// the bundled default)
    pub fn start_hand(&mut self, path: Option<PathBuf>) {
        let loaded = match &path {
            Some(p) => profiles::load(p)
                .and_then(|(_, text)| hand_form::HandForm::new(Some(p.clone()), text)),
            None => {
                let text = self
                    .default_entry()
                    .and_then(|e| std::fs::read_to_string(&e.path).ok())
                    .unwrap_or_else(|| sim_core::profile::DEFAULT_PROFILE_TOML.to_string());
                hand_form::HandForm::new(None, text)
            }
        };
        match loaded {
            Ok(f) => self.hand = f,
            Err(e) => {
                self.hand.message = Some((true, format!("can't start from that profile: {e}")))
            }
        }
    }

    /// writes the "Set by hand" values as a profile in `<data>/profiles`
    /// and selects it in the picker
    pub fn save_hand(&mut self) -> Option<PathBuf> {
        let result = self.hand.write(&results::today()).and_then(|text| {
            let dir = user_profiles_dir().ok_or("no user data folder")?;
            profiles::write_new(&dir, self.hand.name.trim(), &text, self.hand.overwrite)
        });
        match result {
            Ok(p) => {
                info!("[calibration] hand-set profile saved to {}", p.display());
                self.hand.message = Some((false, format!("saved {}", p.display())));
                self.refresh_profiles();
                self.picked = Some(p.clone());
                Some(p)
            }
            Err(e) => {
                warn!("[calibration] hand-set profile not saved: {e}");
                self.hand.message = Some((true, e));
                None
            }
        }
    }

    /// copies the import box's file into `<data>/profiles` and selects it
    pub fn import_profile(&mut self) {
        let text = self.import_box.trim().to_string();
        if text.is_empty() {
            self.files_message = Some((true, "type the path of a profile file to import".into()));
            return;
        }
        let result = user_profiles_dir()
            .ok_or_else(|| "no user data folder".to_string())
            .and_then(|dir| profiles::import(Path::new(&text), &dir, self.files_overwrite));
        self.files_message = Some(match result {
            Ok(p) => {
                info!("[calibration] profile imported to {}", p.display());
                self.refresh_profiles();
                self.picked = Some(p.clone());
                self.import_box.clear();
                (false, format!("imported as {}", p.display()))
            }
            Err(e) => (true, e),
        });
    }

    /// writes the picked profile to the export box's folder or file
    pub fn export_profile(&mut self) {
        let text = self.export_box.trim().to_string();
        let Some(src) = self.picked.clone() else {
            self.files_message = Some((true, "select a profile to export".into()));
            return;
        };
        if text.is_empty() {
            self.files_message = Some((true, "type a folder or a file path to export to".into()));
            return;
        }
        self.files_message = Some(
            match profiles::export(&src, Path::new(&text), self.files_overwrite) {
                Ok(p) => {
                    info!("[calibration] profile exported to {}", p.display());
                    (false, format!("wrote {}", p.display()))
                }
                Err(e) => (true, e),
            },
        );
    }

    /// scans the session folders and the profiles again
    pub fn refresh(&mut self, settings: &Settings) {
        self.sessions = sessions::scan(&self.roots(settings));
        let exists: BTreeSet<PathBuf> = self.sessions.iter().map(|e| e.dir.clone()).collect();
        self.selected.retain(|d| exists.contains(d));
        self.profiles = profiles::discover(
            bundled_profiles_dir().as_deref(),
            user_profiles_dir().as_deref(),
        );
        let paths: BTreeSet<PathBuf> = self.profiles.iter().map(|p| p.path.clone()).collect();
        self.ticked.retain(|p| paths.contains(p));
    }

    /// the listed profile the sim flies now
    pub fn flown_entry(&self, link: &SimLink) -> Option<&profiles::ProfileEntry> {
        let source = Path::new(&link.profile_source);
        self.profiles
            .iter()
            .find(|p| same_path(&p.path, source))
            .or_else(|| {
                // the built-in copy: the bundled default stands for it
                (link.profile_source == "bundled")
                    .then(|| self.default_entry())
                    .flatten()
            })
    }

    fn default_entry(&self) -> Option<&profiles::ProfileEntry> {
        self.profiles.iter().find(|p| {
            p.origin == profiles::ProfileOrigin::Bundled
                && p.path
                    .file_name()
                    .is_some_and(|n| n == profiles::DEFAULT_FILE)
        })
    }

    /// the base profile's (text, name); the built-in default without a repo
    pub fn base_text(&self) -> Result<(String, String), String> {
        let path = self
            .base
            .clone()
            .or_else(|| self.default_entry().map(|e| e.path.clone()));
        match path {
            Some(p) => {
                let (profile, text) = profiles::load(&p)?;
                Ok((text, profile.meta.name))
            }
            None => Ok((
                sim_core::profile::DEFAULT_PROFILE_TOML.to_string(),
                "cde-default".into(),
            )),
        }
    }

    /// the base profile's name for the combo box
    pub fn base_label(&self) -> String {
        let entry = match &self.base {
            Some(p) => self.profiles.iter().find(|e| same_path(&e.path, p)),
            None => self.default_entry(),
        };
        match (entry, &self.base) {
            (Some(e), _) => format!("{} ({})", e.name, e.origin.label()),
            (None, Some(p)) => p.display().to_string(),
            (None, None) => "cde-default (built in)".into(),
        }
    }

    /// adds the path box's folder to the settings' session folders
    pub fn add_path(&mut self, settings: &mut Settings) {
        let text = self.path_box.trim().to_string();
        if text.is_empty() {
            return;
        }
        let path = PathBuf::from(&text);
        if !path.is_dir() {
            self.sessions_message = Some((true, format!("{text}: no such folder")));
            return;
        }
        let found = sessions::scan(&[(path.clone(), sessions::Origin::Added)]);
        if found.is_empty() {
            self.sessions_message = Some((
                true,
                format!("{text}: no session.json in it or in the folders below it"),
            ));
            return;
        }
        if !settings.calibration.paths.contains(&text) {
            settings.calibration.paths.push(text.clone());
        }
        let paths = settings.calibration.paths.clone();
        let saved = persist(|s| s.calibration.paths = paths);
        self.refresh(settings);
        for e in &found {
            if e.error.is_none() {
                self.selected.insert(e.dir.clone());
            }
        }
        self.path_box.clear();
        self.sessions_message = Some(match saved {
            Ok(()) => (
                false,
                format!("added {} session(s) from {text}", found.len()),
            ),
            Err(e) => (
                true,
                format!("added for now, but the settings didn't save: {e}"),
            ),
        });
    }

    /// starts the fit on the ticked sessions
    pub fn start_fit(&mut self, settings: &mut Settings) -> Result<(), String> {
        if self.worker.is_some() {
            return Err("a fit is already running".into());
        }
        let sessions: Vec<PathBuf> = self
            .sessions
            .iter()
            .filter(|e| e.error.is_none() && self.selected.contains(&e.dir))
            .map(|e| e.dir.clone())
            .collect();
        if sessions.is_empty() {
            return Err("tick at least one session".into());
        }
        if self.groups.is_empty() {
            return Err("tick at least one parameter group".into());
        }
        let (base_text, base_name) = self.base_text()?;
        let request = worker::FitRequest {
            sessions,
            base_text,
            base_name,
            groups: self.groups.iter().copied().collect(),
            seed: self.seed,
        };
        settings.calibration.base_profile = self
            .base
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_default();
        settings.calibration.groups = self.groups.iter().map(|g| g.id().to_string()).collect();
        settings.calibration.seed = self.seed;
        let c = settings.calibration.clone();
        if let Err(e) = persist(|s| {
            s.calibration.base_profile = c.base_profile;
            s.calibration.groups = c.groups;
            s.calibration.seed = c.seed;
        }) {
            warn!("[calibration] settings not saved: {e}");
        }
        info!(
            "[calibration] fit of {} session(s) from {}, groups {:?}, seed {}",
            request.sessions.len(),
            request.base_name,
            request.groups,
            request.seed
        );
        self.worker = Some(worker::FitWorker::start(request, worker::Engine::real()));
        self.fit_message = None;
        Ok(())
    }

    /// a finished run: results, save box defaults, waiting hooks
    fn finish(&mut self, o: worker::Outcome) {
        self.fit_message = Some(match (&o.fit, o.cancelled) {
            (_, true) => (true, "the fit was cancelled".into()),
            (Ok(r), _) => (
                false,
                format!(
                    "fit done in {:.1} s: {}",
                    o.seconds,
                    results::fit_quality(r)
                ),
            ),
            (Err(e), _) if o.captures.is_some() => {
                (true, format!("no flight fit ({e}); the captures were read"))
            }
            (Err(e), _) => (true, e.clone()),
        });
        match &o.fit {
            Ok(r) => info!(
                "[calibration] fit done in {:.1} s: {}",
                o.seconds,
                results::fit_quality(r)
            ),
            Err(e) => warn!("[calibration] {e}"),
        }
        if o.cancelled {
            // keep the previous results
            return;
        }
        let view = ResultsView {
            save_name: save::default_profile_name(&o.metas),
            save_drone: save::default_drone_text(&o.metas),
            ..ResultsView::default()
        };
        self.view = view;
        if let Ok(r) = &o.fit {
            let shown = results::overlay_indices(&r.overlays, results::OverlayFilter::Holdout);
            self.view.overlay = shown
                .first()
                .copied()
                .or((!r.overlays.is_empty()).then_some(0));
        }
        self.outcome = Some(o);
        let pending = std::mem::take(&mut self.pending);
        if pending.results {
            self.tab = Tab::Results;
        }
        if let (Some(text), Some(Ok(r))) = (&pending.overlay, self.outcome.as_ref().map(|o| &o.fit))
        {
            self.view.overlay = r
                .overlays
                .iter()
                .position(|ov| results::overlay_label(ov).contains(text.as_str()));
        }
        if let Some(name) = &pending.save {
            self.view.save_name = name.clone();
            self.view.overwrite = true;
            self.save_profile();
            self.save_report();
        }
    }

    /// writes the fitted (and captured) parameters as a profile
    pub fn save_profile(&mut self) {
        let Some(o) = &self.outcome else { return };
        let Some(dir) = user_profiles_dir() else {
            self.view.saved_profile = Some(Err("no user data folder".into()));
            return;
        };
        let fit = o.fit.as_ref().ok();
        let params = results::params_to_save(fit, o.captures.as_ref());
        if params.is_empty() {
            self.view.saved_profile = Some(Err("nothing was fitted or measured".into()));
            return;
        }
        let meta = results::calibration_meta(
            &self.view.save_name,
            &self.view.save_drone,
            &o.request.base_name,
            fit,
            &o.metas,
            &o.session_names,
            &results::today(),
        );
        let saved = save::save_profile(
            &dir,
            self.view.overwrite,
            &o.request.base_text,
            &params,
            &meta,
        );
        match &saved {
            Ok(p) => info!("[calibration] profile saved to {}", p.display()),
            Err(e) => warn!("[calibration] profile not saved: {e}"),
        }
        self.view.saved_profile = Some(saved);
        self.refresh_profiles();
    }

    /// writes the html and json report
    pub fn save_report(&mut self) {
        let Some(o) = &self.outcome else { return };
        let Ok(fit) = &o.fit else {
            self.view.saved_report = Some(Err("there is no fit to report".into()));
            return;
        };
        let Some(dir) = reports_dir() else {
            self.view.saved_report = Some(Err("no user data folder".into()));
            return;
        };
        let captures = o.captures.as_ref();
        let html = calibration::report::to_html(fit, captures, &o.metas);
        let json = calibration::report::to_json(fit, captures, &o.metas);
        let colors = captures.and_then(|c| c.colors_toml.as_deref());
        let saved = save::save_report(&dir, &o.folders, &self.view.save_name, &html, &json, colors);
        match &saved {
            Ok(r) => info!("[calibration] report saved to {}", r.dir.display()),
            Err(e) => warn!("[calibration] report not saved: {e}"),
        }
        self.view.saved_report = Some(saved);
    }

    fn refresh_profiles(&mut self) {
        self.profiles = profiles::discover(
            bundled_profiles_dir().as_deref(),
            user_profiles_dir().as_deref(),
        );
    }

    /// writes the team average of the ticked profiles to `<data>/profiles`
    pub fn write_average(&mut self) {
        let ticked: Vec<&profiles::ProfileEntry> = self
            .profiles
            .iter()
            .filter(|p| p.error.is_none() && self.ticked.contains(&p.path))
            .collect();
        let name = self.average_name.trim().to_string();
        let result = profiles::average(&ticked, &name).and_then(|text| {
            let dir = user_profiles_dir().ok_or("no user data folder")?;
            profiles::write_new(&dir, &name, &text, true)
        });
        self.profiles_message = Some(match result {
            Ok(p) => {
                info!("[calibration] team average written to {}", p.display());
                self.refresh_profiles();
                self.picked = Some(p.clone());
                (false, format!("wrote {}", p.display()))
            }
            Err(e) => (true, e),
        });
    }

    /// the picked profile, loaded once per pick (for the firmware checks)
    pub fn picked_profile(&mut self) -> Option<&sim_core::Profile> {
        let picked = self.picked.clone()?;
        let stale = self
            .picked_profile
            .as_ref()
            .is_none_or(|(p, _)| *p != picked);
        if stale {
            self.picked_profile = profiles::load(&picked).ok().map(|(p, _)| (picked, p));
        }
        self.picked_profile.as_ref().map(|(_, p)| p)
    }

    /// a screenshot should wait: the hooks asked for the results of a fit
    /// that is still running
    pub fn waits_for_fit(&self) -> bool {
        let p = &self.pending;
        self.worker.is_some() && (p.results || p.save.is_some() || p.overlay.is_some())
    }

    /// a listed profile by its name, or a path
    fn profile_by_name(&self, name: &str) -> Option<PathBuf> {
        self.profiles
            .iter()
            .find(|p| p.name == name)
            .map(|p| p.path.clone())
            .or_else(|| {
                let p = PathBuf::from(name);
                p.is_file().then_some(p)
            })
    }
}

/// CODRONE_SIM_CALIBRATION at startup
fn startup_hooks(mut calib: ResMut<Calib>, mut settings: ResMut<Settings>, link: Res<SimLink>) {
    let Ok(text) = std::env::var("CODRONE_SIM_CALIBRATION") else {
        return;
    };
    let h = hooks::parse(&text);
    for w in &h.unknown {
        warn!("[calibration] CODRONE_SIM_CALIBRATION: unknown or bad entry {w:?}");
    }
    if !h.open {
        return;
    }
    let c = &mut *calib;
    c.run_paths = h.paths.iter().map(PathBuf::from).collect();
    c.open_screen(&settings, &link);
    for p in &c.run_paths {
        let inside: Vec<PathBuf> = c
            .sessions
            .iter()
            .filter(|e| e.error.is_none() && e.dir.starts_with(p))
            .map(|e| e.dir.clone())
            .collect();
        if inside.is_empty() {
            warn!(
                "[calibration] CODRONE_SIM_CALIBRATION: no sessions in {}",
                p.display()
            );
        }
        c.shown = c.shown.clone().or_else(|| inside.first().cloned());
        c.selected.extend(inside);
    }
    if let Some(t) = h.tab {
        c.tab = t;
    }
    if let Some(b) = &h.base {
        match c.profile_by_name(b) {
            Some(p) => c.base = Some(p),
            None => warn!("[calibration] CODRONE_SIM_CALIBRATION: no profile {b:?}"),
        }
    }
    if let Some(g) = &h.groups {
        c.groups = g.iter().copied().collect();
    }
    if let Some(s) = h.seed {
        c.seed = s;
    }
    if let Some(name) = &h.pick {
        match c.profile_by_name(name) {
            Some(p) => c.picked = Some(p),
            None => warn!("[calibration] CODRONE_SIM_CALIBRATION: no profile {name:?}"),
        }
    }
    for name in &h.ticks {
        match c.profile_by_name(name) {
            Some(p) => {
                c.ticked.insert(p);
            }
            None => warn!("[calibration] CODRONE_SIM_CALIBRATION: no profile {name:?}"),
        }
    }
    if let Some(name) = &h.average {
        c.average_name = name.clone();
        c.write_average();
    }
    if let Some(name) = &h.start {
        match c.profile_by_name(name) {
            Some(p) => c.start_hand(Some(p)),
            None => warn!("[calibration] CODRONE_SIM_CALIBRATION: no profile {name:?}"),
        }
    }
    if let Some(search) = &h.advanced {
        c.hand.show_advanced = true;
        c.hand.filter = search.clone();
    }
    for (key, value) in &h.sets {
        if let Err(e) = c.hand.set(key, value) {
            warn!("[calibration] CODRONE_SIM_CALIBRATION set: {e}");
        }
    }
    if let Some(name) = &h.hand_save {
        c.hand.name = name.clone();
        c.hand.overwrite = true;
        c.save_hand();
    }
    if let Some(path) = &h.import {
        c.import_box = path.clone();
        c.files_overwrite = true;
        c.import_profile();
    }
    if let Some(path) = &h.export {
        c.export_box = path.clone();
        c.files_overwrite = true;
        c.export_profile();
    }
    c.fly_request = h.fly;
    if h.fit
        && let Err(e) = c.start_fit(&mut settings)
    {
        warn!("[calibration] CODRONE_SIM_CALIBRATION fit: {e}");
        c.fit_message = Some((true, e));
    }
    c.pending = h;
}

/// hands a finished fit to the screen
fn poll_worker(mut calib: ResMut<Calib>) {
    let Some(o) = calib
        .worker
        .as_ref()
        .and_then(worker::FitWorker::take_outcome)
    else {
        return;
    };
    calib.worker = None;
    calib.finish(o);
}

/// Fly on the profile page: the sim restarts with the picked profile and
/// the choice is saved
fn fly_requested(
    mut calib: ResMut<Calib>,
    mut settings: ResMut<Settings>,
    mut link: ResMut<SimLink>,
    args: Res<AppArgs>,
) {
    if !calib.fly_request {
        return;
    }
    calib.fly_request = false;
    let Some(path) = calib.picked.clone() else {
        return;
    };
    // the bundled default is stored as "" so the usual search keeps working
    // when the checkout moves
    let is_default = calib
        .default_entry()
        .is_some_and(|d| same_path(&d.path, &path));
    let value = if is_default {
        String::new()
    } else {
        path.display().to_string()
    };
    let before = std::mem::replace(&mut settings.sim.profile, value.clone());
    calib.profiles_message = Some(match link.rebuild(&args, &settings) {
        Ok(()) => {
            let saved = persist(|s| s.sim.profile = value);
            let name = link.profile.meta.name.clone();
            match saved {
                Ok(()) => (false, format!("the simulator now flies {name}")),
                Err(e) => (
                    true,
                    format!("the simulator now flies {name}, but the choice didn't save: {e}"),
                ),
            }
        }
        Err(e) => {
            settings.sim.profile = before;
            (true, format!("not changed: {e}"))
        }
    });
}

/// Esc goes back to the main menu (unless a text box has the keyboard)
fn close_on_esc(
    keys: Res<ButtonInput<KeyCode>>,
    egui: Option<Res<bevy_egui::input::EguiWantsInput>>,
    state: Res<State<AppState>>,
    mut calib: ResMut<Calib>,
) {
    if *state.get() == AppState::Menu
        && calib.open
        && keys.just_pressed(KeyCode::Escape)
        && !egui.is_some_and(|e| e.wants_keyboard_input())
    {
        calib.open = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::Settings;

    #[test]
    fn a_screenshot_waits_only_for_a_hooked_fit_that_runs() {
        use calibration::fit::{FitError, FitJob, Progress};
        use std::sync::atomic::{AtomicBool, Ordering};
        fn until_cancelled(
            _: &FitJob,
            _: &mut dyn FnMut(&Progress),
            cancel: &AtomicBool,
        ) -> Result<calibration::fit::FitResult, FitError> {
            while !cancel.load(Ordering::Relaxed) {
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
            Err(FitError::Cancelled)
        }
        let mut c = Calib::new(&CalibrationSettings::default());
        assert!(!c.waits_for_fit());
        let engine = worker::Engine {
            load: |_| Err("no sessions in this test".into()),
            fit: until_cancelled,
            captures: |_, _| calibration::captures::CaptureResult::default(),
        };
        let request = worker::FitRequest {
            sessions: vec![],
            base_text: sim_core::profile::DEFAULT_PROFILE_TOML.into(),
            base_name: "cde-default".into(),
            groups: vec![],
            seed: 1,
        };
        c.worker = Some(worker::FitWorker::start(request, engine));
        assert!(!c.waits_for_fit(), "nobody asked for the results");
        c.pending.results = true;
        assert!(c.waits_for_fit());
        c.worker.as_ref().unwrap().cancel();
        c.worker = None;
        assert!(!c.waits_for_fit());
    }

    #[test]
    fn calibration_settings_default_and_round_trip() {
        let d = CalibrationSettings::default();
        assert_eq!(d.seed, 1);
        assert!(d.paths.is_empty() && d.groups.is_empty() && d.base_profile.is_empty());
        assert_eq!(toml::from_str::<CalibrationSettings>("").unwrap(), d);
        let mut s = Settings::default();
        s.calibration.paths = vec!["/media/usb/sessions".into()];
        s.calibration.groups = vec!["velocity".into(), "yaw".into()];
        s.calibration.base_profile = "/x/team-drone-a.toml".into();
        s.calibration.seed = 9;
        s.sim.profile = "/x/team-drone-a.toml".into();
        let back = Settings::from_toml(&s.to_toml().unwrap()).unwrap();
        assert_eq!(back, s);
        // older files have no profile: the default search
        assert_eq!(
            Settings::from_toml("[sim]\nseed = 3\n")
                .unwrap()
                .sim
                .profile,
            ""
        );
    }

    #[test]
    fn choosing_a_profile_changes_only_that_in_the_file() {
        let on_disk = "[sim]\nseed = 5\n\n[ui]\nscale = 1.25\n";
        let set = |text, profile: &str| {
            let profile = profile.to_string();
            settings_file_with(text, move |s| s.sim.profile = profile)
        };
        let text = set(Some(on_disk), "/p/team-drone-a.toml").unwrap();
        let s = Settings::from_toml(&text).unwrap();
        assert_eq!(s.sim.profile, "/p/team-drone-a.toml");
        assert_eq!(s.sim.seed, 5);
        assert_eq!(s.ui.scale, 1.25);
        let fresh = Settings::from_toml(&set(None, "").unwrap()).unwrap();
        assert_eq!(fresh, Settings::default());
        assert!(set(Some("[sim\n"), "x").is_err());
    }
}
