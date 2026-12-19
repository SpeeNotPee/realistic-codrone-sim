//! python setup (M8): gets codrone-sim (and, if allowed, codrone-edu from
//! PyPI) into a python on this computer so codrone_edu scripts can fly the
//! simulator. one implementation, two front ends: the non-interactive
//! `--setup-python` command (`cli`) and the first-run wizard (`wizard`).
//! see docs/app-ui.md, "Python setup"
//!
//! - `python`: finding interpreters and asking them what they are (pure
//!   parsing, tested with fake linux and windows output)
//! - `plan`: the commands a setup runs (pure, tested)
//! - `run`: the `Runner` trait (real processes, fakes in tests)
//! - `flow`: the whole setup, step by step, with events
//! - `worker`: the wizard's thread
//! - `wizard`: the egui pages
//!
//! linux makes (or reuses) a venv at `<data>/venv`, because recent ubuntu
//! refuses pip installs into the system python (PEP 668); windows installs
//! into the chosen python for the user. codrone-edu has no license, so it
//! is never bundled: it comes from PyPI only when the user allows it

pub mod cli;
pub mod flow;
pub mod plan;
pub mod python;
pub mod run;
mod wizard;
pub mod worker;

use crate::args::AppArgs;
use crate::settings::Settings;
use crate::shared::AppState;
use bevy::prelude::*;
use bevy_egui::EguiPrimaryContextPass;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

pub use flow::{Finished, Request};

/// the platform the setup works for (a parameter so the tests on linux
/// cover windows too)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Platform {
    /// linux (and macos)
    Unix,
    Windows,
}

impl Platform {
    pub fn current() -> Platform {
        if cfg!(windows) {
            Platform::Windows
        } else {
            Platform::Unix
        }
    }
}

/// where codrone-sim goes
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EnvChoice {
    /// linux: a venv at `<data>/venv`; windows: the interpreter itself
    Default,
    /// a venv in this folder (made, or reused when it is one)
    Venv(PathBuf),
    /// the interpreter itself (`--user` unless it is a venv's python)
    Direct,
}

/// `--setup-python`'s options, as typed
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SetupArgs {
    pub python: Option<String>,
    pub venv: Option<String>,
    pub no_venv: bool,
    pub no_codrone_edu: bool,
    pub enable: bool,
}

/// a typed path made absolute against the working directory; a bare
/// program name (python3.12) stays one, the PATH finds it
fn typed_path(text: &str, bare_ok: bool) -> PathBuf {
    let p = PathBuf::from(text);
    let bare = p.components().count() == 1 && !p.has_root();
    if bare_ok && bare {
        return p;
    }
    std::path::absolute(&p).unwrap_or(p)
}

impl SetupArgs {
    pub fn request(&self) -> Request {
        Request {
            python: self.python.as_deref().map(|p| typed_path(p, true)),
            env: match (&self.venv, self.no_venv) {
                (Some(d), _) => EnvChoice::Venv(typed_path(d, false)),
                (None, true) => EnvChoice::Direct,
                (None, false) => EnvChoice::Default,
            },
            codrone_edu: !self.no_codrone_edu,
            enable: self.enable,
        }
    }
}

/// setup section of the settings file
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SetupSettings {
    /// the wizard ran, or was skipped: it doesn't open by itself again
    pub done: bool,
    /// the python codrone-sim was installed into (a venv's python on linux)
    pub python: String,
}

/// a bundled file or folder (`wheel`, `assets/examples/hello.py`,
/// `python/pyproject.toml`): the one place the setup asks for resources
pub fn find_resource(rel: &str) -> Option<PathBuf> {
    device_emulator::install::find_resource(rel)
}

/// marks the setup done in the settings file (and names the python), the
/// rest of the file as it is on disk
pub fn save_choice(python: Option<&Path>) -> Result<(), String> {
    let Some(path) = Settings::path() else {
        return Ok(());
    };
    let text = std::fs::read_to_string(&path).ok();
    let python = python.map(|p| p.display().to_string());
    let new = crate::calib::settings_file_with(text.as_deref(), |s| {
        s.setup.done = true;
        if let Some(p) = python {
            s.setup.python = p;
        }
    })
    .map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(&path, new).map_err(|e| format!("{}: {e}", path.display()))
}

// ---------------------------------------------------------------- hooks

/// the wizard's pages
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Page {
    #[default]
    Python,
    Options,
    Install,
    Done,
}

/// CODRONE_SIM_SETUP, a comma list: `skip` (never opens by itself), `open`
/// (any other entry opens it too), `select:<n>` (the n-th python found,
/// from 1), `python:<path>` (probes it and selects it), `venv:<dir>`,
/// `no-venv`, `no-codrone-edu`, `enable`, `page:python|options`, `install`
/// (starts the setup once the search ends)
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Hooks {
    pub skip: bool,
    pub open: bool,
    pub select: Option<usize>,
    pub python: Option<String>,
    pub venv: Option<String>,
    pub no_venv: bool,
    pub no_codrone_edu: bool,
    pub enable: bool,
    pub page: Option<Page>,
    pub install: bool,
    pub unknown: Vec<String>,
}

pub fn parse_hooks(text: &str) -> Hooks {
    let mut h = Hooks::default();
    for word in text.split(',').map(str::trim).filter(|w| !w.is_empty()) {
        let (name, arg) = word.split_once(':').unwrap_or((word, ""));
        let arg = arg.trim();
        let mut ok = true;
        match name.trim().to_ascii_lowercase().as_str() {
            "skip" => h.skip = true,
            "open" => {}
            "select" => match arg.parse::<usize>() {
                Ok(n) if n >= 1 => h.select = Some(n),
                _ => ok = false,
            },
            "python" if !arg.is_empty() => h.python = Some(arg.to_string()),
            "venv" if !arg.is_empty() => h.venv = Some(arg.to_string()),
            "no-venv" => h.no_venv = true,
            "no-codrone-edu" => h.no_codrone_edu = true,
            "enable" => h.enable = true,
            "page" => match arg.to_ascii_lowercase().as_str() {
                "python" => h.page = Some(Page::Python),
                "options" => h.page = Some(Page::Options),
                _ => ok = false,
            },
            "install" => h.install = true,
            _ => ok = false,
        }
        if ok {
            h.open |= !h.skip;
        } else {
            h.unknown.push(word.to_string());
        }
    }
    h
}

/// the wizard opens by itself on the first launch, never for screenshots
/// or benchmarks; the hook overrides both ways
pub fn opens_at_start(done: bool, args: &AppArgs, hooks: &Hooks) -> bool {
    if hooks.skip {
        return false;
    }
    hooks.open || (!done && args.screenshot.is_none() && args.benchmark.is_none())
}

// ---------------------------------------------------------------- wizard state

/// where the wizard installs
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EnvPick {
    /// linux: the simulator's venv; windows: the chosen python
    #[default]
    Default,
    /// a venv folder typed in
    Folder,
    /// linux only: the chosen python itself
    Direct,
}

/// most log lines the wizard keeps
const LOG_LINES: usize = 3000;

#[derive(Resource)]
pub struct SetupWizard {
    pub open: bool,
    pub page: Page,
    pub platform: Platform,
    pub found: Vec<python::Interpreter>,
    pub selected: Option<usize>,
    pub path_box: String,
    pub env: EnvPick,
    pub venv_box: String,
    pub codrone_edu: bool,
    pub enable: bool,
    pub worker: Option<worker::SetupWorker>,
    pub log: Vec<String>,
    /// the log as one text, for one wrapped label (made when lines come)
    pub log_text: String,
    pub step: Option<worker::StepInfo>,
    pub result: Option<Result<Finished, String>>,
    /// (is an error, text) under the interpreter list
    pub message: Option<(bool, String)>,
    /// the default venv folder, for its label
    pub default_venv: Option<PathBuf>,
    /// the python the last setup used (preselected)
    pub saved_python: String,
    /// the options page's command list and the request it was made for
    pub preview: Option<(Request, Result<Vec<String>, String>)>,
    pending: Hooks,
}

impl SetupWizard {
    pub fn new(settings: &SetupSettings) -> SetupWizard {
        SetupWizard {
            open: false,
            page: Page::Python,
            platform: Platform::current(),
            found: Vec::new(),
            selected: None,
            path_box: String::new(),
            env: EnvPick::Default,
            venv_box: String::new(),
            codrone_edu: true,
            enable: false,
            worker: None,
            log: Vec::new(),
            log_text: String::new(),
            step: None,
            result: None,
            message: None,
            default_venv: device_emulator::args::data_dir().map(|d| d.join("venv")),
            saved_python: settings.python.clone(),
            preview: None,
            pending: Hooks::default(),
        }
    }

    /// shows the wizard on its first page and looks for python (once)
    pub fn open_wizard(&mut self) {
        self.open = true;
        if self.worker.is_none() {
            self.page = Page::Python;
            if self.found.is_empty() {
                self.rescan();
            }
        }
    }

    pub fn busy(&self) -> bool {
        self.worker.is_some()
    }

    pub fn installing(&self) -> bool {
        self.worker
            .as_ref()
            .is_some_and(|w| matches!(w.job, worker::Job::Install(_)))
    }

    pub fn rescan(&mut self) {
        if self.busy() {
            return;
        }
        self.message = None;
        self.worker = Some(worker::SetupWorker::start(worker::Job::Discover));
    }

    /// probes the path box's python
    pub fn use_path(&mut self) {
        let text = self.path_box.trim().to_string();
        if text.is_empty() {
            self.message = Some((true, "Type the path of a python executable first.".into()));
            return;
        }
        if self.busy() {
            return;
        }
        self.message = None;
        self.worker = Some(worker::SetupWorker::start(worker::Job::Probe(typed_path(
            &text, true,
        ))));
    }

    /// what the chosen environment needs from the interpreter
    pub fn need(&self) -> python::Need {
        match (self.env, self.platform) {
            (EnvPick::Direct, _) | (EnvPick::Default, Platform::Windows) => python::Need::Direct,
            _ => python::Need::Venv,
        }
    }

    pub fn chosen(&self) -> Option<&python::Interpreter> {
        self.selected.and_then(|i| self.found.get(i))
    }

    /// why Next can't go on (None = it can)
    pub fn blocker(&self) -> Option<String> {
        let Some(i) = self.chosen() else {
            return Some(if self.found.is_empty() {
                "No Python found yet. Install Python 3.9 or newer, or type the path of one above."
                    .into()
            } else {
                "Pick a Python from the list.".into()
            });
        };
        if let Some(why) = python::problem(i, self.need(), self.platform) {
            return Some(format!("This Python can't be used: {why}."));
        }
        if self.env == EnvPick::Folder && self.venv_box.trim().is_empty() {
            return Some("Type the folder for the virtual environment.".into());
        }
        None
    }

    pub fn request(&self) -> Request {
        Request {
            python: self.chosen().map(|i| i.path.clone()),
            env: match self.env {
                EnvPick::Default => EnvChoice::Default,
                EnvPick::Folder => EnvChoice::Venv(typed_path(self.venv_box.trim(), false)),
                EnvPick::Direct => EnvChoice::Direct,
            },
            codrone_edu: self.codrone_edu,
            enable: self.enable,
        }
    }

    /// the options page's command list, made again when the choices change
    pub fn refresh_preview(&mut self) {
        let req = self.request();
        if self.preview.as_ref().is_some_and(|(r, _)| *r == req) {
            return;
        }
        let lines = match self.chosen() {
            Some(i) => flow::preview(&req, &flow::Machine::real(), i)
                .map(|p| p.steps.iter().map(|s| s.cmd.display()).collect()),
            None => Err("no Python chosen".into()),
        };
        self.preview = Some((req, lines));
    }

    pub fn start_install(&mut self) {
        if self.busy() {
            return;
        }
        if let Some(why) = self.blocker() {
            self.message = Some((true, why));
            return;
        }
        self.log.clear();
        self.log_text.clear();
        self.step = None;
        self.result = None;
        self.page = Page::Install;
        let req = self.request();
        info!("[setup] starting the python setup: {req:?}");
        self.worker = Some(worker::SetupWorker::start(worker::Job::Install(req)));
    }

    pub fn cancel(&self) {
        if let Some(w) = &self.worker {
            w.cancel();
        }
    }

    /// new log lines; the oldest go past LOG_LINES
    pub fn add_log(&mut self, lines: Vec<String>) {
        if lines.is_empty() {
            return;
        }
        self.log.extend(lines);
        let extra = self.log.len().saturating_sub(LOG_LINES);
        self.log.drain(..extra);
        self.log_text = self.log.join("\n");
    }

    /// the first usable interpreter, preferring the one used last time
    fn preselect(&mut self) {
        let need = self.need();
        let usable = |i: &python::Interpreter| python::problem(i, need, self.platform).is_none();
        let saved = self
            .found
            .iter()
            .position(|i| !self.saved_python.is_empty() && i.path == Path::new(&self.saved_python));
        self.selected = saved
            .filter(|&n| usable(&self.found[n]))
            .or_else(|| self.found.iter().position(usable))
            .or(self.selected.filter(|&n| n < self.found.len()));
    }

    /// a finished job from the worker
    fn finish(&mut self, done: worker::Done, settings: &mut Settings) {
        match done {
            worker::Done::Found(found) => {
                info!("[setup] found {} python interpreter(s)", found.len());
                // a typed-in one stays in the list
                let typed: Vec<python::Interpreter> = self
                    .found
                    .drain(..)
                    .filter(|i| i.source == "typed in" && !found.iter().any(|f| f.path == i.path))
                    .collect();
                self.found = found;
                self.found.extend(typed);
                self.preselect();
                self.apply_pending();
            }
            worker::Done::Probed(i) => {
                // a python that can't be used: the reason shows under the
                // page (the blocker), once
                self.message = match &i.probe {
                    Ok(p) => Some((
                        false,
                        format!("Python {} added to the list.", p.version_text()),
                    )),
                    Err(_) => None,
                };
                let n = match self.found.iter().position(|f| f.path == i.path) {
                    Some(n) => {
                        self.found[n] = i;
                        n
                    }
                    None => {
                        self.found.push(i);
                        self.found.len() - 1
                    }
                };
                self.selected = Some(n);
                self.path_box.clear();
                self.apply_pending();
            }
            worker::Done::Installed(result) => {
                match &result {
                    Ok(f) => {
                        info!("[setup] codrone-sim installed in {}", f.python.display());
                        settings.setup.done = true;
                        settings.setup.python = f.python.display().to_string();
                        self.saved_python = settings.setup.python.clone();
                        if let Err(e) = save_choice(Some(&f.python)) {
                            warn!("[setup] the settings weren't saved: {e}");
                        }
                        // the list's "codrone-sim installed" marks are stale now
                        self.found.clear();
                    }
                    Err(e) => warn!("[setup] the python setup failed: {e}"),
                }
                self.result = Some(result);
                self.page = Page::Done;
            }
        }
    }

    /// hooks that wait for the search (or the typed-in python)
    fn apply_pending(&mut self) {
        if self.pending.python.is_some() {
            // its probe comes first; the rest waits for it
            if let Some(p) = self.pending.python.take() {
                self.path_box = p;
                self.use_path();
            }
            return;
        }
        let h = std::mem::take(&mut self.pending);
        if let Some(n) = h.select {
            if n <= self.found.len() {
                self.selected = Some(n - 1);
            } else {
                warn!(
                    "[setup] CODRONE_SIM_SETUP select:{n}: only {} found",
                    self.found.len()
                );
            }
        }
        if let Some(p) = h.page {
            self.page = p;
        }
        if h.install {
            self.start_install();
        }
    }

    /// Skip for now, Later, Close: the wizard doesn't open by itself again
    pub fn close(&mut self, settings: &mut Settings) {
        self.open = false;
        if !settings.setup.done {
            settings.setup.done = true;
            if let Err(e) = save_choice(None) {
                warn!("[setup] the settings weren't saved: {e}");
            }
        }
    }
}

// ---------------------------------------------------------------- plugin

pub struct SetupPlugin;

impl Plugin for SetupPlugin {
    fn build(&self, app: &mut App) {
        let settings = app
            .world()
            .get_resource::<Settings>()
            .cloned()
            .unwrap_or_default();
        app.insert_resource(SetupWizard::new(&settings.setup))
            .add_systems(Startup, open_at_start)
            .add_systems(Update, (poll_worker, close_on_esc))
            .add_systems(EguiPrimaryContextPass, wizard::draw);
    }
}

fn open_at_start(mut wizard: ResMut<SetupWizard>, settings: Res<Settings>, args: Res<AppArgs>) {
    let hooks = std::env::var("CODRONE_SIM_SETUP")
        .map(|t| parse_hooks(&t))
        .unwrap_or_default();
    for w in &hooks.unknown {
        warn!("[setup] CODRONE_SIM_SETUP: unknown or bad entry {w:?}");
    }
    if !opens_at_start(settings.setup.done, &args, &hooks) {
        return;
    }
    let w = &mut *wizard;
    if hooks.no_venv && w.platform == Platform::Unix {
        w.env = EnvPick::Direct;
    }
    if let Some(d) = &hooks.venv {
        w.env = EnvPick::Folder;
        w.venv_box = d.clone();
    }
    w.codrone_edu = !hooks.no_codrone_edu;
    w.enable = hooks.enable;
    w.pending = hooks;
    w.open_wizard();
}

fn poll_worker(mut wizard: ResMut<SetupWizard>, mut settings: ResMut<Settings>) {
    let w = &mut *wizard;
    let Some(worker) = &w.worker else {
        return;
    };
    let lines = worker.take_log();
    let step = worker.step();
    let done = worker.take_done();
    if matches!(worker.job, worker::Job::Install(_)) {
        w.add_log(lines);
        w.step = step;
    }
    if let Some(d) = done {
        w.worker = None;
        w.finish(d, &mut settings);
    }
}

/// Esc is Later, except while the setup runs (a text box with the keyboard
/// keeps it)
fn close_on_esc(
    keys: Res<ButtonInput<KeyCode>>,
    egui: Option<Res<bevy_egui::input::EguiWantsInput>>,
    state: Res<State<AppState>>,
    mut wizard: ResMut<SetupWizard>,
    mut settings: ResMut<Settings>,
) {
    if *state.get() == AppState::Menu
        && wizard.open
        && !wizard.installing()
        && keys.just_pressed(KeyCode::Escape)
        && !egui.is_some_and(|e| e.wants_keyboard_input())
    {
        wizard.close(&mut settings);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hooks_parse() {
        let h =
            parse_hooks("open, select:2,venv:/tmp/v,no-codrone-edu,enable,page:options,install");
        assert!(h.open && !h.skip && h.install && h.enable && h.no_codrone_edu);
        assert_eq!(h.select, Some(2));
        assert_eq!(h.venv.as_deref(), Some("/tmp/v"));
        assert_eq!(h.page, Some(Page::Options));
        assert!(h.unknown.is_empty(), "{:?}", h.unknown);
        let p = parse_hooks("python:C:\\Python312\\python.exe,no-venv");
        assert!(p.open && p.no_venv);
        assert_eq!(p.python.as_deref(), Some("C:\\Python312\\python.exe"));
        let s = parse_hooks("skip");
        assert!(s.skip && !s.open);
        let bad = parse_hooks("select:0,select:x,page:done,frobnicate,venv:");
        assert_eq!(bad.unknown.len(), 5);
        assert!(!bad.open);
        assert_eq!(parse_hooks(""), Hooks::default());
    }

    #[test]
    fn the_wizard_opens_on_the_first_launch_only_and_never_for_shots() {
        let plain = AppArgs::default();
        let none = Hooks::default();
        assert!(opens_at_start(false, &plain, &none));
        assert!(!opens_at_start(true, &plain, &none));
        let shot = AppArgs {
            screenshot: Some("x.png".into()),
            ..AppArgs::default()
        };
        let bench = AppArgs {
            benchmark: Some("b.csv".into()),
            ..AppArgs::default()
        };
        assert!(!opens_at_start(false, &shot, &none));
        assert!(!opens_at_start(false, &bench, &none));
        let open = parse_hooks("open");
        assert!(opens_at_start(true, &shot, &open));
        let skip = parse_hooks("skip");
        assert!(!opens_at_start(false, &plain, &skip));
    }

    #[test]
    fn setup_args_make_the_request() {
        let r = SetupArgs::default().request();
        assert_eq!(r, Request::default());
        assert!(r.codrone_edu && !r.enable && r.env == EnvChoice::Default);
        let a = SetupArgs {
            python: Some("python3.12".into()),
            venv: Some("/opt/v".into()),
            no_venv: false,
            no_codrone_edu: true,
            enable: true,
        };
        let r = a.request();
        assert_eq!(r.python, Some(PathBuf::from("python3.12")));
        // made absolute: "/opt/v" is D:\opt\v on windows
        let opt_v = std::path::absolute("/opt/v").unwrap();
        assert_eq!(r.env, EnvChoice::Venv(opt_v));
        assert!(!r.codrone_edu && r.enable);
        let direct = SetupArgs {
            no_venv: true,
            python: Some("bin/python".into()),
            ..SetupArgs::default()
        }
        .request();
        assert_eq!(direct.env, EnvChoice::Direct);
        assert!(direct.python.unwrap().is_absolute());
    }

    #[test]
    fn setup_settings_default_and_round_trip() {
        assert_eq!(
            toml::from_str::<SetupSettings>("").unwrap(),
            SetupSettings::default()
        );
        let mut s = Settings::default();
        assert!(!s.setup.done);
        s.setup.done = true;
        s.setup.python = "/home/u/.local/share/codrone-sim/venv/bin/python".into();
        let back = Settings::from_toml(&s.to_toml().unwrap()).unwrap();
        assert_eq!(back, s);
        // files from before M8 have no [setup]: the wizard opens once
        assert!(!Settings::from_toml("[sim]\nseed = 3\n").unwrap().setup.done);
        let only = Settings::from_toml("[setup]\ndone = true\n").unwrap();
        assert!(only.setup.done && only.setup.python.is_empty());
    }

    fn interp(path: &str, line: &str) -> python::Interpreter {
        python::Interpreter {
            path: path.into(),
            source: "PATH".into(),
            probe: python::parse_probe(line).ok_or_else(|| "broken".to_string()),
        }
    }

    #[test]
    fn the_wizard_preselects_and_explains_what_blocks_next() {
        let mut w = SetupWizard::new(&SetupSettings {
            done: false,
            python: "/usr/bin/python3.12".into(),
        });
        w.platform = Platform::Unix;
        assert!(w.blocker().unwrap().contains("No Python found"));
        w.found = vec![
            interp(
                "/usr/bin/python3.8",
                "CODRONE_SIM_PROBE 3 8 1 venv=1 pip=1 invenv=0 managed=0 sim=0 cde=0 exe=/usr/bin/python3.8",
            ),
            interp(
                "/usr/bin/python3",
                "CODRONE_SIM_PROBE 3 13 1 venv=1 pip=0 invenv=0 managed=1 sim=0 cde=0 exe=/usr/bin/python3",
            ),
            interp(
                "/usr/bin/python3.12",
                "CODRONE_SIM_PROBE 3 12 1 venv=1 pip=0 invenv=0 managed=1 sim=0 cde=0 exe=/usr/bin/python3.12",
            ),
        ];
        w.preselect();
        assert_eq!(w.selected, Some(2), "last time's python");
        w.saved_python.clear();
        w.preselect();
        assert_eq!(w.selected, Some(1), "the first usable one");
        assert_eq!(w.blocker(), None);
        w.env = EnvPick::Direct;
        assert!(w.blocker().unwrap().contains("PEP 668"));
        w.env = EnvPick::Folder;
        assert!(w.blocker().unwrap().contains("folder"));
        w.venv_box = "/tmp/v".into();
        assert_eq!(w.blocker(), None);
        let r = w.request();
        assert_eq!(r.python, Some(PathBuf::from("/usr/bin/python3")));
        assert_eq!(
            r.env,
            EnvChoice::Venv(std::path::absolute("/tmp/v").unwrap())
        );
        w.selected = Some(0);
        assert!(w.blocker().unwrap().contains("too old"));
    }
}
