//! the fit on a worker thread: loads the sessions, runs
//! `calibration::fit::run` with progress and cancel, then
//! `captures::analyze`. the screen polls `stage` and `take_outcome` once a
//! frame and never waits on the worker; Cancel sets the flag the fit checks.
//! the engine functions are passed in, so the tests run it with fakes

use calibration::captures::CaptureResult;
use calibration::fit::{FitError, FitJob, FitResult, Progress};
use calibration::groups::GroupId;
use calibration::session::{Session, SessionMeta};
use sim_core::Profile;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// share of the progress bar the session loading takes (the rest is the
/// fit; captures are quick and get the last bit)
const LOAD_SHARE: f32 = 0.05;
const CAPTURE_SHARE: f32 = 0.05;

/// what to fit
#[derive(Debug, Clone, PartialEq)]
pub struct FitRequest {
    pub sessions: Vec<PathBuf>,
    /// the base profile's toml text and name
    pub base_text: String,
    pub base_name: String,
    /// empty = every group
    pub groups: Vec<GroupId>,
    pub seed: u64,
}

/// `calibration::fit::run`'s shape
pub type FitFn = fn(&FitJob, &mut dyn FnMut(&Progress), &AtomicBool) -> Result<FitResult, FitError>;

/// the engine: the calibration crate's functions, or fakes in tests
#[derive(Clone, Copy)]
pub struct Engine {
    pub load: fn(&Path) -> Result<Session, String>,
    pub fit: FitFn,
    pub captures: fn(&[Session], &Profile) -> CaptureResult,
}

impl Engine {
    pub fn real() -> Engine {
        Engine {
            load: |dir| Session::load(dir).map_err(|e| e.to_string()),
            fit: calibration::fit::run,
            captures: calibration::captures::analyze,
        }
    }
}

/// what the worker is doing
#[derive(Debug, Clone, PartialEq)]
pub enum Stage {
    Loading {
        done: usize,
        total: usize,
        current: String,
    },
    Fitting(Progress),
    Captures,
    Done,
}

/// a finished run
#[derive(Debug, Clone)]
pub struct Outcome {
    /// Err: why there's no fit (no data, a replay error, cancelled, a crash)
    pub fit: Result<FitResult, String>,
    pub cancelled: bool,
    /// None when cancelled or the sessions didn't load
    pub captures: Option<CaptureResult>,
    pub metas: Vec<SessionMeta>,
    /// Session::name of each session
    pub session_names: Vec<String>,
    /// the session folders' names (the report folder is named after them)
    pub folders: Vec<String>,
    pub request: FitRequest,
    pub seconds: f64,
}

#[derive(Debug)]
struct Shared {
    stage: Stage,
    outcome: Option<Outcome>,
}

/// a running (or finished) fit
pub struct FitWorker {
    shared: Arc<Mutex<Shared>>,
    cancel: Arc<AtomicBool>,
    started: Instant,
}

impl FitWorker {
    /// starts the worker thread
    pub fn start(request: FitRequest, engine: Engine) -> FitWorker {
        let shared = Arc::new(Mutex::new(Shared {
            stage: Stage::Loading {
                done: 0,
                total: request.sessions.len(),
                current: String::new(),
            },
            outcome: None,
        }));
        let cancel = Arc::new(AtomicBool::new(false));
        let started = Instant::now();
        let (s, c) = (shared.clone(), cancel.clone());
        std::thread::Builder::new()
            .name("calibration-fit".into())
            .spawn(move || {
                let set_stage = |stage: Stage| lock(&s).stage = stage;
                let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    run(&request, engine, &c, &set_stage)
                }));
                let mut outcome = match run {
                    Ok(o) => o,
                    Err(panic) => {
                        let why = panic
                            .downcast_ref::<&str>()
                            .map(|s| s.to_string())
                            .or_else(|| panic.downcast_ref::<String>().cloned())
                            .unwrap_or_else(|| "unknown reason".into());
                        empty_outcome(&request, Err(format!("the fit crashed: {why}")))
                    }
                };
                outcome.seconds = started.elapsed().as_secs_f64();
                let mut g = lock(&s);
                g.stage = Stage::Done;
                g.outcome = Some(outcome);
            })
            .expect("a thread for the fit");
        FitWorker {
            shared,
            cancel,
            started,
        }
    }

    pub fn stage(&self) -> Stage {
        lock(&self.shared).stage.clone()
    }

    /// asks the fit to stop (it stops within about a second)
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    pub fn cancelling(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }

    /// the outcome once the worker is done (once)
    pub fn take_outcome(&self) -> Option<Outcome> {
        lock(&self.shared).outcome.take()
    }

    pub fn elapsed_s(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }
}

fn lock(m: &Mutex<Shared>) -> std::sync::MutexGuard<'_, Shared> {
    m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn empty_outcome(request: &FitRequest, fit: Result<FitResult, String>) -> Outcome {
    Outcome {
        fit,
        cancelled: false,
        captures: None,
        metas: Vec::new(),
        session_names: Vec::new(),
        folders: Vec::new(),
        request: request.clone(),
        seconds: 0.0,
    }
}

fn folder_name(dir: &Path) -> String {
    dir.file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| dir.display().to_string())
}

/// the worker's body: load, fit, captures
fn run(
    request: &FitRequest,
    engine: Engine,
    cancel: &AtomicBool,
    set_stage: &dyn Fn(Stage),
) -> Outcome {
    let cancelled = |request: &FitRequest| Outcome {
        cancelled: true,
        ..empty_outcome(request, Err(FitError::Cancelled.to_string()))
    };
    let base = match Profile::from_toml_str(&request.base_text) {
        Ok(p) => p,
        Err(e) => {
            return empty_outcome(
                request,
                Err(format!(
                    "the base profile {} doesn't load: {e}",
                    request.base_name
                )),
            );
        }
    };
    let total = request.sessions.len();
    let mut sessions = Vec::with_capacity(total);
    for (i, dir) in request.sessions.iter().enumerate() {
        if cancel.load(Ordering::Relaxed) {
            return cancelled(request);
        }
        set_stage(Stage::Loading {
            done: i,
            total,
            current: folder_name(dir),
        });
        match (engine.load)(dir) {
            Ok(s) => sessions.push(s),
            Err(e) => {
                return empty_outcome(request, Err(format!("{}: {e}", folder_name(dir))));
            }
        }
    }
    let metas: Vec<SessionMeta> = sessions.iter().map(|s| s.meta.clone()).collect();
    let session_names: Vec<String> = sessions.iter().map(Session::name).collect();
    let folders: Vec<String> = request.sessions.iter().map(|d| folder_name(d)).collect();
    let mut job = FitJob::new(base.clone(), request.base_text.clone(), sessions);
    job.groups = request.groups.clone();
    job.seed = request.seed;
    let mut on_progress = |p: &Progress| set_stage(Stage::Fitting(p.clone()));
    let fit = (engine.fit)(&job, &mut on_progress, cancel);
    if matches!(fit, Err(FitError::Cancelled)) || cancel.load(Ordering::Relaxed) {
        return Outcome {
            metas,
            session_names,
            folders,
            ..cancelled(request)
        };
    }
    set_stage(Stage::Captures);
    let captures = (engine.captures)(&job.sessions, &base);
    Outcome {
        fit: fit.map_err(|e| e.to_string()),
        cancelled: false,
        captures: Some(captures),
        metas,
        session_names,
        folders,
        request: request.clone(),
        seconds: 0.0,
    }
}

/// 0..1 for the progress bar
pub fn fraction(stage: &Stage) -> f32 {
    let fit_share = 1.0 - LOAD_SHARE - CAPTURE_SHARE;
    match stage {
        Stage::Loading { done, total, .. } => LOAD_SHARE * (*done as f32 / (*total).max(1) as f32),
        Stage::Fitting(p) => {
            let within = if p.max_iterations > 0 {
                (p.iteration as f32 / p.max_iterations as f32).min(1.0)
            } else {
                0.0
            };
            let groups = p.group_count.max(1) as f32;
            let done = ((p.group_index as f32 + within) / groups).min(1.0);
            LOAD_SHARE + fit_share * done
        }
        Stage::Captures => 1.0 - CAPTURE_SHARE,
        Stage::Done => 1.0,
    }
}

/// one line under the progress bar
pub fn stage_text(stage: &Stage) -> String {
    match stage {
        Stage::Loading {
            done,
            total,
            current,
        } => {
            format!("loading session {} of {total}: {current}", done + 1)
        }
        Stage::Fitting(p) => {
            let mut t = format!(
                "group {} of {}: {}, iteration {} / {}, cost {}",
                p.group_index + 1,
                p.group_count,
                p.group.title(),
                p.iteration,
                p.max_iterations,
                crate::calib::results::num(p.cost)
            );
            // the engine's message often repeats the group and iteration
            let title = format!("{}: ", p.group.title());
            let extra = p.message.strip_prefix(&title).unwrap_or(&p.message).trim();
            if !extra.is_empty() && !extra.starts_with("iteration") {
                t.push_str(&format!(" ({extra})"));
            }
            t
        }
        Stage::Captures => "reading the captures".into(),
        Stage::Done => "done".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::results::tests::sample_result;
    use crate::calib::sessions::tests::meta;
    use calibration::session::Source;
    use std::time::Duration;

    fn fake_session(dir: &Path) -> Result<Session, String> {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        if name.starts_with("bad") {
            return Err("commands.csv line 3: bad hex".into());
        }
        Ok(Session {
            meta: meta(&name, "2026-12-15T14:03:22-06:00", Source::Sim),
            commands: vec![],
            telemetry: Default::default(),
            events: vec![],
            truth: None,
        })
    }

    fn progress(i: usize, it: u32) -> Progress {
        Progress {
            group: GroupId::ALL[i],
            group_index: i,
            group_count: 2,
            iteration: it,
            max_iterations: 10,
            cost: 1.0 / f64::from(it + 1),
            message: format!("group {i} iteration {it}"),
        }
    }

    fn quick_fit(
        job: &FitJob,
        p: &mut dyn FnMut(&Progress),
        _: &AtomicBool,
    ) -> Result<FitResult, FitError> {
        assert_eq!(job.sessions.len(), 2);
        assert_eq!(job.groups, [GroupId::Velocity]);
        assert_eq!(job.seed, 7);
        assert!((job.holdout_share - 0.2).abs() < 1e-12, "the spec's 20 %");
        p(&progress(0, 3));
        p(&progress(1, 10));
        Ok(sample_result())
    }

    fn until_cancelled(
        _: &FitJob,
        p: &mut dyn FnMut(&Progress),
        cancel: &AtomicBool,
    ) -> Result<FitResult, FitError> {
        let mut it = 0;
        while !cancel.load(Ordering::Relaxed) {
            p(&progress(0, it % 10));
            it += 1;
            std::thread::sleep(Duration::from_millis(5));
        }
        Err(FitError::Cancelled)
    }

    fn no_data(
        _: &FitJob,
        _: &mut dyn FnMut(&Progress),
        _: &AtomicBool,
    ) -> Result<FitResult, FitError> {
        Err(FitError::NoData("no flight phases".into()))
    }

    fn crashes(
        _: &FitJob,
        _: &mut dyn FnMut(&Progress),
        _: &AtomicBool,
    ) -> Result<FitResult, FitError> {
        panic!("index out of bounds")
    }

    fn captures(sessions: &[Session], _: &Profile) -> CaptureResult {
        CaptureResult {
            warnings: vec![format!("{} sessions looked at", sessions.len())],
            ..CaptureResult::default()
        }
    }

    fn engine(fit: FitFn) -> Engine {
        Engine {
            load: fake_session,
            fit,
            captures,
        }
    }

    fn request(dirs: &[&str]) -> FitRequest {
        FitRequest {
            sessions: dirs.iter().map(|d| PathBuf::from("/s").join(d)).collect(),
            base_text: std::fs::read_to_string(
                Path::new(env!("CARGO_MANIFEST_DIR")).join("../../profiles/cde-default.toml"),
            )
            .unwrap(),
            base_name: "cde-default".into(),
            groups: vec![GroupId::Velocity],
            seed: 7,
        }
    }

    fn wait(w: &FitWorker) -> Outcome {
        let until = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(o) = w.take_outcome() {
                return o;
            }
            assert!(Instant::now() < until, "the worker never finished");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn a_fit_runs_on_its_own_thread_and_hands_over_fit_and_captures() {
        let w = FitWorker::start(request(&["one", "two"]), engine(quick_fit));
        let o = wait(&w);
        assert!(
            w.take_outcome().is_none(),
            "the outcome is handed over once"
        );
        let fit = o.fit.expect("the fit result");
        assert_eq!(fit.params.len(), 2);
        assert!(!o.cancelled);
        assert_eq!(
            o.captures.unwrap().warnings,
            ["2 sessions looked at"],
            "captures ran on the same sessions"
        );
        assert_eq!(o.folders, ["one", "two"]);
        assert_eq!(o.metas.len(), 2);
        assert_eq!(o.session_names.len(), 2);
        assert!(o.session_names[0].ends_with("_one"));
        assert_eq!(w.stage(), Stage::Done);
        assert_eq!(fraction(&w.stage()), 1.0);
    }

    #[test]
    fn cancel_stops_the_fit_quickly() {
        let w = FitWorker::start(request(&["one", "two"]), engine(until_cancelled));
        // wait for the fit to report progress
        let until = Instant::now() + Duration::from_secs(10);
        while !matches!(w.stage(), Stage::Fitting(_)) {
            assert!(Instant::now() < until);
            std::thread::sleep(Duration::from_millis(2));
        }
        let at = Instant::now();
        w.cancel();
        assert!(w.cancelling());
        let o = wait(&w);
        assert!(at.elapsed() < Duration::from_secs(1));
        assert!(o.cancelled);
        assert!(o.captures.is_none());
        assert_eq!(o.fit.unwrap_err(), "cancelled");
    }

    #[test]
    fn a_session_that_does_not_load_is_named() {
        let w = FitWorker::start(request(&["one", "bad-one"]), engine(quick_fit));
        let o = wait(&w);
        let e = o.fit.unwrap_err();
        assert!(e.contains("bad-one") && e.contains("bad hex"), "{e}");
        assert!(o.captures.is_none());
    }

    #[test]
    fn captures_still_run_when_there_is_nothing_to_fit() {
        let w = FitWorker::start(request(&["one", "two"]), engine(no_data));
        let o = wait(&w);
        assert!(o.fit.unwrap_err().contains("no flight phases"));
        assert!(o.captures.is_some());
        assert!(!o.cancelled);
    }

    #[test]
    fn a_crash_in_the_engine_ends_the_run_with_an_error() {
        let w = FitWorker::start(request(&["one", "two"]), engine(crashes));
        let o = wait(&w);
        let e = o.fit.unwrap_err();
        assert!(
            e.contains("crashed") && e.contains("index out of bounds"),
            "{e}"
        );
    }

    #[test]
    fn a_base_profile_that_does_not_load_is_an_error() {
        let mut r = request(&["one", "two"]);
        r.base_text = "[meta]\n".into();
        let o = wait(&FitWorker::start(r, engine(quick_fit)));
        assert!(o.fit.unwrap_err().contains("base profile"));
    }

    #[test]
    fn the_progress_bar_moves_forward_through_the_stages() {
        let stages = [
            Stage::Loading {
                done: 0,
                total: 2,
                current: "a".into(),
            },
            Stage::Loading {
                done: 1,
                total: 2,
                current: "b".into(),
            },
            Stage::Fitting(progress(0, 0)),
            Stage::Fitting(progress(0, 5)),
            Stage::Fitting(progress(1, 0)),
            Stage::Fitting(progress(1, 10)),
            Stage::Captures,
            Stage::Done,
        ];
        let f: Vec<f32> = stages.iter().map(fraction).collect();
        assert_eq!(f[0], 0.0);
        assert!(f.windows(2).all(|w| w[0] <= w[1]), "{f:?}");
        assert_eq!(*f.last().unwrap(), 1.0);
        let t = stage_text(&Stage::Fitting(progress(1, 4)));
        assert!(
            t.contains("2 of 2") && t.contains("Velocity") && t.contains("4 / 10"),
            "{t}"
        );
        assert!(stage_text(&stages[1]).contains("b"));
        // the engine's own message repeats the group and iteration: only
        // what it adds is shown
        let mut p = progress(1, 4);
        p.message = format!("{}: iteration 4, cost 0.25", p.group.title());
        let t = stage_text(&Stage::Fitting(p.clone()));
        assert_eq!(t.matches("iteration").count(), 1, "{t}");
        p.message = format!("{}: replaying the base profile", p.group.title());
        let t = stage_text(&Stage::Fitting(p));
        assert!(t.ends_with("(replaying the base profile)"), "{t}");
    }
}
