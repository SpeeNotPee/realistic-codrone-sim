//! the wizard's work on its own thread: finding interpreters, probing a
//! typed-in path, and the setup itself. the wizard polls once a frame and
//! never waits; Cancel stops the running command

use super::flow::{self, Event, Finished, Machine, Request};
use super::python::{self, Interpreter};
use super::run::{ProcessRunner, Runner};
use std::path::PathBuf;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, MutexGuard};

#[derive(Debug, Clone)]
pub enum Job {
    /// every python on this computer
    Discover,
    /// one python by its path
    Probe(PathBuf),
    Install(Request),
}

#[derive(Debug, Clone)]
pub enum Done {
    Found(Vec<Interpreter>),
    Probed(Interpreter),
    Installed(Result<Finished, String>),
}

/// the step that runs: (index from 0, total, title)
pub type StepInfo = (usize, usize, String);

#[derive(Debug, Default)]
struct Shared {
    log: Vec<String>,
    step: Option<StepInfo>,
    done: Option<Done>,
}

fn lock(s: &Mutex<Shared>) -> MutexGuard<'_, Shared> {
    s.lock().unwrap_or_else(|e| e.into_inner())
}

pub struct SetupWorker {
    shared: Arc<Mutex<Shared>>,
    runner: ProcessRunner,
    pub job: Job,
}

/// runs a job to the end, telling `shared` as it goes
fn work(job: &Job, machine: &Machine, runner: &dyn Runner, shared: &Mutex<Shared>) -> Done {
    let say = |line: String| lock(shared).log.push(line);
    match job {
        Job::Discover => {
            let found = python::discover(machine.platform, &machine.search, runner, &mut |i| {
                say(format!(
                    "found {} at {}",
                    i.version_text(),
                    i.path.display()
                ))
            });
            Done::Found(found)
        }
        Job::Probe(path) => Done::Probed(Interpreter {
            path: path.clone(),
            source: "typed in".into(),
            probe: python::probe(runner, path),
        }),
        Job::Install(req) => {
            let result = flow::run_setup(req, machine, runner, &mut |e| match e {
                Event::Note(n) => say(n),
                Event::Step {
                    index,
                    total,
                    title,
                    command,
                } => {
                    let mut s = lock(shared);
                    s.log.push(String::new());
                    s.log.push(format!("[{}/{total}] {title}", index + 1));
                    s.log.push(format!("$ {command}"));
                    s.step = Some((index, total, title));
                }
                Event::Output(l) => say(format!("  {l}")),
            });
            Done::Installed(result)
        }
    }
}

impl SetupWorker {
    pub fn start(job: Job) -> SetupWorker {
        SetupWorker::start_with(job, Machine::real, ProcessRunner::new())
    }

    /// `machine` runs on the worker thread (finding the resources touches
    /// the disk)
    pub fn start_with(
        job: Job,
        machine: impl FnOnce() -> Machine + Send + 'static,
        runner: ProcessRunner,
    ) -> SetupWorker {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let (s, r, j) = (shared.clone(), runner.clone(), job.clone());
        let spawned = std::thread::Builder::new()
            .name("python-setup".into())
            .spawn(move || {
                let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    work(&j, &machine(), &r, &s)
                }));
                let done = run.unwrap_or_else(|_| {
                    let e = "the setup crashed (a bug); see the log".to_string();
                    match j {
                        Job::Discover => Done::Found(Vec::new()),
                        Job::Probe(p) => Done::Probed(Interpreter {
                            path: p,
                            source: "typed in".into(),
                            probe: Err(e),
                        }),
                        Job::Install(_) => Done::Installed(Err(e)),
                    }
                });
                lock(&s).done = Some(done);
            });
        if let Err(e) = spawned {
            let mut s = lock(&shared);
            s.done = Some(Done::Installed(Err(format!("can't start a thread: {e}"))));
        }
        SetupWorker {
            shared,
            runner,
            job,
        }
    }

    /// log lines since the last call
    pub fn take_log(&self) -> Vec<String> {
        std::mem::take(&mut lock(&self.shared).log)
    }

    pub fn step(&self) -> Option<StepInfo> {
        lock(&self.shared).step.clone()
    }

    /// the result, once (None while it runs)
    pub fn take_done(&self) -> Option<Done> {
        lock(&self.shared).done.take()
    }

    pub fn cancel(&self) {
        self.runner.cancel.store(true, Ordering::Relaxed);
    }
}

// the one test drives a shell script as a fake python
#[cfg(all(test, unix))]
mod tests {
    use super::super::Platform;
    use super::super::plan::WheelSource;
    use super::super::python::SearchEnv;
    use super::*;
    use std::time::{Duration, Instant};

    #[test]
    fn an_install_runs_on_the_thread_and_cancel_stops_it() {
        // a "python" that is a shell script sleeping: the probe times out
        // only after 20 s, so Cancel must end it much sooner
        let dir =
            std::env::temp_dir().join(format!("codrone-app-setup-worker-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let slow = dir.join("slowpython");
        std::fs::write(&slow, "#!/bin/sh\nsleep 30\n").unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&slow, std::fs::Permissions::from_mode(0o755)).unwrap();
        let data = dir.clone();
        let machine = move || Machine {
            platform: Platform::Unix,
            data_dir: Some(data),
            wheel: Ok(WheelSource::Source("/nowhere/python".into())),
            hello: None,
            search: SearchEnv::default(),
        };
        let req = Request {
            python: Some(slow),
            ..Request::default()
        };
        let w = SetupWorker::start_with(Job::Install(req), machine, ProcessRunner::new());
        std::thread::sleep(Duration::from_millis(300));
        assert!(w.take_done().is_none());
        let t = Instant::now();
        w.cancel();
        let done = loop {
            if let Some(d) = w.take_done() {
                break d;
            }
            assert!(
                t.elapsed() < Duration::from_secs(5),
                "cancel didn't stop it"
            );
            std::thread::sleep(Duration::from_millis(20));
        };
        // the probe was cancelled, so the python "doesn't run"
        assert!(matches!(done, Done::Installed(Err(_))), "{done:?}");
        let log = w.take_log();
        assert!(
            log.iter()
                .any(|l| l.contains("making a virtual environment")),
            "{log:?}"
        );
    }
}
