//! the setup from start to end, shared by `--setup-python` and the wizard:
//! the venv folder as found, the interpreter (given, or the first usable
//! one found), the plan, then each step through the runner with its output
//! passed on as events

use super::plan::{self, Plan, PlanInput, StepKind, Target, VenvState, WheelSource};
use super::python::{self, Interpreter, Need, Probe, SearchEnv};
use super::run::{CANCELLED, Runner};
use super::{EnvChoice, Platform};
use std::path::{Path, PathBuf};

/// what to set up
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// the interpreter to use; None = the first usable one found
    pub python: Option<PathBuf>,
    pub env: EnvChoice,
    /// codrone-edu from PyPI
    pub codrone_edu: bool,
    /// `codrone-sim enable`
    pub enable: bool,
}

impl Default for Request {
    fn default() -> Request {
        Request {
            python: None,
            env: EnvChoice::Default,
            codrone_edu: true,
            enable: false,
        }
    }
}

/// what the setup needs to know about this computer (real, or made up in
/// tests)
#[derive(Debug, Clone)]
pub struct Machine {
    pub platform: Platform,
    pub data_dir: Option<PathBuf>,
    pub wheel: Result<WheelSource, String>,
    /// assets/examples/hello.py, for the closing instructions
    pub hello: Option<PathBuf>,
    pub search: SearchEnv,
}

impl Machine {
    pub fn real() -> Machine {
        let list_dir = |d: &Path| -> Vec<String> {
            std::fs::read_dir(d)
                .map(|rd| {
                    rd.flatten()
                        .map(|e| e.file_name().to_string_lossy().into_owned())
                        .collect()
                })
                .unwrap_or_default()
        };
        Machine {
            platform: Platform::current(),
            data_dir: device_emulator::args::data_dir(),
            wheel: plan::wheel_source(
                super::find_resource("wheel"),
                super::find_resource("python/pyproject.toml"),
                list_dir,
            ),
            hello: super::find_resource("assets/examples/hello.py").map(|p| {
                stable_example(
                    p,
                    std::env::var_os("APPDIR").map(PathBuf::from).as_deref(),
                    device_emulator::args::data_dir().as_deref(),
                )
            }),
            search: SearchEnv::from_env(),
        }
    }
}

/// an example inside a running AppImage (/tmp/.mount_...) vanishes when the
/// app exits, so the closing instructions would point at nothing: copy it to
/// <data>/examples and point there. anywhere else, or if the copy fails, the
/// path as found
fn stable_example(found: PathBuf, appdir: Option<&Path>, data_dir: Option<&Path>) -> PathBuf {
    let (Some(appdir), Some(data)) = (appdir, data_dir) else {
        return found;
    };
    if appdir.as_os_str().is_empty() || !found.starts_with(appdir) {
        return found;
    }
    let Some(name) = found.file_name() else {
        return found;
    };
    let dest = data.join("examples").join(name);
    let copied =
        std::fs::create_dir_all(data.join("examples")).and_then(|_| std::fs::copy(&found, &dest));
    if copied.is_ok() { dest } else { found }
}

/// what the setup says while it works
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// a line of its own: what it found and decided
    Note(String),
    /// a step starts (index from 0)
    Step {
        index: usize,
        total: usize,
        title: String,
        command: String,
    },
    /// a line the running command printed
    Output(String),
}

/// a setup that got codrone-sim installed
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Finished {
    /// the python codrone-sim is in
    pub python: PathBuf,
    pub version: String,
    /// codrone-sim run <hello.py>
    pub run_command: String,
    pub enabled: bool,
    /// steps that failed without stopping the setup (codrone-edu, enable)
    pub problems: Vec<String>,
    pub platform: Platform,
}

impl Finished {
    /// powershell won't run a command that starts with a quoted path
    pub fn powershell_note(&self) -> Option<&'static str> {
        (self.platform == Platform::Windows && self.run_command.starts_with('"'))
            .then_some("in PowerShell, put & and a space in front of it")
    }
}

/// a venv folder as found: works (with its probe), broken, missing, or a
/// folder that isn't a venv (an error: it is never overwritten)
pub fn venv_state(
    dir: &Path,
    platform: Platform,
    runner: &dyn Runner,
) -> Result<(VenvState, Option<Probe>), String> {
    let py = plan::venv_python(dir, platform);
    if py.is_file()
        && let Ok(p) = python::probe(runner, &py)
        && p.new_enough()
        && p.pip
    {
        return Ok((VenvState::Works, Some(p)));
    }
    if dir.join("pyvenv.cfg").is_file() {
        return Ok((VenvState::Broken, None));
    }
    let has_files = std::fs::read_dir(dir).is_ok_and(|mut entries| entries.next().is_some());
    if has_files {
        return Err(format!(
            "{} is there and isn't a Python virtual environment; choose another folder",
            dir.display()
        ));
    }
    Ok((VenvState::Missing, None))
}

/// the venv state without running anything (the wizard's preview)
fn venv_state_quick(dir: &Path, platform: Platform) -> VenvState {
    if plan::venv_python(dir, platform).is_file() {
        VenvState::Works
    } else if dir.join("pyvenv.cfg").is_file() {
        VenvState::Broken
    } else {
        VenvState::Missing
    }
}

/// a venv, or straight into the interpreter (`--user` unless it is a
/// venv's python already)
fn target_for(venv: Option<(PathBuf, VenvState)>, in_venv: bool) -> Target {
    match venv {
        Some((dir, state)) => Target::Venv { dir, state },
        None => Target::Direct { user: !in_venv },
    }
}

/// the commands the setup would run with this interpreter, for the
/// wizard's options page (the venv state from the files alone)
pub fn preview(req: &Request, m: &Machine, base: &Interpreter) -> Result<Plan, String> {
    let wheel = m.wheel.clone()?;
    let dir = plan::venv_dir(&req.env, m.platform, m.data_dir.as_deref())?;
    let venv = dir.map(|d| {
        let s = venv_state_quick(&d, m.platform);
        (d, s)
    });
    let in_venv = base.probe.as_ref().is_ok_and(|p| p.in_venv);
    let target = target_for(venv, in_venv);
    Ok(plan::build(&PlanInput {
        platform: m.platform,
        python: &base.path,
        target: &target,
        wheel: &wheel,
        codrone_edu: req.codrone_edu,
        enable: req.enable,
    }))
}

fn none_found(found: &[Interpreter], need: Need, platform: Platform) -> String {
    if found.is_empty() {
        return match platform {
            Platform::Unix => {
                "no Python found on PATH (python3, python, python3.N). Install Python \
                               3.9 or newer (on Debian and Ubuntu: sudo apt install python3 \
                               python3-venv), or name one with --python"
                    .into()
            }
            Platform::Windows => "no Python found. Install Python 3.9 or newer from python.org \
                                  (tick \"Add python.exe to PATH\"), or name one with --python"
                .into(),
        };
    }
    let why: Vec<String> = found
        .iter()
        .map(|i| {
            format!(
                "{}: {}",
                i.path.display(),
                python::problem(i, need, platform).unwrap_or_default()
            )
        })
        .collect();
    format!("no usable Python. {}", why.join("; "))
}

fn step_failure(
    kind: StepKind,
    why: &str,
    plan: &Plan,
    base: &Interpreter,
    platform: Platform,
) -> String {
    let py = super::run::quote(&plan.python.display().to_string());
    match kind {
        StepKind::MakeVenv => {
            let hint = match (&base.probe, platform) {
                (Ok(p), Platform::Unix) => format!("; {}", python::apt_venv_hint(p.version)),
                _ => String::new(),
            };
            format!("making the virtual environment failed ({why}){hint}")
        }
        StepKind::InstallSim => {
            format!("pip couldn't install codrone-sim ({why}); the lines above say why")
        }
        StepKind::InstallCodroneEdu => format!(
            "codrone-edu didn't install ({why}). It comes from PyPI and needs internet; install it \
             later with: {py} -m pip install codrone-edu"
        ),
        StepKind::Enable => format!("codrone-sim enable failed ({why})"),
        StepKind::Doctor => {
            format!("codrone-sim doctor found a problem ({why}); see its lines above")
        }
    }
}

/// a line about a found interpreter
pub fn found_line(i: &Interpreter, need: Need, platform: Platform) -> String {
    let status = match python::problem(i, need, platform) {
        None => "usable".to_string(),
        Some(why) => format!("not usable: {why}"),
    };
    format!(
        "found {} at {} ({}; {status})",
        i.version_text(),
        i.path.display(),
        i.source
    )
}

/// the whole setup. Err = codrone-sim isn't installed (the reason, with
/// what to do about it)
pub fn run_setup(
    req: &Request,
    m: &Machine,
    runner: &dyn Runner,
    ev: &mut dyn FnMut(Event),
) -> Result<Finished, String> {
    let wheel = m.wheel.clone()?;
    match &wheel {
        WheelSource::Wheel(w) => ev(Event::Note(format!("codrone-sim wheel: {}", w.display()))),
        WheelSource::Source(s) => ev(Event::Note(format!(
            "no bundled wheel (a development checkout): codrone-sim from the source folder {}",
            s.display()
        ))),
    }
    let dir = plan::venv_dir(&req.env, m.platform, m.data_dir.as_deref())?;
    let need = if dir.is_some() {
        Need::Venv
    } else {
        Need::Direct
    };
    let mut venv = None;
    let mut reused: Option<Interpreter> = None;
    if let Some(d) = &dir {
        let (state, probe) = venv_state(d, m.platform, runner)?;
        match state {
            VenvState::Works => {
                ev(Event::Note(format!(
                    "reusing the virtual environment at {}",
                    d.display()
                )));
                reused = probe.map(|p| Interpreter {
                    path: plan::venv_python(d, m.platform),
                    source: "virtual environment".into(),
                    probe: Ok(p),
                });
            }
            VenvState::Broken => ev(Event::Note(format!(
                "the virtual environment at {} doesn't work, making it again",
                d.display()
            ))),
            VenvState::Missing => ev(Event::Note(format!(
                "making a virtual environment at {}",
                d.display()
            ))),
        }
        venv = Some((d.clone(), state));
    }
    let base = match (reused, &req.python) {
        (Some(v), _) => v,
        (None, Some(p)) => {
            let probe = python::probe(runner, p);
            // a bare name (python3.12) found on PATH: keep the real path
            let path = match &probe {
                Ok(pr) if !p.is_absolute() && !pr.executable.is_empty() => {
                    PathBuf::from(&pr.executable)
                }
                _ => p.clone(),
            };
            let i = Interpreter {
                path,
                source: "--python".into(),
                probe,
            };
            if let Some(why) = python::problem(&i, need, m.platform) {
                return Err(format!("{}: {why}", p.display()));
            }
            i
        }
        (None, None) => {
            ev(Event::Note("looking for Python".into()));
            let found = python::discover(m.platform, &m.search, runner, &mut |i| {
                ev(Event::Note(found_line(i, need, m.platform)))
            });
            match python::pick(&found, need, m.platform) {
                Some(i) => i.clone(),
                None => return Err(none_found(&found, need, m.platform)),
            }
        }
    };
    ev(Event::Note(format!(
        "using {} at {}",
        base.version_text(),
        base.path.display()
    )));
    let in_venv = base.probe.as_ref().is_ok_and(|p| p.in_venv);
    let target = target_for(venv, in_venv);
    let plan = plan::build(&PlanInput {
        platform: m.platform,
        python: &base.path,
        target: &target,
        wheel: &wheel,
        codrone_edu: req.codrone_edu,
        enable: req.enable,
    });
    let mut problems = Vec::new();
    let total = plan.steps.len();
    for (index, step) in plan.steps.iter().enumerate() {
        ev(Event::Step {
            index,
            total,
            title: step.title.clone(),
            command: step.cmd.display(),
        });
        let result = runner.run(&step.cmd, &mut |l| ev(Event::Output(l.to_string())));
        let why = match result {
            Ok(0) => continue,
            Ok(code) => format!("exit code {code}"),
            Err(e) if e == CANCELLED => return Err("the setup was cancelled".into()),
            Err(e) => e,
        };
        let text = step_failure(step.kind, &why, &plan, &base, m.platform);
        if step.required {
            return Err(text);
        }
        ev(Event::Note(text.clone()));
        problems.push(text);
    }
    Ok(Finished {
        python: plan.python.clone(),
        version: base
            .probe
            .as_ref()
            .map(Probe::version_text)
            .unwrap_or_default(),
        run_command: plan::run_command(&plan, m.hello.as_deref()),
        enabled: req.enable,
        problems,
        platform: m.platform,
    })
}

#[cfg(test)]
mod tests {
    use super::super::run::fake::FakeRunner;
    use super::*;

    const PROBE_OK: &str =
        "CODRONE_SIM_PROBE 3 12 3 venv=1 pip=1 invenv=0 managed=1 sim=0 cde=0 exe=/usr/bin/python3";

    fn scratch(name: &str) -> PathBuf {
        let d =
            std::env::temp_dir().join(format!("codrone-app-setup-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    fn machine(data: &Path) -> Machine {
        Machine {
            platform: Platform::Unix,
            data_dir: Some(data.to_path_buf()),
            wheel: Ok(WheelSource::Wheel(
                "/r/wheel/codrone_sim-0.1.0-py3-none-any.whl".into(),
            )),
            hello: Some("/r/assets/examples/hello.py".into()),
            search: SearchEnv::default(),
        }
    }

    // only the linux-path tests use it
    #[cfg(unix)]
    fn collect(events: &mut Vec<Event>) -> impl FnMut(Event) + '_ {
        move |e| events.push(e)
    }

    // linux paths throughout: on windows Path::join writes '\'
    #[cfg(unix)]
    #[test]
    fn a_fresh_linux_setup_makes_the_venv_and_runs_every_step() {
        let data = scratch("fresh");
        let r = FakeRunner::new()
            .on("/usr/bin/python3 -c", 0, PROBE_OK)
            .on("-m venv", 0, "")
            .on("pip install", 0, "Successfully installed codrone-sim-0.1.0")
            .on("codrone-sim doctor", 0, "codrone-sim 0.1.0");
        let req = Request {
            python: Some("/usr/bin/python3".into()),
            ..Request::default()
        };
        let mut events = Vec::new();
        let f = run_setup(&req, &machine(&data), &r, &mut collect(&mut events)).unwrap();
        let v = data.join("venv");
        assert_eq!(f.python, v.join("bin/python"));
        assert_eq!(f.version, "3.12.3");
        assert_eq!(
            f.run_command,
            format!(
                "{} run /r/assets/examples/hello.py",
                v.join("bin/codrone-sim").display()
            )
        );
        assert!(f.problems.is_empty());
        let ran = r.ran();
        assert!(ran[0].starts_with("/usr/bin/python3 -c"), "{ran:?}");
        assert_eq!(ran[1], format!("/usr/bin/python3 -m venv {}", v.display()));
        assert!(ran[2].contains("pip install --upgrade --find-links /r/wheel"));
        assert!(ran[3].ends_with("pip install codrone-edu"));
        assert!(ran[4].ends_with("codrone-sim doctor"));
        let steps: Vec<(usize, usize)> = events
            .iter()
            .filter_map(|e| match e {
                Event::Step { index, total, .. } => Some((*index, *total)),
                _ => None,
            })
            .collect();
        assert_eq!(steps, [(0, 4), (1, 4), (2, 4), (3, 4)]);
        assert!(events.contains(&Event::Output(
            "Successfully installed codrone-sim-0.1.0".into()
        )));
    }

    #[test]
    fn codrone_edu_failing_is_a_problem_not_a_stop_and_venv_failing_names_apt() {
        let data = scratch("offline");
        let r = FakeRunner::new()
            .on("/usr/bin/python3 -c", 0, PROBE_OK)
            .on("-m venv", 0, "")
            .on(
                "install codrone-edu",
                1,
                "ERROR: No matching distribution found for codrone-edu",
            )
            .on("pip install", 0, "")
            .on("doctor", 0, "");
        let req = Request {
            python: Some("/usr/bin/python3".into()),
            ..Request::default()
        };
        let f = run_setup(&req, &machine(&data), &r, &mut |_| {}).unwrap();
        assert_eq!(f.problems.len(), 1);
        assert!(f.problems[0].contains("needs internet"), "{:?}", f.problems);
        assert!(f.problems[0].contains("-m pip install codrone-edu"));

        let r = FakeRunner::new()
            .on("/usr/bin/python3 -c", 0, PROBE_OK)
            .on("-m venv", 1, "Error: Command '['/x/bin/python3', '-m', 'ensurepip'...]' returned non-zero exit status 1.");
        let err = run_setup(&req, &machine(&data), &r, &mut |_| {}).unwrap_err();
        assert!(err.contains("sudo apt install python3.12-venv"), "{err}");
    }

    // linux paths and a linux PATH search
    #[cfg(unix)]
    #[test]
    fn a_working_venv_is_reused_without_looking_for_python() {
        let data = scratch("reuse");
        let v = data.join("venv");
        std::fs::create_dir_all(v.join("bin")).unwrap();
        std::fs::write(v.join("bin/python"), "").unwrap();
        std::fs::write(v.join("pyvenv.cfg"), "home = /usr/bin\n").unwrap();
        let r = FakeRunner::new()
            .on(
                "venv/bin/python -c",
                0,
                "CODRONE_SIM_PROBE 3 13 5 venv=1 pip=1 invenv=1 managed=0 sim=1 cde=1 exe=/v/bin/python",
            )
            .on("pip install", 0, "")
            .on("doctor", 0, "");
        let mut notes = Vec::new();
        let f = run_setup(&Request::default(), &machine(&data), &r, &mut |e| {
            if let Event::Note(n) = e {
                notes.push(n)
            }
        })
        .unwrap();
        assert_eq!(f.version, "3.13.5");
        assert!(notes.iter().any(|n| n.starts_with("reusing")), "{notes:?}");
        assert!(!r.ran().iter().any(|c| c.contains("-m venv")));
        // a venv whose python doesn't answer is made again over the old one
        let r = FakeRunner::new()
            .on("venv/bin/python -c", 1, "")
            .on("/usr/bin/python3 -c", 0, PROBE_OK)
            .on("-m venv", 0, "")
            .on("pip install", 0, "")
            .on("doctor", 0, "");
        let req = Request {
            python: Some("/usr/bin/python3".into()),
            ..Request::default()
        };
        run_setup(&req, &machine(&data), &r, &mut |_| {}).unwrap();
        assert!(r.ran().iter().any(|c| c.contains("-m venv --clear")));
    }

    #[test]
    fn a_cancelled_step_stops_the_setup_even_when_optional() {
        let data = scratch("cancel");
        let r = FakeRunner::new()
            .on("/usr/bin/python3 -c", 0, PROBE_OK)
            .on("-m venv", 0, "")
            .fail("install codrone-edu", super::super::run::CANCELLED)
            .on("pip install", 0, "");
        let req = Request {
            python: Some("/usr/bin/python3".into()),
            ..Request::default()
        };
        let err = run_setup(&req, &machine(&data), &r, &mut |_| {}).unwrap_err();
        assert_eq!(err, "the setup was cancelled");
        assert!(!r.ran().iter().any(|c| c.contains("doctor")));
    }

    #[test]
    fn a_folder_that_isnt_a_venv_is_never_touched() {
        let data = scratch("notvenv");
        std::fs::create_dir_all(data.join("venv")).unwrap();
        std::fs::write(data.join("venv/notes.txt"), "mine").unwrap();
        let r = FakeRunner::new().on("-c", 0, PROBE_OK);
        let err = run_setup(&Request::default(), &machine(&data), &r, &mut |_| {}).unwrap_err();
        assert!(err.contains("isn't a Python virtual environment"), "{err}");
        assert!(r.ran().is_empty());
    }

    #[test]
    fn nothing_usable_found_explains_each_one() {
        let data = scratch("none");
        let bin = data.join("bin");
        std::fs::create_dir_all(&bin).unwrap();
        std::fs::write(bin.join("python3"), "").unwrap();
        let mut m = machine(&data);
        m.search.path = Some(bin.clone().into_os_string());
        let r = FakeRunner::new().on(
            "python3 -c",
            0,
            "CODRONE_SIM_PROBE 3 12 3 venv=0 pip=0 invenv=0 managed=1 sim=0 cde=0 exe=/usr/bin/python3",
        );
        let err = run_setup(&Request::default(), &m, &r, &mut |_| {}).unwrap_err();
        assert!(err.contains("no usable Python"), "{err}");
        assert!(err.contains("python3.12-venv"), "{err}");
        m.search.path = None;
        let err = run_setup(&Request::default(), &m, &r, &mut |_| {}).unwrap_err();
        assert!(err.contains("no Python found"), "{err}");
    }

    #[test]
    fn a_bad_python_or_no_wheel_stops_before_anything_runs() {
        let data = scratch("bad");
        let req = Request {
            python: Some("/opt/py27/bin/python".into()),
            ..Request::default()
        };
        let r = FakeRunner::new().on(
            "py27",
            0,
            "CODRONE_SIM_PROBE 2 7 18 venv=0 pip=1 invenv=0 managed=0 sim=0 cde=0 exe=/opt/py27/bin/python",
        );
        let err = run_setup(&req, &machine(&data), &r, &mut |_| {}).unwrap_err();
        assert!(err.contains("too old"), "{err}");
        let mut m = machine(&data);
        m.wheel = Err("no wheel".into());
        assert_eq!(
            run_setup(&req, &m, &r, &mut |_| {}).unwrap_err(),
            "no wheel"
        );
    }

    #[test]
    fn windows_installs_into_the_python_for_the_user() {
        let r = FakeRunner::new()
            .on(
                "python.exe -c",
                0,
                "CODRONE_SIM_PROBE 3 12 4 venv=1 pip=1 invenv=0 managed=0 sim=0 cde=0 exe=C:\\Python312\\python.exe",
            )
            .on("pip install", 0, "")
            .on("codrone_sim doctor", 0, "");
        let m = Machine {
            platform: Platform::Windows,
            data_dir: None,
            wheel: Ok(WheelSource::Wheel(
                "C:\\Sim\\wheel\\codrone_sim-0.1.0-py3-none-any.whl".into(),
            )),
            hello: Some("C:\\Program Files\\Sim\\assets\\examples\\hello.py".into()),
            search: SearchEnv::default(),
        };
        let req = Request {
            python: Some("C:\\Python312\\python.exe".into()),
            enable: true,
            ..Request::default()
        };
        let f = run_setup(&req, &m, &r, &mut |_| {});
        // enable has no answer in the table: a problem, not a stop
        let f = f.unwrap();
        assert_eq!(f.problems.len(), 1);
        assert!(f.problems[0].contains("enable failed"));
        assert_eq!(
            f.run_command,
            "C:\\Python312\\python.exe -m codrone_sim run \"C:\\Program Files\\Sim\\assets\\examples\\hello.py\""
        );
        assert_eq!(f.powershell_note(), None);
    }

    #[test]
    fn the_preview_matches_the_files() {
        let data = scratch("preview");
        let base = Interpreter {
            path: "/usr/bin/python3".into(),
            source: "PATH".into(),
            probe: Ok(python::parse_probe(PROBE_OK).unwrap()),
        };
        let p = preview(&Request::default(), &machine(&data), &base).unwrap();
        assert_eq!(p.steps[0].kind, StepKind::MakeVenv);
        let direct = Request {
            env: EnvChoice::Direct,
            codrone_edu: false,
            ..Request::default()
        };
        let p = preview(&direct, &machine(&data), &base).unwrap();
        assert!(p.steps[0].cmd.args.contains(&"--user".to_string()));
        assert_eq!(p.steps.len(), 2);
    }

    #[test]
    fn an_example_inside_an_appimage_is_copied_to_the_data_folder() {
        let base = std::env::temp_dir().join(format!("setup-example-{}", std::process::id()));
        let appdir = base.join(".mount_x");
        let ex = appdir.join("usr/lib/realistic-codrone-sim/assets/examples");
        std::fs::create_dir_all(&ex).unwrap();
        std::fs::write(ex.join("hello.py"), "print('hi')\n").unwrap();
        let data = base.join("data");
        let got = stable_example(ex.join("hello.py"), Some(&appdir), Some(&data));
        assert_eq!(got, data.join("examples/hello.py"));
        assert_eq!(std::fs::read_to_string(&got).unwrap(), "print('hi')\n");
        // not in an appimage, or a path outside it: unchanged
        let deb = PathBuf::from("/usr/lib/realistic-codrone-sim/assets/examples/hello.py");
        assert_eq!(stable_example(deb.clone(), None, Some(&data)), deb);
        assert_eq!(stable_example(deb.clone(), Some(&appdir), Some(&data)), deb);
        // no data folder: unchanged
        assert_eq!(
            stable_example(ex.join("hello.py"), Some(&appdir), None),
            ex.join("hello.py")
        );
        std::fs::remove_dir_all(&base).unwrap();
    }
}
