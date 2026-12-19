//! what the setup runs, as a list of commands: making or reusing the
//! virtual environment, pip installs of the bundled wheel (or the python/
//! source folder in a dev checkout) and codrone-edu, `codrone-sim enable`
//! and `codrone-sim doctor`. pure: the caller checked the machine first

use super::Platform;
use super::run::{Cmd, quote};
use std::path::{Path, PathBuf};

/// the package name in the bundled wheel's file name
const WHEEL_PREFIX: &str = "codrone_sim-";

/// where codrone-sim comes from
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WheelSource {
    /// a bundled `codrone_sim-<ver>-py3-none-any.whl`
    Wheel(PathBuf),
    /// the python/ folder of a dev checkout (pip builds it)
    Source(PathBuf),
}

impl WheelSource {
    pub fn path(&self) -> &Path {
        match self {
            WheelSource::Wheel(p) | WheelSource::Source(p) => p,
        }
    }
}

/// "codrone_sim-0.10.2-py3-none-any.whl" -> [0, 10, 2]
fn wheel_version(name: &str) -> Option<Vec<u64>> {
    let rest = name.strip_prefix(WHEEL_PREFIX)?.strip_suffix(".whl")?;
    let version = rest.split('-').next()?;
    let parts: Vec<u64> = version
        .split('.')
        .map(|p| {
            p.chars()
                .take_while(char::is_ascii_digit)
                .collect::<String>()
                .parse()
                .unwrap_or(0)
        })
        .collect();
    Some(parts)
}

/// the newest codrone_sim wheel among these file names
pub fn newest_wheel(names: &[String]) -> Option<&String> {
    names
        .iter()
        .filter_map(|n| Some((wheel_version(n)?, n)))
        .max()
        .map(|(_, n)| n)
}

/// the wheel folder's newest wheel, else the python/ source folder
pub fn wheel_source(
    wheel_dir: Option<PathBuf>,
    source_pyproject: Option<PathBuf>,
    list_dir: impl Fn(&Path) -> Vec<String>,
) -> Result<WheelSource, String> {
    if let Some(dir) = &wheel_dir
        && let Some(name) = newest_wheel(&list_dir(dir))
    {
        return Ok(WheelSource::Wheel(dir.join(name)));
    }
    if let Some(src) = source_pyproject.as_deref().and_then(Path::parent) {
        return Ok(WheelSource::Source(src.to_path_buf()));
    }
    Err(match wheel_dir {
        Some(d) => format!("no codrone_sim-*.whl in {}", d.display()),
        None => {
            "the bundled codrone-sim wheel isn't there (no wheel folder next to the app)".into()
        }
    })
}

/// a virtual environment's python
pub fn venv_python(dir: &Path, platform: Platform) -> PathBuf {
    match platform {
        Platform::Unix => dir.join("bin").join("python"),
        Platform::Windows => dir.join("Scripts").join("python.exe"),
    }
}

/// a console script in a virtual environment (codrone-sim)
pub fn venv_script(dir: &Path, platform: Platform, name: &str) -> PathBuf {
    match platform {
        Platform::Unix => dir.join("bin").join(name),
        Platform::Windows => dir.join("Scripts").join(format!("{name}.exe")),
    }
}

/// a venv folder as found on disk
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VenvState {
    /// nothing there yet: make it
    Missing,
    /// its python runs: reuse it
    Works,
    /// a venv whose python doesn't run (its base python went away): make it
    /// again over the old one
    Broken,
}

/// where codrone-sim goes
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Target {
    Venv {
        dir: PathBuf,
        state: VenvState,
    },
    /// into the interpreter itself; `--user` unless it is a venv's python
    Direct {
        user: bool,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepKind {
    MakeVenv,
    InstallSim,
    InstallCodroneEdu,
    Enable,
    Doctor,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Step {
    pub kind: StepKind,
    pub title: String,
    pub cmd: Cmd,
    /// a failure stops the setup; the others are reported at the end
    pub required: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Plan {
    pub steps: Vec<Step>,
    /// the python codrone-sim ends up in
    pub python: PathBuf,
    /// how to call codrone-sim: the venv's console script, or `python -m
    /// codrone_sim` (a --user install's scripts folder is often not on PATH)
    pub codrone_sim: Cmd,
}

pub struct PlanInput<'a> {
    pub platform: Platform,
    /// the interpreter that makes the venv, or the one installed into
    pub python: &'a Path,
    pub target: &'a Target,
    pub wheel: &'a WheelSource,
    pub codrone_edu: bool,
    pub enable: bool,
}

pub fn build(i: &PlanInput) -> Plan {
    let mut steps = Vec::new();
    let (python, codrone_sim, user) = match i.target {
        Target::Venv { dir, state } => {
            if *state != VenvState::Works {
                let mut cmd = Cmd::new(i.python).arg("-m").arg("venv");
                if *state == VenvState::Broken {
                    cmd = cmd.arg("--clear");
                }
                steps.push(Step {
                    kind: StepKind::MakeVenv,
                    title: "Making the virtual environment".into(),
                    cmd: cmd.arg_path(dir),
                    required: true,
                });
            }
            (
                venv_python(dir, i.platform),
                Cmd::new(venv_script(dir, i.platform, "codrone-sim")),
                false,
            )
        }
        Target::Direct { user } => (
            i.python.to_path_buf(),
            Cmd::new(i.python).arg("-m").arg("codrone_sim"),
            *user,
        ),
    };
    let pip = || {
        let c = Cmd::new(&python).arg("-m").arg("pip").arg("install");
        if user { c.arg("--user") } else { c }
    };
    let mut sim = pip().arg("--upgrade");
    if let WheelSource::Wheel(w) = i.wheel
        && let Some(dir) = w.parent().filter(|d| !d.as_os_str().is_empty())
    {
        // other wheels bundled next to it (pyserial) install without internet
        sim = sim.arg("--find-links").arg_path(dir);
    }
    steps.push(Step {
        kind: StepKind::InstallSim,
        title: "Installing codrone-sim".into(),
        cmd: sim.arg_path(i.wheel.path()),
        required: true,
    });
    if i.codrone_edu {
        steps.push(Step {
            kind: StepKind::InstallCodroneEdu,
            title: "Installing codrone-edu from PyPI".into(),
            cmd: pip().arg("codrone-edu"),
            required: false,
        });
    }
    if i.enable {
        steps.push(Step {
            kind: StepKind::Enable,
            title: "Turning on the simulator hook (codrone-sim enable)".into(),
            cmd: with_args(&codrone_sim, &["enable", "--python"]).arg_path(&python),
            required: false,
        });
    }
    steps.push(Step {
        kind: StepKind::Doctor,
        title: "Checking the setup (codrone-sim doctor)".into(),
        cmd: with_args(&codrone_sim, &["doctor"]),
        required: true,
    });
    Plan {
        steps,
        python,
        codrone_sim,
    }
}

fn with_args(base: &Cmd, args: &[&str]) -> Cmd {
    args.iter().fold(base.clone(), |c, a| c.arg(*a))
}

/// the command that runs a script on the simulator
pub fn run_command(plan: &Plan, script: Option<&Path>) -> String {
    let script = script.map_or_else(|| "hello.py".to_string(), |s| s.display().to_string());
    format!("{} run {}", plan.codrone_sim.display(), quote(&script))
}

/// where the venv goes: None = straight into the interpreter
pub fn venv_dir(
    choice: &super::EnvChoice,
    platform: Platform,
    data_dir: Option<&Path>,
) -> Result<Option<PathBuf>, String> {
    use super::EnvChoice;
    match (choice, platform) {
        (EnvChoice::Venv(d), _) => Ok(Some(d.clone())),
        (EnvChoice::Direct, _) | (EnvChoice::Default, Platform::Windows) => Ok(None),
        (EnvChoice::Default, Platform::Unix) => data_dir
            .map(|d| Some(d.join("venv")))
            .ok_or_else(|| "no user data folder (HOME isn't set); use --venv DIR".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::super::EnvChoice;
    use super::*;

    fn input<'a>(
        platform: Platform,
        python: &'a Path,
        target: &'a Target,
        wheel: &'a WheelSource,
    ) -> PlanInput<'a> {
        PlanInput {
            platform,
            python,
            target,
            wheel,
            codrone_edu: true,
            enable: true,
        }
    }

    #[test]
    fn the_newest_wheel_wins_by_version_not_by_name() {
        let names: Vec<String> = [
            "codrone_sim-0.9.0-py3-none-any.whl",
            "codrone_sim-0.10.0-py3-none-any.whl",
            "pyserial-3.5-py2.py3-none-any.whl",
            "codrone_sim-0.2.0.tar.gz",
            "README.txt",
        ]
        .map(String::from)
        .into();
        assert_eq!(
            newest_wheel(&names).map(String::as_str),
            Some("codrone_sim-0.10.0-py3-none-any.whl")
        );
        assert_eq!(newest_wheel(&names[2..]), None);
    }

    #[test]
    fn the_wheel_folder_comes_before_the_source_folder() {
        let listing = |_: &Path| vec!["codrone_sim-0.1.0-py3-none-any.whl".to_string()];
        let empty = |_: &Path| Vec::new();
        let w = wheel_source(
            Some("/r/wheel".into()),
            Some("/r/python/pyproject.toml".into()),
            listing,
        );
        assert_eq!(
            w,
            Ok(WheelSource::Wheel(
                "/r/wheel/codrone_sim-0.1.0-py3-none-any.whl".into()
            ))
        );
        let s = wheel_source(
            Some("/r/wheel".into()),
            Some("/r/python/pyproject.toml".into()),
            empty,
        );
        assert_eq!(s, Ok(WheelSource::Source("/r/python".into())));
        assert!(wheel_source(Some("/r/wheel".into()), None, empty).is_err());
        assert!(wheel_source(None, None, empty).is_err());
    }

    // linux paths throughout: on windows Path::join writes '\'
    #[cfg(unix)]
    #[test]
    fn linux_default_makes_a_venv_and_installs_everything_into_it() {
        let target = Target::Venv {
            dir: "/home/u/.local/share/codrone-sim/venv".into(),
            state: VenvState::Missing,
        };
        let wheel = WheelSource::Wheel(
            "/usr/lib/realistic-codrone-sim/wheel/codrone_sim-0.1.0-py3-none-any.whl".into(),
        );
        let plan = build(&input(
            Platform::Unix,
            Path::new("/usr/bin/python3"),
            &target,
            &wheel,
        ));
        let lines: Vec<String> = plan.steps.iter().map(|s| s.cmd.display()).collect();
        let v = "/home/u/.local/share/codrone-sim/venv";
        assert_eq!(
            lines,
            [
                format!("/usr/bin/python3 -m venv {v}"),
                format!(
                    "{v}/bin/python -m pip install --upgrade --find-links /usr/lib/realistic-codrone-sim/wheel \
                     /usr/lib/realistic-codrone-sim/wheel/codrone_sim-0.1.0-py3-none-any.whl"
                ),
                format!("{v}/bin/python -m pip install codrone-edu"),
                format!("{v}/bin/codrone-sim enable --python {v}/bin/python"),
                format!("{v}/bin/codrone-sim doctor"),
            ]
        );
        let kinds: Vec<(StepKind, bool)> =
            plan.steps.iter().map(|s| (s.kind, s.required)).collect();
        assert_eq!(
            kinds,
            [
                (StepKind::MakeVenv, true),
                (StepKind::InstallSim, true),
                (StepKind::InstallCodroneEdu, false),
                (StepKind::Enable, false),
                (StepKind::Doctor, true),
            ]
        );
        assert_eq!(plan.python, PathBuf::from(format!("{v}/bin/python")));
        assert_eq!(
            run_command(
                &plan,
                Some(Path::new(
                    "/usr/lib/realistic-codrone-sim/assets/examples/hello.py"
                ))
            ),
            format!(
                "{v}/bin/codrone-sim run /usr/lib/realistic-codrone-sim/assets/examples/hello.py"
            )
        );
    }

    // linux paths throughout: on windows Path::join writes '\'
    #[cfg(unix)]
    #[test]
    fn a_working_venv_is_reused_and_a_broken_one_cleared() {
        let wheel = WheelSource::Source("/repo/python".into());
        let works = Target::Venv {
            dir: "/v".into(),
            state: VenvState::Works,
        };
        let mut i = input(
            Platform::Unix,
            Path::new("/usr/bin/python3"),
            &works,
            &wheel,
        );
        i.codrone_edu = false;
        i.enable = false;
        let plan = build(&i);
        let lines: Vec<String> = plan.steps.iter().map(|s| s.cmd.display()).collect();
        assert_eq!(
            lines,
            [
                "/v/bin/python -m pip install --upgrade /repo/python",
                "/v/bin/codrone-sim doctor"
            ]
        );
        let broken = Target::Venv {
            dir: "/v".into(),
            state: VenvState::Broken,
        };
        let plan = build(&input(
            Platform::Unix,
            Path::new("/usr/bin/python3"),
            &broken,
            &wheel,
        ));
        assert_eq!(
            plan.steps[0].cmd.display(),
            "/usr/bin/python3 -m venv --clear /v"
        );
    }

    #[test]
    fn windows_default_installs_for_the_user_and_runs_codrone_sim_as_a_module() {
        let py = Path::new(
            "C:\\Users\\Ann Lee\\AppData\\Local\\Programs\\Python\\Python312\\python.exe",
        );
        let wheel = WheelSource::Wheel(PathBuf::from(
            "C:\\Users\\Ann Lee\\AppData\\Local\\Realistic CoDrone Sim\\wheel\\codrone_sim-0.1.0-py3-none-any.whl",
        ));
        let target = Target::Direct { user: true };
        let plan = build(&input(Platform::Windows, py, &target, &wheel));
        let q = quote(&py.display().to_string());
        let lines: Vec<String> = plan.steps.iter().map(|s| s.cmd.display()).collect();
        assert_eq!(lines.len(), 4);
        // (--find-links <the wheel's folder> follows on windows; a windows
        // path has no parent on linux)
        assert!(lines[0].starts_with(&format!("{q} -m pip install --user --upgrade ")));
        assert!(lines[0].ends_with("codrone_sim-0.1.0-py3-none-any.whl\""));
        assert_eq!(lines[1], format!("{q} -m pip install --user codrone-edu"));
        assert_eq!(lines[2], format!("{q} -m codrone_sim enable --python {q}"));
        assert_eq!(lines[3], format!("{q} -m codrone_sim doctor"));
        assert_eq!(
            run_command(&plan, None),
            format!("{q} -m codrone_sim run hello.py")
        );
        // a venv's python takes no --user
        let plain = build(&input(
            Platform::Windows,
            py,
            &Target::Direct { user: false },
            &wheel,
        ));
        assert!(!plain.steps[0].cmd.args.contains(&"--user".to_string()));
    }

    #[test]
    fn a_windows_venv_uses_its_scripts_folder() {
        let dir = PathBuf::from("C:\\sim-venv");
        assert!(
            venv_python(&dir, Platform::Windows).ends_with(Path::new("Scripts").join("python.exe"))
        );
        let target = Target::Venv {
            dir: dir.clone(),
            state: VenvState::Missing,
        };
        let wheel = WheelSource::Source("C:\\repo\\python".into());
        let plan = build(&input(
            Platform::Windows,
            Path::new("py.exe"),
            &target,
            &wheel,
        ));
        assert_eq!(plan.steps[0].kind, StepKind::MakeVenv);
        assert!(
            plan.codrone_sim
                .program
                .ends_with(Path::new("Scripts").join("codrone-sim.exe"))
        );
        assert_eq!(plan.python, venv_python(&dir, Platform::Windows));
    }

    #[test]
    fn the_default_environment_depends_on_the_platform() {
        let data = Path::new("/home/u/.local/share/codrone-sim");
        assert_eq!(
            venv_dir(&EnvChoice::Default, Platform::Unix, Some(data)),
            Ok(Some(data.join("venv")))
        );
        assert!(venv_dir(&EnvChoice::Default, Platform::Unix, None).is_err());
        assert_eq!(
            venv_dir(&EnvChoice::Default, Platform::Windows, Some(data)),
            Ok(None)
        );
        assert_eq!(
            venv_dir(&EnvChoice::Direct, Platform::Unix, Some(data)),
            Ok(None)
        );
        assert_eq!(
            venv_dir(&EnvChoice::Venv("/x".into()), Platform::Windows, None),
            Ok(Some("/x".into()))
        );
    }
}
