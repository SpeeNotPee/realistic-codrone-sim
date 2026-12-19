//! finding python interpreters: candidate paths per platform (PATH and
//! python3.N names on linux; the py launcher, `where python` and the usual
//! install folders on windows), the probe that asks each one what it is,
//! and whether it can take codrone-sim. the windows parsing is plain text
//! work, compiled and tested on linux too

use super::Platform;
use super::run::{Cmd, Runner, capture};
use std::collections::HashSet;
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::time::Duration;

/// oldest python codrone-sim supports (python/pyproject.toml)
pub const MIN_VERSION: (u32, u32) = (3, 9);
/// newest python3.N name looked for on PATH
const MAX_MINOR: u32 = 30;
/// a probe that takes longer than this is a broken interpreter
const PROBE_TIMEOUT: Duration = Duration::from_secs(20);
const PROBE_TAG: &str = "CODRONE_SIM_PROBE";

/// the probe script: runs on python 2 too, so an old `python` reports its
/// version instead of a syntax error
const PROBE_SCRIPT: &str = r#"import sys, os
def has(m):
    try:
        __import__(m)
        return 1
    except Exception:
        return 0
def spec(m):
    try:
        import importlib.util
        return int(importlib.util.find_spec(m) is not None)
    except Exception:
        return 0
managed = 0
try:
    import sysconfig
    managed = int(os.path.exists(os.path.join(sysconfig.get_path("stdlib"), "EXTERNALLY-MANAGED")))
except Exception:
    pass
v = sys.version_info
invenv = int(sys.prefix != getattr(sys, "base_prefix", sys.prefix))
sys.stdout.write("CODRONE_SIM_PROBE %d %d %d venv=%d pip=%d invenv=%d managed=%d sim=%d cde=%d exe=%s\n" % (v[0], v[1], v[2], has("venv") and has("ensurepip"), spec("pip"), invenv, managed, spec("codrone_sim"), spec("codrone_edu"), sys.executable))
"#;

/// what an interpreter said about itself
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Probe {
    pub version: (u32, u32, u32),
    /// `import venv, ensurepip` works (debian and ubuntu split ensurepip
    /// into the python3.N-venv package)
    pub venv: bool,
    pub pip: bool,
    /// it is a virtual environment's python
    pub in_venv: bool,
    /// the system manages it (PEP 668's EXTERNALLY-MANAGED): pip refuses
    pub managed: bool,
    pub codrone_sim: bool,
    pub codrone_edu: bool,
    /// sys.executable
    pub executable: String,
}

impl Probe {
    pub fn version_text(&self) -> String {
        let (a, b, c) = self.version;
        format!("{a}.{b}.{c}")
    }

    pub fn new_enough(&self) -> bool {
        (self.version.0, self.version.1) >= MIN_VERSION
    }
}

/// the probe's output line, None when it isn't there
pub fn parse_probe(output: &str) -> Option<Probe> {
    let line = output
        .lines()
        .find_map(|l| l.trim_start().strip_prefix(PROBE_TAG))?;
    let (head, exe) = line.split_once(" exe=")?;
    let mut words = head.split_whitespace();
    let mut num = || words.next()?.parse::<u32>().ok();
    let version = (num()?, num()?, num()?);
    let flag = |name: &str| {
        head.split_whitespace()
            .find_map(|w| w.strip_prefix(name)?.strip_prefix('='))
            .is_some_and(|v| v == "1")
    };
    Some(Probe {
        version,
        venv: flag("venv"),
        pip: flag("pip"),
        in_venv: flag("invenv"),
        managed: flag("managed"),
        codrone_sim: flag("sim"),
        codrone_edu: flag("cde"),
        executable: exe.trim_end().to_string(),
    })
}

/// the command that probes `python`
pub fn probe_cmd(python: &Path) -> Cmd {
    Cmd::new(python)
        .arg("-c")
        .arg(PROBE_SCRIPT)
        .timeout(PROBE_TIMEOUT)
}

/// runs the probe
pub fn probe(runner: &dyn Runner, python: &Path) -> Result<Probe, String> {
    let (code, out) = capture(runner, &probe_cmd(python))?;
    match parse_probe(&out) {
        Some(p) => Ok(p),
        None => {
            let said = out.lines().rev().find(|l| !l.trim().is_empty());
            Err(match said {
                Some(l) => format!("it doesn't run as python (exit code {code}: {})", l.trim()),
                None => format!("it doesn't run as python (exit code {code})"),
            })
        }
    }
}

/// a python found on this computer
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Interpreter {
    pub path: PathBuf,
    /// where it was found: "PATH", "py launcher", "typed in", ...
    pub source: String,
    pub probe: Result<Probe, String>,
}

impl Interpreter {
    pub fn version_text(&self) -> String {
        match &self.probe {
            Ok(p) => format!("Python {}", p.version_text()),
            Err(_) => "Python ?".into(),
        }
    }
}

/// what the setup wants from the interpreter
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Need {
    /// it makes a virtual environment
    Venv,
    /// codrone-sim goes into it with pip
    Direct,
}

/// the apt package with ensurepip for this python (debian, ubuntu)
pub fn apt_venv_hint(version: (u32, u32, u32)) -> String {
    format!(
        "on Debian and Ubuntu install it with: sudo apt install python{}.{}-venv",
        version.0, version.1
    )
}

/// what keeps an interpreter from doing what's needed
#[derive(Debug, Clone, PartialEq, Eq)]
enum Issue {
    Broken(String),
    TooOld(String),
    NoVenv((u32, u32, u32)),
    Managed,
    NoPip,
}

fn issue(i: &Interpreter, need: Need) -> Option<Issue> {
    let p = match &i.probe {
        Ok(p) => p,
        Err(e) => return Some(Issue::Broken(e.clone())),
    };
    if !p.new_enough() {
        return Some(Issue::TooOld(p.version_text()));
    }
    match need {
        Need::Venv if !p.venv => Some(Issue::NoVenv(p.version)),
        Need::Direct if p.managed && !p.in_venv => Some(Issue::Managed),
        Need::Direct if !p.pip => Some(Issue::NoPip),
        _ => None,
    }
}

/// why this interpreter can't do what's needed; None = it can
pub fn problem(i: &Interpreter, need: Need, platform: Platform) -> Option<String> {
    Some(match issue(i, need)? {
        Issue::Broken(e) => e,
        Issue::TooOld(v) => format!(
            "Python {v} is too old, codrone-sim needs {}.{} or newer",
            MIN_VERSION.0, MIN_VERSION.1
        ),
        Issue::NoVenv(version) => match platform {
            Platform::Unix => format!(
                "it can't make virtual environments (no venv or ensurepip module); {}",
                apt_venv_hint(version)
            ),
            Platform::Windows => {
                "it can't make virtual environments (no venv or ensurepip module)".into()
            }
        },
        Issue::Managed => "the system manages this Python (PEP 668), so pip can't install \
                           into it; use a virtual environment"
            .into(),
        Issue::NoPip => {
            "it has no pip; reinstall Python with pip, or use a virtual environment".into()
        }
    })
}

/// the same in a word or two, for the wizard's list
pub fn problem_word(i: &Interpreter, need: Need) -> Option<&'static str> {
    Some(match issue(i, need)? {
        Issue::Broken(_) => "doesn't run",
        Issue::TooOld(_) => "too old",
        Issue::NoVenv(_) => "no venv module",
        Issue::Managed => "managed by the system",
        Issue::NoPip => "no pip",
    })
}

// ---------------------------------------------------------------- candidates

/// where to look, taken from the environment (or made up in tests)
#[derive(Debug, Clone, Default)]
pub struct SearchEnv {
    pub path: Option<OsString>,
    pub local_app_data: Option<PathBuf>,
    pub program_files: Option<PathBuf>,
}

impl SearchEnv {
    pub fn from_env() -> SearchEnv {
        SearchEnv {
            path: std::env::var_os("PATH"),
            local_app_data: std::env::var_os("LOCALAPPDATA").map(PathBuf::from),
            program_files: std::env::var_os("ProgramFiles").map(PathBuf::from),
        }
    }
}

/// linux and macos: python3, python, then python3.N newest first, each in
/// every PATH folder in PATH order
pub fn unix_candidates(
    path_var: Option<&OsString>,
    is_file: impl Fn(&Path) -> bool,
) -> Vec<PathBuf> {
    let dirs: Vec<PathBuf> = path_var
        .map(|p| std::env::split_paths(p).collect())
        .unwrap_or_default();
    let mut names = vec!["python3".to_string(), "python".to_string()];
    names.extend(
        (MIN_VERSION.1..=MAX_MINOR)
            .rev()
            .map(|m| format!("python3.{m}")),
    );
    let mut out = Vec::new();
    for name in &names {
        for d in &dirs {
            let p = d.join(name);
            if is_file(&p) && !out.contains(&p) {
                out.push(p);
            }
        }
    }
    out
}

/// the path in a line of windows tool output: from the drive letter (or
/// `\\server`) on, without the launcher's `*` default marker
fn windows_path_in(line: &str) -> Option<String> {
    let b = line.as_bytes();
    let start = (0..b.len()).find(|&i| {
        (i + 2 < b.len() && b[i].is_ascii_alphabetic() && b[i + 1] == b':' && b[i + 2] == b'\\')
            || (i + 1 < b.len() && b[i] == b'\\' && b[i + 1] == b'\\')
    })?;
    // a drive letter glued to a word isn't one ("-V:3.12" has no backslash
    // after the colon, so it never matches)
    let path = line[start..].trim().trim_end_matches('*').trim_end();
    (!path.is_empty()).then(|| path.to_string())
}

/// `py -0p`: the launcher's list. old launchers print ` -3.9-64  C:\...\python.exe *`,
/// new ones ` -V:3.12 *  C:\...\python.exe`; headers and "No Installed
/// Pythons Found!" have no path
pub fn parse_py_launcher(output: &str) -> Vec<PathBuf> {
    output
        .lines()
        .filter(|l| l.trim_start().starts_with('-'))
        .filter_map(windows_path_in)
        .map(PathBuf::from)
        .collect()
}

/// the Microsoft Store's app execution aliases (python.exe, python3.exe in
/// %LOCALAPPDATA%\Microsoft\WindowsApps) open the Store when no Store
/// python is installed; never run them
pub fn is_store_stub(path: &str) -> bool {
    let p = path.to_ascii_lowercase().replace('/', "\\");
    let Some((dir, file)) = p.rsplit_once('\\') else {
        return false;
    };
    dir.ends_with("\\microsoft\\windowsapps") && (file == "python.exe" || file == "python3.exe")
}

/// `where python`: one path a line, store stubs left out
pub fn parse_where(output: &str) -> Vec<PathBuf> {
    output
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty() && windows_path_in(l).is_some() && !is_store_stub(l))
        .map(PathBuf::from)
        .collect()
}

/// python.org's per-user installs (%LOCALAPPDATA%\Programs\Python\Python3*),
/// the install manager's (%LOCALAPPDATA%\Python\*) and all-users installs
/// (%ProgramFiles%\Python3*), newest folder name first
pub fn windows_folders(env: &SearchEnv, list_dir: impl Fn(&Path) -> Vec<String>) -> Vec<PathBuf> {
    let mut places: Vec<(PathBuf, &str)> = Vec::new();
    if let Some(l) = &env.local_app_data {
        places.push((l.join("Programs").join("Python"), "python3"));
        places.push((l.join("Python"), ""));
    }
    if let Some(p) = &env.program_files {
        places.push((p.clone(), "python3"));
    }
    let mut out = Vec::new();
    for (dir, prefix) in places {
        let mut names: Vec<String> = list_dir(&dir)
            .into_iter()
            .filter(|n| n.to_ascii_lowercase().starts_with(prefix))
            .collect();
        names.sort_by_key(|n| std::cmp::Reverse(version_key(n)));
        out.extend(names.iter().map(|n| dir.join(n).join("python.exe")));
    }
    out
}

/// "Python312" -> 312, "pythoncore-3.13-64" -> 313: sorts install folders
fn version_key(name: &str) -> u32 {
    let digits: String = name
        .split('-')
        .find(|w| w.starts_with(|c: char| c.is_ascii_digit()))
        .unwrap_or(name)
        .chars()
        .filter(|c| c.is_ascii_digit())
        .collect();
    digits.parse().unwrap_or(0)
}

/// the same file found twice (case-insensitive on windows), first kept
pub fn dedupe(found: Vec<(PathBuf, String)>, platform: Platform) -> Vec<(PathBuf, String)> {
    let mut seen = HashSet::new();
    found
        .into_iter()
        .filter(|(p, _)| {
            let canon = p.canonicalize().unwrap_or_else(|_| p.clone());
            let key = canon.display().to_string();
            seen.insert(match platform {
                Platform::Windows => key.to_ascii_lowercase(),
                Platform::Unix => key,
            })
        })
        .collect()
}

fn list_dir(dir: &Path) -> Vec<String> {
    std::fs::read_dir(dir)
        .map(|rd| {
            rd.flatten()
                .map(|e| e.file_name().to_string_lossy().into_owned())
                .collect()
        })
        .unwrap_or_default()
}

/// every python found on this computer, with where it was found, not yet
/// probed
pub fn candidates(
    platform: Platform,
    env: &SearchEnv,
    runner: &dyn Runner,
) -> Vec<(PathBuf, String)> {
    let mut found: Vec<(PathBuf, String)> = Vec::new();
    match platform {
        Platform::Unix => {
            for p in unix_candidates(env.path.as_ref(), |p| p.is_file()) {
                found.push((p, "PATH".into()));
            }
        }
        Platform::Windows => {
            let ask = |cmd: Cmd| {
                capture(runner, &cmd.timeout(PROBE_TIMEOUT))
                    .map(|(_, out)| out)
                    .unwrap_or_default()
            };
            for p in parse_py_launcher(&ask(Cmd::new("py").arg("-0p"))) {
                found.push((p, "py launcher".into()));
            }
            for name in ["python", "python3"] {
                for p in parse_where(&ask(Cmd::new("where").arg(name))) {
                    found.push((p, "PATH".into()));
                }
            }
            for p in windows_folders(env, list_dir) {
                if p.is_file() {
                    found.push((p, "install folder".into()));
                }
            }
        }
    }
    dedupe(found, platform)
}

/// finds and probes every python; `note` hears about each one
pub fn discover(
    platform: Platform,
    env: &SearchEnv,
    runner: &dyn Runner,
    note: &mut dyn FnMut(&Interpreter),
) -> Vec<Interpreter> {
    let mut out: Vec<Interpreter> = Vec::new();
    for (path, source) in candidates(platform, env, runner) {
        let probe = probe(runner, &path);
        // python3 and python3.13 as two names of one file (hard links, or a
        // windows alias and its target): keep the first
        if let Ok(p) = &probe
            && out.iter().any(|i| {
                i.probe
                    .as_ref()
                    .is_ok_and(|q| q.executable == p.executable && q.version == p.version)
            })
        {
            continue;
        }
        let i = Interpreter {
            path,
            source,
            probe,
        };
        note(&i);
        out.push(i);
    }
    out
}

/// the first one that can do what's needed
pub fn pick(found: &[Interpreter], need: Need, platform: Platform) -> Option<&Interpreter> {
    found.iter().find(|i| problem(i, need, platform).is_none())
}

#[cfg(test)]
mod tests {
    use super::super::run::fake::FakeRunner;
    use super::*;

    const DEBIAN: &str = "CODRONE_SIM_PROBE 3 13 5 venv=1 pip=0 invenv=0 managed=1 sim=0 cde=0 exe=/usr/bin/python3\n";

    #[test]
    fn the_probe_line_parses() {
        let p = parse_probe(&format!("some warning\n{DEBIAN}")).unwrap();
        assert_eq!(p.version, (3, 13, 5));
        assert!(p.venv && !p.pip && !p.in_venv && p.managed && !p.codrone_sim);
        assert_eq!(p.executable, "/usr/bin/python3");
        let w = parse_probe(
            "CODRONE_SIM_PROBE 3 12 1 venv=1 pip=1 invenv=0 managed=0 sim=1 cde=1 exe=C:\\Users\\Ann Lee\\AppData\\Local\\Programs\\Python\\Python312\\python.exe\r\n",
        )
        .unwrap();
        assert_eq!(
            w.executable,
            "C:\\Users\\Ann Lee\\AppData\\Local\\Programs\\Python\\Python312\\python.exe"
        );
        assert!(w.pip && w.codrone_sim && w.codrone_edu);
        assert!(parse_probe("Python 2.7.18").is_none());
        assert!(parse_probe("CODRONE_SIM_PROBE 3 x 1 exe=/x").is_none());
    }

    #[test]
    fn the_probe_script_runs_on_this_machine() {
        // the real thing on whatever python3 is here (skipped without one)
        let r = super::super::run::ProcessRunner::new();
        let Ok(p) = probe(&r, Path::new("python3")) else {
            return;
        };
        assert!(p.version.0 == 3, "{p:?}");
        assert!(!p.executable.is_empty());
    }

    fn interp(line: &str) -> Interpreter {
        Interpreter {
            path: "/usr/bin/python3".into(),
            source: "PATH".into(),
            probe: parse_probe(line).ok_or_else(|| "it doesn't run".to_string()),
        }
    }

    #[test]
    fn problems_explain_what_is_missing() {
        let debian = interp(DEBIAN);
        assert_eq!(problem(&debian, Need::Venv, Platform::Unix), None);
        assert!(
            problem(&debian, Need::Direct, Platform::Unix)
                .unwrap()
                .contains("PEP 668")
        );
        let no_venv = interp(
            "CODRONE_SIM_PROBE 3 12 3 venv=0 pip=0 invenv=0 managed=1 sim=0 cde=0 exe=/usr/bin/python3.12",
        );
        let why = problem(&no_venv, Need::Venv, Platform::Unix).unwrap();
        assert!(why.contains("sudo apt install python3.12-venv"), "{why}");
        let old = interp(
            "CODRONE_SIM_PROBE 3 8 10 venv=1 pip=1 invenv=0 managed=0 sim=0 cde=0 exe=/usr/bin/python3.8",
        );
        assert!(
            problem(&old, Need::Venv, Platform::Unix)
                .unwrap()
                .contains("too old")
        );
        let venv = interp(
            "CODRONE_SIM_PROBE 3 11 2 venv=1 pip=1 invenv=1 managed=1 sim=0 cde=0 exe=/home/u/v/bin/python",
        );
        assert_eq!(problem(&venv, Need::Direct, Platform::Unix), None);
        let windows = interp(
            "CODRONE_SIM_PROBE 3 12 1 venv=1 pip=0 invenv=0 managed=0 sim=0 cde=0 exe=C:\\P\\python.exe",
        );
        assert!(
            problem(&windows, Need::Direct, Platform::Windows)
                .unwrap()
                .contains("no pip")
        );
        let broken = interp("nothing");
        assert!(problem(&broken, Need::Venv, Platform::Unix).is_some());
        let found = [broken, old, no_venv, debian.clone()];
        assert_eq!(pick(&found, Need::Venv, Platform::Unix), Some(&debian));
        assert_eq!(pick(&found, Need::Direct, Platform::Unix), None);
    }

    // a ':' separated PATH, split by the host's rules
    #[cfg(unix)]
    #[test]
    fn unix_candidates_follow_path_order_and_names() {
        let path = OsString::from("/home/u/.local/bin:/usr/bin:/bin");
        let exists = [
            "/usr/bin/python3",
            "/usr/bin/python3.12",
            "/home/u/.local/bin/python3.11",
            "/bin/python3",
            "/usr/bin/python3.8",
        ];
        let got = unix_candidates(Some(&path), |p| exists.iter().any(|e| Path::new(e) == p));
        let got: Vec<String> = got.iter().map(|p| p.display().to_string()).collect();
        assert_eq!(
            got,
            [
                "/usr/bin/python3",
                "/bin/python3",
                "/usr/bin/python3.12",
                "/home/u/.local/bin/python3.11"
            ]
        );
        assert!(unix_candidates(None, |_| true).is_empty());
    }

    #[test]
    fn the_old_and_new_py_launcher_lists_parse() {
        let old = "Installed Pythons found by py Launcher for Windows\r\n \
            -3.11-64       C:\\Users\\ann\\AppData\\Local\\Programs\\Python\\Python311\\python.exe *\r\n \
            -3.8-32        C:\\Program Files (x86)\\Python38-32\\python.exe\r\n";
        assert_eq!(
            parse_py_launcher(old),
            [
                PathBuf::from(
                    "C:\\Users\\ann\\AppData\\Local\\Programs\\Python\\Python311\\python.exe"
                ),
                PathBuf::from("C:\\Program Files (x86)\\Python38-32\\python.exe"),
            ]
        );
        let new = " -V:3.13 *        C:\\Users\\ann\\AppData\\Local\\Programs\\Python\\Python313\\python.exe\n \
            -V:3.12          C:\\Python312\\python.exe\n \
            -V:ContinuumAnalytics/Anaconda39-64 C:\\Users\\ann\\anaconda3\\python.exe\n";
        let got = parse_py_launcher(new);
        assert_eq!(got.len(), 3);
        assert_eq!(
            got[0],
            PathBuf::from(
                "C:\\Users\\ann\\AppData\\Local\\Programs\\Python\\Python313\\python.exe"
            )
        );
        assert_eq!(
            got[2],
            PathBuf::from("C:\\Users\\ann\\anaconda3\\python.exe")
        );
        assert!(parse_py_launcher("No Installed Pythons Found!\r\n").is_empty());
        assert!(parse_py_launcher("").is_empty());
    }

    #[test]
    fn where_output_skips_the_store_aliases() {
        let out = "C:\\Python312\\python.exe\r\n\
            C:\\Users\\ann\\AppData\\Local\\Microsoft\\WindowsApps\\python.exe\r\n\
            C:\\Users\\ann\\AppData\\Local\\Microsoft\\WindowsApps\\PythonSoftwareFoundation.Python.3.12_qbz5n2kfra8p0\\python.exe\r\n";
        assert_eq!(
            parse_where(out),
            [
                PathBuf::from("C:\\Python312\\python.exe"),
                PathBuf::from(
                    "C:\\Users\\ann\\AppData\\Local\\Microsoft\\WindowsApps\\PythonSoftwareFoundation.Python.3.12_qbz5n2kfra8p0\\python.exe"
                ),
            ]
        );
        assert!(is_store_stub(
            "c:\\users\\ann\\appdata\\local\\microsoft\\windowsapps\\python3.exe"
        ));
        assert!(!is_store_stub("C:\\Python312\\python.exe"));
        assert!(parse_where("INFO: Could not find files for the given pattern(s).\r\n").is_empty());
    }

    #[test]
    fn windows_install_folders_newest_first() {
        let env = SearchEnv {
            path: None,
            local_app_data: Some(PathBuf::from("L")),
            program_files: Some(PathBuf::from("P")),
        };
        let got = windows_folders(&env, |d| match d.display().to_string().as_str() {
            s if s.ends_with("Programs/Python") || s.ends_with("Programs\\Python") => {
                vec!["Python39".into(), "Python312".into(), "Launcher".into()]
            }
            "P" => vec!["Python313".into(), "Common Files".into()],
            s if s.ends_with("Python") => vec!["pythoncore-3.14-64".into()],
            _ => vec![],
        });
        let tail: Vec<String> = got
            .iter()
            .map(|p| {
                p.parent()
                    .unwrap()
                    .file_name()
                    .unwrap()
                    .to_string_lossy()
                    .into_owned()
            })
            .collect();
        assert_eq!(
            tail,
            ["Python312", "Python39", "pythoncore-3.14-64", "Python313"]
        );
        assert!(got.iter().all(|p| p.ends_with("python.exe")));
    }

    #[test]
    fn windows_discovery_uses_the_launcher_and_where_through_the_runner() {
        let r = FakeRunner::new()
            .on(
                "py -0p",
                0,
                " -V:3.12 *  C:\\Python312\\python.exe\n -V:3.7  C:\\Python37\\python.exe\n",
            )
            .on(
                "where python",
                0,
                "C:\\PYTHON312\\python.exe\nC:\\Users\\a\\AppData\\Local\\Microsoft\\WindowsApps\\python.exe\n",
            );
        let env = SearchEnv::default();
        let got = candidates(Platform::Windows, &env, &r);
        // the launcher's two, `where`'s copy of the first is the same file
        assert_eq!(
            got,
            [
                (
                    PathBuf::from("C:\\Python312\\python.exe"),
                    "py launcher".to_string()
                ),
                (
                    PathBuf::from("C:\\Python37\\python.exe"),
                    "py launcher".to_string()
                ),
            ]
        );
        let r = r
            .on(
                "Python312",
                0,
                "CODRONE_SIM_PROBE 3 12 4 venv=1 pip=1 invenv=0 managed=0 sim=0 cde=0 exe=C:\\Python312\\python.exe",
            )
            .on(
                "Python37",
                0,
                "CODRONE_SIM_PROBE 3 7 9 venv=1 pip=1 invenv=0 managed=0 sim=0 cde=0 exe=C:\\Python37\\python.exe",
            );
        let mut notes = 0;
        let found = discover(Platform::Windows, &env, &r, &mut |_| notes += 1);
        assert_eq!((found.len(), notes), (2, 2));
        assert_eq!(
            pick(&found, Need::Direct, Platform::Windows).map(|i| &i.path),
            Some(&PathBuf::from("C:\\Python312\\python.exe"))
        );
        // no py launcher, nothing on PATH: nothing found, no error
        assert!(candidates(Platform::Windows, &env, &FakeRunner::new()).is_empty());
    }

    #[test]
    fn version_keys_sort_install_folders() {
        assert_eq!(version_key("Python312"), 312);
        assert_eq!(version_key("pythoncore-3.13-64"), 313);
        assert_eq!(version_key("Launcher"), 0);
    }
}
