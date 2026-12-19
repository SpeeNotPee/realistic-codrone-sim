//! the scripts panel's runner: starts `codrone-sim run <script>` as a child
//! process, captures its stdout and stderr line by line on two reader
//! threads (the ui only drains a channel, never blocks), and kills it on
//! stop. `codrone-sim run` refuses to fall back to the real controller
//! (docs/DECISIONS.md, M2), so nothing started here can fly a real drone.

use std::collections::VecDeque;
use std::ffi::{OsStr, OsString};
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::time::{Duration, Instant};

/// how long after an exit to wait for the last output lines
const EXIT_GRACE: Duration = Duration::from_millis(500);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stream {
    Stdout,
    Stderr,
    /// messages from the app itself (started, exit code, errors)
    App,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Line {
    pub stream: Stream,
    pub text: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RunState {
    Idle,
    Running {
        pid: u32,
    },
    /// None = killed by a signal
    Exited {
        code: Option<i32>,
    },
}

/// the codrone-sim executable's file name on this platform
pub fn exe_name() -> &'static str {
    if cfg!(windows) {
        "codrone-sim.exe"
    } else {
        "codrone-sim"
    }
}

/// a virtual environment's codrone-sim under `root`
pub fn venv_exe(root: &Path) -> PathBuf {
    if cfg!(windows) {
        root.join(".venv").join("Scripts").join(exe_name())
    } else {
        root.join(".venv").join("bin").join(exe_name())
    }
}

/// codrone-sim on PATH first, else a `.venv` in one of `roots` or their
/// parents (the repo's dev environment)
pub fn find_codrone_sim(path_var: Option<&OsStr>, roots: &[PathBuf]) -> Option<PathBuf> {
    if let Some(path) = path_var {
        for dir in std::env::split_paths(path) {
            let candidate = dir.join(exe_name());
            if candidate.is_file() {
                return Some(candidate);
            }
        }
    }
    roots
        .iter()
        .flat_map(|r| r.ancestors())
        .map(venv_exe)
        .find(|p| p.is_file())
}

/// how to start codrone-sim: its console script, or `python -m codrone_sim`
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Launcher {
    pub program: PathBuf,
    /// arguments before `run ...` (`-m codrone_sim` for a python)
    pub prefix: Vec<OsString>,
}

impl Launcher {
    fn script(program: PathBuf) -> Launcher {
        Launcher {
            program,
            prefix: Vec::new(),
        }
    }

    /// `program prefix...` for showing to the user
    pub fn describe(&self) -> String {
        let mut s = self.program.display().to_string();
        for a in &self.prefix {
            s.push(' ');
            s.push_str(&a.to_string_lossy());
        }
        s
    }
}

/// the python the setup installed into (settings `setup.python`) first: the
/// codrone-sim next to it (a venv) or `python -m codrone_sim` (a --user
/// install, whose Scripts folder often isn't on PATH); then find_codrone_sim
pub fn find_launcher(
    setup_python: &str,
    path_var: Option<&OsStr>,
    roots: &[PathBuf],
) -> Option<Launcher> {
    let python = Path::new(setup_python.trim());
    if !python.as_os_str().is_empty() && python.is_file() {
        let beside = python.with_file_name(exe_name());
        if beside.is_file() {
            return Some(Launcher::script(beside));
        }
        return Some(Launcher {
            program: python.to_path_buf(),
            prefix: vec!["-m".into(), "codrone_sim".into()],
        });
    }
    find_codrone_sim(path_var, roots).map(Launcher::script)
}

/// where to look for the repo's .venv: the executable's folder and the
/// working directory
pub fn default_roots() -> Vec<PathBuf> {
    let mut roots = Vec::new();
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        roots.push(dir.to_path_buf());
    }
    if let Ok(cwd) = std::env::current_dir() {
        roots.push(cwd);
    }
    roots
}

/// the command line for running a script on one drone (1-based)
pub fn run_args(script: &Path, drone: usize, discovery_file: Option<&Path>) -> Vec<OsString> {
    let mut args: Vec<OsString> = vec!["run".into(), "--drone".into(), drone.to_string().into()];
    if let Some(f) = discovery_file {
        args.push("--discovery-file".into());
        args.push(f.as_os_str().to_owned());
    }
    args.push(script.as_os_str().to_owned());
    args
}

/// a running or finished child plus its console
pub struct ScriptRunner {
    child: Option<Child>,
    /// in a mutex only so the runner is Sync (a bevy resource); only the ui
    /// thread ever locks it
    rx: Option<Mutex<Receiver<Line>>>,
    state: RunState,
    /// set at exit until the exit line is in the console
    exited_at: Option<Instant>,
    pub console: VecDeque<Line>,
    pub max_lines: usize,
}

fn spawn_reader<R: Read + Send + 'static>(r: R, stream: Stream, tx: Sender<Line>) {
    let _ = std::thread::Builder::new()
        .name(format!("script-{stream:?}").to_lowercase())
        .spawn(move || {
            let mut reader = BufReader::new(r);
            let mut buf = Vec::new();
            loop {
                buf.clear();
                match reader.read_until(b'\n', &mut buf) {
                    Ok(0) | Err(_) => break,
                    Ok(_) => {
                        let text = String::from_utf8_lossy(&buf)
                            .trim_end_matches(['\r', '\n'])
                            .to_string();
                        if tx.send(Line { stream, text }).is_err() {
                            break;
                        }
                    }
                }
            }
        });
}

impl ScriptRunner {
    pub fn new(max_lines: usize) -> ScriptRunner {
        ScriptRunner {
            child: None,
            rx: None,
            state: RunState::Idle,
            exited_at: None,
            console: VecDeque::new(),
            max_lines: max_lines.max(1),
        }
    }

    pub fn state(&self) -> &RunState {
        &self.state
    }

    pub fn running(&self) -> bool {
        matches!(self.state, RunState::Running { .. })
    }

    fn push(&mut self, stream: Stream, text: impl Into<String>) {
        if self.console.len() == self.max_lines {
            self.console.pop_front();
        }
        self.console.push_back(Line {
            stream,
            text: text.into(),
        });
    }

    /// start `program args...`. python output is unbuffered so lines show up
    /// as they're printed. stops a previous run first
    pub fn start(
        &mut self,
        program: &Path,
        args: &[OsString],
        cwd: Option<&Path>,
    ) -> Result<u32, String> {
        self.stop();
        let mut cmd = Command::new(program);
        cmd.args(args)
            .env("PYTHONUNBUFFERED", "1")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        if let Some(dir) = cwd {
            cmd.current_dir(dir);
        }
        // inside the appimage: the user's python, not AppRun's
        device_emulator::install::clean_child_env(&mut cmd);
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            // CREATE_NO_WINDOW: no console window pops up next to the app
            cmd.creation_flags(0x0800_0000);
        }
        let shown = std::iter::once(program.display().to_string())
            .chain(args.iter().map(|a| a.to_string_lossy().into_owned()))
            .collect::<Vec<_>>()
            .join(" ");
        let mut child = match cmd.spawn() {
            Ok(c) => c,
            Err(e) => {
                let msg = format!("could not start {shown}: {e}");
                self.push(Stream::App, msg.clone());
                return Err(msg);
            }
        };
        let (tx, rx) = channel();
        if let Some(out) = child.stdout.take() {
            spawn_reader(out, Stream::Stdout, tx.clone());
        }
        if let Some(err) = child.stderr.take() {
            spawn_reader(err, Stream::Stderr, tx);
        }
        let pid = child.id();
        self.push(Stream::App, format!("$ {shown}"));
        self.child = Some(child);
        self.rx = Some(Mutex::new(rx));
        self.state = RunState::Running { pid };
        Ok(pid)
    }

    /// move captured lines into the console and notice an exit. never blocks
    pub fn poll(&mut self) -> &RunState {
        let mut lines = Vec::new();
        let mut readers_done = false;
        if let Some(rx) = &self.rx
            && let Ok(rx) = rx.lock()
        {
            loop {
                match rx.try_recv() {
                    Ok(l) => lines.push(l),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        readers_done = true;
                        break;
                    }
                }
            }
        }
        for l in lines {
            self.push(l.stream, l.text);
        }
        if let Some(child) = &mut self.child
            && let Ok(Some(status)) = child.try_wait()
        {
            self.child = None;
            self.state = RunState::Exited {
                code: status.code(),
            };
            self.exited_at = Some(Instant::now());
        }
        // report the exit after the last captured line. a grandchild that
        // keeps the pipes open would hold it back forever, so not past a grace
        if let (RunState::Exited { code }, Some(at)) = (self.state.clone(), self.exited_at)
            && (readers_done || at.elapsed() > EXIT_GRACE)
        {
            self.exited_at = None;
            self.rx = None;
            self.push(
                Stream::App,
                match code {
                    Some(c) => format!("[exited with code {c}]"),
                    None => "[ended by a signal]".to_string(),
                },
            );
        }
        &self.state
    }

    /// kill the child if it runs, and wait for it
    pub fn stop(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let status = child.wait().ok();
            let code = status.and_then(|s| s.code());
            self.push(Stream::App, "[stopped by the app]");
            self.state = RunState::Exited { code };
            self.exited_at = None;
            self.rx = None;
        }
    }

    pub fn clear(&mut self) {
        self.console.clear();
    }
}

impl Drop for ScriptRunner {
    fn drop(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn python() -> Option<PathBuf> {
        let repo = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let venv = if cfg!(windows) {
            repo.join(".venv/Scripts/python.exe")
        } else {
            repo.join(".venv/bin/python")
        };
        if venv.is_file() {
            return Some(venv);
        }
        let name = if cfg!(windows) {
            "python.exe"
        } else {
            "python3"
        };
        std::env::var_os("PATH").and_then(|p| {
            std::env::split_paths(&p)
                .map(|d| d.join(name))
                .find(|c| c.is_file())
        })
    }

    fn script(name: &str, body: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("b2-runner-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(name);
        std::fs::write(&p, body).unwrap();
        p
    }

    fn wait_until(r: &mut ScriptRunner, mut done: impl FnMut(&ScriptRunner) -> bool) {
        let t0 = Instant::now();
        while !done(r) {
            assert!(
                t0.elapsed() < Duration::from_secs(20),
                "timed out: {:?}",
                r.console
            );
            r.poll();
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn captures_stdout_and_stderr_and_the_exit_code() {
        let Some(py) = python() else {
            eprintln!("no python, skipped");
            return;
        };
        let s = script(
            "hello.py",
            "import sys\nprint('hello from the script')\nprint('oops', file=sys.stderr)\nsys.exit(3)\n",
        );
        let mut r = ScriptRunner::new(100);
        r.start(&py, &[s.into_os_string()], None).unwrap();
        assert!(r.running());
        wait_until(&mut r, |r| {
            matches!(r.state(), RunState::Exited { .. })
                && r.console.iter().any(|l| l.stream == Stream::Stderr)
                && r.console.iter().any(|l| l.stream == Stream::Stdout)
        });
        assert_eq!(r.state(), &RunState::Exited { code: Some(3) });
        let out: Vec<_> = r
            .console
            .iter()
            .filter(|l| l.stream == Stream::Stdout)
            .collect();
        assert_eq!(out[0].text, "hello from the script");
        let err: Vec<_> = r
            .console
            .iter()
            .filter(|l| l.stream == Stream::Stderr)
            .collect();
        assert_eq!(err[0].text, "oops");
    }

    #[test]
    fn lines_arrive_while_the_script_still_runs_and_stop_kills_it() {
        let Some(py) = python() else {
            eprintln!("no python, skipped");
            return;
        };
        let s = script(
            "forever.py",
            "import time\nprint('started')\nwhile True:\n    time.sleep(0.05)\n",
        );
        let mut r = ScriptRunner::new(100);
        r.start(&py, &[s.into_os_string()], None).unwrap();
        wait_until(&mut r, |r| r.console.iter().any(|l| l.text == "started"));
        assert!(r.running(), "still running after the first line");
        let t0 = Instant::now();
        r.stop();
        assert!(t0.elapsed() < Duration::from_secs(5));
        assert!(matches!(r.state(), RunState::Exited { .. }));
        assert!(!r.running());
    }

    #[test]
    fn a_missing_program_is_a_clear_error() {
        let mut r = ScriptRunner::new(10);
        let err = r
            .start(Path::new("/nonexistent/codrone-sim"), &[], None)
            .unwrap_err();
        assert!(err.contains("could not start"), "{err}");
        assert_eq!(r.state(), &RunState::Idle);
        assert_eq!(r.console.back().unwrap().stream, Stream::App);
    }

    #[test]
    fn the_console_keeps_the_newest_lines() {
        let mut r = ScriptRunner::new(3);
        for i in 0..5 {
            r.push(Stream::Stdout, i.to_string());
        }
        let texts: Vec<_> = r.console.iter().map(|l| l.text.as_str()).collect();
        assert_eq!(texts, ["2", "3", "4"]);
    }

    #[test]
    fn finds_codrone_sim_on_path_then_in_a_venv() {
        let base = std::env::temp_dir().join(format!("b2-find-{}", std::process::id()));
        let bin = base.join("bin");
        let repo = base.join("repo");
        let nested = repo.join("target/debug");
        std::fs::create_dir_all(&bin).unwrap();
        std::fs::create_dir_all(&nested).unwrap();
        let roots = [nested];
        // nothing anywhere
        assert_eq!(find_codrone_sim(Some(bin.as_os_str()), &roots), None);
        // the repo's venv, found from target/debug
        let venv = venv_exe(&repo);
        std::fs::create_dir_all(venv.parent().unwrap()).unwrap();
        std::fs::write(&venv, "").unwrap();
        assert_eq!(find_codrone_sim(None, &roots), Some(venv.clone()));
        // PATH wins
        let on_path = bin.join(exe_name());
        std::fs::write(&on_path, "").unwrap();
        let path = std::env::join_paths([bin.clone()]).unwrap();
        assert_eq!(find_codrone_sim(Some(&path), &roots), Some(on_path));
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn the_setups_python_comes_first() {
        let base = std::env::temp_dir().join(format!("b2-launch-{}", std::process::id()));
        let bin = base
            .join("venv")
            .join(if cfg!(windows) { "Scripts" } else { "bin" });
        std::fs::create_dir_all(&bin).unwrap();
        let python = bin.join(if cfg!(windows) {
            "python.exe"
        } else {
            "python"
        });
        std::fs::write(&python, "").unwrap();
        let py = python.to_str().unwrap();
        // a --user style install: python -m codrone_sim
        let l = find_launcher(py, None, &[]).unwrap();
        assert_eq!(l.program, python);
        assert_eq!(l.prefix, ["-m", "codrone_sim"]);
        assert!(l.describe().ends_with(" -m codrone_sim"));
        // a venv: its codrone-sim
        let script = bin.join(exe_name());
        std::fs::write(&script, "").unwrap();
        assert_eq!(find_launcher(py, None, &[]), Some(Launcher::script(script)));
        // nothing saved, or a python that's gone: the old search
        assert_eq!(find_launcher("", None, &[]), None);
        assert_eq!(find_launcher("/no/such/python", None, &[]), None);
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn run_args_target_one_drone() {
        let a = run_args(Path::new("my_script.py"), 1, None);
        assert_eq!(a, ["run", "--drone", "1", "my_script.py"]);
        let b = run_args(Path::new("s.py"), 2, Some(Path::new("/tmp/running.json")));
        assert_eq!(
            b,
            [
                "run",
                "--drone",
                "2",
                "--discovery-file",
                "/tmp/running.json",
                "s.py"
            ]
        );
    }
}
