//! running commands for the python setup: the `Runner` trait (real
//! processes here, fakes in the tests), the command type and how a command
//! reads in the log and in instructions

use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// a program and its arguments
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cmd {
    pub program: PathBuf,
    pub args: Vec<String>,
    /// killed after this long (None = no limit)
    pub timeout: Option<Duration>,
}

impl Cmd {
    pub fn new(program: impl Into<PathBuf>) -> Cmd {
        Cmd {
            program: program.into(),
            args: Vec::new(),
            timeout: None,
        }
    }

    pub fn arg(mut self, a: impl Into<String>) -> Cmd {
        self.args.push(a.into());
        self
    }

    pub fn arg_path(self, p: &Path) -> Cmd {
        self.arg(p.display().to_string())
    }

    pub fn timeout(mut self, d: Duration) -> Cmd {
        self.timeout = Some(d);
        self
    }

    /// the command line as typed in a terminal: words with spaces quoted
    pub fn display(&self) -> String {
        let mut words = vec![quote(&self.program.display().to_string())];
        words.extend(self.args.iter().map(|a| quote(a)));
        words.join(" ")
    }
}

/// a word for a terminal: double quotes around it when it has spaces or is
/// empty (fine for bash, cmd and powershell arguments alike)
pub fn quote(word: &str) -> String {
    if word.is_empty() || word.chars().any(|c| c.is_whitespace() || c == '"') {
        format!("\"{}\"", word.replace('"', "\\\""))
    } else {
        word.to_string()
    }
}

/// what a cancelled command returns (the gui's Cancel)
pub const CANCELLED: &str = "cancelled";

/// runs commands to the end. `line` gets each output line (stdout and
/// stderr together, in arrival order) while it runs. Ok = the exit code;
/// Err = it didn't start, timed out, was cancelled or killed by a signal
pub trait Runner: Send + Sync {
    fn run(&self, cmd: &Cmd, line: &mut dyn FnMut(&str)) -> Result<i32, String>;
}

/// runs a command and collects its output
pub fn capture(runner: &dyn Runner, cmd: &Cmd) -> Result<(i32, String), String> {
    let mut out = String::new();
    let code = runner.run(cmd, &mut |l| {
        out.push_str(l);
        out.push('\n');
    })?;
    Ok((code, out))
}

/// real processes, with a cancel flag the gui sets
#[derive(Default, Clone)]
pub struct ProcessRunner {
    pub cancel: Arc<AtomicBool>,
}

impl ProcessRunner {
    pub fn new() -> ProcessRunner {
        ProcessRunner::default()
    }
}

/// a gui app's child processes would flash a console window on windows
fn no_console_window(c: &mut Command) {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        c.creation_flags(CREATE_NO_WINDOW);
    }
    #[cfg(not(windows))]
    let _ = c;
}

fn read_lines(from: impl Read + Send + 'static, to: mpsc::Sender<String>) {
    std::thread::spawn(move || {
        let mut r = BufReader::new(from);
        let mut buf = Vec::new();
        loop {
            buf.clear();
            match r.read_until(b'\n', &mut buf) {
                Ok(0) | Err(_) => break,
                Ok(_) => {
                    let text = String::from_utf8_lossy(&buf);
                    let text = text.trim_end_matches(['\r', '\n']);
                    // a progress bar redrawn with \r: what a terminal would show
                    let shown = text.rsplit('\r').next().unwrap_or(text);
                    if to.send(shown.to_string()).is_err() {
                        break;
                    }
                }
            }
        }
    });
}

impl Runner for ProcessRunner {
    fn run(&self, cmd: &Cmd, line: &mut dyn FnMut(&str)) -> Result<i32, String> {
        let mut c = Command::new(&cmd.program);
        c.args(&cmd.args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            // output as it happens, in utf-8, and no questions or nagging from pip
            .env("PYTHONUNBUFFERED", "1")
            .env("PYTHONIOENCODING", "utf-8")
            .env("PIP_DISABLE_PIP_VERSION_CHECK", "1")
            .env("PIP_NO_INPUT", "1");
        device_emulator::install::clean_child_env(&mut c);
        no_console_window(&mut c);
        let mut child = c
            .spawn()
            .map_err(|e| format!("can't start {}: {e}", cmd.program.display()))?;
        let (tx, rx) = mpsc::channel();
        if let Some(out) = child.stdout.take() {
            read_lines(out, tx.clone());
        }
        if let Some(err) = child.stderr.take() {
            read_lines(err, tx.clone());
        }
        drop(tx);
        let started = Instant::now();
        loop {
            match rx.recv_timeout(Duration::from_millis(100)) {
                Ok(l) => line(&l),
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
                Err(mpsc::RecvTimeoutError::Timeout) => {}
            }
            let stop = if self.cancel.load(Ordering::Relaxed) {
                Some(CANCELLED.to_string())
            } else {
                cmd.timeout
                    .filter(|t| started.elapsed() > *t)
                    .map(|t| format!("no answer in {} s, stopped", t.as_secs()))
            };
            if let Some(why) = stop {
                let _ = child.kill();
                let _ = child.wait();
                return Err(why);
            }
        }
        let status = child.wait().map_err(|e| e.to_string())?;
        status
            .code()
            .ok_or_else(|| "it was stopped by a signal".to_string())
    }
}

#[cfg(test)]
pub mod fake {
    //! a runner that answers from a table: (command line contains, exit
    //! code, output). every command it got is kept for the assertions

    use super::*;
    use std::sync::Mutex;

    #[derive(Default)]
    pub struct FakeRunner {
        pub answers: Vec<(String, Result<i32, String>, String)>,
        pub ran: Mutex<Vec<String>>,
    }

    impl FakeRunner {
        pub fn new() -> FakeRunner {
            FakeRunner::default()
        }

        /// the first rule whose text is in the command line answers
        pub fn on(mut self, contains: &str, code: i32, output: &str) -> FakeRunner {
            self.answers
                .push((contains.to_string(), Ok(code), output.to_string()));
            self
        }

        pub fn fail(mut self, contains: &str, err: &str) -> FakeRunner {
            self.answers
                .push((contains.to_string(), Err(err.to_string()), String::new()));
            self
        }

        pub fn ran(&self) -> Vec<String> {
            self.ran.lock().unwrap().clone()
        }
    }

    impl Runner for FakeRunner {
        fn run(&self, cmd: &Cmd, line: &mut dyn FnMut(&str)) -> Result<i32, String> {
            let text = cmd.display();
            self.ran.lock().unwrap().push(text.clone());
            for (contains, result, output) in &self.answers {
                if text.contains(contains.as_str()) {
                    for l in output.lines() {
                        line(l);
                    }
                    return result.clone();
                }
            }
            Err(format!("can't start {}: not found", cmd.program.display()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_read_like_a_terminal_line() {
        let c = Cmd::new("/opt/py 3/bin/python")
            .arg("-m")
            .arg("pip")
            .arg_path(Path::new("C:\\Program Files\\x.whl"));
        assert_eq!(
            c.display(),
            "\"/opt/py 3/bin/python\" -m pip \"C:\\Program Files\\x.whl\""
        );
        assert_eq!(quote(""), "\"\"");
        assert_eq!(quote("plain"), "plain");
    }

    #[cfg(unix)]
    #[test]
    fn the_process_runner_streams_lines_and_codes_and_times_out() {
        let r = ProcessRunner::new();
        let mut lines = Vec::new();
        let code = r
            .run(
                &Cmd::new("sh")
                    .arg("-c")
                    .arg("echo one; echo two >&2; exit 3"),
                &mut |l| lines.push(l.to_string()),
            )
            .unwrap();
        assert_eq!(code, 3);
        lines.sort();
        assert_eq!(lines, ["one", "two"]);
        let slow = Cmd::new("sleep")
            .arg("5")
            .timeout(Duration::from_millis(200));
        let t = Instant::now();
        assert!(r.run(&slow, &mut |_| {}).is_err());
        assert!(t.elapsed() < Duration::from_secs(3));
        assert!(
            r.run(&Cmd::new("/no/such/program"), &mut |_| {})
                .unwrap_err()
                .contains("can't start")
        );
    }
}
