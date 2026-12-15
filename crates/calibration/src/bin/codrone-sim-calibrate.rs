//! codrone-sim-calibrate: the calibration pipeline on the command line.
//! fit a drone profile to recorded sessions, check a profile against
//! sessions without fitting, average the team's profiles, compare firmware
//! versions, and make sim sessions. std only: a small hand written parser
//! like device-emulator's args.rs. docs/calibration.md is the guide.

use calibration::captures::{self, CaptureResult};
use calibration::fit::{self, FitJob, FitResult, FittedParam, Progress};
use calibration::groups::GroupId;
use calibration::metrics::Metric;
use calibration::profile_out::{self, CalibrationMeta};
use calibration::report;
use calibration::routine::Routine;
use calibration::session::{self, DroneInfo, Session, SessionMeta, Venue};
use calibration::synth::{self, SynthOptions};
use sim_core::Profile;
use sim_core::Realism;
use sim_core::profile::DEFAULT_PROFILE_TOML;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const USAGE: &str = "\
usage: codrone-sim-calibrate <command> [options]

commands:
  fit <session dir>... [options]   fit a drone profile to recorded sessions, write it and its report
      --base PATH          profile to start from (default: the bundled cde-default)
      --name NAME          name of the new profile (default: the sessions' drone name)
      --out PATH           where to write it (default: <data>/profiles/<name>.toml)
      --report DIR         where to write report.html and report.json
                           (default: <data>/reports/<first session folder>/<name>/)
      --groups a,b         groups to fit, in fitting order (default: all of them)
      --seed N             holdout split and replay noise seed (default 1)
      --iterations N       iteration cap per group (default 0 = the engine's)
      --date RFC3339       date written into the profile (default: now, UTC)
  report <session dir>... [options]  check a profile against sessions without fitting it
      --profile PATH       the profile (default: the bundled cde-default)
      --out DIR            where to write report.html and report.json
                           (default: <data>/reports/<first session folder>/<profile name>/)
      --seed N             replay noise seed (default 1)
  average <profile>... --name NAME --out PATH
                           the team average: calibrated values averaged over the drones
                           calibrated for them, everything else from the first profile
  check <profile> <session dir>
                           compare the profile's firmware with the session's
  synth --out DIR [options]  fly the calibration routine in the simulator, write a session
      --profile PATH       the drone profile to fly (default: the bundled cde-default)
      --phases a,b         routine phases to fly (default: every flight phase)
      --seed N             (default 1)
      --realism ideal|realistic  (default realistic)
      --drone-name NAME    (default sim-drone)
      --floor KEY          a profiles/floors.toml key (default: reference)
      --routine PATH       a routine file (default: the bundled assets/calibration/routine.json)
      --date RFC3339       the session's start time (default: now, UTC)
  help

groups: motor_thrust, velocity, yaw, drag, drift, battery, sensor_noise
<data> is the user data folder: $XDG_DATA_HOME/codrone-sim (~/.local/share/codrone-sim) on
linux, %APPDATA%\\CoDroneSim on windows.

exit codes:
  0  done; fit and report: every measured target met; check: same firmware (or none recorded)
  1  done, but fit or report missed a target, or check found a different firmware
  2  bad command line
  3  failed: a session or profile doesn't load, the fit failed, a file can't be written";

/// exit codes (documented in USAGE and docs/calibration.md)
const EXIT_OK: i32 = 0;
const EXIT_NOT_MET: i32 = 1;
const EXIT_USAGE: i32 = 2;
const EXIT_FAILED: i32 = 3;

/// how often the fit prints progress at most
const PROGRESS_EVERY: Duration = Duration::from_secs(2);
/// sim sessions without --drone-name, --floor: the synthesizer's drone on
/// the floor the profile's drift belongs to (profiles/floors.toml)
const SIM_DRONE_NAME: &str = "sim-drone";
const SIM_EDITION: &str = "standard";
const SIM_FLOOR: &str = "reference";

#[derive(Clone, Debug, PartialEq)]
enum Cmd {
    Help,
    Fit(FitArgs),
    Report(ReportArgs),
    Average {
        profiles: Vec<PathBuf>,
        name: String,
        out: PathBuf,
    },
    Check {
        profile: PathBuf,
        session: PathBuf,
    },
    Synth(SynthArgs),
}

#[derive(Clone, Debug, PartialEq)]
struct FitArgs {
    sessions: Vec<PathBuf>,
    base: Option<PathBuf>,
    out: Option<PathBuf>,
    name: Option<String>,
    report: Option<PathBuf>,
    groups: Vec<GroupId>,
    seed: u64,
    iterations: u32,
    date: Option<String>,
}

#[derive(Clone, Debug, PartialEq)]
struct ReportArgs {
    sessions: Vec<PathBuf>,
    profile: Option<PathBuf>,
    out: Option<PathBuf>,
    seed: u64,
}

#[derive(Clone, Debug, PartialEq)]
struct SynthArgs {
    out: PathBuf,
    profile: Option<PathBuf>,
    phases: Vec<String>,
    seed: u64,
    realism: Realism,
    drone_name: Option<String>,
    floor: Option<String>,
    routine: Option<PathBuf>,
    date: Option<String>,
}

// ---------------------------------------------------------------- parsing

/// the words of a command line: positional arguments and --flag value pairs
struct Words {
    positional: Vec<String>,
    flags: Vec<(String, String)>,
}

/// splits the arguments after the command; every flag in `known` takes a value
fn words(args: &[String], known: &[&str]) -> Result<Words, String> {
    let mut w = Words {
        positional: Vec::new(),
        flags: Vec::new(),
    };
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if let Some(flag) = a.strip_prefix("--") {
            if !known.contains(&flag) {
                return Err(format!("unknown option {a}"));
            }
            let v = it.next().ok_or_else(|| format!("{a} needs a value"))?;
            w.flags.push((flag.to_string(), v.clone()));
        } else {
            w.positional.push(a.clone());
        }
    }
    Ok(w)
}

impl Words {
    fn get(&self, flag: &str) -> Option<&str> {
        self.flags
            .iter()
            .rev()
            .find(|(f, _)| f == flag)
            .map(|(_, v)| v.as_str())
    }

    fn path(&self, flag: &str) -> Option<PathBuf> {
        self.get(flag).map(PathBuf::from)
    }

    fn number<T: std::str::FromStr>(&self, flag: &str, default: T) -> Result<T, String> {
        match self.get(flag) {
            None => Ok(default),
            Some(v) => v
                .parse()
                .map_err(|_| format!("--{flag}: '{v}' is not a valid number")),
        }
    }

    fn list(&self, flag: &str) -> Vec<String> {
        self.get(flag).map_or_else(Vec::new, |v| {
            v.split(',')
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(String::from)
                .collect()
        })
    }

    fn paths(&self) -> Vec<PathBuf> {
        self.positional.iter().map(PathBuf::from).collect()
    }

    fn required(&self, flag: &str) -> Result<String, String> {
        self.get(flag)
            .map(String::from)
            .ok_or_else(|| format!("--{flag} is required"))
    }
}

fn parse(args: &[String]) -> Result<Cmd, String> {
    let Some((command, rest)) = args.split_first() else {
        return Ok(Cmd::Help);
    };
    if matches!(command.as_str(), "help" | "--help" | "-h")
        || rest.iter().any(|a| a == "--help" || a == "-h")
    {
        return Ok(Cmd::Help);
    }
    match command.as_str() {
        "fit" => {
            let w = words(
                rest,
                &[
                    "base",
                    "out",
                    "name",
                    "report",
                    "groups",
                    "seed",
                    "iterations",
                    "date",
                ],
            )?;
            if w.positional.is_empty() {
                return Err("fit needs at least one session folder".into());
            }
            Ok(Cmd::Fit(FitArgs {
                sessions: w.paths(),
                base: w.path("base"),
                out: w.path("out"),
                name: w.get("name").map(String::from),
                report: w.path("report"),
                groups: groups(&w.list("groups"))?,
                seed: w.number("seed", 1)?,
                iterations: w.number("iterations", 0)?,
                date: w.get("date").map(String::from),
            }))
        }
        "report" => {
            let w = words(rest, &["profile", "out", "seed"])?;
            if w.positional.is_empty() {
                return Err("report needs at least one session folder".into());
            }
            Ok(Cmd::Report(ReportArgs {
                sessions: w.paths(),
                profile: w.path("profile"),
                out: w.path("out"),
                seed: w.number("seed", 1)?,
            }))
        }
        "average" => {
            let w = words(rest, &["name", "out"])?;
            if w.positional.is_empty() {
                return Err("average needs at least one profile".into());
            }
            Ok(Cmd::Average {
                profiles: w.paths(),
                name: w.required("name")?,
                out: PathBuf::from(w.required("out")?),
            })
        }
        "check" => {
            let w = words(rest, &[])?;
            match w.positional.as_slice() {
                [profile, session] => Ok(Cmd::Check {
                    profile: profile.into(),
                    session: session.into(),
                }),
                _ => Err("check needs a profile and a session folder".into()),
            }
        }
        "synth" => {
            let w = words(
                rest,
                &[
                    "out",
                    "profile",
                    "phases",
                    "seed",
                    "realism",
                    "drone-name",
                    "floor",
                    "routine",
                    "date",
                ],
            )?;
            if let Some(extra) = w.positional.first() {
                return Err(format!("synth takes no positional arguments ({extra})"));
            }
            let realism = match w.get("realism").unwrap_or("realistic") {
                "ideal" => Realism::Ideal,
                "realistic" => Realism::Realistic,
                other => {
                    return Err(format!(
                        "--realism must be ideal or realistic, not '{other}'"
                    ));
                }
            };
            Ok(Cmd::Synth(SynthArgs {
                out: PathBuf::from(w.required("out")?),
                profile: w.path("profile"),
                phases: w.list("phases"),
                seed: w.number("seed", 1)?,
                realism,
                drone_name: w.get("drone-name").map(String::from),
                floor: w.get("floor").map(String::from),
                routine: w.path("routine"),
                date: w.get("date").map(String::from),
            }))
        }
        other => Err(format!("unknown command {other}")),
    }
}

fn groups(ids: &[String]) -> Result<Vec<GroupId>, String> {
    ids.iter()
        .map(|id| {
            GroupId::from_id(id).ok_or_else(|| {
                let all: Vec<&str> = GroupId::ALL.iter().map(|g| g.id()).collect();
                format!("unknown group {id}; groups are {}", all.join(", "))
            })
        })
        .collect()
}

// ---------------------------------------------------------------- running

/// why a command couldn't finish (exit code 3)
type Failed = String;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = match parse(&args) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("codrone-sim-calibrate: {e}\n\n{USAGE}");
            std::process::exit(EXIT_USAGE);
        }
    };
    let result = match cmd {
        Cmd::Help => {
            println!("{USAGE}");
            Ok(EXIT_OK)
        }
        Cmd::Fit(a) => fit_cmd(&a),
        Cmd::Report(a) => report_cmd(&a),
        Cmd::Average {
            profiles,
            name,
            out,
        } => average_cmd(&profiles, &name, &out),
        Cmd::Check { profile, session } => check_cmd(&profile, &session),
        Cmd::Synth(a) => synth_cmd(&a),
    };
    match result {
        Ok(code) => std::process::exit(code),
        Err(e) => {
            eprintln!("codrone-sim-calibrate: {e}");
            std::process::exit(EXIT_FAILED);
        }
    }
}

fn fit_cmd(a: &FitArgs) -> Result<i32, Failed> {
    let (sessions, metas) = load_sessions(&a.sessions)?;
    let (base_text, base, base_from) = load_profile(a.base.as_deref())?;
    println!("base profile: {} ({base_from})", base.meta.name);
    for m in &metas {
        if let Some(w) = profile_out::firmware_mismatch(&base, m) {
            println!("note: {w}");
        }
    }
    let firmware = common_firmware(&metas);
    let name = a
        .name
        .clone()
        .or_else(|| metas.first().map(|m| m.drone.name.clone()))
        .filter(|n| !n.trim().is_empty())
        .ok_or("the sessions have no drone name; give one with --name")?;

    let mut job = FitJob::new(base.clone(), base_text.clone(), sessions.clone());
    job.groups = a.groups.clone();
    job.seed = a.seed;
    job.max_iterations = a.iterations;
    println!(
        "fitting {} session{} ...",
        sessions.len(),
        if sessions.len() == 1 { "" } else { "s" }
    );
    let result = fit::run(&job, &mut progress_printer(), &AtomicBool::new(false))
        .map_err(|e| format!("fit: {e}"))?;
    let caps = captures::analyze(&sessions, &base);

    let mut params: Vec<FittedParam> = result.params.clone();
    for c in &caps.params {
        if let Some(i) = params.iter().position(|f| f.key == c.key) {
            println!("note: {} comes from the captures, not the fit", c.key);
            params.remove(i);
        }
        params.push(c.clone());
    }
    let meta = CalibrationMeta {
        name: name.clone(),
        drone: drone_description(&metas),
        firmware,
        sessions: result.sessions.clone(),
        fit_quality: fit_quality(&result),
        date: a.date.clone().unwrap_or_else(now_rfc3339),
        base: base.meta.name.clone(),
    };
    let text = profile_out::write_profile(&base_text, &params, &meta)?;
    let out = match &a.out {
        Some(p) => p.clone(),
        None => data_dir()?.join("profiles").join(format!("{name}.toml")),
    };
    write(&out, &text)?;
    println!("profile: {}", out.display());
    if let Some(colors) = &caps.colors_toml {
        let stem = out
            .file_stem()
            .map_or_else(|| name.clone(), |s| s.to_string_lossy().into_owned());
        let path = out.with_file_name(format!("{stem}-surface-colors.toml"));
        write(&path, colors)?;
        println!("surface colours: {}", path.display());
    }
    let dir = match &a.report {
        Some(d) => d.clone(),
        None => default_report_dir(&a.sessions, &name)?,
    };
    // the report heads with the profile as written (name, date, base, quality)
    let mut shown = result.clone();
    shown.profile = Profile::from_toml_str(&text).map_err(|e| e.to_string())?;
    write_report(&dir, &shown, Some(&caps), &metas)?;
    print_outcome(&result, &caps);
    Ok(outcome(&result.metrics))
}

fn report_cmd(a: &ReportArgs) -> Result<i32, Failed> {
    let (sessions, metas) = load_sessions(&a.sessions)?;
    let (text, profile, from) = load_profile(a.profile.as_deref())?;
    println!("profile: {} ({from})", profile.meta.name);
    let mut job = FitJob::new(profile.clone(), text, sessions.clone());
    job.seed = a.seed;
    let result = fit::evaluate(&job, &mut progress_printer(), &AtomicBool::new(false))
        .map_err(|e| format!("evaluate: {e}"))?;
    let caps = captures::analyze(&sessions, &profile);
    let dir = match &a.out {
        Some(d) => d.clone(),
        None => default_report_dir(&a.sessions, &profile.meta.name)?,
    };
    write_report(&dir, &result, Some(&caps), &metas)?;
    print_outcome(&result, &caps);
    Ok(outcome(&result.metrics))
}

fn average_cmd(paths: &[PathBuf], name: &str, out: &Path) -> Result<i32, Failed> {
    let mut members: Vec<(String, String)> = Vec::new();
    for path in paths {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let p = Profile::from_toml_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let stem = path
            .file_stem()
            .map_or_else(String::new, |s| s.to_string_lossy().into_owned());
        // the profile's own name, unless two members share it
        let mut member = p.meta.name.clone();
        if member.is_empty() || members.iter().any(|(n, _)| *n == member) {
            member = stem;
        }
        members.push((member, text));
    }
    let text = profile_out::team_average(&members, name)?;
    write(out, &text)?;
    let list: Vec<&str> = members.iter().map(|(n, _)| n.as_str()).collect();
    println!("team average of {}: {}", list.join(", "), out.display());
    Ok(EXIT_OK)
}

fn check_cmd(profile: &Path, session: &Path) -> Result<i32, Failed> {
    let p = Profile::load(profile).map_err(|e| format!("{}: {e}", profile.display()))?;
    let m = read_meta(session)?;
    let flown = m
        .drone
        .firmware
        .map_or_else(|| "none recorded".to_string(), profile_out::firmware_string);
    println!(
        "profile {}: drone firmware {}\nsession {} ({}): drone firmware {flown}",
        p.meta.name, p.meta.firmware, m.created, m.drone.name
    );
    if let Some(w) = profile_out::firmware_mismatch(&p, &m) {
        println!("{w}");
        return Ok(EXIT_NOT_MET);
    }
    if m.drone.firmware.is_none() {
        println!("the session has no firmware version (no Information reply), nothing to compare");
    } else {
        println!("same firmware");
    }
    Ok(EXIT_OK)
}

fn synth_cmd(a: &SynthArgs) -> Result<i32, Failed> {
    let (_, profile, from) = load_profile(a.profile.as_deref())?;
    let opts = SynthOptions {
        realism: a.realism,
        seed: a.seed,
        venue: Venue {
            floor: a.floor.clone().unwrap_or_else(|| SIM_FLOOR.into()),
            ..Venue::default()
        },
        phases: a.phases.clone(),
        drone: DroneInfo {
            name: a
                .drone_name
                .clone()
                .unwrap_or_else(|| SIM_DRONE_NAME.into()),
            edition: SIM_EDITION.into(),
            ..DroneInfo::default()
        },
        profile_name: if a.profile.is_some() {
            from
        } else {
            profile.meta.name.clone()
        },
        created: a.date.clone().unwrap_or_else(now_rfc3339),
        ..SynthOptions::default()
    };
    let routine = match &a.routine {
        Some(path) => {
            let text =
                std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
            Routine::parse(&text).map_err(|e| format!("{}: {e}", path.display()))?
        }
        None => Routine::bundled(),
    };
    let started = Instant::now();
    let session =
        synth::synthesize(&profile, &routine, &opts).map_err(|e| format!("synth: {e}"))?;
    session
        .save(&a.out)
        .map_err(|e| format!("{}: {e}", a.out.display()))?;
    let flown: Vec<&str> = session.meta.phases.iter().map(|p| p.id.as_str()).collect();
    println!(
        "sim session ({} phases: {}) in {:.1} s: {}",
        flown.len(),
        flown.join(", "),
        started.elapsed().as_secs_f64(),
        a.out.display()
    );
    Ok(EXIT_OK)
}

// ---------------------------------------------------------------- helpers

fn data_dir() -> Result<PathBuf, Failed> {
    device_emulator::args::data_dir().ok_or_else(|| {
        "no user data folder (HOME or APPDATA unset); give the path explicitly".into()
    })
}

fn load_sessions(dirs: &[PathBuf]) -> Result<(Vec<Session>, Vec<SessionMeta>), Failed> {
    let mut sessions = Vec::new();
    for d in dirs {
        let s = Session::load(d).map_err(|e| format!("session {}: {e}", d.display()))?;
        sessions.push(s);
    }
    let metas = sessions.iter().map(|s| s.meta.clone()).collect();
    Ok((sessions, metas))
}

/// session.json alone (check needs no telemetry); a folder or the file
fn read_meta(path: &Path) -> Result<SessionMeta, Failed> {
    let file = if path.is_dir() {
        path.join("session.json")
    } else {
        path.to_path_buf()
    };
    let text = std::fs::read_to_string(&file).map_err(|e| format!("{}: {e}", file.display()))?;
    let m: SessionMeta =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", file.display()))?;
    if m.format > session::FORMAT {
        return Err(format!(
            "{}: session format {} is newer than this build reads ({})",
            file.display(),
            m.format,
            session::FORMAT
        ));
    }
    Ok(m)
}

/// (toml text, profile, where it came from)
fn load_profile(path: Option<&Path>) -> Result<(String, Profile, String), Failed> {
    let (text, from) = match path {
        Some(p) => (
            std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))?,
            p.display().to_string(),
        ),
        None => (DEFAULT_PROFILE_TOML.to_string(), "bundled".to_string()),
    };
    let profile = Profile::from_toml_str(&text).map_err(|e| format!("{from}: {e}"))?;
    Ok((text, profile, from))
}

fn write(path: &Path, text: &str) -> Result<(), Failed> {
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))
}

fn default_report_dir(sessions: &[PathBuf], name: &str) -> Result<PathBuf, Failed> {
    let folder = sessions.first().and_then(|s| s.file_name()).map_or_else(
        || "session".to_string(),
        |f| f.to_string_lossy().into_owned(),
    );
    Ok(data_dir()?.join("reports").join(folder).join(name))
}

fn write_report(
    dir: &Path,
    result: &FitResult,
    caps: Option<&CaptureResult>,
    metas: &[SessionMeta],
) -> Result<(), Failed> {
    let html = dir.join("report.html");
    write(&html, &report::to_html(result, caps, metas))?;
    write(
        &dir.join("report.json"),
        &report::to_json(result, caps, metas),
    )?;
    println!("report: {}", html.display());
    Ok(())
}

/// prints progress at most every PROGRESS_EVERY and at each new group
fn progress_printer() -> impl FnMut(&Progress) {
    let mut last: Option<(usize, Instant)> = None;
    move |p: &Progress| {
        let due = match last {
            Some((g, t)) => g != p.group_index || t.elapsed() >= PROGRESS_EVERY,
            None => true,
        };
        if due {
            let what = if p.message.is_empty() {
                format!(
                    "{}: iteration {}/{}, cost {:.4e}",
                    p.group.title(),
                    p.iteration,
                    p.max_iterations,
                    p.cost
                )
            } else {
                p.message.clone()
            };
            eprintln!("  [{}/{}] {what}", p.group_index + 1, p.group_count);
            last = Some((p.group_index, Instant::now()));
        }
    }
}

/// the sessions' drone firmware when they agree; the first one otherwise
fn common_firmware(metas: &[SessionMeta]) -> Option<[u16; 3]> {
    let known: Vec<[u16; 3]> = metas.iter().filter_map(|m| m.drone.firmware).collect();
    let first = *known.first()?;
    if known.iter().any(|f| *f != first) {
        let all: Vec<String> = known
            .iter()
            .map(|f| profile_out::firmware_string(*f))
            .collect();
        println!(
            "warning: the sessions were flown on different firmware ({}); the profile records {}",
            all.join(", "),
            profile_out::firmware_string(first)
        );
    }
    Some(first)
}

fn drone_description(metas: &[SessionMeta]) -> String {
    let Some(first) = metas.first() else {
        return "CoDrone EDU".into();
    };
    let edition = match first.drone.edition.as_str() {
        "" | "unknown" => "edition not recorded".to_string(),
        e => format!("{e} edition"),
    };
    let mut batteries: Vec<&str> = metas
        .iter()
        .map(|m| m.drone.battery_id.as_str())
        .filter(|b| !b.is_empty())
        .collect();
    batteries.sort_unstable();
    batteries.dedup();
    let mut d = format!("CoDrone EDU ({edition}), team name {}", first.drone.name);
    if !batteries.is_empty() {
        d.push_str(&format!(", batteries {}", batteries.join(", ")));
    }
    d
}

/// one line for the profile's [meta] fit_quality
fn fit_quality(r: &FitResult) -> String {
    let met = r.metrics.iter().filter(|m| m.pass == Some(true)).count();
    let missed = r.metrics.iter().filter(|m| m.pass == Some(false)).count();
    let none = r.metrics.len() - met - missed;
    let mut q = format!(
        "{met} of {} targets met on {} holdout segments",
        r.metrics.len(),
        r.holdout.len()
    );
    if missed > 0 {
        q.push_str(&format!(", {missed} missed"));
    }
    if none > 0 {
        q.push_str(&format!(", {none} not measured"));
    }
    q
}

fn outcome(metrics: &[Metric]) -> i32 {
    if metrics.iter().any(|m| m.pass == Some(false)) {
        EXIT_NOT_MET
    } else {
        EXIT_OK
    }
}

fn print_outcome(r: &FitResult, caps: &CaptureResult) {
    for m in &r.metrics {
        let verdict = match m.pass {
            Some(true) => "pass",
            Some(false) => "FAIL",
            None => "no data",
        };
        let value = m
            .value
            .map_or_else(|| "-".to_string(), |v| format!("{v:.4}"));
        println!(
            "  {verdict:>7}  {}: {value} {} (target {} {}, {} segments)",
            m.name, m.unit, m.target, m.unit, m.segments
        );
    }
    for w in r.warnings.iter().chain(&caps.warnings) {
        println!("warning: {w}");
    }
}

/// now as rfc 3339 in utc (std has no local time zone)
fn now_rfc3339() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    rfc3339_utc(secs)
}

/// seconds since 1970 as "YYYY-MM-DDTHH:MM:SSZ" (days to a civil date after
/// Howard Hinnant's days_from_civil inverse)
fn rfc3339_utc(secs: u64) -> String {
    const SECS_PER_DAY: u64 = 86_400;
    // days from 0000-03-01 to 1970-01-01, and the 400 year era
    const EPOCH_SHIFT: i64 = 719_468;
    const DAYS_PER_ERA: i64 = 146_097;
    let days = (secs / SECS_PER_DAY) as i64 + EPOCH_SHIFT;
    let rem = secs % SECS_PER_DAY;
    let era = days.div_euclid(DAYS_PER_ERA);
    let doe = days.rem_euclid(DAYS_PER_ERA);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        rem / 60 % 60,
        rem % 60
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(String::from).collect()
    }

    fn p(s: &str) -> PathBuf {
        PathBuf::from(s)
    }

    #[test]
    fn help_and_nothing_mean_help() {
        assert_eq!(parse(&[]), Ok(Cmd::Help));
        assert_eq!(parse(&args("help")), Ok(Cmd::Help));
        assert_eq!(parse(&args("--help")), Ok(Cmd::Help));
        assert_eq!(parse(&args("fit --help")), Ok(Cmd::Help));
    }

    #[test]
    fn fit_takes_sessions_and_every_option() {
        let c = parse(&args(
            "fit s1 s2 --base b.toml --out o.toml --name team-a --report r --groups velocity,yaw \
             --seed 7 --iterations 50 --date 2026-12-21T10:00:00Z",
        ))
        .unwrap();
        assert_eq!(
            c,
            Cmd::Fit(FitArgs {
                sessions: vec![p("s1"), p("s2")],
                base: Some(p("b.toml")),
                out: Some(p("o.toml")),
                name: Some("team-a".into()),
                report: Some(p("r")),
                groups: vec![GroupId::Velocity, GroupId::Yaw],
                seed: 7,
                iterations: 50,
                date: Some("2026-12-21T10:00:00Z".into()),
            })
        );
    }

    #[test]
    fn fit_defaults() {
        let Cmd::Fit(f) = parse(&args("fit s1")).unwrap() else {
            panic!("not fit");
        };
        assert_eq!(f.sessions, vec![p("s1")]);
        assert_eq!((f.base, f.out, f.name, f.report), (None, None, None, None));
        assert!(f.groups.is_empty(), "empty = every group");
        assert_eq!((f.seed, f.iterations), (1, 0));
    }

    #[test]
    fn options_may_come_before_the_sessions() {
        let Cmd::Fit(f) = parse(&args("fit --seed 3 s1 s2")).unwrap() else {
            panic!("not fit");
        };
        assert_eq!(f.sessions, vec![p("s1"), p("s2")]);
        assert_eq!(f.seed, 3);
    }

    #[test]
    fn report_average_check_and_synth_parse() {
        assert_eq!(
            parse(&args("report s1 --profile x.toml --out d --seed 2")),
            Ok(Cmd::Report(ReportArgs {
                sessions: vec![p("s1")],
                profile: Some(p("x.toml")),
                out: Some(p("d")),
                seed: 2,
            }))
        );
        assert_eq!(
            parse(&args("average a.toml b.toml --name team --out t.toml")),
            Ok(Cmd::Average {
                profiles: vec![p("a.toml"), p("b.toml")],
                name: "team".into(),
                out: p("t.toml"),
            })
        );
        assert_eq!(
            parse(&args("check a.toml s1")),
            Ok(Cmd::Check {
                profile: p("a.toml"),
                session: p("s1"),
            })
        );
        assert_eq!(
            parse(&args(
                "synth --out d --profile x.toml --phases hover,steps-s1 --seed 4 --realism ideal \
                 --drone-name sim-a --floor gym_hardwood --routine r.json --date 2026-12-15T00:00:00Z"
            )),
            Ok(Cmd::Synth(SynthArgs {
                out: p("d"),
                profile: Some(p("x.toml")),
                phases: vec!["hover".into(), "steps-s1".into()],
                seed: 4,
                realism: Realism::Ideal,
                drone_name: Some("sim-a".into()),
                floor: Some("gym_hardwood".into()),
                routine: Some(p("r.json")),
                date: Some("2026-12-15T00:00:00Z".into()),
            }))
        );
        let Cmd::Synth(s) = parse(&args("synth --out d")).unwrap() else {
            panic!("not synth");
        };
        assert_eq!(
            s.realism,
            Realism::Realistic,
            "sim sessions look like real ones"
        );
        assert!(s.phases.is_empty(), "empty = every flight phase");
    }

    #[test]
    fn bad_command_lines_are_errors() {
        for bad in [
            "frobnicate",
            "fit",
            "fit s1 --groups velocity,wobble",
            "fit s1 --seed x",
            "fit s1 --out",
            "fit s1 --frob 1",
            "report",
            "average a.toml --out t.toml",
            "average a.toml --name t",
            "average --name t --out t.toml",
            "check a.toml",
            "check a.toml s1 s2",
            "synth",
            "synth --out d --realism wobbly",
            "synth --out d extra",
        ] {
            assert!(parse(&args(bad)).is_err(), "{bad}");
        }
        let e = parse(&args("fit s1 --groups velocity,wobble")).unwrap_err();
        assert!(e.contains("wobble") && e.contains("motor_thrust"), "{e}");
    }

    #[test]
    fn usage_names_every_command_and_exit_code() {
        for word in [
            "fit",
            "report",
            "average",
            "check",
            "synth",
            "exit codes",
            "0",
            "1",
            "2",
            "3",
        ] {
            assert!(USAGE.contains(word), "{word}");
        }
        for g in GroupId::ALL {
            assert!(USAGE.contains(g.id()), "{}", g.id());
        }
    }

    #[test]
    fn dates_are_rfc3339_utc() {
        assert_eq!(rfc3339_utc(0), "1970-01-01T00:00:00Z");
        assert_eq!(rfc3339_utc(951_868_800), "2000-03-01T00:00:00Z");
        assert_eq!(rfc3339_utc(1_781_546_400), "2026-06-15T18:00:00Z");
        assert_eq!(rfc3339_utc(4_107_542_399), "2100-02-28T23:59:59Z");
    }
}
