//! the codrone-sim-calibrate binary end to end: exit codes, the average and
//! check commands on files, and (once the fit engine and synth are in) a
//! synth -> fit -> report round on a small sim session.

use calibration::fit::FittedParam;
use calibration::groups::GroupId;
use calibration::profile_out::{CalibrationMeta, write_profile};
use sim_core::Profile;
use sim_core::profile::DEFAULT_PROFILE_TOML;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

const BIN: &str = env!("CARGO_BIN_EXE_codrone-sim-calibrate");

fn scratch(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("cli-{name}"));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// runs the binary with the user data folder pointed into `data`
fn run(data: &Path, args: &[&str]) -> Output {
    Command::new(BIN)
        .args(args)
        .env("XDG_DATA_HOME", data)
        .env("APPDATA", data)
        .env("HOME", data)
        .output()
        .expect("the binary runs")
}

fn stdout(o: &Output) -> String {
    String::from_utf8_lossy(&o.stdout).into_owned()
}

/// the user data folder `run` gives the binary (device_emulator::args::data_dir
/// with XDG_DATA_HOME, APPDATA and HOME all set to `data`)
fn data_folder(data: &Path) -> PathBuf {
    if cfg!(windows) {
        data.join("CoDroneSim")
    } else if cfg!(target_os = "macos") {
        data.join("Library/Application Support/codrone-sim")
    } else {
        data.join("codrone-sim")
    }
}

fn stderr(o: &Output) -> String {
    String::from_utf8_lossy(&o.stderr).into_owned()
}

fn drone_profile(dir: &Path, name: &str, tc: f64, firmware: [u16; 3]) -> PathBuf {
    let fitted = [FittedParam {
        key: "motors.time_constant".into(),
        unit: "s".into(),
        before: vec![0.03],
        after: vec![tc],
        sigma: vec![0.001],
        group: GroupId::MotorThrust,
        note: "test".into(),
    }];
    let meta = CalibrationMeta {
        name: name.into(),
        drone: format!("test drone {name}"),
        firmware: Some(firmware),
        sessions: vec![format!("2026-12-20_140000_{name}")],
        fit_quality: "test".into(),
        date: "2026-12-21T10:00:00Z".into(),
        base: "cde-default".into(),
    };
    let path = dir.join(format!("{name}.toml"));
    std::fs::write(
        &path,
        write_profile(DEFAULT_PROFILE_TOML, &fitted, &meta).unwrap(),
    )
    .unwrap();
    path
}

fn session_json(dir: &Path, firmware: Option<[u16; 3]>) -> PathBuf {
    let s = dir.join("2026-12-20_140000_team-drone-a");
    std::fs::create_dir_all(&s).unwrap();
    let meta = serde_json::json!({
        "format": 1,
        "source": "real",
        "created": "2026-12-20T14:00:00-06:00",
        "drone": {"name": "team-drone-a", "firmware": firmware},
        "venue": {"floor": "gym_hardwood"},
    });
    std::fs::write(
        s.join("session.json"),
        serde_json::to_string_pretty(&meta).unwrap(),
    )
    .unwrap();
    s
}

#[test]
fn help_exits_zero_and_lists_the_commands() {
    let d = scratch("help");
    let o = run(&d, &["--help"]);
    assert_eq!(o.status.code(), Some(0));
    for c in ["fit", "report", "average", "check", "synth", "exit codes"] {
        assert!(stdout(&o).contains(c), "{c}");
    }
}

#[test]
fn a_bad_command_line_exits_two() {
    let d = scratch("usage");
    for args in [
        &["frobnicate"][..],
        &["fit"],
        &["average", "a.toml"],
        &["fit", "s", "--seed", "x"],
    ] {
        let o = run(&d, args);
        assert_eq!(o.status.code(), Some(2), "{args:?}: {}", stderr(&o));
        assert!(stderr(&o).contains("usage"), "{args:?}");
    }
}

#[test]
fn average_writes_a_loadable_team_profile() {
    let d = scratch("average");
    let a = drone_profile(&d, "drone-a", 0.03, [25, 2, 1]);
    let b = drone_profile(&d, "drone-b", 0.05, [25, 2, 1]);
    let out = d.join("out/team.toml");
    let o = run(
        &d,
        &[
            "average",
            a.to_str().unwrap(),
            b.to_str().unwrap(),
            "--name",
            "team-average",
            "--out",
            out.to_str().unwrap(),
        ],
    );
    assert_eq!(o.status.code(), Some(0), "{}", stderr(&o));
    let p = Profile::load(&out).unwrap();
    assert_eq!(p.meta.name, "team-average");
    assert_eq!(p.meta.average_of, vec!["drone-a", "drone-b"]);
    assert!((p.motors.time_constant - 0.04).abs() < 1e-12);
    assert!(
        stdout(&o).contains(out.to_str().unwrap()),
        "prints the path"
    );
}

#[test]
fn average_of_a_missing_file_fails_with_three() {
    let d = scratch("average-missing");
    let o = run(
        &d,
        &[
            "average",
            "/nonexistent/a.toml",
            "--name",
            "t",
            "--out",
            d.join("t.toml").to_str().unwrap(),
        ],
    );
    assert_eq!(o.status.code(), Some(3), "{}", stderr(&o));
    assert!(stderr(&o).contains("/nonexistent/a.toml"));
}

#[test]
fn check_compares_firmware() {
    let d = scratch("check");
    let profile = drone_profile(&d, "team-drone-a", 0.03, [25, 2, 1]);
    let same = session_json(&d.join("same"), Some([25, 2, 1]));
    let o = run(
        &d,
        &["check", profile.to_str().unwrap(), same.to_str().unwrap()],
    );
    assert_eq!(o.status.code(), Some(0), "{}{}", stdout(&o), stderr(&o));
    assert!(stdout(&o).contains("25.2.1"));

    let newer = session_json(&d.join("newer"), Some([25, 3, 0]));
    let o = run(
        &d,
        &["check", profile.to_str().unwrap(), newer.to_str().unwrap()],
    );
    assert_eq!(o.status.code(), Some(1));
    assert!(stdout(&o).contains("re-calibrate"), "{}", stdout(&o));

    let unknown = session_json(&d.join("unknown"), None);
    let o = run(
        &d,
        &[
            "check",
            profile.to_str().unwrap(),
            unknown.to_str().unwrap(),
        ],
    );
    assert_eq!(o.status.code(), Some(0));
    assert!(stdout(&o).contains("no firmware"), "{}", stdout(&o));

    let o = run(
        &d,
        &["check", profile.to_str().unwrap(), "/nonexistent/session"],
    );
    assert_eq!(o.status.code(), Some(3));
}

#[test]
fn fit_on_a_missing_session_fails_with_three() {
    let d = scratch("fit-missing");
    let o = run(&d, &["fit", "/nonexistent/session"]);
    assert_eq!(o.status.code(), Some(3), "{}", stderr(&o));
    assert!(stderr(&o).contains("/nonexistent/session"));
}

#[test]
fn synth_writes_a_sim_session_folder() {
    let d = scratch("synth");
    let out = d.join("session");
    let o = run(
        &d,
        &[
            "synth",
            "--out",
            out.to_str().unwrap(),
            "--phases",
            "hover",
            "--seed",
            "2",
            "--realism",
            "ideal",
        ],
    );
    assert_eq!(o.status.code(), Some(0), "{}", stderr(&o));
    let s = calibration::session::Session::load(&out).unwrap();
    assert_eq!(s.meta.source, calibration::session::Source::Sim);
    let phases: Vec<&str> = s.meta.phases.iter().map(|p| p.id.as_str()).collect();
    assert_eq!(phases, ["hover"]);
    let sim = s.meta.sim.as_ref().unwrap();
    assert_eq!(
        (sim.seed, sim.realism.as_str(), sim.profile.as_str()),
        (2, "ideal", "cde-default")
    );
    assert_eq!(s.meta.drone.name, "sim-drone");
    assert_eq!(
        s.meta.drone.firmware,
        Some([25, 2, 1]),
        "the profile's identity"
    );
    assert_eq!(s.meta.venue.floor, "reference");
    assert!(s.truth.is_some(), "sim sessions carry the true pose");
    assert!(stdout(&o).contains(out.to_str().unwrap()));
}

#[test]
fn synth_refuses_an_unknown_phase() {
    let d = scratch("synth-bad");
    let o = run(
        &d,
        &[
            "synth",
            "--out",
            d.join("s").to_str().unwrap(),
            "--phases",
            "wobble",
        ],
    );
    assert_eq!(o.status.code(), Some(3), "{}", stderr(&o));
    assert!(stderr(&o).contains("wobble"));
}

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// the whole pipeline on a small sim session: synth, fit (one group, a few
/// iterations, so it stays quick in debug), report, check
#[test]
fn synth_fit_report_and_check_end_to_end() {
    let d = scratch("pipeline");
    let routine = repo().join("tests/fidelity/synthetic-cde-default/routine.json");
    let session = d.join("2026-12-15_120000_sim-drone");
    let o = run(
        &d,
        &[
            "synth",
            "--out",
            session.to_str().unwrap(),
            "--routine",
            routine.to_str().unwrap(),
            "--seed",
            "3",
        ],
    );
    assert_eq!(o.status.code(), Some(0), "{}", stderr(&o));

    // defaults: the profile and report land in the user data folder
    let o = run(
        &d,
        &[
            "fit",
            session.to_str().unwrap(),
            "--name",
            "pipeline-drone",
            "--groups",
            "drag",
            "--iterations",
            "4",
            "--date",
            "2026-12-15T18:00:00Z",
        ],
    );
    let code = o.status.code();
    assert!(
        code == Some(0) || code == Some(1),
        "{code:?}: {}",
        stderr(&o)
    );
    let data = data_folder(&d);
    let profile = data.join("profiles/pipeline-drone.toml");
    let p = Profile::load(&profile).unwrap();
    assert_eq!(p.meta.name, "pipeline-drone");
    assert_eq!(p.meta.calibrated.as_deref(), Some("2026-12-15T18:00:00Z"));
    assert_eq!(p.meta.base.as_deref(), Some("cde-default"));
    assert_eq!(p.meta.firmware, "25.2.1");
    assert_eq!(p.meta.sessions.len(), 1);
    assert!(
        p.params
            .values()
            .any(|v| v.source == sim_core::profile::Source::Calibrated),
        "something was fitted"
    );
    let report = data.join("reports/2026-12-15_120000_sim-drone/pipeline-drone");
    let html = std::fs::read_to_string(report.join("report.html")).unwrap();
    assert!(html.contains("Calibration report: pipeline-drone"));
    let json: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(report.join("report.json")).unwrap())
            .unwrap();
    assert_eq!(json["groups"][0]["id"], "drag");
    assert_eq!(
        code == Some(1),
        json["summary"]["pass"] == false,
        "exit 1 = a missed target"
    );

    // the fitted profile checked on the session without fitting
    let out = d.join("check-report");
    let o = run(
        &d,
        &[
            "report",
            session.to_str().unwrap(),
            "--profile",
            profile.to_str().unwrap(),
            "--out",
            out.to_str().unwrap(),
        ],
    );
    assert!(matches!(o.status.code(), Some(0 | 1)), "{}", stderr(&o));
    let json: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(out.join("report.json")).unwrap()).unwrap();
    assert_eq!(json["profile"]["name"], "pipeline-drone");
    assert!(
        json["params"].as_array().unwrap().is_empty(),
        "nothing fitted"
    );
    assert_eq!(json["metrics"].as_array().unwrap().len(), 5);

    // same firmware as the sim session (the profile's identity)
    let o = run(
        &d,
        &[
            "check",
            profile.to_str().unwrap(),
            session.to_str().unwrap(),
        ],
    );
    assert_eq!(o.status.code(), Some(0), "{}", stdout(&o));
}
