//! fidelity ci (spec "Testing and validation", layer 4): every session
//! folder under tests/fidelity/ is checked against the profile its
//! fidelity.toml names. the profile must meet the spec's targets on that
//! session, so a change to the flight model that drifts away from the real
//! drone fails the build. docs/calibration.md says how to add a case.

use calibration::fit::{self, FitJob, FitResult};
use calibration::profile_out::with_values;
use calibration::report;
use calibration::session::Session;
use serde::Deserialize;
use sim_core::Profile;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;

/// a case's folder (session files plus fidelity.toml) stays small: the
/// repo keeps these logs forever
const MAX_CASE_BYTES: u64 = 400 * 1024;
const CASE_FILE: &str = "fidelity.toml";

/// fidelity.toml
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Case {
    /// the profile to check, relative to the repo root
    profile: String,
    /// sim-made session (until real logs exist)
    #[serde(default)]
    synthetic: bool,
    /// where the session came from and why it's here
    note: String,
    /// metric ids that must be measured on this session (a target without
    /// data fails instead of being skipped)
    #[serde(default)]
    require: Vec<String>,
    /// seed for the replays
    #[serde(default = "default_seed")]
    seed: u64,
}

fn default_seed() -> u64 {
    1
}

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// every case folder, sorted
fn cases() -> Vec<(PathBuf, Case)> {
    let root = repo().join("tests/fidelity");
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(&root)
        .unwrap_or_else(|e| panic!("{}: {e}", root.display()))
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir())
        .collect();
    dirs.sort();
    dirs.into_iter()
        .map(|d| {
            let file = d.join(CASE_FILE);
            let text = std::fs::read_to_string(&file)
                .unwrap_or_else(|e| panic!("{}: {e}", file.display()));
            let case: Case =
                toml::from_str(&text).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
            (d, case)
        })
        .collect()
}

fn folder_bytes(dir: &Path) -> u64 {
    std::fs::read_dir(dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| {
            let p = e.path();
            if p.is_dir() {
                folder_bytes(&p)
            } else {
                e.metadata().map_or(0, |m| m.len())
            }
        })
        .sum()
}

fn name(dir: &Path) -> String {
    dir.file_name().unwrap().to_string_lossy().into_owned()
}

#[test]
fn every_fidelity_case_is_well_formed() {
    let all = cases();
    assert!(!all.is_empty(), "tests/fidelity/ has no cases");
    for (dir, case) in &all {
        let n = name(dir);
        Profile::load(&repo().join(&case.profile))
            .unwrap_or_else(|e| panic!("{n}: profile {}: {e}", case.profile));
        let s = Session::load(dir).unwrap_or_else(|e| panic!("{n}: {e}"));
        assert!(!s.meta.phases.is_empty(), "{n}: no flight phases");
        if case.synthetic {
            assert_eq!(
                s.meta.source,
                calibration::session::Source::Sim,
                "{n}: synthetic = true but the session says real"
            );
            assert!(
                case.note.to_lowercase().contains("synthetic"),
                "{n}: the note must say the session is synthetic"
            );
        }
        let bytes = folder_bytes(dir);
        assert!(
            bytes <= MAX_CASE_BYTES,
            "{n}: {bytes} bytes, keep a case under {MAX_CASE_BYTES}"
        );
    }
}

/// the profile replayed on the session without fitting
fn evaluate(job: &FitJob) -> Result<FitResult, String> {
    fit::evaluate(job, &mut |_| {}, &AtomicBool::new(false)).map_err(|e| e.to_string())
}

/// a case's session and its profile, as a job
fn job(dir: &Path, case: &Case, profile_text: String) -> FitJob {
    let profile = Profile::from_toml_str(&profile_text).unwrap();
    let session = Session::load(dir).unwrap();
    let mut job = FitJob::new(profile, profile_text, vec![session]);
    job.seed = case.seed;
    job
}

#[test]
fn every_fidelity_case_meets_the_targets() {
    let out = Path::new(env!("CARGO_TARGET_TMPDIR")).join("fidelity");
    let mut failures = Vec::new();
    for (dir, case) in cases() {
        let n = name(&dir);
        let text = std::fs::read_to_string(repo().join(&case.profile)).unwrap();
        let job = job(&dir, &case, text);
        let meta = job.sessions[0].meta.clone();
        let result = match evaluate(&job) {
            Ok(r) => r,
            Err(e) => {
                failures.push(format!("{n}: {e}"));
                continue;
            }
        };
        // the report helps when this fails in ci
        let report_dir = out.join(&n);
        std::fs::create_dir_all(&report_dir).unwrap();
        std::fs::write(
            report_dir.join("report.html"),
            report::to_html(&result, None, std::slice::from_ref(&meta)),
        )
        .unwrap();
        for m in &result.metrics {
            let value = m
                .value
                .map_or("no data".to_string(), |v| format!("{v:.4} {}", m.unit));
            if m.pass == Some(false) {
                failures.push(format!(
                    "{n}: {} = {value}, target {} {}",
                    m.name, m.target, m.unit
                ));
            }
            if case.require.contains(&m.id) && m.pass.is_none() {
                failures.push(format!(
                    "{n}: {} has no data but the case requires it",
                    m.id
                ));
            }
        }
        for id in &case.require {
            if !result.metrics.iter().any(|m| &m.id == id) {
                failures.push(format!("{n}: required metric {id} doesn't exist"));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "fidelity targets missed (reports in {}):\n{}",
        out.display(),
        failures.join("\n")
    );
}

/// the check has teeth: the synthetic case flown with cde-default fails
/// when the replay uses a profile whose speed level 2 is too slow
#[test]
fn a_wrong_profile_fails_the_synthetic_case() {
    let (dir, case) = cases()
        .into_iter()
        .find(|(d, _)| name(d) == "synthetic-cde-default")
        .expect("the synthetic case");
    let base = std::fs::read_to_string(repo().join(&case.profile)).unwrap();
    // assumed for the test: 0.45 instead of 0.7, a third slower at S2
    let slow = with_values(
        &base,
        &[("firmware.speed_levels".into(), vec![0.3, 0.45, 1.0])],
    )
    .unwrap();
    let result = evaluate(&job(&dir, &case, slow)).unwrap();
    let failed: Vec<&str> = result
        .metrics
        .iter()
        .filter(|m| m.pass == Some(false))
        .map(|m| m.id.as_str())
        .collect();
    assert!(failed.contains(&"step_velocity_rmse"), "{failed:?}");
}
