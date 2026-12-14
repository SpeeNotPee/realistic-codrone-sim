//! M5 acceptance: our data-driven scoring against the official online Fast
//! Track score calculator (https://games.recf.org/adc/calculator).
//!
//! every case in tests/fixtures/calculator/*.json was captured from the live
//! calculator (capture.cjs next to the fixtures, see docs/calculator-cases.md).
//! each case's tally, scored by `Rules::score` under the official rules file
//! of its mission, must give the calculator's total (and the goal bonus the
//! calculator shows, where it shows one).
//!
//! `cargo test -p courses --test calculator -- --nocapture` prints one line per
//! case.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use courses::scoring::{Rules, ScoreBreakdown, Tally};
use serde::Deserialize;

/// manual acceptance: at least this many calculator cases per mission
const MIN_CASES: usize = 10;

struct Mission {
    id: &'static str,
    fixture: &'static str,
    rules: &'static str,
    /// tallied task ids pinned in the M5 contract (3.3); computed tasks like
    /// goal_bonus are never tallied
    tasks: &'static [&'static str],
    landing: &'static [&'static str],
    drones: usize,
}

const SOLO_PILOTING: Mission = Mission {
    id: "solo_piloting",
    fixture: "solo_piloting.json",
    rules: "fast-track-solo-piloting.json",
    tasks: &["takeoff", "phase_1", "phase_2", "phase_3", "phase_4"],
    landing: &["pad", "cube", "bullseye", "none"],
    drones: 1,
};

const SOLO_AUTONOMOUS: Mission = Mission {
    id: "solo_autonomous",
    fixture: "solo_autonomous.json",
    rules: "fast-track-solo-autonomous.json",
    tasks: &[
        "takeoff",
        "arch_red",
        "arch_blue",
        "keyhole_green",
        "keyhole_yellow",
        "cube_large",
        "mini_keyhole_1",
        "mini_keyhole_2",
        "mini_keyhole_3",
        "spiral_bonus",
        "tunnel",
    ],
    landing: &["pad", "cube", "bullseye", "none"],
    drones: 1,
};

const ALLIANCE: Mission = Mission {
    id: "alliance",
    fixture: "alliance.json",
    rules: "fast-track-alliance.json",
    tasks: &[
        "goal_1",
        "goal_2",
        "goal_3",
        "goal_4",
        "scoring_zone",
        "bean_bag",
        "flight_path",
    ],
    landing: &["large_cube", "small_cube", "none"],
    drones: 2,
};

const MISSIONS: [&Mission; 3] = [&SOLO_PILOTING, &SOLO_AUTONOMOUS, &ALLIANCE];

#[derive(Deserialize)]
struct Fixture {
    source: Source,
    mission: String,
    cases: Vec<Case>,
}

#[derive(Deserialize)]
struct Source {
    url: String,
    captured: String,
    method: String,
    bundle_hash: Option<String>,
    manual_version: Option<String>,
}

#[derive(Deserialize)]
struct Case {
    name: String,
    #[serde(default)]
    description: String,
    /// calculator fields as the calculator held them
    inputs: serde_json::Map<String, serde_json::Value>,
    tally: CaseTally,
    expected_total: i64,
    /// task id -> points, only where the calculator shows that part
    #[serde(default)]
    expected_lines: BTreeMap<String, i64>,
}

#[derive(Deserialize)]
struct CaseTally {
    #[serde(default)]
    counts: BTreeMap<String, u32>,
    #[serde(default)]
    outcomes: BTreeMap<String, Vec<String>>,
}

impl CaseTally {
    // field by field so new optional Tally fields keep their defaults
    #[allow(clippy::field_reassign_with_default)]
    fn to_tally(&self) -> Tally {
        let mut t = Tally::default();
        t.counts = self.counts.clone();
        t.outcomes = self.outcomes.clone();
        t
    }
}

fn crate_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn fixture_path(m: &Mission) -> PathBuf {
    crate_dir()
        .join("tests/fixtures/calculator")
        .join(m.fixture)
}

fn rules_path(m: &Mission) -> PathBuf {
    crate_dir().join("../../assets/courses/rules").join(m.rules)
}

fn read(path: &Path, what: &str) -> String {
    std::fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("{what} {} can't be read: {e}", path.display()))
}

fn load_fixture(m: &Mission) -> Fixture {
    let path = fixture_path(m);
    let text = read(&path, "calculator fixture");
    let f: Fixture = serde_json::from_str(&text)
        .unwrap_or_else(|e| panic!("calculator fixture {} doesn't parse: {e}", path.display()));
    assert_eq!(
        f.mission,
        m.id,
        "{} names the wrong mission",
        path.display()
    );
    f
}

fn load_rules(m: &Mission) -> Rules {
    let path = rules_path(m);
    let text = read(&path, "official rules file");
    Rules::parse(&text).unwrap_or_else(|e| {
        panic!(
            "official rules file {} doesn't parse: {e:?}",
            path.display()
        )
    })
}

/// what's wrong with our score for this case, if anything
fn mismatch(case: &Case, got: &ScoreBreakdown) -> Option<String> {
    let mut why = Vec::new();
    if got.total != case.expected_total {
        why.push(format!(
            "total {} but the calculator shows {}",
            got.total, case.expected_total
        ));
    }
    for (task, &points) in &case.expected_lines {
        let ours: i64 = got
            .lines
            .iter()
            .filter(|l| &l.task == task)
            .map(|l| l.points)
            .sum();
        if ours != points {
            why.push(format!(
                "{task} line {ours} but the calculator shows {points}"
            ));
        }
    }
    if !got.lines.is_empty() {
        let sum: i64 = got.lines.iter().map(|l| l.points).sum();
        if sum != got.total {
            why.push(format!("lines add up to {sum}, total says {}", got.total));
        }
    }
    (!why.is_empty()).then(|| why.join("; "))
}

fn check_mission(m: &Mission) {
    let fixture = load_fixture(m);
    let rules = load_rules(m);
    let mut failures = Vec::new();
    for case in &fixture.cases {
        let got = rules.score(&case.tally.to_tally());
        match mismatch(case, &got) {
            None => eprintln!("pass {}/{}: {}", m.id, case.name, got.total),
            Some(why) => {
                eprintln!("FAIL {}/{}: {why}", m.id, case.name);
                failures.push(format!(
                    "  {} ({}): {why}\n    inputs {}\n    tally counts {:?} outcomes {:?}",
                    case.name,
                    case.description,
                    serde_json::Value::Object(case.inputs.clone()),
                    case.tally.counts,
                    case.tally.outcomes,
                ));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} of {} {} calculator cases disagree with {} (captured {} from {}):\n{}",
        failures.len(),
        fixture.cases.len(),
        m.id,
        rules_path(m).display(),
        fixture.source.captured,
        fixture.source.url,
        failures.join("\n")
    );
}

#[test]
fn solo_piloting_matches_the_calculator() {
    check_mission(&SOLO_PILOTING);
}

#[test]
fn solo_autonomous_matches_the_calculator() {
    check_mission(&SOLO_AUTONOMOUS);
}

#[test]
fn alliance_matches_the_calculator() {
    check_mission(&ALLIANCE);
}

#[test]
fn fixtures_say_where_they_came_from() {
    for m in MISSIONS {
        let f = load_fixture(m);
        let s = &f.source;
        assert!(
            s.url.starts_with("https://games.recf.org/adc/calculator"),
            "{}: source url {}",
            m.id,
            s.url
        );
        assert!(!s.captured.is_empty(), "{}: no capture date", m.id);
        assert!(!s.method.is_empty(), "{}: no capture method", m.id);
        assert!(
            s.bundle_hash
                .as_deref()
                .is_some_and(|h| h.starts_with("sha256:")),
            "{}: no bundle hash",
            m.id
        );
        assert!(
            s.manual_version.as_deref().is_some_and(|v| !v.is_empty()),
            "{}: no manual version",
            m.id
        );
    }
}

#[test]
fn fixtures_have_enough_distinct_cases() {
    for m in MISSIONS {
        let f = load_fixture(m);
        assert!(
            f.cases.len() >= MIN_CASES,
            "{}: {} cases, the M5 acceptance needs at least {MIN_CASES}",
            m.id,
            f.cases.len()
        );
        let names: BTreeSet<&str> = f.cases.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names.len(), f.cases.len(), "{}: duplicate case names", m.id);
        let totals: BTreeSet<i64> = f.cases.iter().map(|c| c.expected_total).collect();
        assert!(
            totals.len() >= MIN_CASES / 2,
            "{}: too few distinct totals ({totals:?})",
            m.id
        );
    }
}

#[test]
fn fixture_tallies_use_the_pinned_task_ids() {
    for m in MISSIONS {
        let f = load_fixture(m);
        for case in &f.cases {
            let at = format!("{}/{}", m.id, case.name);
            for task in case.tally.counts.keys() {
                assert!(
                    m.tasks.contains(&task.as_str()),
                    "{at}: task {task} isn't a pinned {} task id",
                    m.id
                );
            }
            let keys: Vec<&str> = case.tally.outcomes.keys().map(String::as_str).collect();
            assert_eq!(keys, ["landing"], "{at}: outcomes other than landing");
            let landing = &case.tally.outcomes["landing"];
            assert_eq!(
                landing.len(),
                m.drones,
                "{at}: one landing outcome per drone"
            );
            for o in landing {
                assert!(
                    m.landing.contains(&o.as_str()),
                    "{at}: landing outcome {o} isn't pinned"
                );
            }
            assert!(!case.inputs.is_empty(), "{at}: no calculator inputs");
        }
    }
}
