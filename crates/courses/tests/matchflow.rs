//! match flow: setup, countdown, the sim-time timer, the end, stopping,
//! fouls before the start, manual entries with time stamps, resets during
//! solo autonomous, determinism and the state the app and control port see.

use courses::matchflow::{EndReason, Match, MatchOptions, MatchPhase, MatchState};
use courses::scoring::{EventKind, ManualEntry, Rules, ScorerSetup};
use courses::triggers::{Aperture, Area, LandingSurface, Trigger, TriggerKind};
use sim_core::clock::DT;
use sim_core::{Environment, FlightState, PieceCounts, Profile, Sim, Snapshot, Vec3};
use std::path::PathBuf;

const R: f64 = 0.1;

fn rules(name: &str) -> Rules {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/courses/rules")
        .join(name);
    Rules::load(&p).unwrap()
}

fn profile() -> &'static Profile {
    static P: std::sync::OnceLock<Profile> = std::sync::OnceLock::new();
    P.get_or_init(Profile::cde_default)
}

fn base() -> Snapshot {
    Sim::new(profile(), Environment::ideal(), 1).snapshot()
}

fn feet(p: Vec3, z: f64) -> [Vec3; 4] {
    let a = profile().motors.arm_offset;
    [
        Vec3::new(p.x + a, p.y - a, z),
        Vec3::new(p.x - a, p.y - a, z),
        Vec3::new(p.x - a, p.y + a, z),
        Vec3::new(p.x + a, p.y + a, z),
    ]
}

fn air(p: Vec3) -> Snapshot {
    let mut s = base();
    s.truth.position = p;
    s.truth.velocity = Vec3::new(1.0, 0.0, 0.0);
    s.flight_state = FlightState::Flight;
    s.contact.feet_down = [false; 4];
    s.contact.floor = false;
    s.contact.support = None;
    s.contact.feet = feet(p, p.z - 0.02);
    s
}

fn rest(x: f64, y: f64) -> Snapshot {
    let mut s = base();
    s.truth.position = Vec3::new(x, y, profile().airframe.cg_height);
    s.truth.velocity = Vec3::ZERO;
    s.flight_state = FlightState::Ready;
    s.contact.feet_down = [true; 4];
    s.contact.feet = feet(s.truth.position, 0.0);
    s
}

/// the red arch at x = 1 (pass +x) and the landing pad at x = 2
fn triggers() -> Vec<Trigger> {
    vec![
        Trigger {
            id: "arch_red.under".into(),
            element: "arch_red".into(),
            kind: TriggerKind::Gate {
                center: Vec3::new(1.0, 0.0, 0.0),
                normal: Vec3::X,
                up: Vec3::Z,
                aperture: Aperture::Arch {
                    half_width: 0.76,
                    height: 1.6,
                },
            },
        },
        Trigger {
            id: "landing_pad.pad".into(),
            element: "landing_pad".into(),
            kind: TriggerKind::Landing {
                area: Area::Disc {
                    center: Vec3::new(2.0, 0.0, 0.0),
                    radius: 0.381,
                },
                z: 0.0,
                surface: LandingSurface::Pad,
            },
        },
    ]
}

fn setup() -> ScorerSetup {
    ScorerSetup {
        drones: 1,
        triggers: triggers(),
        elements: vec!["arch_red".into(), "landing_pad".into()],
        element_types: vec!["arch_gate".into(), "landing_pad".into()],
        bounds: None,
        radius: R,
    }
}

struct Run {
    m: Match,
    now: Snapshot,
}

impl Run {
    fn new(file: &str) -> Run {
        Run {
            m: Match::new(rules(file), setup()),
            now: rest(0.0, 0.0),
        }
    }

    fn tick(&mut self) {
        let now = self.now;
        self.m.step(&[now], &PieceCounts::default());
    }

    fn hold(&mut self, s: f64) {
        for _ in 0..(s / DT).round() as usize {
            self.tick();
        }
    }

    /// straight to `to`, 2 mm a tick
    fn fly(&mut self, to: [f64; 3]) {
        let from = self.now.truth.position;
        let to = Vec3::new(to[0], to[1], to[2]);
        let n = (((to - from).norm() / 0.002).ceil() as usize).max(1);
        for k in 1..=n {
            self.now = air(from + (to - from) * (k as f64 / n as f64));
            self.tick();
        }
    }

    fn land(&mut self, x: f64, y: f64) {
        self.fly([x, y, 0.08]);
        self.now = rest(x, y);
        self.hold(0.5);
    }

    fn total(&self) -> i64 {
        self.m.scorer().breakdown().total
    }

    fn events(&self, kind: EventKind) -> Vec<String> {
        self.m
            .scorer()
            .events()
            .iter()
            .filter(|e| e.kind == kind)
            .map(|e| e.label.clone())
            .collect()
    }
}

#[test]
fn setup_countdown_running_ended_on_sim_time() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    assert_eq!(r.m.phase(), MatchPhase::Setup);
    // nothing moves in setup
    r.hold(1.0);
    assert_eq!(r.m.phase(), MatchPhase::Setup);
    assert_eq!(r.m.time_left(), 60.0);
    r.m.start(&MatchOptions::default());
    assert_eq!(r.m.phase(), MatchPhase::Countdown);
    assert!((r.m.countdown_left() - 3.0).abs() < 1e-9, "3 s (assumed)");
    r.hold(1.0);
    assert!((r.m.time() + 2.0).abs() < 1e-9, "{}", r.m.time());
    r.hold(2.0);
    assert_eq!(r.m.phase(), MatchPhase::Running);
    assert_eq!(r.m.time(), 0.0);
    r.hold(59.999);
    assert_eq!(r.m.phase(), MatchPhase::Running);
    assert!((r.m.time_left() - 0.001).abs() < 1e-9);
    r.tick();
    assert_eq!(r.m.phase(), MatchPhase::Ended);
    assert_eq!(r.m.ended(), Some(EndReason::Timer));
    assert!((r.m.time() - 60.0).abs() < 1e-9);
    assert_eq!(r.m.time_left(), 0.0);
    // the clock stays at the end
    r.hold(1.0);
    assert!((r.m.time() - 60.0).abs() < 1e-9);
    assert_eq!(r.m.phase(), MatchPhase::Ended);
}

#[test]
fn the_three_lengths_and_a_custom_countdown() {
    for (file, len) in [
        ("fast-track-solo-piloting.json", 60.0),
        ("fast-track-solo-autonomous.json", 180.0),
        ("fast-track-alliance.json", 90.0),
    ] {
        let m = Match::new(rules(file), setup());
        assert_eq!(m.time_left(), len, "{file}");
    }
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    assert_eq!(r.m.phase(), MatchPhase::Running);
}

#[test]
fn lifting_off_in_the_countdown_is_a_foul_and_scores_nothing() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions::default());
    r.tick();
    r.fly([0.0, 0.0, 0.5]);
    let fouls = r.events(EventKind::Foul);
    assert_eq!(fouls.len(), 1, "{fouls:?}");
    assert!(fouls[0].contains("before the match started"));
    assert_eq!(r.m.scorer().tally().count("takeoff"), 0);
    // still in the air when the timer starts: no take off either (3.1.2)
    r.hold(3.0);
    assert_eq!(r.m.phase(), MatchPhase::Running);
    r.hold(1.0);
    assert_eq!(r.m.scorer().tally().count("takeoff"), 0);
}

#[test]
fn points_and_the_landing_then_stop_judges_the_landing() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    r.tick();
    r.fly([0.0, 0.0, 0.6]);
    assert_eq!(r.total(), 5, "take off");
    r.land(2.0, 0.0);
    assert_eq!(r.total(), 5, "the landing counts at the end only");
    r.m.stop(&[r.now]);
    assert_eq!(r.m.ended(), Some(EndReason::Stopped));
    assert_eq!(r.total(), 10, "take off 5 + pad 5");
    let ev = r.events(EventKind::Landing);
    assert_eq!(ev.len(), 1, "{ev:?}");
    // the timeline ends at the final score
    assert_eq!(r.m.scorer().timeline().last().unwrap().total, 10);
    // stopping again changes nothing
    let rev = r.m.revision();
    r.m.stop(&[r.now]);
    assert_eq!(r.m.revision(), rev);
}

#[test]
fn stop_in_the_countdown_goes_back_to_setup() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions::default());
    r.hold(1.0);
    r.m.stop(&[r.now]);
    assert_eq!(r.m.phase(), MatchPhase::Setup);
    assert_eq!(r.m.ended(), None);
    // and a fresh start begins from a fresh scorer
    r.m.start(&MatchOptions::default());
    assert!((r.m.countdown_left() - 3.0).abs() < 1e-9);
}

#[test]
fn a_restart_clears_the_score() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    let go = MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    };
    r.m.start(&go);
    r.tick();
    r.fly([0.0, 0.0, 0.6]);
    assert_eq!(r.total(), 5);
    r.now = rest(0.0, 0.0);
    r.m.start(&go);
    assert_eq!(r.total(), 0);
    assert!(
        r.m.scorer()
            .events()
            .iter()
            .all(|e| e.kind == EventKind::Match)
    );
}

#[test]
fn manual_entries_are_stamped_with_the_match_clock() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    r.tick();
    r.fly([0.0, 0.0, 0.6]);
    r.hold(2.0);
    let t = r.m.time();
    let ruling = ManualEntry {
        id: "ruling".into(),
        drone: Some(1),
        task: Some("phase_1".into()),
        value: Some(1),
        outcome: None,
        note: Some("edge of the keyhole, higher value (3.1.1.3)".into()),
    };
    r.m.manual_entry(&ruling).unwrap();
    assert_eq!(r.total(), 10);
    let ev = r.m.scorer().events().last().unwrap().clone();
    assert!((ev.t - t).abs() < 1e-9, "{} vs {t}", ev.t);
    assert_eq!(ev.kind, EventKind::Manual);
    // unknown ids are refused with the reason
    let bad = ManualEntry {
        id: "pizza".into(),
        drone: None,
        task: None,
        value: None,
        outcome: None,
        note: None,
    };
    assert!(r.m.manual_entry(&bad).unwrap_err().contains("pizza"));
    // a red card zeroes the match
    let red = ManualEntry {
        id: "red_card".into(),
        ..bad
    };
    r.m.manual_entry(&red).unwrap();
    assert_eq!(r.total(), 0);
}

#[test]
fn a_grounded_drone_scores_nothing_more() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    r.tick();
    r.m.manual_entry(&ManualEntry {
        id: "grounded".into(),
        drone: Some(1),
        task: None,
        value: None,
        outcome: None,
        note: None,
    })
    .unwrap();
    r.fly([0.0, 0.0, 0.6]);
    r.land(2.0, 0.0);
    r.m.stop(&[r.now]);
    assert_eq!(r.total(), 0);
}

#[test]
fn resets_only_where_the_rules_allow_them_and_the_timer_runs_on() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    r.tick();
    assert!(r.m.reset_drone(0).is_err(), "no resets in solo piloting");

    let mut r = Run::new("fast-track-solo-autonomous.json");
    r.m.start(&MatchOptions {
        countdown_s: Some(0.0),
        ..MatchOptions::default()
    });
    r.tick();
    r.fly([0.0, 0.0, 0.6]);
    r.fly([2.0, 0.0, 0.6]);
    assert_eq!(r.total(), 10, "take off + red arch");
    let t = r.m.time();
    // back to the start (a teleport for the scorer)
    r.m.reset_drone(0).unwrap();
    r.now = rest(0.0, 0.0);
    r.tick();
    assert!(r.m.time() > t, "the timer keeps running");
    assert_eq!(r.total(), 10, "the points stay");
    assert_eq!(
        r.events(EventKind::Notice).last().unwrap(),
        "reset to the start"
    );
    // through the arch again: the cap is 2 per match
    r.fly([0.0, 0.0, 0.6]);
    r.fly([2.0, 0.0, 0.6]);
    assert_eq!(r.m.scorer().tally().count("arch_red"), 2);
    assert_eq!(r.m.scorer().tally().count("takeoff"), 1, "take off once");
    assert_eq!(r.total(), 15);
}

#[test]
fn the_same_ticks_give_the_same_match() {
    let fly = || {
        let mut r = Run::new("fast-track-solo-autonomous.json");
        r.m.start(&MatchOptions::default());
        r.hold(3.0);
        r.fly([0.0, 0.0, 0.6]);
        r.fly([2.0, 0.0, 0.6]);
        r.land(2.0, 0.0);
        r.m.stop(&[r.now]);
        r.m.state()
    };
    let (a, b) = (fly(), fly());
    assert_eq!(a, b);
    assert!(a.events.len() >= 4);
}

#[test]
fn the_state_carries_everything_and_survives_json() {
    let mut r = Run::new("fast-track-solo-piloting.json");
    r.m.start(&MatchOptions::default());
    r.hold(3.5);
    r.fly([0.0, 0.0, 0.6]);
    let st = r.m.state();
    assert_eq!(st.phase, MatchPhase::Running);
    assert_eq!(st.mission, "solo_piloting");
    assert_eq!(st.length, 60.0);
    assert!(st.time > 0.5 && (st.time + st.time_left - 60.0).abs() < 1e-9);
    assert_eq!(st.score.total, 5);
    assert!(st.progress.iter().any(|p| p.task == "phase_1"));
    assert!(!st.timeline.is_empty());
    assert_eq!(st.result, None, "official missions have no drill result");
    assert!(
        st.missing_triggers
            .iter()
            .any(|t| t == "keyhole_green.through")
    );
    let text = serde_json::to_string(&st).unwrap();
    let back: MatchState = serde_json::from_str(&text).unwrap();
    assert_eq!(back, st);
    // the revision moves with events, not with the clock
    let rev = r.m.revision();
    r.hold(0.5);
    assert_eq!(r.m.revision(), rev);
    r.land(2.0, 0.0);
    r.fly([0.0, 0.0, 0.6]);
    assert_ne!(r.m.revision(), rev);
}
