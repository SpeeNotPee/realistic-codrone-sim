//! scoring: the rules files, Rules::score (the calculator), and the engine
//! against hand made snapshot sequences on a hand made solo field (and an
//! alliance one), plus a real Sim flown through a gate.

use courses::scoring::{
    EventKind, ManualEntry, Rules, ScoreEvent, Scorer, ScorerSetup, Stage, Tally,
    referenced_triggers,
};
use courses::triggers::{Aperture, Area, LandingSurface, Trigger, TriggerKind};
use sim_core::clock::DT;
use sim_core::{
    Command, Environment, FlightState, PieceCounts, PositionMove, Profile, Sim, Snapshot, Vec3,
};
use std::path::PathBuf;

const R: f64 = 0.1;

fn rules_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/courses/rules")
        .join(name)
}

fn rules(name: &str) -> Rules {
    Rules::load(&rules_path(name)).unwrap()
}

// ---------------------------------------------------------------- the files

const OFFICIAL: [&str; 3] = [
    "fast-track-solo-piloting.json",
    "fast-track-solo-autonomous.json",
    "fast-track-alliance.json",
];

#[test]
fn every_rules_file_parses_round_trips_and_is_canonical() {
    let dir = rules_path("");
    let mut n = 0;
    for entry in std::fs::read_dir(&dir).unwrap() {
        let path = entry.unwrap().path();
        if path.extension().is_none_or(|e| e != "json") {
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap();
        let r = Rules::parse(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let again = Rules::parse(&r.to_json()).unwrap();
        assert_eq!(r, again, "{} round trip", path.display());
        assert_eq!(
            text,
            r.to_json(),
            "{} is not in canonical form",
            path.display()
        );
        n += 1;
    }
    assert!(n >= 13, "3 official + 10 drill rules files, found {n}");
}

#[test]
fn official_rules_cite_the_v1_2_manual_on_every_task() {
    for f in OFFICIAL {
        let r = rules(f);
        let m = &r.sources["manual"];
        assert_eq!(m.version.as_deref(), Some("1.2"), "{f}");
        assert_eq!(m.date.as_deref(), Some("2026-11-10"), "{f}");
        for t in &r.tasks {
            assert!(!t.cite.is_empty(), "{f}: task {} has no citation", t.id);
            assert!(t.cite.iter().all(|c| c.doc == "manual" && c.page >= 12));
        }
        for m in &r.manual {
            if r.mission != "drill" {
                assert!(
                    !m.cite.is_empty(),
                    "{f}: manual entry {} has no citation",
                    m.id
                );
            }
        }
        assert_eq!(r.timing.countdown.source, Some(courses::Source::Assumed));
        assert!(r.timing.countdown.note.is_some());
        assert_eq!(r.timing.length.source, Some(courses::Source::Official));
    }
}

#[test]
fn official_task_ids_and_lengths_match_the_contract() {
    let ids = |r: &Rules| r.tasks.iter().map(|t| t.id.clone()).collect::<Vec<_>>();
    let p = rules(OFFICIAL[0]);
    assert_eq!(p.mission, "solo_piloting");
    assert_eq!(p.length(), 60.0);
    assert_eq!(
        ids(&p),
        [
            "takeoff", "phase_1", "phase_2", "phase_3", "phase_4", "landing"
        ]
    );
    let a = rules(OFFICIAL[1]);
    assert_eq!(a.mission, "solo_autonomous");
    assert_eq!(a.length(), 180.0);
    assert!(a.timing.resets);
    assert_eq!(
        ids(&a),
        [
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
            "landing"
        ]
    );
    let t = rules(OFFICIAL[2]);
    assert_eq!(t.mission, "alliance");
    assert_eq!(t.length(), 90.0);
    assert_eq!(t.drones, 2);
    assert_eq!(
        ids(&t),
        [
            "goal_1",
            "goal_2",
            "goal_3",
            "goal_4",
            "goal_bonus",
            "scoring_zone",
            "bean_bag",
            "flight_path",
            "landing"
        ]
    );
    for (r, outcomes) in [
        (&p, vec!["bullseye", "cube", "pad"]),
        (&a, vec!["bullseye", "cube", "pad"]),
        (&t, vec!["small_cube", "large_cube"]),
    ] {
        let Some(courses::scoring::TaskKind::Landing(l)) = r.task("landing").map(|t| &t.kind)
        else {
            panic!("no landing task");
        };
        assert_eq!(
            l.options.iter().map(|o| o.id.as_str()).collect::<Vec<_>>(),
            outcomes
        );
        assert_eq!(l.none, "none");
    }
}

#[test]
fn referenced_triggers_name_the_pinned_elements() {
    let p = referenced_triggers(&rules(OFFICIAL[0]));
    for id in [
        "arch_red.under",
        "arch_blue.under",
        "keyhole_green.through",
        "keyhole_yellow.through",
        "keyhole_yellow.over",
        "cube_large.through",
        "spiral.mini_1",
        "spiral.mini_2",
        "spiral.mini_3",
        "tunnel.top",
        "tunnel.bottom",
        "landing_pad.pad",
        "landing_pad.bullseye",
        "cube_large.top",
        "cube_small.top",
    ] {
        assert!(p.contains(&id.to_string()), "{id} missing from {p:?}");
    }
    let mut sorted = p.clone();
    sorted.sort();
    sorted.dedup();
    assert_eq!(p, sorted, "sorted, no repeats");
    let t = referenced_triggers(&rules(OFFICIAL[2]));
    assert!(t.contains(&"cube_small_1.top".to_string()));
    assert!(t.contains(&"cube_large_1.top".to_string()));
}

#[test]
fn bad_rules_are_refused_with_the_reason() {
    let good = std::fs::read_to_string(rules_path(OFFICIAL[1])).unwrap();
    let bad = good.replace("\"event\": \"arch_red\"", "\"event\": \"arch_purple\"");
    let e = Rules::parse(&bad).unwrap_err();
    assert!(e.contains("arch_purple"), "{e}");
    let typo = good.replace("\"max_per_drone\"", "\"max_per_drnoe\"");
    assert!(Rules::parse(&typo).is_ok(), "no max_per_drone in this file");
    let unknown = good.replacen("\"points\": 5", "\"pionts\": 5", 1);
    let e = Rules::parse(&unknown).unwrap_err();
    assert!(e.contains("pionts"), "{e}");
}

// ---------------------------------------------------------------- the calculator

fn tally(counts: &[(&str, u32)], outcomes: &[(&str, &[&str])]) -> Tally {
    Tally {
        counts: counts.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
        outcomes: outcomes
            .iter()
            .map(|(k, v)| (k.to_string(), v.iter().map(|s| s.to_string()).collect()))
            .collect(),
    }
}

#[test]
fn solo_piloting_scores_like_the_table() {
    let r = rules(OFFICIAL[0]);
    assert_eq!(r.score(&Tally::default()).total, 0);
    let t = tally(
        &[
            ("takeoff", 1),
            ("phase_1", 2),
            ("phase_2", 2),
            ("phase_3", 1),
            ("phase_4", 1),
        ],
        &[("landing", &["bullseye"])],
    );
    // 5 + 2*5 + 2*10 + 15 + 10 + 15
    let b = r.score(&t);
    assert_eq!(b.total, 75);
    assert_eq!(b.lines.iter().map(|l| l.points).sum::<i64>(), 75);
    assert_eq!(b.points("phase_2"), 20);
    // take off counts once, landing once
    let t = tally(&[("takeoff", 3)], &[("landing", &["cube", "pad"])]);
    assert_eq!(r.score(&t).total, 5 + 10);
    let t = tally(&[], &[("landing", &["pad"])]);
    assert_eq!(r.score(&t).total, 5);
    let t = tally(&[], &[("landing", &["none"])]);
    assert_eq!(r.score(&t).total, 0);
}

#[test]
fn solo_autonomous_caps_every_task_at_two() {
    let r = rules(OFFICIAL[1]);
    let t = tally(
        &[
            ("takeoff", 1),
            ("arch_red", 3),
            ("arch_blue", 2),
            ("keyhole_green", 1),
            ("keyhole_yellow", 5),
            ("cube_large", 2),
            ("mini_keyhole_1", 2),
            ("mini_keyhole_2", 2),
            ("mini_keyhole_3", 4),
            ("spiral_bonus", 3),
            ("tunnel", 1),
        ],
        &[("landing", &["cube"])],
    );
    let expect = 5 + 2 * 5 + 2 * 5 + 10 + 2 * 20 + 2 * 25 + 6 * 15 + 2 * 10 + 15 + 10;
    assert_eq!(r.score(&t).total, expect);
}

#[test]
fn alliance_goal_bonus_caps_and_cube_landings() {
    let r = rules(OFFICIAL[2]);
    let t = tally(
        &[
            ("goal_1", 3),
            ("goal_2", 1),
            ("goal_3", 4),
            ("goal_4", 2),
            ("scoring_zone", 6),
            ("bean_bag", 3),
            ("flight_path", 2),
        ],
        &[("landing", &["small_cube", "large_cube"])],
    );
    // balls 10*2, bonus 5*1, zone 6, bean bags 2*10, paths 2*10, 20 + 15
    let b = r.score(&t);
    assert_eq!(b.points("goal_bonus"), 5);
    assert_eq!(b.points("bean_bag"), 20);
    assert_eq!(b.total, 20 + 5 + 6 + 20 + 20 + 35);
    // a goal with no balls: no bonus
    let t = tally(&[("goal_1", 3), ("goal_2", 3), ("goal_3", 3)], &[]);
    assert_eq!(r.score(&t).points("goal_bonus"), 0);
    let t = tally(
        &[
            ("goal_1", 10),
            ("goal_2", 10),
            ("goal_3", 10),
            ("goal_4", 10),
        ],
        &[],
    );
    assert_eq!(r.score(&t).points("goal_bonus"), 50, "example 4 of 5.1.2");
    // two drones on the small cube: one counts (5.1.6)
    let t = tally(&[], &[("landing", &["small_cube", "small_cube"])]);
    assert_eq!(r.score(&t).total, 20);
    let t = tally(&[], &[("landing", &["none", "large_cube"])]);
    assert_eq!(r.score(&t).total, 15);
}

#[test]
fn a_red_card_zeroes_the_score_and_the_lines_still_add_up() {
    let r = rules(OFFICIAL[0]);
    let t = tally(&[("takeoff", 1), ("phase_1", 1), ("red_card", 1)], &[]);
    let b = r.score(&t);
    assert_eq!(b.total, 0);
    assert_eq!(b.lines.iter().map(|l| l.points).sum::<i64>(), 0);
    assert_eq!(b.lines.last().unwrap().points, -10);
}

// ---------------------------------------------------------------- a hand made field

fn gate(id: &str, c: [f64; 3], n: Vec3, aperture: Aperture) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Gate {
            center: Vec3::new(c[0], c[1], c[2]),
            normal: n,
            up: if n.z.abs() > 0.5 { Vec3::X } else { Vec3::Z },
            aperture,
        },
    }
}

fn arch() -> Aperture {
    Aperture::Arch {
        half_width: 0.76,
        height: 1.6,
    }
}

fn over() -> Aperture {
    Aperture::Sector {
        inner: 0.38,
        outer: 0.99,
        from: -60f64.to_radians(),
        to: 60f64.to_radians(),
    }
}

fn landing(id: &str, area: Area, z: f64, surface: LandingSurface) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Landing { area, z, surface },
    }
}

/// along x: red arch 1, green keyhole 2.5 (1 m up), large cube 4, minis at
/// 6 / 6.5 / 7 (0.5 / 0.9 / 1.3 m up), blue arch 8, yellow keyhole 9.5,
/// tunnel 11 (0.72 to 1.2 m); the pad at (0, -1), the small cube at (12, 0)
fn solo_triggers() -> Vec<Trigger> {
    let mini = |n: usize, x: f64, z: f64| {
        gate(
            &format!("spiral.mini_{n}"),
            [x, 0.0, z],
            Vec3::X,
            Aperture::Circle { radius: 0.15 },
        )
    };
    vec![
        gate("arch_red.under", [1.0, 0.0, 0.0], Vec3::X, arch()),
        gate(
            "keyhole_green.through",
            [2.5, 0.0, 1.0],
            Vec3::X,
            Aperture::Circle { radius: 0.3 },
        ),
        gate("keyhole_green.over", [2.5, 0.0, 1.0], -Vec3::X, over()),
        Trigger {
            id: "cube_large.through".into(),
            element: "cube_large".into(),
            kind: TriggerKind::Volume {
                center: Vec3::new(4.0, 0.0, 0.254),
                half: Vec3::new(0.216, 0.216, 0.254),
                yaw: 0.0,
            },
        },
        landing(
            "cube_large.top",
            Area::Rect {
                center: Vec3::new(4.0, 0.0, 0.0),
                half: [0.216, 0.216],
                yaw: 0.0,
            },
            0.508,
            LandingSurface::CubeTop,
        ),
        mini(1, 6.0, 0.5),
        mini(2, 6.5, 0.9),
        mini(3, 7.0, 1.3),
        gate("arch_blue.under", [8.0, 0.0, 0.0], Vec3::X, arch()),
        gate(
            "keyhole_yellow.through",
            [9.5, 0.0, 1.0],
            Vec3::X,
            Aperture::Circle { radius: 0.3 },
        ),
        gate("keyhole_yellow.over", [9.5, 0.0, 1.0], -Vec3::X, over()),
        gate(
            "tunnel.top",
            [11.0, 0.0, 1.2],
            -Vec3::Z,
            Aperture::Circle { radius: 0.3 },
        ),
        gate(
            "tunnel.bottom",
            [11.0, 0.0, 0.72],
            -Vec3::Z,
            Aperture::Circle { radius: 0.3 },
        ),
        landing(
            "landing_pad.pad",
            Area::Disc {
                center: Vec3::new(0.0, -1.0, 0.0),
                radius: 0.381,
            },
            0.005,
            LandingSurface::Pad,
        ),
        landing(
            "landing_pad.bullseye",
            Area::Disc {
                center: Vec3::new(0.0, -1.0, 0.0),
                radius: 0.127,
            },
            0.005,
            LandingSurface::Bullseye,
        ),
        landing(
            "cube_small.top",
            Area::Rect {
                center: Vec3::new(12.0, 0.0, 0.0),
                half: [0.15, 0.15],
                yaw: 0.0,
            },
            0.33,
            LandingSurface::CubeTop,
        ),
    ]
}

const SOLO_ELEMENTS: [&str; 9] = [
    "arch_red",
    "keyhole_green",
    "cube_large",
    "spiral",
    "arch_blue",
    "keyhole_yellow",
    "tunnel",
    "landing_pad",
    "cube_small",
];

fn setup(triggers: Vec<Trigger>, elements: &[&str], drones: usize) -> ScorerSetup {
    ScorerSetup {
        drones,
        triggers,
        elements: elements.iter().map(|s| s.to_string()).collect(),
        element_types: elements
            .iter()
            .map(|s| {
                s.trim_end_matches(|c: char| c.is_ascii_digit() || c == '_')
                    .to_string()
            })
            .collect(),
        bounds: None,
        radius: R,
    }
}

/// a scorer and a clock, flown by hand
struct Run {
    sc: Scorer,
    t: f64,
    base: Snapshot,
    /// one drone's current state
    now: Vec<Snapshot>,
    stage: Stage,
    pieces: PieceCounts,
}

fn base() -> Snapshot {
    Sim::new(profile(), Environment::ideal(), 1).snapshot()
}

/// the default profile (parsed once: it is a toml file)
fn profile() -> &'static Profile {
    static P: std::sync::OnceLock<Profile> = std::sync::OnceLock::new();
    P.get_or_init(Profile::cde_default)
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

fn in_air(b: &Snapshot, p: Vec3) -> Snapshot {
    let mut s = *b;
    s.truth.position = p;
    s.truth.velocity = Vec3::new(0.5, 0.0, 0.0);
    s.flight_state = FlightState::Flight;
    s.on_ground = false;
    s.contact.floor = false;
    s.contact.feet_down = [false; 4];
    s.contact.support = None;
    s.contact.feet = feet(p, p.z - 0.02);
    s
}

/// resting level on a surface `z` high at (x, y)
fn resting(b: &Snapshot, x: f64, y: f64, z: f64) -> Snapshot {
    let cg = profile().airframe.cg_height;
    let mut s = *b;
    s.truth.position = Vec3::new(x, y, z + cg);
    s.truth.velocity = Vec3::ZERO;
    s.flight_state = FlightState::Ready;
    s.on_ground = true;
    s.contact.floor = z < 0.01;
    s.contact.feet_down = [true; 4];
    s.contact.feet = feet(s.truth.position, z);
    s
}

impl Run {
    fn new(rules: &Rules, setup: ScorerSetup) -> Run {
        let b = base();
        let n = setup.drones;
        let mut r = Run {
            sc: Scorer::new(rules, setup),
            t: 0.0,
            now: vec![resting(&b, 0.0, 0.0, 0.0); n],
            base: b,
            stage: Stage::Running,
            pieces: PieceCounts::default(),
        };
        // the scorer sees the drones on the ground first, as in a match
        r.tick();
        r
    }

    fn solo(name: &str) -> Run {
        Run::new(&rules(name), setup(solo_triggers(), &SOLO_ELEMENTS, 1))
    }

    fn tick(&mut self) {
        self.t += DT;
        let (stage, t, pieces) = (self.stage, self.t, self.pieces);
        self.sc.step(stage, t, DT, &self.now, &pieces);
    }

    fn hold(&mut self, seconds: f64) {
        for _ in 0..(seconds / DT).round() as usize {
            self.tick();
        }
    }

    fn set(&mut self, drone: usize, s: Snapshot) {
        self.now[drone] = s;
        self.tick();
    }

    /// fly drone 0 in a straight line at 1 m/s
    fn fly(&mut self, to: [f64; 3]) {
        self.fly_drone(0, to);
    }

    fn fly_drone(&mut self, drone: usize, to: [f64; 3]) {
        let from = self.now[drone].truth.position;
        let to = Vec3::new(to[0], to[1], to[2]);
        let n = (((to - from).norm() / 0.001).ceil() as usize).max(1);
        for k in 1..=n {
            let p = from + (to - from) * (k as f64 / n as f64);
            let mut s = in_air(&self.base, p);
            s.truth.velocity = (to - from) / ((to - from).norm().max(1e-9));
            s.speed_level = self.now[drone].speed_level;
            self.now[drone] = s;
            self.tick();
        }
    }

    fn path(&mut self, points: &[[f64; 3]]) {
        for p in points {
            self.fly(*p);
        }
    }

    fn take_off(&mut self) {
        let p = self.now[0].truth.position;
        self.fly([p.x, p.y, 0.5]);
    }

    fn land(&mut self, drone: usize, x: f64, y: f64, z: f64) {
        let b = self.base;
        self.set(drone, resting(&b, x, y, z));
        self.hold(1.0);
    }

    fn count(&self, task: &str) -> u32 {
        self.sc.tally().count(task)
    }

    fn total(&self) -> i64 {
        self.sc.breakdown().total
    }

    fn events(&self, kind: EventKind) -> Vec<&ScoreEvent> {
        self.sc.events().iter().filter(|e| e.kind == kind).collect()
    }

    fn finish(&mut self) {
        let (t, now) = (self.t, self.now.clone());
        self.sc.finish(t, &now);
        self.stage = Stage::After;
    }
}

// paths over the hand made solo field
const PHASE_1: [[f64; 3]; 6] = [
    [0.0, 0.0, 0.5],
    [1.5, 0.0, 0.5],
    [2.0, 0.0, 1.0],
    [3.0, 0.0, 1.0],
    [3.4, 0.0, 0.25],
    [4.6, 0.0, 0.25],
];
const PHASE_2: [[f64; 3]; 7] = [
    [5.5, 0.0, 0.25],
    [5.5, 0.0, 0.5],
    [6.25, 0.0, 0.5],
    [6.25, 0.0, 0.9],
    [6.75, 0.0, 0.9],
    [6.75, 0.0, 1.3],
    [7.3, 0.0, 1.3],
];
const PHASE_3: [[f64; 3]; 9] = [
    [7.3, 0.0, 1.0],
    [8.6, 0.0, 1.0],
    [10.0, 0.0, 1.0],
    [10.0, 0.0, 1.6],
    [9.0, 0.0, 1.6],
    [9.0, 0.0, 1.0],
    [10.2, 0.0, 1.0],
    [11.0, 0.0, 1.5],
    [11.0, 0.0, 0.4],
];
const PHASE_3_BACK: [[f64; 3]; 2] = [[11.0, 0.0, 0.2], [7.5, 0.0, 0.2]];
const PHASE_4: [[f64; 3]; 7] = [
    [5.5, 0.0, 0.2],
    [5.5, 0.0, 0.5],
    [6.25, 0.0, 0.5],
    [6.25, 0.0, 0.9],
    [6.75, 0.0, 0.9],
    [6.75, 0.0, 1.3],
    [7.3, 0.0, 1.3],
];
/// back to the start over the red arch (3.3.4)
const OVER_RED: [[f64; 3]; 3] = [[7.3, 0.0, 2.2], [0.5, 0.0, 2.2], [0.0, 0.0, 0.5]];

#[test]
fn a_gate_counts_only_forward_inside_and_once_fully_through() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    assert_eq!(r.count("takeoff"), 1);
    // centre crosses, but the drone stops with part of it still under the arch
    r.fly([1.0 + R * 0.5, 0.0, 0.5]);
    r.hold(0.5);
    assert_eq!(r.count("arch_red"), 0, "part of the drone is still under");
    r.fly([1.0 + R * 1.2, 0.0, 0.5]);
    assert_eq!(r.count("arch_red"), 1);
    // backwards does not count
    r.fly([0.5, 0.0, 0.5]);
    assert_eq!(r.count("arch_red"), 1);
    // beside the arch does not count
    r.path(&[[0.5, 1.2, 0.5], [1.5, 1.2, 0.5]]);
    assert_eq!(r.count("arch_red"), 1);
    // in and back out the same side does not count
    r.path(&[[1.5, 0.0, 0.5], [0.95, 0.0, 0.5], [1.5, 0.0, 0.5]]);
    assert_eq!(r.count("arch_red"), 1);
    r.path(&[[0.5, 0.0, 0.5], [1.5, 0.0, 0.5]]);
    assert_eq!(r.count("arch_red"), 2);
    assert_eq!(r.total(), 5 + 10);
}

#[test]
fn takeoff_counts_once_after_the_timer_and_a_pre_start_lift_off_is_a_foul() {
    let mut r = Run::solo("fast-track-solo-piloting.json");
    r.stage = Stage::Pre;
    r.hold(0.1);
    r.fly([0.0, 0.0, 0.3]);
    assert_eq!(r.count("takeoff"), 0);
    assert_eq!(r.events(EventKind::Foul).len(), 1);
    r.land(0, 0.0, 0.0, 0.0);
    r.stage = Stage::Running;
    r.hold(0.1);
    r.take_off();
    r.land(0, 0.0, 0.0, 0.0);
    r.take_off();
    assert_eq!(r.count("takeoff"), 1);
    assert_eq!(r.total(), 5);
}

#[test]
fn the_large_cube_counts_in_by_any_side_and_out_by_another() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    // in -x, out +x
    r.path(&[[3.4, 0.0, 0.25], [4.6, 0.0, 0.25]]);
    assert_eq!(r.count("cube_large"), 1);
    // in +y, out -x
    r.path(&[[4.0, 0.6, 0.25], [4.0, 0.0, 0.25], [3.4, 0.0, 0.25]]);
    assert_eq!(r.count("cube_large"), 2);
    // in and out the same side: no
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    r.path(&[[3.4, 0.0, 0.25], [4.0, 0.0, 0.25], [3.4, 0.0, 0.25]]);
    assert_eq!(r.count("cube_large"), 0);
    // clipping a corner without all of the drone inside: no
    r.path(&[[3.79, 0.6, 0.25], [3.79, -0.6, 0.25]]);
    assert_eq!(r.count("cube_large"), 0);
}

#[test]
fn the_tunnel_counts_top_to_bottom_only() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    r.path(&[[11.0, 0.0, 1.5], [11.0, 0.0, 0.4]]);
    assert_eq!(r.count("tunnel"), 1);
    r.path(&[[11.0, 0.0, 1.5]]);
    assert_eq!(r.count("tunnel"), 1, "bottom to top");
    // in at the top, back out the top
    r.path(&[[11.0, 0.0, 0.9], [11.0, 0.0, 1.5]]);
    assert_eq!(r.count("tunnel"), 1);
}

#[test]
fn phases_count_in_order_and_the_path_repeats_after_flying_over_the_red_arch() {
    let mut r = Run::solo("fast-track-solo-piloting.json");
    r.take_off();
    r.path(&PHASE_1);
    assert_eq!(r.count("phase_1"), 1);
    r.path(&PHASE_2);
    assert_eq!(r.count("phase_2"), 1);
    r.path(&PHASE_3);
    assert_eq!(r.count("phase_3"), 0, "the blue arch back is still missing");
    r.path(&PHASE_3_BACK);
    assert_eq!(r.count("phase_3"), 1);
    r.path(&PHASE_4);
    assert_eq!(r.count("phase_4"), 1);
    assert_eq!(r.total(), 5 + 5 + 10 + 15 + 10);
    // phase 1 again without flying over the red arch: nothing
    r.path(&[
        [7.3, 0.0, 0.2],
        [7.3, 2.0, 0.2],
        [0.0, 2.0, 0.5],
        [0.0, 0.0, 0.5],
    ]);
    r.path(&PHASE_1);
    assert_eq!(r.count("phase_1"), 1, "the repeat starts over the red arch");
    // over the red arch, then the whole path again
    r.path(&[[4.6, 0.0, 2.2]]);
    r.path(&OVER_RED);
    r.path(&PHASE_1);
    assert_eq!(r.count("phase_1"), 2);
    r.path(&PHASE_2);
    assert_eq!(r.count("phase_2"), 2);
    let p = r.sc.progress();
    let row = p
        .iter()
        .find(|x| x.task == "phase_3" && x.drone == 1)
        .unwrap();
    assert!(row.active);
    assert_eq!(row.steps.len(), 6);
}

#[test]
fn a_skipped_step_spoils_its_phase_until_the_team_returns_to_it() {
    let mut r = Run::solo("fast-track-solo-piloting.json");
    r.take_off();
    // red arch, then past the green keyhole straight to the cube
    r.path(&[
        [0.0, 0.0, 0.5],
        [1.5, 0.0, 0.5],
        [3.4, 0.0, 0.25],
        [4.6, 0.0, 0.25],
    ]);
    assert_eq!(r.count("phase_1"), 0);
    let missed = r.events(EventKind::Missed);
    assert_eq!(missed.len(), 1, "{missed:?}");
    assert!(missed[0].note.contains("green"), "{}", missed[0].note);
    // the minis don't count while phase 1 waits for the green keyhole
    r.path(&PHASE_2);
    assert_eq!(r.count("phase_2"), 0);
    // back to the green keyhole, then the cube: phase 1 done, no points
    r.path(&[
        [7.3, 1.0, 1.0],
        [2.0, 1.0, 1.0],
        [2.0, 0.0, 1.0],
        [3.0, 0.0, 1.0],
        [3.4, 0.0, 0.25],
        [4.6, 0.0, 0.25],
    ]);
    assert_eq!(r.count("phase_1"), 0);
    assert_eq!(r.events(EventKind::Missed).len(), 2);
    // phase 2 earns points again
    r.path(&PHASE_2);
    assert_eq!(r.count("phase_2"), 1);
    assert_eq!(r.total(), 5 + 10);
}

#[test]
fn the_loop_needs_the_pass_over_the_top_between_10_and_2_o_clock() {
    let mut r = Run::solo("fast-track-solo-piloting.json");
    r.take_off();
    r.path(&PHASE_1);
    r.path(&PHASE_2);
    // blue arch, through yellow, back round the side (not over), through again
    r.path(&[
        [7.3, 0.0, 1.0],
        [8.6, 0.0, 1.0],
        [10.0, 0.0, 1.0],
        [10.0, 1.2, 1.0],
        [9.0, 1.2, 1.0],
        [9.0, 0.0, 1.0],
        [10.2, 0.0, 1.0],
    ]);
    let row = |r: &Run| {
        r.sc.progress()
            .into_iter()
            .find(|x| x.task == "phase_3")
            .unwrap()
    };
    assert_eq!(row(&r).done, 2, "waiting for the pass over the top");
    // over the top at 3 o'clock (beside the ring) does not count
    r.path(&[[10.2, -0.6, 1.0], [8.8, -0.6, 1.0]]);
    assert_eq!(row(&r).done, 2);
    // over at 12 o'clock does
    r.path(&[[10.0, 0.0, 1.6], [9.0, 0.0, 1.6]]);
    assert_eq!(row(&r).done, 3);
}

#[test]
fn the_spiral_bonus_needs_the_minis_in_order_with_nothing_between() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    r.path(&PHASE_2);
    assert_eq!(r.count("spiral_bonus"), 1);
    assert_eq!(r.count("mini_keyhole_1"), 1);
    // mini 1, then the blue arch (another scoring task), then minis 2 and 3
    r.path(&[
        [7.3, 0.0, 0.2],
        [5.5, 0.0, 0.2],
        [5.5, 0.0, 0.5],
        [6.25, 0.0, 0.5],
    ]);
    r.path(&[
        [6.25, 2.0, 0.5],
        [8.6, 2.0, 0.5],
        [7.5, 0.0, 1.0],
        [8.6, 0.0, 1.0],
    ]);
    assert_eq!(r.count("arch_blue"), 1);
    r.path(&[
        [8.6, 0.0, 0.2],
        [6.25, 0.0, 0.2],
        [6.25, 0.0, 0.9],
        [6.75, 0.0, 0.9],
    ]);
    r.path(&[[6.75, 0.0, 1.3], [7.3, 0.0, 1.3]]);
    assert_eq!(r.count("mini_keyhole_3"), 2);
    assert_eq!(r.count("spiral_bonus"), 1, "interrupted by the arch");
    assert_eq!(r.events(EventKind::Voided).len(), 1);
    // out of order (1 then 3) does not count either
    r.path(&[
        [7.3, 0.0, 0.2],
        [5.5, 0.0, 0.2],
        [5.5, 0.0, 0.5],
        [6.25, 0.0, 0.5],
    ]);
    r.path(&[
        [6.25, 1.0, 0.5],
        [6.75, 1.0, 1.3],
        [6.75, 0.0, 1.3],
        [7.3, 0.0, 1.3],
    ]);
    assert_eq!(r.count("spiral_bonus"), 1);
    // in order again: the second bonus
    r.path(&[[7.3, 0.0, 0.2]]);
    r.path(&PHASE_2);
    assert_eq!(r.count("spiral_bonus"), 2);
    // a third: over the cap, logged with 0 points
    r.path(&[[7.3, 0.0, 0.2]]);
    r.path(&PHASE_2);
    assert_eq!(r.sc.breakdown().points("spiral_bonus"), 20);
    assert_eq!(r.sc.breakdown().points("mini_keyhole_1"), 30);
    let last =
        r.sc.events()
            .iter()
            .rev()
            .find(|e| e.task.as_deref() == Some("spiral_bonus"))
            .unwrap();
    assert_eq!(last.points, 0);
}

#[test]
fn points_after_the_timer_do_not_count() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    r.finish();
    r.path(&[[1.5, 0.0, 0.5]]);
    assert_eq!(r.count("arch_red"), 0);
    let after = r.events(EventKind::After);
    assert_eq!(after.len(), 1);
    assert_eq!(after[0].points, 0);
    assert_eq!(r.total(), 5);
}

/// a landing case: name, how the drone ends up, the outcome
type LandingCase = (&'static str, Box<dyn Fn(&mut Run)>, &'static str);

#[test]
fn landing_outcomes_follow_3_1_12_to_3_1_15() {
    let cases: Vec<LandingCase> = vec![
        (
            "bullseye",
            Box::new(|r| r.land(0, 0.0, -1.0, 0.005)),
            "bullseye",
        ),
        ("pad", Box::new(|r| r.land(0, 0.2, -1.0, 0.005)), "pad"),
        (
            "on the line of the pad: a foot on the mat",
            Box::new(|r| r.land(0, 0.36, -1.0, 0.005)),
            "none",
        ),
        (
            "large cube top",
            Box::new(|r| r.land(0, 4.0, 0.0, 0.508)),
            "cube",
        ),
        (
            "small cube top",
            Box::new(|r| r.land(0, 12.1, 0.0, 0.33)),
            "cube",
        ),
        ("the floor", Box::new(|r| r.land(0, 2.0, 2.0, 0.0)), "none"),
        (
            "upside down on the pad",
            Box::new(|r| {
                r.land(0, 0.0, -1.0, 0.005);
                let mut s = r.now[0];
                s.truth.attitude = sim_core::Quat::from_euler(std::f64::consts::PI, 0.0, 0.0);
                r.set(0, s);
            }),
            "none",
        ),
        (
            "took off again after landing",
            Box::new(|r| {
                r.land(0, 0.0, -1.0, 0.005);
                r.fly([0.0, -1.0, 0.6]);
            }),
            "none",
        ),
        (
            "still coming down",
            Box::new(|r| {
                let mut s = in_air(&r.base, Vec3::new(0.0, -1.0, 0.04));
                s.flight_state = FlightState::Landing;
                r.set(0, s);
            }),
            "none",
        ),
    ];
    for (what, act, want) in cases {
        let mut r = Run::solo("fast-track-solo-piloting.json");
        r.take_off();
        act(&mut r);
        r.finish();
        let got = &r.sc.tally().outcomes["landing"];
        assert_eq!(got, &vec![want.to_string()], "{what}");
        let ev = r.events(EventKind::Landing);
        assert_eq!(ev.len(), 1, "{what}");
        let points = match want {
            "bullseye" => 15,
            "cube" => 10,
            "pad" => 5,
            _ => 0,
        };
        assert_eq!(r.total(), 5 + points, "{what}");
    }
}

#[test]
fn a_pad_landing_touching_another_element_is_not_a_pad_landing() {
    let mut r = Run::solo("fast-track-solo-piloting.json");
    r.take_off();
    r.land(0, 0.2, -1.0, 0.005);
    let mut s = r.now[0];
    s.contact.elements[0] = Some(0); // the red arch
    r.set(0, s);
    r.finish();
    assert_eq!(r.sc.tally().outcomes["landing"], vec!["none".to_string()]);
}

// ---------------------------------------------------------------- the alliance field

/// a loop: green keyhole at (0, 2), yellow at (-2, 2) passed going -x, blue
/// arch at x = -4 (pass +y), red arch at x = 3 (pass -y), cubes in corners
fn alliance_triggers() -> Vec<Trigger> {
    vec![
        gate(
            "keyhole_green.through",
            [0.0, 2.0, 1.0],
            -Vec3::X,
            Aperture::Circle { radius: 0.3 },
        ),
        gate(
            "keyhole_yellow.through",
            [-2.0, 2.0, 1.0],
            -Vec3::X,
            Aperture::Circle { radius: 0.3 },
        ),
        gate("arch_blue.under", [-4.0, 0.0, 0.0], -Vec3::Y, arch()),
        gate("arch_red.under", [3.0, 0.0, 0.0], Vec3::Y, arch()),
        landing(
            "cube_small_1.top",
            Area::Rect {
                center: Vec3::new(-5.5, -5.5, 0.0),
                half: [0.15, 0.15],
                yaw: 0.0,
            },
            0.33,
            LandingSurface::CubeTop,
        ),
        landing(
            "cube_large_1.top",
            Area::Rect {
                center: Vec3::new(5.5, -5.5, 0.0),
                half: [0.216, 0.216],
                yaw: 0.0,
            },
            0.508,
            LandingSurface::CubeTop,
        ),
    ]
}

const ALLIANCE_ELEMENTS: [&str; 10] = [
    "keyhole_green",
    "keyhole_yellow",
    "arch_blue",
    "arch_red",
    "cube_small_1",
    "cube_large_1",
    "goal_1",
    "goal_2",
    "goal_3",
    "goal_4",
];

fn alliance_run() -> Run {
    let mut s = setup(alliance_triggers(), &ALLIANCE_ELEMENTS, 2);
    s.element_types[6..]
        .iter_mut()
        .for_each(|t| *t = "goal".into());
    Run::new(&rules(OFFICIAL[2]), s)
}

/// the five steps: green, yellow (both going -x), blue arch going -y, round
/// to the red arch going +y, back under the blue arch going +y
const FLIGHT_PATH: [[f64; 3]; 9] = [
    [1.0, 2.0, 1.0],
    [-3.0, 2.0, 1.0],
    [-4.0, 1.0, 0.5],
    [-4.0, -1.0, 0.5],
    [3.0, -1.0, 0.5],
    [3.0, 1.0, 0.5],
    [3.0, 1.0, 2.0],
    [-4.0, -1.0, 2.0],
    [-4.0, 1.0, 0.5],
];

#[test]
fn the_flight_path_counts_only_in_the_last_30_s_once_per_drone() {
    let mut r = alliance_run();
    r.fly([1.0, 2.0, 1.0]);
    r.path(&FLIGHT_PATH);
    assert_eq!(r.count("flight_path"), 0, "before the final 30 s");
    r.hold(60.0 - r.t);
    r.fly([1.0, 2.0, 1.0]);
    r.path(&FLIGHT_PATH);
    assert_eq!(r.count("flight_path"), 1);
    r.fly([1.0, 2.0, 1.0]);
    r.path(&FLIGHT_PATH);
    assert_eq!(r.count("flight_path"), 1, "one per drone");
    // the other drone earns its own
    for p in [[1.0, 2.0, 1.0]].iter().chain(FLIGHT_PATH.iter()) {
        r.fly_drone(1, *p);
    }
    assert_eq!(r.count("flight_path"), 2);
    assert_eq!(r.total(), 20);
}

#[test]
fn a_deviation_in_order_direction_or_a_gate_touch_voids_the_attempt() {
    let start = |r: &mut Run| {
        r.hold(61.0);
        r.fly([1.0, 2.0, 1.0]);
    };
    // order: the red arch before the blue arch
    let mut r = alliance_run();
    start(&mut r);
    r.path(&FLIGHT_PATH[..2]);
    r.path(&[[3.0, 2.0, 0.5], [3.0, -1.0, 0.5], [3.0, 1.0, 0.5]]);
    r.path(&FLIGHT_PATH[2..]);
    assert_eq!(r.count("flight_path"), 0);
    assert!(!r.events(EventKind::Voided).is_empty());
    // direction: the green keyhole backwards in the middle
    let mut r = alliance_run();
    start(&mut r);
    r.path(&FLIGHT_PATH[..3]);
    r.path(&[[-1.0, 2.0, 1.0], [1.0, 2.0, 1.0], [-4.0, 1.0, 0.5]]);
    r.path(&FLIGHT_PATH[3..]);
    assert_eq!(r.count("flight_path"), 0);
    // touching the yellow keyhole while passing
    let mut r = alliance_run();
    start(&mut r);
    r.fly([-1.5, 2.0, 1.0]);
    let mut s = r.now[0];
    s.contact.elements[0] = Some(1);
    r.set(0, s);
    r.path(&FLIGHT_PATH[1..]);
    assert_eq!(r.count("flight_path"), 0);
    // and clean: counts
    let mut r = alliance_run();
    start(&mut r);
    r.path(&FLIGHT_PATH);
    assert_eq!(r.count("flight_path"), 1);
}

#[test]
fn one_drone_per_cube_the_first_to_land_counts() {
    let mut r = alliance_run();
    r.fly_drone(0, [-5.5, -5.5, 1.0]);
    r.fly_drone(1, [-5.4, -5.5, 1.0]);
    r.land(0, -5.5, -5.5, 0.33);
    r.land(1, -5.42, -5.5, 0.33);
    r.finish();
    assert_eq!(
        r.sc.tally().outcomes["landing"],
        vec!["small_cube".to_string(), "none".to_string()]
    );
    assert_eq!(r.total(), 20);
}

#[test]
fn piece_counts_feed_the_goals_the_bonus_and_freeze_at_the_end() {
    let mut r = alliance_run();
    r.pieces.goals[..4].copy_from_slice(&[3, 1, 2, 4]);
    r.pieces.goal_count = 4;
    r.pieces.scoring_zone = 5;
    r.pieces.bean_bags_cleared = 3;
    r.hold(0.01);
    assert_eq!(r.count("goal_1"), 3);
    assert_eq!(r.count("goal_4"), 4);
    assert_eq!(r.sc.breakdown().points("goal_bonus"), 5);
    assert_eq!(r.total(), 10 * 2 + 5 + 5 + 20);
    r.finish();
    r.pieces.goals[1] = 9;
    r.hold(0.01);
    assert_eq!(r.count("goal_2"), 1, "frozen when the timer reached 0");
}

// ---------------------------------------------------------------- notices, manual entries

#[test]
fn net_contact_out_of_bounds_and_crashes_are_notices() {
    let mut s = setup(solo_triggers(), &SOLO_ELEMENTS, 1);
    s.bounds = Some(courses::scoring::Bounds {
        center: [6.0, 0.0],
        half: [7.0, 3.0],
        yaw: 0.0,
        top: 3.0,
    });
    let mut r = Run::new(&rules(OFFICIAL[1]), s);
    r.take_off();
    r.fly([0.0, 4.0, 0.5]);
    r.fly([0.0, 2.0, 0.5]);
    r.fly([0.0, 2.0, 3.5]);
    let mut snap = r.now[0];
    snap.contact.net = true;
    r.set(0, snap);
    snap.contact.net = false;
    snap.contact.impact_speed = 3.0;
    r.set(0, snap);
    let notes: Vec<String> = r
        .events(EventKind::Notice)
        .iter()
        .map(|e| e.label.clone())
        .collect();
    assert_eq!(
        notes,
        ["out of bounds", "out of bounds", "net contact", "crash"],
        "{notes:?}"
    );
    assert_eq!(r.total(), 5, "notices score nothing");
}

#[test]
fn manual_entries_apply_with_their_time() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    let mut stamps = Vec::new();
    r.take_off();
    r.path(&[[1.5, 0.0, 0.5]]);
    assert_eq!(r.total(), 10);
    stamps.push(r.t);
    let entry = |id: &str| ManualEntry {
        id: id.into(),
        ..ManualEntry::default()
    };
    r.sc.manual(
        r.t,
        &ManualEntry {
            task: Some("keyhole_green".into()),
            value: Some(1),
            note: Some("edge of the ring, the referee's call".into()),
            ..entry("ruling")
        },
    )
    .unwrap();
    assert_eq!(r.total(), 20);
    assert!(r.sc.manual(r.t, &entry("no_such_button")).is_err());
    assert!(
        r.sc.manual(r.t, &entry("grounded")).is_err(),
        "needs a drone"
    );
    r.hold(0.5);
    stamps.push(r.t);
    r.sc.manual(
        r.t,
        &ManualEntry {
            drone: Some(1),
            ..entry("grounded")
        },
    )
    .unwrap();
    r.path(&[[0.5, 0.0, 0.5], [1.5, 0.0, 0.5]]);
    assert_eq!(
        r.count("arch_red"),
        1,
        "a grounded drone scores nothing more"
    );
    r.land(0, 0.0, -1.0, 0.005);
    r.finish();
    assert_eq!(r.sc.tally().outcomes["landing"], vec!["none".to_string()]);
    stamps.push(r.t);
    stamps.push(r.t);
    r.sc.manual(
        r.t,
        &ManualEntry {
            drone: Some(1),
            outcome: Some("pad".into()),
            ..entry("landing_ruling")
        },
    )
    .unwrap();
    assert_eq!(r.total(), 25);
    r.sc.manual(r.t, &entry("red_card")).unwrap();
    assert_eq!(r.total(), 0);
    let manual = r.events(EventKind::Manual);
    assert_eq!(manual.len(), 4);
    for (e, t) in manual.iter().zip(&stamps) {
        assert!((e.t - t).abs() < 1e-9, "{} at {} not {t}", e.label, e.t);
    }
    assert_eq!(r.sc.timeline().last().unwrap().total, 0);
}

#[test]
fn a_reset_ends_attempts_in_progress_but_keeps_the_points() {
    let mut r = Run::solo("fast-track-solo-autonomous.json");
    r.take_off();
    r.path(&[
        [0.0, 0.0, 0.5],
        [1.5, 0.0, 0.5],
        [5.5, 0.0, 0.5],
        [6.25, 0.0, 0.5],
    ]);
    assert_eq!(r.count("mini_keyhole_1"), 1);
    let t = r.t;
    r.sc.reset_drone(t, 0);
    let b = r.base;
    r.set(0, resting(&b, 0.0, 0.0, 0.0));
    r.take_off();
    r.path(&[
        [0.0, 2.0, 0.5],
        [6.25, 2.0, 0.2],
        [6.25, 0.0, 0.2],
        [6.25, 0.0, 0.9],
        [6.75, 0.0, 0.9],
        [6.75, 0.0, 1.3],
    ]);
    r.fly([7.3, 0.0, 1.3]);
    assert_eq!(r.count("mini_keyhole_3"), 1);
    assert_eq!(
        r.count("spiral_bonus"),
        0,
        "the reset ended the spiral attempt"
    );
    assert_eq!(r.count("arch_red"), 1);
    assert_eq!(r.count("takeoff"), 1);
}

// ---------------------------------------------------------------- determinism

#[test]
fn the_same_inputs_give_the_same_log() {
    let go = || {
        let mut r = Run::solo("fast-track-solo-piloting.json");
        r.take_off();
        r.path(&PHASE_1);
        r.path(&PHASE_2);
        r.land(0, 0.0, -1.0, 0.005);
        r.finish();
        (r.sc.events().to_vec(), r.sc.timeline().to_vec())
    };
    assert_eq!(go(), go());
}

// ---------------------------------------------------------------- a real sim

#[test]
fn a_real_sim_flies_through_a_gate_and_lands_on_a_pad() {
    let r = rules("drill-auto-move-and-land.json");
    let triggers = vec![
        gate("arch.under", [1.0, 0.0, 0.0], Vec3::X, arch()),
        landing(
            "pad.pad",
            Area::Disc {
                center: Vec3::new(2.0, 0.0, 0.0),
                radius: 0.381,
            },
            0.0,
            LandingSurface::Pad,
        ),
    ];
    let profile = Profile::cde_default();
    let mut s = setup(triggers, &["arch", "pad"], 1);
    s.radius = courses::scoring::engine::bounding_radius(&profile);
    let mut sc = Scorer::new(&r, s);
    let mut sim = Sim::new(&profile, Environment::ideal(), 7);
    let pieces = PieceCounts::default();
    let mut t = 0.0;
    let mut run = |sim: &mut Sim, sc: &mut Scorer, seconds: f64| {
        for _ in 0..(seconds / DT).round() as usize {
            sim.step();
            t += DT;
            sc.step(Stage::Running, t, DT, &[sim.snapshot()], &pieces);
        }
    };
    run(&mut sim, &mut sc, 0.2);
    sim.apply(Command::TakeOff);
    run(&mut sim, &mut sc, 4.0);
    sim.apply(Command::PositionMove(PositionMove {
        x: 2.0,
        y: 0.0,
        z: 0.0,
        speed: 0.5,
        heading_deg: 0.0,
        rotation_speed_deg: 0.0,
    }));
    run(&mut sim, &mut sc, 7.0);
    sim.apply(Command::Land);
    run(&mut sim, &mut sc, 6.0);
    let tally = sc.tally();
    assert_eq!(tally.count("takeoff"), 1, "{:?}", sc.events());
    assert_eq!(tally.count("arch"), 1, "{:?}", sc.events());
    let land = tally.count("land");
    assert!(land >= 45, "landed {land} of 50 points: {:?}", sc.events());
    assert_eq!(sc.breakdown().total, 5 + 10 + i64::from(land));
}
