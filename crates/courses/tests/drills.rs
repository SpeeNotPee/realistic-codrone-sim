//! practice drills: every drill course and its rules load, cite their
//! assumptions and name triggers the course offers; each drill's scoring
//! against hand made snapshot sequences; and the official courses offer
//! every trigger their rules name.

use courses::matchflow::{EndReason, Match, MatchOptions, MatchPhase};
use courses::scoring::{
    Better, EventKind, ResultKind, Rules, Scorer, ScorerSetup, Stage, referenced_triggers,
};
use courses::triggers::{Aperture, Area, LandingSurface, Trigger, TriggerKind};
use courses::{CourseKind, ElementLibrary, LoadedCourse, Source};
use sim_core::clock::DT;
use sim_core::{Environment, FlightState, PieceCounts, Profile, Quat, Sim, Snapshot, Vec3};
use std::path::{Path, PathBuf};

const R: f64 = 0.1;

fn assets() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses")
}

fn drill_files() -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(assets().join("drills"))
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "json"))
        .collect();
    v.sort();
    v
}

fn rules(name: &str) -> Rules {
    Rules::load(&assets().join("rules").join(name)).unwrap()
}

/// the bundled library, or the assets file while bundled() is still empty
fn library() -> ElementLibrary {
    let lib = ElementLibrary::bundled();
    if lib.types.is_empty() {
        ElementLibrary::load(&assets().join("elements.json")).unwrap()
    } else {
        lib
    }
}

fn load(path: &Path) -> LoadedCourse {
    LoadedCourse::load(path, &library()).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

// ---------------------------------------------------------------- the files

#[test]
fn ten_drills_each_with_its_rules_and_a_main_result() {
    let files = drill_files();
    let names: Vec<String> = files
        .iter()
        .map(|p| p.file_stem().unwrap().to_string_lossy().into_owned())
        .collect();
    for want in [
        "hover-box",
        "nose-in-pirouette",
        "figure-eight",
        "gate-run",
        "precision-landing",
        "speed-level-run",
        "low-battery-run",
        "auto-move-and-land",
        "auto-wall-approach",
        "auto-color-route",
    ] {
        assert!(names.contains(&want.to_string()), "no drill {want}");
        let r = rules(&format!("drill-{want}.json"));
        let res = r
            .result
            .as_ref()
            .unwrap_or_else(|| panic!("{want}: no result"));
        match res.kind {
            ResultKind::Time => {
                assert_eq!(res.better, Better::Lower, "{want}");
                assert!(
                    !r.timing.end_when_done.is_empty(),
                    "{want}: a time needs an end"
                );
            }
            ResultKind::Score => assert_eq!(res.better, Better::Higher, "{want}"),
        }
        assert_eq!(r.mission, format!("drill_{}", want.replace('-', "_")));
        for t in &r.tasks {
            assert_eq!(t.source, Some(Source::Assumed), "{want}: {}", t.id);
            assert!(t.note.is_some(), "{want}: {} needs a note", t.id);
        }
        assert_eq!(r.timing.length.source, Some(Source::Assumed));
    }
}

#[test]
fn drill_courses_load_with_their_rules_and_mark_every_placement_assumed() {
    for path in drill_files() {
        let c = load(&path);
        let name = path.display();
        assert_eq!(c.course.meta.kind, CourseKind::Drill, "{name}");
        let r = c
            .rules
            .as_ref()
            .unwrap_or_else(|| panic!("{name}: no rules"));
        assert_eq!(c.course.meta.mission.as_deref(), Some(r.mission.as_str()));
        for e in &c.course.elements {
            assert_eq!(e.source, Some(Source::Assumed), "{name}: {}", e.id);
            assert!(e.note.is_some(), "{name}: {} needs a note", e.id);
        }
        for s in &c.course.start {
            assert_eq!(s.source, Some(Source::Assumed), "{name}");
        }
        // every trigger the rules name is there
        let offered: Vec<String> = courses::elements::course_triggers(&c)
            .into_iter()
            .map(|t| t.id)
            .collect();
        for t in referenced_triggers(r) {
            assert!(
                offered.contains(&t),
                "{name}: no trigger {t} in {offered:?}"
            );
        }
    }
    let low = load(&assets().join("drills/low-battery-run.json"));
    assert_eq!(low.course.start[0].battery, Some(30.0));
}

#[test]
fn the_official_courses_offer_every_trigger_their_rules_name() {
    for f in ["solo-piloting", "solo-autonomous", "alliance"] {
        let path = assets().join(format!("fast-track/{f}.json"));
        let c = load(&path);
        let r = c.rules.as_ref().expect("rules");
        let offered: Vec<String> = courses::elements::course_triggers(&c)
            .into_iter()
            .map(|t| t.id)
            .collect();
        for t in referenced_triggers(r) {
            assert!(offered.contains(&t), "{f}: no trigger {t}");
        }
        for e in courses::scoring::referenced_elements(r) {
            assert!(c.element(&e).is_some(), "{f}: no element {e}");
        }
        let setup = ScorerSetup::from_course(&c, courses::elements::course_triggers(&c), 1, R, 0.5);
        assert!(Scorer::new(r, setup).missing_triggers().is_empty());
    }
}

// ---------------------------------------------------------------- drill scoring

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

fn air(p: Vec3, yaw: f64, v: Vec3) -> Snapshot {
    let mut s = base();
    s.truth.position = p;
    s.truth.velocity = v;
    s.truth.attitude = Quat::from_euler(0.0, 0.0, yaw);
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

fn zone(id: &str, c: [f64; 3], half: [f64; 3]) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Zone {
            center: Vec3::new(c[0], c[1], c[2]),
            half: Vec3::new(half[0], half[1], half[2]),
            yaw: 0.0,
        },
    }
}

fn pad(id: &str, x: f64, y: f64, r: f64) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Landing {
            area: Area::Disc {
                center: Vec3::new(x, y, 0.0),
                radius: r,
            },
            z: 0.0,
            surface: LandingSurface::Pad,
        },
    }
}

fn card(id: &str, x: f64, y: f64) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Landing {
            area: Area::Rect {
                center: Vec3::new(x, y, 0.0),
                half: [0.15, 0.1],
                yaw: 0.0,
            },
            z: 0.0,
            surface: LandingSurface::Pad,
        },
    }
}

fn arch(id: &str, x: f64, y: f64) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Gate {
            center: Vec3::new(x, y, 0.0),
            normal: Vec3::X,
            up: Vec3::Z,
            aperture: Aperture::Arch {
                half_width: 0.76,
                height: 1.6,
            },
        },
    }
}

fn keyhole(id: &str, x: f64) -> Trigger {
    Trigger {
        id: id.into(),
        element: id.split('.').next().unwrap().into(),
        kind: TriggerKind::Gate {
            center: Vec3::new(x, 0.0, 1.0),
            normal: Vec3::X,
            up: Vec3::Z,
            aperture: Aperture::Circle { radius: 0.3 },
        },
    }
}

fn setup(triggers: Vec<Trigger>, elements: &[&str]) -> ScorerSetup {
    ScorerSetup {
        drones: 1,
        triggers,
        elements: elements.iter().map(|s| s.to_string()).collect(),
        element_types: elements.iter().map(|_| String::new()).collect(),
        bounds: None,
        radius: R,
    }
}

/// a drill match flown by hand, one drone
struct Drill {
    m: Match,
    now: Snapshot,
}

impl Drill {
    fn new(rules_file: &str, triggers: Vec<Trigger>, elements: &[&str]) -> Drill {
        let mut m = Match::new(rules(rules_file), setup(triggers, elements));
        m.start(&MatchOptions {
            countdown_s: Some(0.0),
            ..MatchOptions::default()
        });
        let mut d = Drill {
            m,
            now: rest(0.0, 0.0),
        };
        d.tick();
        d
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

    fn fly(&mut self, to: [f64; 3]) {
        let from = self.now.truth.position;
        let yaw = sim_core::frames::heading(self.now.truth.attitude);
        let to = Vec3::new(to[0], to[1], to[2]);
        let n = (((to - from).norm() / 0.002).ceil() as usize).max(1);
        let v = (to - from) / ((to - from).norm().max(1e-9)) * 2.0;
        let level = self.now.speed_level;
        for k in 1..=n {
            self.now = air(from + (to - from) * (k as f64 / n as f64), yaw, v);
            self.now.speed_level = level;
            self.tick();
        }
        self.now.truth.velocity = Vec3::ZERO;
    }

    fn turn_to(&mut self, yaw: f64) {
        let start = sim_core::frames::heading(self.now.truth.attitude);
        let p = self.now.truth.position;
        let n = 400;
        for k in 1..=n {
            let y = start + (yaw - start) * (k as f64 / n as f64);
            self.now = air(p, y, Vec3::ZERO);
            self.tick();
        }
    }

    /// down to just above the floor, then resting there
    fn land(&mut self, x: f64, y: f64) {
        self.fly([x, y, 0.08]);
        self.now = rest(x, y);
        self.hold(1.0);
    }

    fn count(&self, task: &str) -> u32 {
        self.m.scorer().tally().count(task)
    }
}

#[test]
fn hover_box_counts_seconds_of_the_longest_hold_and_ends_at_30() {
    let mut d = Drill::new(
        "drill-hover-box.json",
        vec![zone("box.zone", [1.5, 0.0, 1.0], [0.5, 0.5, 0.2])],
        &["box"],
    );
    d.fly([0.0, 0.0, 1.0]);
    d.fly([1.5, 0.0, 1.0]);
    d.hold(10.4);
    assert_eq!(d.count("hover"), 10);
    // out of the box (too high) and back: the best hold stays 10 until beaten
    d.fly([1.5, 0.0, 1.5]);
    d.fly([1.5, 0.0, 1.0]);
    d.hold(5.0);
    assert_eq!(d.count("hover"), 10);
    d.hold(26.0);
    assert_eq!(d.count("hover"), 30);
    assert_eq!(d.m.phase(), MatchPhase::Ended);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    let res = d.m.result().unwrap();
    assert_eq!(res.value, Some(30.0));
}

#[test]
fn nose_in_then_pirouette_gives_a_time() {
    let mut d = Drill::new(
        "drill-nose-in-pirouette.json",
        vec![zone("spot.zone", [1.5, 0.0, 1.0], [0.3, 0.3, 0.5])],
        &["spot"],
    );
    d.fly([0.0, 0.0, 1.0]);
    d.fly([1.5, 0.0, 1.0]);
    // a turn before the nose-in hold doesn't count
    d.turn_to(2.0 * std::f64::consts::PI);
    assert_eq!(d.count("pirouette"), 0);
    d.turn_to(std::f64::consts::PI);
    d.hold(9.0);
    assert_eq!(d.count("nose_in"), 0);
    d.hold(1.1);
    assert_eq!(d.count("nose_in"), 1);
    d.turn_to(3.2 * std::f64::consts::PI);
    assert_eq!(d.count("pirouette"), 1);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    let t = d.m.result().unwrap().value.unwrap();
    assert!(t > 10.0 && t < 30.0, "{t}");
}

#[test]
fn figure_eight_needs_both_arches_the_same_way_then_the_other_way() {
    let mut d = Drill::new(
        "drill-figure-eight.json",
        vec![
            arch("arch_a.under", 2.0, 1.2),
            arch("arch_b.under", 2.0, -1.2),
        ],
        &["arch_a", "arch_b"],
    );
    d.fly([0.0, 0.0, 0.8]);
    // an oval: A forward, B backward: not an eight
    for p in [
        [1.0, 1.2, 0.8],
        [3.0, 1.2, 0.8],
        [3.0, -1.2, 0.8],
        [1.0, -1.2, 0.8],
    ] {
        d.fly(p);
    }
    assert_eq!(d.count("eight_forward"), 0);
    // the eight: A forward, round, B forward, round, A forward
    for p in [
        [1.0, 1.2, 0.8],
        [3.0, 1.2, 0.8],
        [3.0, 2.5, 0.8],
        [1.0, 2.5, 0.8],
        [1.0, -1.2, 0.8],
        [3.0, -1.2, 0.8],
        [3.0, -2.5, 0.8],
        [1.0, -2.5, 0.8],
        [1.0, 1.2, 0.8],
        [3.0, 1.2, 0.8],
    ] {
        d.fly(p);
    }
    assert_eq!(d.count("eight_forward"), 1);
    // the other way round
    for p in [
        [3.0, 1.2, 0.8],
        [1.0, 1.2, 0.8],
        [1.0, 2.5, 0.8],
        [3.0, 2.5, 0.8],
        [3.0, -1.2, 0.8],
        [1.0, -1.2, 0.8],
        [1.0, -2.5, 0.8],
        [3.0, -2.5, 0.8],
        [3.0, 1.2, 0.8],
        [1.0, 1.2, 0.8],
    ] {
        d.fly(p);
    }
    assert_eq!(d.count("eight_reverse"), 1);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
}

fn gate_run_triggers() -> Vec<Trigger> {
    vec![
        arch("arch_1.under", 1.5, 0.0),
        keyhole("keyhole_1.through", 3.0),
        arch("arch_2.under", 4.5, 0.0),
        keyhole("keyhole_2.through", 6.0),
    ]
}

const GATES: [&str; 4] = ["arch_1", "keyhole_1", "arch_2", "keyhole_2"];

fn run_gates(d: &mut Drill) {
    d.fly([0.0, 0.0, 1.0]);
    d.fly([6.5, 0.0, 1.0]);
}

#[test]
fn gate_run_times_the_run() {
    let mut d = Drill::new("drill-gate-run.json", gate_run_triggers(), &GATES);
    d.hold(1.0);
    // the keyholes out of order first do nothing
    d.fly([0.0, 0.0, 1.0]);
    d.fly([0.0, 2.0, 1.0]);
    d.fly([2.0, 2.0, 1.0]);
    d.fly([2.0, 0.0, 1.0]);
    d.fly([3.5, 0.0, 1.0]);
    d.fly([3.5, 2.0, 1.0]);
    d.fly([0.0, 2.0, 1.0]);
    assert_eq!(d.count("gate_run"), 0);
    run_gates(&mut d);
    assert_eq!(d.count("gate_run"), 1);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    let v = d.m.result().unwrap().value.unwrap();
    assert!((v - d.m.time()).abs() < 1e-9 && v > 5.0, "{v}");
}

#[test]
fn speed_level_run_needs_each_level() {
    let mut d = Drill::new("drill-speed-level-run.json", gate_run_triggers(), &GATES);
    for level in [1, 3, 2] {
        d.now.speed_level = level;
        d.fly([0.0, 2.0, 1.0]);
        d.fly([-0.5, 0.0, 1.0]);
        run_gates(&mut d);
    }
    assert_eq!(d.count("run_s1"), 1);
    assert_eq!(d.count("run_s2"), 1);
    assert_eq!(d.count("run_s3"), 1);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    // a run that changes level half way counts for neither
    let mut d = Drill::new("drill-speed-level-run.json", gate_run_triggers(), &GATES);
    d.now.speed_level = 1;
    d.fly([0.0, 0.0, 1.0]);
    d.fly([3.5, 0.0, 1.0]);
    d.now.speed_level = 2;
    d.fly([6.5, 0.0, 1.0]);
    assert_eq!(d.count("run_s1") + d.count("run_s2"), 0);
}

#[test]
fn precision_landing_scores_each_pad_once_by_distance() {
    let mut d = Drill::new(
        "drill-precision-landing.json",
        vec![
            pad("pad_red.pad", 1.5, 0.8, 0.381),
            pad("pad_blue.pad", 1.5, -0.8, 0.381),
            pad("pad_far.pad", 3.0, 0.0, 0.381),
        ],
        &["pad_red", "pad_blue", "pad_far"],
    );
    d.fly([0.0, 0.0, 0.5]);
    d.fly([1.5, 0.8, 0.5]);
    d.land(1.5, 0.8);
    assert_eq!(d.count("precision"), 50, "dead centre");
    d.fly([1.5, 0.8, 0.5]);
    d.land(1.5, 0.8);
    assert_eq!(d.count("precision"), 50, "each pad once");
    d.fly([1.5, -0.6, 0.5]);
    d.land(1.5, -0.6);
    // 0.2 m off: 50 * (1 - 0.2 / 0.381) = 23.8 -> 24
    assert_eq!(d.count("precision"), 74);
    d.fly([3.3, 0.0, 0.5]);
    d.land(3.3, 0.0);
    assert_eq!(d.count("precision"), 74 + 11);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    assert_eq!(d.m.result().unwrap().value, Some(85.0));
}

#[test]
fn wall_approach_scores_the_stopping_distance_and_a_touch_scores_0() {
    let triggers = || vec![zone("approach.zone", [1.5, 0.0, 1.05], [0.5, 0.5, 0.95])];
    // stops with its front 5 cm from the wall face at x = 2.0
    let mut d = Drill::new(
        "drill-auto-wall-approach.json",
        triggers(),
        &["wall", "approach"],
    );
    d.fly([0.0, 0.0, 0.8]);
    d.fly([2.0 - R - 0.05, 0.0, 0.8]);
    d.hold(1.0);
    assert_eq!(d.count("stop"), 90, "100 * (1 - 0.05 / 0.5)");
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    // touching the wall first
    let mut d = Drill::new(
        "drill-auto-wall-approach.json",
        triggers(),
        &["wall", "approach"],
    );
    d.fly([0.0, 0.0, 0.8]);
    d.fly([2.0 - R, 0.0, 0.8]);
    d.now.contact.elements[0] = Some(0);
    d.tick();
    d.now.contact.elements[0] = None;
    d.fly([1.6, 0.0, 0.8]);
    d.hold(1.0);
    assert_eq!(d.count("stop"), 0);
    let ev =
        d.m.scorer()
            .events()
            .iter()
            .rev()
            .find(|e| e.task.as_deref() == Some("stop"))
            .unwrap();
    assert!(ev.note.contains("touched"), "{}", ev.note);
}

#[test]
fn colour_route_needs_the_cards_in_order() {
    let mut d = Drill::new(
        "drill-auto-color-route.json",
        vec![
            card("card_red.pad", 1.0, 0.0),
            card("card_green.pad", 2.0, 0.8),
            card("card_blue.pad", 3.0, 0.0),
        ],
        &["card_red", "card_green", "card_blue"],
    );
    for (x, y) in [(1.0, 0.0), (3.0, 0.0), (2.0, 0.8)] {
        d.fly([x, y, 0.5]);
        d.land(x, y);
    }
    assert_eq!(d.count("route"), 0, "red, blue, green");
    for (x, y) in [(1.0, 0.0), (2.0, 0.8), (3.0, 0.0)] {
        d.fly([x, y, 0.5]);
        d.land(x, y);
    }
    assert_eq!(d.count("route"), 1);
    assert_eq!(d.m.ended(), Some(EndReason::Done));
    let steps: Vec<_> =
        d.m.scorer()
            .events()
            .iter()
            .filter(|e| e.kind == EventKind::Step)
            .collect();
    assert!(steps.len() >= 2);
}

#[test]
fn move_and_land_through_the_scorer_alone() {
    let r = rules("drill-auto-move-and-land.json");
    let mut sc = Scorer::new(
        &r,
        setup(
            vec![
                arch("arch.under", 1.0, 0.0),
                pad("pad.pad", 2.0, 0.0, 0.381),
            ],
            &["arch", "pad"],
        ),
    );
    let pieces = PieceCounts::default();
    let mut t = 0.0;
    let mut feed = |sc: &mut Scorer, s: Snapshot| {
        t += DT;
        sc.step(Stage::Running, t, DT, &[s], &pieces);
    };
    feed(&mut sc, rest(0.0, 0.0));
    // up gently (a jump of over 0.5 m in a tick reads as a teleport)
    for k in 1..=600 {
        feed(
            &mut sc,
            air(Vec3::new(0.0, 0.0, k as f64 * 0.001), 0.0, Vec3::Z),
        );
    }
    for k in 0..=2500 {
        feed(
            &mut sc,
            air(Vec3::new(k as f64 * 0.001, 0.0, 0.6), 0.0, Vec3::X),
        );
    }
    for k in 0..=500 {
        feed(
            &mut sc,
            air(Vec3::new(2.5, 0.0, 0.6 - k as f64 * 0.001), 0.0, -Vec3::Z),
        );
    }
    for _ in 0..1000 {
        feed(&mut sc, rest(2.5, 0.0));
    }
    assert_eq!(sc.tally().count("takeoff"), 1);
    assert_eq!(sc.tally().count("arch"), 1);
    // 0.5 m off the centre is off the pad (beyond 0.381): nothing
    assert_eq!(sc.tally().count("land"), 0);
}

#[test]
fn the_flight_zone_of_a_course_without_a_perimeter_covers_its_starts() {
    let c = load(&assets().join("drills/gate-run.json"));
    let s = ScorerSetup::from_course(&c, Vec::new(), 1, R, 0.5);
    let b = s.bounds.expect("bounds from the elements");
    let start = &c.course.start[0].pose;
    let (x, y) = (start.x - b.center[0], start.y - b.center[1]);
    assert!(
        x.abs() <= b.half[0] - R && y.abs() <= b.half[1] - R,
        "{b:?}"
    );
}
