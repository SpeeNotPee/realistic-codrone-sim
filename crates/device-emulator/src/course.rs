//! courses in the emulator (M5): what `Emulator::set_course` hands the
//! physics thread (the course world merged with the room, the game pieces,
//! the start spots, the rules and the scorer's view of the course) and the
//! match the physics thread runs every tick, so scoring is the same in the
//! app and headless.
//!
//! ```text
//! LoadedCourse --course_setup--> CourseSetup --PhysicsMsg::SetCourse--> CourseRun
//!                                                  (physics thread: Match::step per tick,
//!                                                   MatchState published on change)
//! ```

use crate::physics::{PhysicsMsg, PhysicsShared};
use crate::server::{DroneShared, lock};
use courses::matchflow::{Match, MatchOptions, MatchPhase, MatchState};
use courses::scoring::engine::bounding_radius;
use courses::scoring::{ManualEntry, Rules, ScorerSetup};
use courses::{ElementLibrary, LoadedCourse};
use sim_core::{PieceCounts, PieceSetup, PiecesSnapshot, Profile, Sim, Snapshot, World};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// how long a call waits for the physics thread (it answers within a tick,
/// also while paused)
const REPLY_TIMEOUT: Duration = Duration::from_secs(2);

/// where a drone starts a match, world frame, SI
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StartSpot {
    pub x: f64,
    pub y: f64,
    /// rad, left positive
    pub yaw: f64,
    /// starting charge, %; None = as it is
    pub battery: Option<f64>,
}

/// everything the physics thread needs for a course
#[derive(Clone, Debug)]
pub struct CourseSetup {
    /// the course's solids, patches and nets plus the room's
    pub world: World,
    pub pieces: PieceSetup,
    /// one per drone (drones without a start entry start at the origin)
    pub starts: Vec<StartSpot>,
    pub rules: Rules,
    pub scorer: ScorerSetup,
}

/// the room around the course: its walls, boxes, nets, solids and patches
/// go on top of the course's
pub fn merge_world(course: &World, room: &World) -> World {
    let mut w = course.clone();
    for x in room.walls() {
        w.add_wall(*x);
    }
    for x in room.boxes() {
        w.add_box(*x);
    }
    for x in room.nets() {
        w.add_net(*x);
    }
    for x in room.solids() {
        w.add_solid(*x);
    }
    for x in room.patches() {
        w.add_patch(*x);
    }
    w
}

/// a loaded course as the physics thread needs it, for `drones` drones
pub fn course_setup(
    course: &LoadedCourse,
    room: &World,
    profile: &Profile,
    drones: usize,
) -> CourseSetup {
    let world = merge_world(&courses::world::build_world(course), room);
    let pieces = courses::pieces::piece_setup(course);
    let triggers = courses::elements::course_triggers(course);
    let rules = course.rules.clone().unwrap_or_default();
    let u = course.course.meta.units;
    let starts = (1..=drones)
        .map(|n| {
            course
                .course
                .start
                .iter()
                .find(|s| s.drone as usize == n)
                .map_or(
                    StartSpot {
                        x: 0.0,
                        y: 0.0,
                        yaw: 0.0,
                        battery: None,
                    },
                    |s| StartSpot {
                        x: u.length_si(s.pose.x),
                        y: u.length_si(s.pose.y),
                        yaw: u.angle_si(s.pose.yaw),
                        battery: s.battery,
                    },
                )
        })
        .collect();
    let scorer = ScorerSetup::from_course(
        course,
        triggers,
        drones,
        bounding_radius(profile),
        rules.engine.flight_zone_margin.value,
    );
    CourseSetup {
        world,
        pieces,
        starts,
        rules,
        scorer,
    }
}

/// the course and its match on the physics thread
#[derive(Debug)]
pub struct CourseRun {
    pub setup: Box<CourseSetup>,
    pub game: Match,
    /// revision of the last published state
    pub published: u64,
}

impl CourseRun {
    pub fn new(setup: Box<CourseSetup>) -> CourseRun {
        let game = Match::new(setup.rules.clone(), setup.scorer.clone());
        CourseRun {
            setup,
            game,
            published: u64::MAX,
        }
    }

    /// one physics tick with every drone's snapshot (drone order)
    pub fn step(&mut self, snaps: &[Snapshot]) {
        let pieces = snaps.first().map_or(PieceCounts::default(), |s| s.pieces);
        self.game.step(snaps, &pieces);
    }

    /// the drone on its start spot (landed, motors off), battery as given
    pub fn place(&self, sim: &mut Sim, drone: usize, battery: Option<f64>) {
        if let Some(s) = self.setup.starts.get(drone) {
            sim.place(s.x, s.y, s.yaw);
            if let Some(pct) = battery.or(s.battery) {
                sim.set_battery_charge((pct / 100.0).clamp(0.0, 1.0));
            }
        }
    }

    pub fn start(&mut self, options: &MatchOptions) {
        self.game.start(options);
    }

    pub fn manual(&mut self, entry: &ManualEntry) -> Result<(), String> {
        self.game.manual_entry(entry)
    }

    pub fn state(&self) -> MatchState {
        self.game.state()
    }

    pub fn phase(&self) -> MatchPhase {
        self.game.phase()
    }
}

/// the course and match api the `Emulator` and the control port share
pub struct CourseHub {
    course: Mutex<Option<LoadedCourse>>,
    profile: Profile,
    drones: usize,
    physics: Arc<PhysicsShared>,
    /// the first drone's, for its physics channel
    sender: Arc<DroneShared>,
}

impl std::fmt::Debug for CourseHub {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CourseHub({} drones)", self.drones)
    }
}

impl CourseHub {
    pub fn new(
        profile: Profile,
        drones: usize,
        physics: Arc<PhysicsShared>,
        sender: Arc<DroneShared>,
    ) -> CourseHub {
        CourseHub {
            course: Mutex::new(None),
            profile,
            drones,
            physics,
            sender,
        }
    }

    fn send(&self, msg: PhysicsMsg) {
        self.sender.send_physics(msg);
    }

    /// wait until the physics thread handled and published everything sent
    /// so far. bounded, so a stalled or gone thread can't hang the caller
    fn sync(&self) {
        let (tx, rx) = mpsc::channel();
        self.send(PhysicsMsg::Sync(tx));
        let _ = rx.recv_timeout(REPLY_TIMEOUT);
    }

    /// the course's world plus the room for every drone, its game pieces,
    /// the drones on their starts and a new match in setup. kept over resets.
    /// returns once the physics thread has it (match_state is Some right away)
    pub fn set_course(&self, course: LoadedCourse, room: World) {
        let setup = course_setup(&course, &room, &self.profile, self.drones);
        *lock(&self.physics.world) = setup.world.clone();
        *lock(&self.course) = Some(course);
        self.send(PhysicsMsg::SetCourse(Some(Box::new(setup))));
        self.sync();
    }

    /// no course: no match and no pieces (the world stays until set_world).
    /// returns once the physics thread dropped it
    pub fn clear_course(&self) {
        *lock(&self.course) = None;
        self.send(PhysicsMsg::SetCourse(None));
        self.sync();
    }

    pub fn course(&self) -> Option<LoadedCourse> {
        lock(&self.course).clone()
    }

    pub fn match_start(&self, options: MatchOptions) {
        self.send(PhysicsMsg::MatchStart(options));
    }

    pub fn match_stop(&self) {
        self.send(PhysicsMsg::MatchStop);
    }

    /// the match with its live clock; None without a course (set_course and
    /// clear_course wait for the physics thread, so this follows them at once)
    pub fn try_match_state(&self) -> Option<MatchState> {
        self.physics.match_state()
    }

    /// the match with its live clock; an empty one without a course
    pub fn match_state(&self) -> MatchState {
        self.try_match_state()
            .unwrap_or_else(|| empty_state(self.drones))
    }

    pub fn manual_entry(&self, entry: ManualEntry) -> Result<(), String> {
        let (tx, rx) = mpsc::channel();
        self.send(PhysicsMsg::Manual { entry, reply: tx });
        rx.recv_timeout(REPLY_TIMEOUT)
            .map_err(|_| "the physics thread didn't answer".to_string())?
    }

    /// a visual observer puts a ball from a loading station (0-based) on its
    /// loading zone. false if it has none left (or there are no pieces)
    pub fn load_ball(&self, station: u8) -> bool {
        let (tx, rx) = mpsc::channel();
        self.send(PhysicsMsg::LoadBall { station, reply: tx });
        rx.recv_timeout(REPLY_TIMEOUT).unwrap_or(false)
    }

    /// where the game pieces are (about 60 Hz)
    pub fn pieces(&self) -> PiecesSnapshot {
        lock(&self.physics.pieces).clone()
    }

    /// the drone (0-based) back on its start spot, landed; the match timer
    /// keeps running. Err without a course or when the mission doesn't
    /// allow resets during a match
    pub fn reset_to_start(&self, drone: usize) -> Result<(), String> {
        let (tx, rx) = mpsc::channel();
        self.send(PhysicsMsg::ResetToStart { drone, reply: tx });
        rx.recv_timeout(REPLY_TIMEOUT)
            .map_err(|_| "the physics thread didn't answer".to_string())?
    }
}

/// the element library for course files: the bundled one, or while that
/// is still the empty placeholder (agent C lands the include), the
/// assets/courses/elements.json next to the course's folder or the
/// repo's. adapter: drop the fallback once bundled() is filled
pub fn element_library(course: Option<&std::path::Path>) -> ElementLibrary {
    let lib = ElementLibrary::bundled();
    if !lib.types.is_empty() {
        return lib;
    }
    let mut tries: Vec<std::path::PathBuf> = Vec::new();
    if let Some(p) = course {
        for dir in p.ancestors().skip(1) {
            tries.push(dir.join("elements.json"));
            tries.push(dir.join("assets/courses/elements.json"));
        }
    }
    tries.push(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/elements.json"),
    );
    tries
        .iter()
        .filter(|p| p.is_file())
        .find_map(|p| ElementLibrary::load(p).ok())
        .unwrap_or(lib)
}

/// the match state with no course loaded
pub fn empty_state(drones: usize) -> MatchState {
    let rules = Rules {
        name: "no course".into(),
        mission: String::new(),
        ..Rules::default()
    };
    let setup = ScorerSetup {
        drones,
        triggers: Vec::new(),
        elements: Vec::new(),
        element_types: Vec::new(),
        bounds: None,
        radius: 0.1,
    };
    Match::new(rules, setup).state()
}
