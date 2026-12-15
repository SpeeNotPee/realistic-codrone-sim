//! the physics thread: owns every drone's `Sim` and steps them at a fixed
//! 1 kHz locked to the wall clock. it sleeps until the next tick and catches
//! up when it's late, never waits on io: commands come in through a std
//! channel and the latest snapshot goes out through a mutex, copied once per
//! tick. firmware notices are logged to stderr once per kind and counted.
//!
//! time scale (pause and slow motion, spec "Time"): at scale s the thread
//! runs 1000 s ticks per wall second, still one 1 ms tick at a time, so the
//! physics stays identical. 0 = paused: no ticks, but messages (reset,
//! battery, environment) are still handled and published. changing the
//! scale re-bases the wall clock lock, so nothing is caught up afterwards.
//! scripts and the radio link keep wall time; slow motion is for pilots.
//!
//! courses (M5): with a course set, the thread also runs its match every
//! tick (`course::CourseRun`), on sim time, so pausing and slow motion
//! follow. the match state is published when it changes, its clock every
//! tick, the game pieces at about 60 Hz.

use crate::course::{CourseRun, CourseSetup};
use courses::matchflow::{MatchOptions, MatchPhase, MatchState};
use courses::scoring::ManualEntry;
use sim_core::clock::DT;
use sim_core::{
    ColorClass, Command, Environment, Notice, PieceSetup, PiecesSnapshot, Profile, Sim, Snapshot,
    Wall, World,
};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// further behind the wall clock than this and the backlog is dropped
/// instead of replayed (the machine stalled, e.g. a suspended laptop)
const MAX_LAG: Duration = Duration::from_millis(250);
const PERCENT: f64 = 100.0;
/// while paused the thread looks for messages and a new scale this often
const PAUSE_POLL: Duration = Duration::from_millis(2);
/// step cost average: each new tick moves the mean this share of the way
const STEP_COST_SMOOTHING: f64 = 1.0 / 64.0;
/// the game pieces' poses are published every this many ticks (about 60 Hz)
const PIECES_PUBLISH_TICKS: u32 = 16;
/// slowest and fastest time scale accepted (0 = paused is separate)
pub const TIME_SCALE_RANGE: (f64, f64) = (0.01, 4.0);

/// something for the physics thread to do. `drone` is an index (id - 1)
#[derive(Debug)]
pub enum PhysicsMsg {
    Command {
        drone: usize,
        command: Command,
    },
    /// a fresh landed drone at the origin with a full battery (walls stay)
    Reset {
        drone: usize,
    },
    /// battery state of charge, 0..100 %
    SetBattery {
        drone: usize,
        percent: f64,
    },
    AddWallAhead {
        drone: usize,
        distance: f64,
        reply: Sender<Wall>,
    },
    ClearWalls {
        drone: Option<usize>,
    },
    /// a new environment for every drone (and for drones reset later). boxed,
    /// the M4 groups make Environment much bigger than the other messages
    SetEnvironment(Box<Environment>),
    /// a new world (walls, boxes, nets) for every drone; kept over resets
    SetWorld(Box<World>),
    /// the colour card under one drone (None = the bare floor)
    SetFloorColor {
        drone: usize,
        color: Option<ColorClass>,
    },
    /// a course (M5): its world for every drone, the game pieces for the
    /// first, the drones on their starts and a new match in setup. None =
    /// no course (the world stays)
    SetCourse(Option<Box<CourseSetup>>),
    /// replies once everything sent before it is handled and published, so
    /// a reader sees it right away (set_course, clear_course)
    Sync(Sender<()>),
    /// drones to their starts (unless told not to), then the countdown
    MatchStart(MatchOptions),
    /// a running match ends now (landing judged), a countdown goes back
    MatchStop,
    /// a referee's call
    Manual {
        entry: ManualEntry,
        reply: Sender<Result<(), String>>,
    },
    /// a visual observer loads a ball (the first drone's pieces)
    LoadBall {
        station: u8,
        reply: Sender<bool>,
    },
    /// a drone back on its start spot, the match told (solo autonomous resets)
    ResetToStart {
        drone: usize,
        reply: Sender<Result<(), String>>,
    },
}

/// what the other threads can read
#[derive(Debug)]
pub struct PhysicsShared {
    pub snapshots: Vec<Mutex<Snapshot>>,
    pub ticks: AtomicU64,
    /// times the backlog was dropped (see MAX_LAG)
    pub lag_resets: AtomicU64,
    /// firmware notices per kind, all drones
    pub notices: Mutex<BTreeMap<String, u64>>,
    /// f64 bits of the time scale, 1.0 = wall clock, 0 = paused
    time_scale: AtomicU64,
    /// smoothed cost of one tick (all drones), ns. 0 = no tick yet
    step_nanos: AtomicU64,
    /// the environment the drones fly in now
    pub environment: Mutex<Environment>,
    /// the first drone's world as of the last change (set_world, add_wall,
    /// clear_walls, floor colour)
    pub world: Mutex<World>,
    /// the match as of its last change, None without a course (M5). its
    /// clock fields are as of that change: `match_state` has the live ones
    pub match_state: Mutex<Option<MatchState>>,
    /// the match clock, every tick: f64 bits of time, time left, countdown
    /// left, and the phase
    match_clock: [AtomicU64; 4],
    /// where the first drone's game pieces are (about 60 Hz)
    pub pieces: Mutex<PiecesSnapshot>,
}

impl PhysicsShared {
    pub fn time_scale(&self) -> f64 {
        f64::from_bits(self.time_scale.load(Ordering::Relaxed))
    }

    /// 0 (or anything <= 0, or not a number) pauses; otherwise clamped to TIME_SCALE_RANGE
    pub fn set_time_scale(&self, scale: f64) {
        let s = if scale.is_finite() && scale > 0.0 {
            scale.clamp(TIME_SCALE_RANGE.0, TIME_SCALE_RANGE.1)
        } else {
            0.0
        };
        self.time_scale.store(s.to_bits(), Ordering::Relaxed);
    }

    /// the match with its live clock, None without a course
    pub fn match_state(&self) -> Option<MatchState> {
        let mut st = self.match_state.lock().ok()?.clone()?;
        let f = |i: usize| f64::from_bits(self.match_clock[i].load(Ordering::Relaxed));
        st.time = f(0);
        st.time_left = f(1);
        st.countdown_left = f(2);
        st.phase = match self.match_clock[3].load(Ordering::Relaxed) {
            1 => MatchPhase::Countdown,
            2 => MatchPhase::Running,
            3 => MatchPhase::Ended,
            _ => MatchPhase::Setup,
        };
        Some(st)
    }

    fn publish_clock(&self, run: &CourseRun) {
        let g = &run.game;
        let phase = match g.phase() {
            MatchPhase::Setup => 0,
            MatchPhase::Countdown => 1,
            MatchPhase::Running => 2,
            MatchPhase::Ended => 3,
        };
        let vals = [g.time(), g.time_left(), g.countdown_left()];
        for (slot, v) in self.match_clock.iter().zip(vals) {
            slot.store(v.to_bits(), Ordering::Relaxed);
        }
        self.match_clock[3].store(phase, Ordering::Relaxed);
    }

    /// recent mean cost of one physics tick, None before the first one
    pub fn step_time(&self) -> Option<Duration> {
        match self.step_nanos.load(Ordering::Relaxed) {
            0 => None,
            n => Some(Duration::from_nanos(n)),
        }
    }

    fn record_step(&self, cost: Duration) {
        let old = self.step_nanos.load(Ordering::Relaxed) as f64;
        let x = cost.as_nanos() as f64;
        let new = if old == 0.0 {
            x
        } else {
            old + (x - old) * STEP_COST_SMOOTHING
        };
        self.step_nanos
            .store((new.round() as u64).max(1), Ordering::Relaxed);
    }
}

/// one drone's sim plus what's needed to rebuild it
struct DroneSim {
    sim: Sim,
    seed: u64,
}

pub struct Physics {
    drones: Vec<DroneSim>,
    profile: Profile,
    env: Environment,
    /// a world changed since the last publish (Emulator::world reads it)
    world_changed: std::cell::Cell<bool>,
    /// the course and its match (M5)
    course: Option<CourseRun>,
    /// this tick's snapshots, one per drone (reused)
    snaps: Vec<Snapshot>,
    /// ticks since the pieces were last published
    pieces_age: u32,
    /// the course went away: publish no match (and no pieces)
    course_cleared: bool,
}

impl Physics {
    pub fn new(profile: &Profile, env: Environment, seeds: &[u64]) -> Physics {
        let drones = seeds
            .iter()
            .map(|&seed| DroneSim {
                sim: Sim::new(profile, env, seed),
                seed,
            })
            .collect();
        Physics {
            snaps: Vec::with_capacity(seeds.len()),
            drones,
            profile: profile.clone(),
            env,
            world_changed: std::cell::Cell::new(false),
            course: None,
            pieces_age: 0,
            course_cleared: false,
        }
    }

    pub fn shared(&self) -> PhysicsShared {
        PhysicsShared {
            snapshots: self
                .drones
                .iter()
                .map(|d| Mutex::new(d.sim.snapshot()))
                .collect(),
            ticks: AtomicU64::new(0),
            lag_resets: AtomicU64::new(0),
            notices: Mutex::new(BTreeMap::new()),
            time_scale: AtomicU64::new(1.0f64.to_bits()),
            step_nanos: AtomicU64::new(0),
            environment: Mutex::new(self.env),
            world: Mutex::new(
                self.drones
                    .first()
                    .map(|d| d.sim.world().clone())
                    .unwrap_or_default(),
            ),
            match_state: Mutex::new(None),
            match_clock: std::array::from_fn(|_| AtomicU64::new(0)),
            pieces: Mutex::new(PiecesSnapshot::default()),
        }
    }

    /// the match state after a change, and the clock
    fn publish_match(&mut self, shared: &PhysicsShared, force: bool) {
        let Some(run) = &mut self.course else {
            return;
        };
        shared.publish_clock(run);
        let rev = run.game.revision();
        if force || rev != run.published {
            run.published = rev;
            if let Ok(mut m) = shared.match_state.lock() {
                *m = Some(run.state());
            }
        }
    }

    fn publish_pieces(&mut self, shared: &PhysicsShared, force: bool) {
        self.pieces_age += 1;
        if !force && self.pieces_age < PIECES_PUBLISH_TICKS {
            return;
        }
        self.pieces_age = 0;
        let Some(d) = self.drones.first() else {
            return;
        };
        if !force && d.sim.pieces().is_empty() {
            return;
        }
        if let Ok(mut p) = shared.pieces.lock() {
            *p = d.sim.pieces().snapshot();
        }
    }

    fn snapshots(&self) -> Vec<Snapshot> {
        self.drones.iter().map(|d| d.sim.snapshot()).collect()
    }

    fn set_course(&mut self, setup: Option<Box<CourseSetup>>) {
        match setup {
            Some(setup) => {
                let run = CourseRun::new(setup);
                for (i, d) in self.drones.iter_mut().enumerate() {
                    d.sim.set_world(run.setup.world.clone());
                    // the field's pieces live with the first drone (M7: shared)
                    if i == 0 {
                        d.sim.set_pieces(&run.setup.pieces);
                    }
                    run.place(&mut d.sim, i, None);
                }
                self.course = Some(run);
            }
            None => {
                if self.course.take().is_some()
                    && let Some(d) = self.drones.first_mut()
                {
                    d.sim.set_pieces(&PieceSetup::default());
                }
                self.course_cleared = true;
            }
        }
        self.world_changed.set(true);
    }

    fn match_start(&mut self, options: &MatchOptions) {
        let Some(run) = &mut self.course else {
            return;
        };
        if options.place {
            for (i, d) in self.drones.iter_mut().enumerate() {
                run.place(&mut d.sim, i, options.battery);
            }
        } else if let Some(pct) = options.battery {
            for d in &mut self.drones {
                d.sim.set_battery_charge((pct / PERCENT).clamp(0.0, 1.0));
            }
        }
        run.start(options);
    }

    fn reset_to_start(&mut self, drone: usize) -> Result<(), String> {
        let Some(run) = &mut self.course else {
            return Err("no course is loaded".into());
        };
        let Some(d) = self.drones.get_mut(drone) else {
            return Err(format!("no drone {}", drone + 1));
        };
        run.game.reset_drone(drone)?;
        run.place(&mut d.sim, drone, None);
        Ok(())
    }

    /// publish the first drone's world after a change to any world
    fn publish_world(&self, shared: &PhysicsShared) {
        if !self.world_changed.replace(false) {
            return;
        }
        if let (Some(d), Ok(mut w)) = (self.drones.first(), shared.world.lock()) {
            *w = d.sim.world().clone();
        }
    }

    fn handle(&mut self, msg: PhysicsMsg) {
        match msg {
            PhysicsMsg::Command { drone, command } => {
                if let Some(d) = self.drones.get_mut(drone) {
                    d.sim.apply(command);
                }
            }
            PhysicsMsg::Reset { drone } => self.reset(drone),
            PhysicsMsg::SetBattery { drone, percent } => {
                if let Some(d) = self.drones.get_mut(drone) {
                    d.sim.set_battery_charge(percent / PERCENT);
                }
            }
            PhysicsMsg::AddWallAhead {
                drone,
                distance,
                reply,
            } => {
                if let Some(d) = self.drones.get_mut(drone) {
                    let _ = reply.send(d.sim.add_wall_ahead(distance));
                }
                self.world_changed.set(true);
            }
            PhysicsMsg::ClearWalls { drone } => {
                for (i, d) in self.drones.iter_mut().enumerate() {
                    if drone.is_none_or(|n| n == i) {
                        d.sim.clear_walls();
                    }
                }
                self.world_changed.set(true);
            }
            PhysicsMsg::SetWorld(world) => {
                for d in &mut self.drones {
                    d.sim.set_world((*world).clone());
                }
                self.world_changed.set(true);
            }
            PhysicsMsg::SetFloorColor { drone, color } => {
                if let Some(d) = self.drones.get_mut(drone) {
                    d.sim.set_floor_color(color);
                }
                self.world_changed.set(true);
            }
            PhysicsMsg::SetEnvironment(env) => {
                let env = *env;
                self.env = env;
                for d in &mut self.drones {
                    d.sim.set_environment(env);
                }
            }
            PhysicsMsg::SetCourse(setup) => self.set_course(setup),
            // drain() publishes before it answers; this is only a fallback
            PhysicsMsg::Sync(reply) => {
                let _ = reply.send(());
            }
            PhysicsMsg::MatchStart(options) => self.match_start(&options),
            PhysicsMsg::MatchStop => {
                let snaps = self.snapshots();
                if let Some(run) = &mut self.course {
                    run.game.stop(&snaps);
                }
            }
            PhysicsMsg::Manual { entry, reply } => {
                let r = match &mut self.course {
                    Some(run) => run.manual(&entry),
                    None => Err("no course is loaded".into()),
                };
                let _ = reply.send(r);
            }
            PhysicsMsg::LoadBall { station, reply } => {
                let ok = self
                    .drones
                    .first_mut()
                    .is_some_and(|d| d.sim.load_ball(station));
                let _ = reply.send(ok);
            }
            PhysicsMsg::ResetToStart { drone, reply } => {
                let _ = reply.send(self.reset_to_start(drone));
            }
        }
    }

    /// copy every drone's snapshot out without stepping (after messages
    /// handled while paused)
    fn publish(&mut self, shared: &PhysicsShared) {
        for (i, d) in self.drones.iter().enumerate() {
            if let Ok(mut s) = shared.snapshots[i].lock() {
                *s = d.sim.snapshot();
            }
        }
        self.publish_world(shared);
        if self.course.is_some() {
            self.publish_match(shared, false);
            self.publish_pieces(shared, true);
        } else if std::mem::take(&mut self.course_cleared) {
            self.clear_published(shared);
        }
    }

    fn clear_published(&self, shared: &PhysicsShared) {
        if let Ok(mut m) = shared.match_state.lock() {
            *m = None;
        }
        if let Ok(mut p) = shared.pieces.lock() {
            *p = PiecesSnapshot::default();
        }
    }

    /// handle every queued message. false = the senders are gone
    fn drain(&mut self, rx: &Receiver<PhysicsMsg>, shared: &PhysicsShared) -> Option<usize> {
        let mut n = 0;
        loop {
            match rx.try_recv() {
                Ok(PhysicsMsg::Sync(reply)) => {
                    // whoever waits reads shared state next, so put it there first
                    self.publish(shared);
                    let _ = reply.send(());
                    n += 1;
                }
                Ok(msg) => {
                    self.handle(msg);
                    n += 1;
                }
                Err(TryRecvError::Empty) => return Some(n),
                Err(TryRecvError::Disconnected) => return None,
            }
        }
    }

    fn reset(&mut self, drone: usize) {
        let (profile, env) = (&self.profile, self.env);
        if let Some(d) = self.drones.get_mut(drone) {
            // the world (walls, boxes, nets, floor colour) stays
            let world = d.sim.world().clone();
            d.sim = Sim::new(profile, env, d.seed);
            d.sim.set_world(world);
            // with a course: fresh pieces and the drone on its start
            if let Some(run) = &self.course {
                if drone == 0 {
                    d.sim.set_pieces(&run.setup.pieces);
                }
                run.place(&mut d.sim, drone, None);
            }
        }
    }

    /// one tick for every drone, snapshots published, notices logged
    fn step(&mut self, shared: &PhysicsShared) {
        self.publish_world(shared);
        self.snaps.clear();
        for (i, d) in self.drones.iter_mut().enumerate() {
            d.sim.step();
            let snap = d.sim.snapshot();
            if let Ok(mut s) = shared.snapshots[i].lock() {
                *s = snap;
            }
            self.snaps.push(snap);
            for (tick, notice) in d.sim.drain_notices() {
                log_notice(shared, i, tick, notice);
            }
        }
        if let Some(run) = &mut self.course {
            run.step(&self.snaps);
            self.publish_match(shared, false);
            self.publish_pieces(shared, false);
        } else if std::mem::take(&mut self.course_cleared) {
            self.clear_published(shared);
        }
        shared.ticks.fetch_add(1, Ordering::Relaxed);
    }

    /// step until `stop` is set, locked to the wall clock (times the scale)
    pub fn run(mut self, shared: &PhysicsShared, rx: &Receiver<PhysicsMsg>, stop: &AtomicBool) {
        let mut base = Instant::now();
        let mut done: u32 = 0;
        let mut scale = shared.time_scale();
        while !stop.load(Ordering::Relaxed) {
            let s = shared.time_scale();
            if s != scale {
                // re-base: the new rate starts now, nothing is caught up
                scale = s;
                base = Instant::now();
                done = 0;
            }
            if scale <= 0.0 {
                match self.drain(rx, shared) {
                    None => return,
                    Some(0) => {}
                    Some(_) => self.publish(shared),
                }
                std::thread::sleep(PAUSE_POLL);
                continue;
            }
            let due = base + Duration::from_secs_f64(DT * f64::from(done) / scale);
            let now = Instant::now();
            if now < due {
                // sleep, not recv_timeout: timed channel waits round up to the ~15.6 ms
                // timer tick on windows, thread::sleep uses a high resolution timer.
                // commands only take effect on the next tick anyway
                std::thread::sleep(due - now);
                continue;
            }
            if self.drain(rx, shared).is_none() {
                return;
            }
            let started = Instant::now();
            self.step(shared);
            shared.record_step(started.elapsed());
            done += 1;
            if now - due > MAX_LAG {
                shared.lag_resets.fetch_add(1, Ordering::Relaxed);
                eprintln!(
                    "[device-emulator] physics fell {:?} behind the wall clock, skipping ahead",
                    now - due
                );
                base = Instant::now();
                done = 0;
            }
            if done == u32::MAX {
                base += Duration::from_secs_f64(DT * f64::from(done) / scale);
                done = 0;
            }
        }
    }
}

fn log_notice(shared: &PhysicsShared, drone: usize, tick: u64, notice: Notice) {
    let key = match notice {
        Notice::NotEmulated(what) => format!("{what} is not emulated"),
        Notice::Ignored { command, state } => format!("{command} ignored in {state:?}"),
    };
    let Ok(mut notices) = shared.notices.lock() else {
        return;
    };
    let n = notices.entry(key.clone()).or_default();
    *n += 1;
    if *n == 1 {
        let t = tick as f64 * DT;
        eprintln!(
            "[device-emulator] drone {} t={t:.3}s: {key} (logged once, counted)",
            drone + 1
        );
    }
}

/// start the physics thread
pub fn spawn(
    physics: Physics,
    shared: Arc<PhysicsShared>,
    rx: Receiver<PhysicsMsg>,
    stop: Arc<AtomicBool>,
) -> std::io::Result<std::thread::JoinHandle<()>> {
    std::thread::Builder::new()
        .name("physics".into())
        .spawn(move || physics.run(&shared, &rx, &stop))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::FlightState;
    use std::sync::mpsc;

    fn start() -> (
        Arc<PhysicsShared>,
        Sender<PhysicsMsg>,
        Arc<AtomicBool>,
        std::thread::JoinHandle<()>,
    ) {
        let p = Physics::new(&Profile::cde_default(), Environment::ideal(), &[1, 2]);
        let shared = Arc::new(p.shared());
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let h = spawn(p, shared.clone(), rx, stop.clone()).unwrap();
        (shared, tx, stop, h)
    }

    #[test]
    fn runs_at_wall_clock_speed() {
        let (shared, _tx, stop, h) = start();
        let t0 = Instant::now();
        std::thread::sleep(Duration::from_millis(300));
        let ticks = shared.ticks.load(Ordering::Relaxed);
        let wall = t0.elapsed().as_secs_f64();
        stop.store(true, Ordering::Relaxed);
        h.join().unwrap();
        let sim_time = shared.snapshots[0].lock().unwrap().time;
        println!("{ticks} ticks in {wall:.3} s wall, sim time {sim_time:.3} s");
        assert!(
            (ticks as f64 / 1000.0 - wall).abs() < 0.03,
            "{ticks} ticks in {wall} s"
        );
    }

    #[test]
    fn commands_reach_only_their_drone() {
        let (shared, tx, stop, h) = start();
        tx.send(PhysicsMsg::Command {
            drone: 1,
            command: Command::TakeOff,
        })
        .unwrap();
        std::thread::sleep(Duration::from_millis(800));
        let a = shared.snapshots[0].lock().unwrap().flight_state;
        let b = shared.snapshots[1].lock().unwrap().flight_state;
        assert_eq!(a, FlightState::Ready);
        assert_ne!(b, FlightState::Ready);
        tx.send(PhysicsMsg::Reset { drone: 1 }).unwrap();
        tx.send(PhysicsMsg::SetBattery {
            drone: 0,
            percent: 30.0,
        })
        .unwrap();
        std::thread::sleep(Duration::from_millis(20));
        let b = *shared.snapshots[1].lock().unwrap();
        let a = *shared.snapshots[0].lock().unwrap();
        stop.store(true, Ordering::Relaxed);
        h.join().unwrap();
        assert_eq!(b.flight_state, FlightState::Ready);
        assert!(b.tick < 100, "reset starts the clock again");
        assert!(
            (a.battery.percent - 30.0).abs() < 1.0,
            "{}",
            a.battery.percent
        );
    }

    #[test]
    fn half_speed_runs_half_the_ticks_and_pause_stops_them() {
        let (shared, tx, stop, h) = start();
        shared.set_time_scale(0.5);
        std::thread::sleep(Duration::from_millis(20));
        let t0 = Instant::now();
        let k0 = shared.ticks.load(Ordering::Relaxed);
        std::thread::sleep(Duration::from_millis(400));
        let k1 = shared.ticks.load(Ordering::Relaxed);
        let wall = t0.elapsed().as_secs_f64();
        let rate = (k1 - k0) as f64 / wall;
        assert!((rate - 500.0).abs() < 40.0, "{rate} ticks/s at 0.5x");

        shared.set_time_scale(0.0);
        assert_eq!(shared.time_scale(), 0.0);
        std::thread::sleep(Duration::from_millis(20));
        let p0 = shared.ticks.load(Ordering::Relaxed);
        tx.send(PhysicsMsg::SetBattery {
            drone: 0,
            percent: 40.0,
        })
        .unwrap();
        std::thread::sleep(Duration::from_millis(100));
        let p1 = shared.ticks.load(Ordering::Relaxed);
        assert_eq!(p0, p1, "no ticks while paused");
        let pct = shared.snapshots[0].lock().unwrap().battery.percent;
        assert!(
            (pct - 40.0).abs() < 1.0,
            "messages still apply while paused: {pct}"
        );

        // back to 1x: no burst to catch up the paused time
        shared.set_time_scale(1.0);
        std::thread::sleep(Duration::from_millis(200));
        let p2 = shared.ticks.load(Ordering::Relaxed);
        assert!(p2 - p1 < 260, "{} ticks in 200 ms after unpausing", p2 - p1);
        assert!(
            shared
                .step_time()
                .is_some_and(|d| d < Duration::from_millis(5))
        );
        stop.store(true, Ordering::Relaxed);
        h.join().unwrap();
    }

    #[test]
    fn time_scale_is_clamped_and_bad_values_pause() {
        let p = Physics::new(&Profile::cde_default(), Environment::ideal(), &[1]);
        let s = p.shared();
        assert_eq!(s.time_scale(), 1.0);
        assert_eq!(s.step_time(), None);
        s.set_time_scale(0.25);
        assert_eq!(s.time_scale(), 0.25);
        s.set_time_scale(100.0);
        assert_eq!(s.time_scale(), TIME_SCALE_RANGE.1);
        s.set_time_scale(f64::NAN);
        assert_eq!(s.time_scale(), 0.0);
        s.set_time_scale(-1.0);
        assert_eq!(s.time_scale(), 0.0);
    }

    #[test]
    fn a_new_environment_reaches_every_drone_and_later_resets() {
        let (shared, tx, stop, h) = start();
        let thin = Environment::isa(2500.0);
        tx.send(PhysicsMsg::SetEnvironment(Box::new(thin))).unwrap();
        std::thread::sleep(Duration::from_millis(30));
        let a = shared.snapshots[0].lock().unwrap().air_density;
        let b = shared.snapshots[1].lock().unwrap().air_density;
        tx.send(PhysicsMsg::Reset { drone: 1 }).unwrap();
        std::thread::sleep(Duration::from_millis(30));
        let after_reset = shared.snapshots[1].lock().unwrap().air_density;
        stop.store(true, Ordering::Relaxed);
        h.join().unwrap();
        for d in [a, b, after_reset] {
            assert!((d - thin.air_density()).abs() < 1e-9, "{d}");
        }
    }

    #[test]
    fn walls_survive_a_reset() {
        let (shared, tx, stop, h) = start();
        let (rtx, rrx) = mpsc::channel();
        tx.send(PhysicsMsg::AddWallAhead {
            drone: 0,
            distance: 0.8,
            reply: rtx,
        })
        .unwrap();
        rrx.recv_timeout(Duration::from_secs(1)).unwrap();
        tx.send(PhysicsMsg::Reset { drone: 0 }).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        let r = shared.snapshots[0].lock().unwrap().front_range;
        tx.send(PhysicsMsg::ClearWalls { drone: None }).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        let cleared = shared.snapshots[0].lock().unwrap().front_range;
        stop.store(true, Ordering::Relaxed);
        h.join().unwrap();
        assert!((r.unwrap() - 0.8).abs() < 1e-6, "{r:?}");
        assert_eq!(cleared, None);
    }
}
