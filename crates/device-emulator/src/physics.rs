//! the physics thread: owns every drone's `Sim` and steps them at a fixed
//! 1 kHz locked to the wall clock. it sleeps until the next tick and catches
//! up when it's late, never waits on io: commands come in through a std
//! channel and the latest snapshot goes out through a mutex, copied once per
//! tick. firmware notices are logged to stderr once per kind and counted.

use sim_core::clock::DT;
use sim_core::{Command, Environment, Notice, Profile, Sim, Snapshot, Wall};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// further behind the wall clock than this and the backlog is dropped
/// instead of replayed (the machine stalled, e.g. a suspended laptop)
const MAX_LAG: Duration = Duration::from_millis(250);
const PERCENT: f64 = 100.0;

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
            drones,
            profile: profile.clone(),
            env,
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
            }
            PhysicsMsg::ClearWalls { drone } => {
                for (i, d) in self.drones.iter_mut().enumerate() {
                    if drone.is_none_or(|n| n == i) {
                        d.sim.clear_walls();
                    }
                }
            }
        }
    }

    fn reset(&mut self, drone: usize) {
        let (profile, env) = (&self.profile, self.env);
        if let Some(d) = self.drones.get_mut(drone) {
            let walls = d.sim.walls().to_vec();
            d.sim = Sim::new(profile, env, d.seed);
            for w in walls {
                d.sim.add_wall(w);
            }
        }
    }

    /// one tick for every drone, snapshots published, notices logged
    fn step(&mut self, shared: &PhysicsShared) {
        for (i, d) in self.drones.iter_mut().enumerate() {
            d.sim.step();
            let snap = d.sim.snapshot();
            if let Ok(mut s) = shared.snapshots[i].lock() {
                *s = snap;
            }
            for (tick, notice) in d.sim.drain_notices() {
                log_notice(shared, i, tick, notice);
            }
        }
        shared.ticks.fetch_add(1, Ordering::Relaxed);
    }

    /// step until `stop` is set, locked to the wall clock
    pub fn run(mut self, shared: &PhysicsShared, rx: &Receiver<PhysicsMsg>, stop: &AtomicBool) {
        let tick = Duration::from_secs_f64(DT);
        let mut base = Instant::now();
        let mut done: u32 = 0;
        while !stop.load(Ordering::Relaxed) {
            let due = base + tick * done;
            let now = Instant::now();
            if now < due {
                // sleep, not recv_timeout: timed channel waits round up to the ~15.6 ms
                // timer tick on windows, thread::sleep uses a high resolution timer.
                // commands only take effect on the next tick anyway
                std::thread::sleep(due - now);
                continue;
            }
            loop {
                match rx.try_recv() {
                    Ok(msg) => self.handle(msg),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return,
                }
            }
            self.step(shared);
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
                base += tick * done;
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
