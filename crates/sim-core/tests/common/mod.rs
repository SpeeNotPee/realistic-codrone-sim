//! helpers shared by the sim-core integration tests

#![allow(dead_code)]

use sim_core::clock::DT;
use sim_core::{Command, Environment, FlightState, Profile, Sim, Snapshot, Sticks};

pub fn profile() -> Profile {
    Profile::cde_default()
}

pub fn ideal() -> Sim {
    Sim::new(&profile(), Environment::ideal(), 1)
}

/// step until `done` holds or `max_s` passes; returns the seconds it took
pub fn run_until(
    sim: &mut Sim,
    max_s: f64,
    mut done: impl FnMut(&Snapshot) -> bool,
) -> Option<f64> {
    let start = sim.tick();
    let max = (max_s / DT).round() as u64;
    while sim.tick() - start < max {
        sim.step();
        if done(&sim.snapshot()) {
            return Some((sim.tick() - start) as f64 * DT);
        }
    }
    None
}

/// take off and wait until Flight plus `settle_s`
pub fn take_off(sim: &mut Sim, settle_s: f64) {
    sim.apply(Command::TakeOff);
    run_until(sim, 10.0, |s| s.flight_state == FlightState::Flight).expect("reaches Flight");
    sim.run_for(settle_s);
}

/// step for `seconds`, collecting a snapshot every tick
pub fn record(sim: &mut Sim, seconds: f64) -> Vec<Snapshot> {
    let n = (seconds / DT).round() as usize;
    (0..n)
        .map(|_| {
            sim.step();
            sim.snapshot()
        })
        .collect()
}

pub fn sticks(roll: f64, pitch: f64, yaw: f64, throttle: f64) -> Command {
    Command::Control(Sticks {
        roll,
        pitch,
        yaw,
        throttle,
    })
}

pub fn horizontal_speed(s: &Snapshot) -> f64 {
    s.truth.velocity.horizontal().norm()
}

pub fn mean(values: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = values.fold((0.0, 0usize), |(s, n), v| (s + v, n + 1));
    sum / n as f64
}

pub fn mean_motor_speed(trace: &[Snapshot]) -> f64 {
    mean(
        trace
            .iter()
            .map(|s| s.motor_speeds.iter().sum::<f64>() / 4.0),
    )
}
