//! bench: microseconds per physics step for one drone, in hover and during a
//! position move. the spec's budget is 0.2 ms per step on a school laptop.
//!
//!   cargo run --release -p sim-core --example bench

use sim_core::clock::ticks;
use sim_core::{Command, Environment, FlightState, PositionMove, Profile, Sim};
use std::time::Instant;

/// steps timed per case
const STEPS: u64 = 200_000;
/// the spec's per step budget for one drone, microseconds
const BUDGET_US: f64 = 200.0;
/// a new move every this many seconds in the move case
const MOVE_RESTART_S: f64 = 10.0;

fn airborne(env: Environment) -> Sim {
    let mut sim = Sim::new(&Profile::cde_default(), env, 1);
    sim.apply(Command::TakeOff);
    while sim.snapshot().flight_state != FlightState::Flight {
        sim.step();
    }
    sim.run_for(2.0);
    sim
}

/// average microseconds per step over `STEPS` steps; `before` runs ahead of each
fn time_steps(sim: &mut Sim, mut before: impl FnMut(&mut Sim, u64)) -> f64 {
    let start = Instant::now();
    for i in 0..STEPS {
        before(sim, i);
        sim.step();
    }
    start.elapsed().as_secs_f64() * 1e6 / STEPS as f64
}

fn report(name: &str, us: f64) {
    println!(
        "{name:<28} {us:8.3} us/step  ({:.0}x real time, {:.2}% of the {BUDGET_US} us budget)",
        1000.0 / us,
        us / BUDGET_US * 100.0
    );
}

fn main() {
    if cfg!(debug_assertions) {
        println!("note: debug build, run with --release for real numbers");
    }
    let mut hover = airborne(Environment::ideal());
    report("hover, Ideal", time_steps(&mut hover, |_, _| {}));

    // a 10 m move at 0.5 m/s, turning, replaced by a fresh one every 10 s, so
    // every timed step is inside a move
    let mut moving = airborne(Environment::ideal());
    let leg = PositionMove {
        x: 10.0,
        speed: 0.5,
        heading_deg: 90.0,
        rotation_speed_deg: 10.0,
        ..PositionMove::default()
    };
    let every = ticks(MOVE_RESTART_S);
    let us = time_steps(&mut moving, |sim, i| {
        if i.is_multiple_of(every) {
            sim.apply(Command::PositionMove(leg));
        }
    });
    report("position move, Ideal", us);

    let mut real = airborne(Environment::standard());
    report("hover, Realistic", time_steps(&mut real, |_, _| {}));
}
