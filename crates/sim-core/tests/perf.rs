//! step cost check. timing asserts are flaky on shared ci machines, so this is
//! ignored by default and only means something in a release build:
//!   cargo test --release -p sim-core --test perf -- --ignored

use sim_core::{Command, Environment, FlightState, Profile, Sim};
use std::time::Instant;

/// spec budget: 0.2 ms per step for one drone on the school laptop
const BUDGET_S: f64 = 0.2e-3;
const STEPS: u32 = 100_000;

#[test]
#[ignore = "timing, release builds only"]
fn one_step_fits_the_budget_in_release() {
    if cfg!(debug_assertions) {
        eprintln!("skipped: debug build");
        return;
    }
    let mut sim = Sim::new(&Profile::cde_default(), Environment::standard(), 1);
    sim.apply(Command::TakeOff);
    while sim.snapshot().flight_state != FlightState::Flight {
        sim.step();
    }
    let start = Instant::now();
    for _ in 0..STEPS {
        sim.step();
    }
    let per_step = start.elapsed().as_secs_f64() / f64::from(STEPS);
    eprintln!("{:.3} us per step", per_step * 1e6);
    assert!(per_step < BUDGET_S);
}
