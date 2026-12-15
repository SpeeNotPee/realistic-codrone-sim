//! replay speed bench (spec: replay of sim-core alone at least 100x real
//! time). run in release:
//!
//! ```text
//! cargo run --release -p calibration --example fit_bench [session dir...]
//! ```
//!
//! part 1 flies sim-core alone (takeoff, then 20 Hz centred Control packets)
//! in both realism modes. part 2 replays every flight phase of the given
//! session folders through `replay::replay` (sim-core plus the command
//! schedule and the telemetry replies), in both modes. it prints the
//! simulated seconds per wall second.

use calibration::fit::{FitJob, evaluate};
use calibration::replay::{PhasePlan, ReplayOptions, replay};
use calibration::session::Session;
use sim_core::{Command, Environment, Profile, Realism, Sim, Sticks};
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::time::Instant;

/// simulated time of the sim-core-only run, s
const BENCH_SECONDS: f64 = 120.0;
/// control packets every 50 ms, like the recorder's hover
const CONTROL_TICKS: u64 = 50;

fn sim_alone(realism: Realism) -> f64 {
    let profile = Profile::cde_default();
    let env = Environment {
        realism,
        ..Environment::standard()
    };
    let mut sim = Sim::new(&profile, env, 1);
    sim.apply(Command::TakeOff);
    let ticks = (BENCH_SECONDS * 1000.0) as u64;
    let start = Instant::now();
    for tick in 0..ticks {
        if tick % CONTROL_TICKS == 0 {
            sim.apply(Command::Control(Sticks::CENTRE));
        }
        sim.step();
    }
    BENCH_SECONDS / start.elapsed().as_secs_f64()
}

fn replays(dir: &Path) -> Result<(), String> {
    let session = Session::load(dir).map_err(|e| e.to_string())?;
    let profile = Profile::cde_default();
    let cancel = AtomicBool::new(false);
    for realism in [Realism::Ideal, Realism::Realistic] {
        let mut simulated = 0.0;
        let start = Instant::now();
        for phase in &session.meta.phases {
            let plan = PhasePlan::new(&session, &phase.id, &profile)?;
            if plan.real.iter().all(|t| t.rows.is_empty()) {
                continue;
            }
            let opts = ReplayOptions {
                realism,
                seed: 1,
                until: None,
            };
            replay(&profile, &plan, &opts, &cancel).map_err(|e| e.to_string())?;
            simulated += plan.t_end - plan.t0;
        }
        let wall = start.elapsed().as_secs_f64();
        println!(
            "replay {:?} {}: {simulated:.0} s of phases in {wall:.2} s = {:.0}x real time",
            realism,
            dir.display(),
            simulated / wall
        );
    }
    let job = FitJob::new(
        profile.clone(),
        sim_core::profile::DEFAULT_PROFILE_TOML.to_string(),
        vec![session],
    );
    let start = Instant::now();
    let r = evaluate(&job, &mut |_| {}, &cancel).map_err(|e| e.to_string())?;
    println!(
        "evaluate cde-default on {}: {:.2} s",
        dir.display(),
        start.elapsed().as_secs_f64()
    );
    for m in &r.metrics {
        println!(
            "  {:<22} {:>10} {:<4} target {} pass {:?} ({} segments)",
            m.id,
            m.value.map_or("-".into(), |v| format!("{v:.4}")),
            m.unit,
            m.target,
            m.pass,
            m.segments
        );
    }
    for w in &r.warnings {
        println!("  warning: {w}");
    }
    Ok(())
}

fn main() {
    for realism in [Realism::Ideal, Realism::Realistic] {
        println!(
            "sim-core alone {:?}: {:.0}x real time ({BENCH_SECONDS} s hover)",
            realism,
            sim_alone(realism)
        );
    }
    for arg in std::env::args().skip(1) {
        if let Err(e) = replays(Path::new(&arg)) {
            println!("{arg}: {e}");
        }
    }
}
