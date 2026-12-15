//! recovery tests, the part 1 acceptance proxy: a session flown in the
//! simulator (L's synth, Realistic mode) with a "secret" profile is fitted
//! back starting from cde-default, and the fitted profile must meet the
//! spec targets on the held out segments.
//!
//! - `small_recovery` (always on, debug): pitch steps at three speed levels,
//!   yaw steps, turns and a hover; velocity and yaw groups
//! - `full_recovery` (`#[ignore]`, run in release, see docs/fitting.md):
//!   the whole bundled routine, one parameter per group perturbed by
//!   15-30 %, every group fitted
//!
//! tolerances, and why:
//! - trace groups (motor_thrust, velocity, yaw, drag) compare the Ideal
//!   replay with a Realistic flight. the gap is the flight's noise and drift
//!   (about 0.05 m/s and a few cm), unbiased but large next to what a 1 %
//!   parameter change does, so a few % is the honest tolerance: 5 % for the
//!   main loop parameters
//! - statistic groups estimate a noise level or a drift spread from a
//!   finite number of samples. the sensor noise uses thousands of samples
//!   (a few %), the drift spread about 20 landing points of a random walk
//!   (relative error about 1 / sqrt(2 x 20) = 16 % at 1 sigma), so 35 %
//! - battery capacity shows only through 1 % steps of the reported % over
//!   an 8 minute hover: 10 %

use calibration::Routine;
use calibration::fit::{FitJob, FitResult, profile_with, run};
use calibration::groups::GroupId;
use calibration::synth::{SynthOptions, synthesize};
use sim_core::profile::DEFAULT_PROFILE_TOML;
use sim_core::{Profile, Realism};
use std::sync::atomic::AtomicBool;
use std::time::Instant;

/// synth's seed (A) and the fit's (B), kept different on purpose
const SEED_A: u64 = 11;
const SEED_B: u64 = 7;

/// (key, index, secret value, relative tolerance)
type Secret = (&'static str, usize, f64, f64);

fn secret_profile(secrets: &[Secret]) -> Profile {
    let base = Profile::cde_default();
    let mut values: Vec<(String, Vec<f64>)> = Vec::new();
    for (key, index, value, _) in secrets {
        let mut v = values
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.clone())
            .unwrap_or_else(|| base.params[*key].value.clone());
        v[*index] = *value;
        values.retain(|(k, _)| k != key);
        values.push((key.to_string(), v));
    }
    profile_with(DEFAULT_PROFILE_TOML, &values).unwrap().1
}

fn fit(secret: &Profile, phases: &[&str], groups: Vec<GroupId>) -> (FitResult, f64, f64) {
    let routine = Routine::bundled();
    let opts = SynthOptions {
        realism: Realism::Realistic,
        seed: SEED_A,
        phases: phases.iter().map(|p| p.to_string()).collect(),
        ..SynthOptions::default()
    };
    let t = Instant::now();
    let session = synthesize(secret, &routine, &opts).unwrap();
    let synth_s = t.elapsed().as_secs_f64();
    let mut job = FitJob::new(
        Profile::cde_default(),
        DEFAULT_PROFILE_TOML.to_string(),
        vec![session],
    );
    job.groups = groups;
    job.seed = SEED_B;
    let t = Instant::now();
    let r = run(&job, &mut |_| {}, &AtomicBool::new(false)).unwrap();
    (r, synth_s, t.elapsed().as_secs_f64())
}

fn check(r: &FitResult, secrets: &[Secret], required: &[&str]) {
    let mut failures = Vec::new();
    for g in &r.groups {
        eprintln!(
            "{:?}: cost {:.4} -> {:.4}, {} iterations, converged {}, {} segments {}",
            g.group,
            g.cost_before,
            g.cost_after,
            g.iterations,
            g.converged,
            g.segments.len(),
            g.skipped.as_deref().unwrap_or("")
        );
    }
    for (key, index, value, tol) in secrets {
        let Some(p) = r.params.iter().find(|p| p.key == *key) else {
            failures.push(format!("{key} not fitted"));
            continue;
        };
        let got = p.after[*index];
        let err = (got - value).abs() / value.abs();
        eprintln!(
            "{key}[{index}]: start {} secret {value} fitted {got:.5} (sigma {:.5}) error {:.1} % (tolerance {:.0} %)",
            p.before[*index],
            p.sigma[*index],
            err * 100.0,
            tol * 100.0
        );
        if err > *tol {
            failures.push(format!(
                "{key}[{index}] {got} vs {value}: {:.1} %",
                err * 100.0
            ));
        }
    }
    for m in &r.metrics {
        eprintln!(
            "{}: {:?} {} (target {}) pass {:?}, {} segments",
            m.id, m.value, m.unit, m.target, m.pass, m.segments
        );
        if required.contains(&m.id.as_str()) && m.pass != Some(true) {
            failures.push(format!("{} {:?} misses {}", m.id, m.value, m.target));
        }
    }
    for w in &r.warnings {
        eprintln!("warning: {w}");
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn small_recovery() {
    let secrets: [Secret; 2] = [
        ("firmware.top_speed", 0, 2.0, 0.05),
        ("firmware.top_yaw_rate", 0, 225.0, 0.05),
    ];
    let secret = secret_profile(&secrets);
    let (r, synth_s, fit_s) = fit(
        &secret,
        &[
            "hover",
            "steps-s1-pitch",
            "steps-s2-pitch",
            "steps-s3-pitch",
            "steps-s2-yaw",
            "turns",
        ],
        vec![GroupId::Velocity, GroupId::Yaw],
    );
    eprintln!("small recovery: synth {synth_s:.1} s, fit {fit_s:.1} s");
    check(
        &r,
        &secrets,
        &["step_velocity_rmse", "hover_height_rmse", "turn_yaw_error"],
    );
}

#[test]
#[ignore = "about a minute in release: cargo test --release -p calibration --test recovery -- --ignored"]
fn full_recovery() {
    // one parameter per group, 15-30 % off the default
    let secrets: [Secret; 7] = [
        // motor_thrust: 1.0 -> 0.8 m/s (-20 %). the motor time constant
        // (30 ms) is the other candidate, but 20 Hz height telemetry barely
        // sees it: sigma about 40 % in a trial run, so it can't be checked
        ("firmware.top_climb_speed", 0, 0.8, 0.05),
        // velocity: 5.0 -> 4.0 1/s (-20 %). the loop gain shapes only the
        // first 0.2-0.3 s of each pulse, where stick_accel acts too, so it
        // gets 10 %
        ("firmware.velocity_gain", 0, 4.0, 0.10),
        // yaw: 180 -> 225 deg/s (+25 %)
        ("firmware.top_yaw_rate", 0, 225.0, 0.05),
        // drag: 1.0 -> 1.25 m/s2 (+25 %)
        ("firmware.brake_decel", 0, 1.25, 0.10),
        // drift: 0.04 -> 0.05 m/s (+25 %)
        ("sensors.flow_bias_spread", 0, 0.05, 0.35),
        // battery: 530 -> 430 mAh (-19 %)
        ("battery.capacity", 0, 430.0, 0.10),
        // sensor noise: 0.02 -> 0.025 m/s (+25 %)
        ("sensors.flow_noise", 0, 0.025, 0.10),
    ];
    let secret = secret_profile(&secrets);
    let (r, synth_s, fit_s) = fit(&secret, &[], vec![]);
    eprintln!("full recovery: synth {synth_s:.1} s, fit {fit_s:.1} s");
    // the landing metric is computed but not required to pass: the routine
    // has 3 moves of 100 cm per direction, so the holdout has 1, and one
    // Realistic landing scatters by about 20 cm (the drift model). see
    // docs/fitting.md section 10
    let landing = r
        .metrics
        .iter()
        .find(|m| m.id == "move_landing_median")
        .unwrap();
    assert!(landing.value.is_some(), "{landing:?}");
    check(
        &r,
        &secrets,
        &[
            "step_velocity_rmse",
            "hover_height_rmse",
            "turn_yaw_error",
            "battery_voltage_rmse",
        ],
    );
}
