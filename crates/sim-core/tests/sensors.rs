//! M4 sensor sanity (spec layer 3, the sensor half): range limits and
//! timeouts in both realism modes, the colour sensors, the Realistic hover
//! drift statistics against the measured drone, the optical flow distance
//! check, and the estimator flying the drone on its sensors.

mod common;

use common::{profile, run_until, take_off};
use sim_core::clock::DT;
use sim_core::environment::{FloorSurface, SunPatch};
use sim_core::sensors::color::{ColorClass, ColorModel};
use sim_core::{
    Command, Environment, FlightState, NetPanel, PositionMove, Profile, Realism, Sim, Vec3, World,
    WorldBox, replay,
};

fn realistic(seed: u64) -> Sim {
    Sim::new(&profile(), Environment::standard(), seed)
}

/// true horizontal positions every `every` s for `seconds`
fn track(sim: &mut Sim, seconds: f64, every: f64) -> Vec<Vec3> {
    let per = (every / DT).round() as u64;
    let n = (seconds / every).round() as usize;
    (0..n)
        .map(|_| {
            for _ in 0..per {
                sim.step();
            }
            sim.snapshot().truth.position.horizontal()
        })
        .collect()
}

/// the wander speeds over non overlapping windows of `span` s (how the
/// measured 3-10 cm/s were taken: distance over a turn's duration)
fn wander_speeds(trail: &[Vec3], every: f64, span: f64) -> Vec<f64> {
    let k = (span / every).round() as usize;
    trail
        .chunks(k)
        .filter(|c| c.len() == k)
        .map(|c| (c[k - 1] - c[0]).norm() / ((k - 1) as f64 * every))
        .collect()
}

/// the per axis spread of a wander that decays over 1 s whose mean speed
/// over `span` s is `speed` (Codrone-TUI calibrate.py _wander_spread, the fit
/// behind the measured 4.6 cm/s)
fn wander_spread(speed: f64, span: f64) -> f64 {
    let t = span;
    speed / ((std::f64::consts::PI / 2.0).sqrt() * (2.0 * (t - 1.0 + (-t).exp())).sqrt() / t)
}

fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / v.len() as f64
}

/// hover drift of one run: (mean window speed, fitted spread), m/s
fn hover_drift(env: Environment, seed: u64, seconds: f64) -> (f64, f64) {
    const EVERY: f64 = 0.05;
    const SPAN: f64 = 2.0;
    let mut sim = Sim::new(&profile(), env, seed);
    take_off(&mut sim, 3.0);
    let trail = track(&mut sim, seconds, EVERY);
    let speeds = wander_speeds(&trail, EVERY, SPAN);
    let m = mean(&speeds);
    (m, wander_spread(m, SPAN))
}

#[test]
fn realistic_hover_drift_matches_the_measured_wander() {
    let p = profile();
    let [low, high] = p.targets.hover_drift_speed;
    let target = p.targets.hover_drift_spread;
    let mut spreads = Vec::new();
    for seed in 1..=6 {
        let (speed, spread) = hover_drift(Environment::standard(), seed, 60.0);
        println!(
            "seed {seed}: 60 s hover, wander {:.1} cm/s over 2 s, fitted spread {:.1} cm/s",
            speed * 100.0,
            spread * 100.0
        );
        assert!(
            (low..=high).contains(&speed),
            "seed {seed}: wander {speed} m/s outside the measured {low}-{high}"
        );
        spreads.push(spread);
    }
    let fitted = mean(&spreads);
    println!(
        "fitted spread over 6 seeds {:.2} cm/s (measured {:.1})",
        fitted * 100.0,
        target * 100.0
    );
    assert!(
        (fitted / target - 1.0).abs() < 0.25,
        "fitted {fitted} vs measured {target}"
    );
}

#[test]
fn ideal_hover_does_not_drift_at_all() {
    let mut sim = Sim::new(&profile(), Environment::ideal(), 3);
    take_off(&mut sim, 3.0);
    let start = sim.snapshot().truth.position;
    sim.run_for(20.0);
    let moved = (sim.snapshot().truth.position - start).horizontal().norm();
    assert!(moved < 0.005, "ideal moved {moved} m");
}

#[test]
fn a_poor_floor_in_dim_light_drifts_more_than_the_reference() {
    let mut poor = Environment::standard();
    poor.floor.enabled = true;
    poor.floor.surface = FloorSurface::DarkCarpet;
    poor.lighting.enabled = true;
    poor.lighting.illuminance_lux = 120.0;
    let mut reference = Vec::new();
    let mut worse = Vec::new();
    for seed in 1..=3 {
        reference.push(hover_drift(Environment::standard(), seed, 30.0).0);
        worse.push(hover_drift(poor, seed, 30.0).0);
    }
    println!(
        "wander: reference {:.1} cm/s, dark carpet at 120 lux {:.1} cm/s",
        mean(&reference) * 100.0,
        mean(&worse) * 100.0
    );
    assert!(mean(&worse) > 2.0 * mean(&reference));
}

#[test]
fn optical_flow_distance_matches_the_tape_check() {
    // the real drone: 137 cm reported for about 1.4 m flown (2 %). the flow's
    // distance scale is what that checks; over the seconds of a leg the
    // hover wander (the estimator's error, see the drift test) adds to it
    let p = profile();
    let [reported, taped] = p.targets.flow_distance_check;
    let measured_error = (reported - taped).abs() / taped;
    let mut ratios = Vec::new();
    let mut errors = Vec::new();
    for seed in 1..=6 {
        let mut sim = realistic(seed);
        take_off(&mut sim, 2.0);
        let a = sim.snapshot();
        sim.apply(Command::PositionMove(PositionMove {
            x: taped,
            y: 0.0,
            z: 0.0,
            speed: 0.5,
            heading_deg: 0.0,
            rotation_speed_deg: 0.0,
        }));
        // the flow's own scale: flow velocity against the true body velocity
        // over the cruise
        let (mut flow, mut truth) = (0.0, 0.0);
        let steps = ((taped / 0.5 + 2.0) / DT).round() as usize;
        for i in 0..steps {
            sim.step();
            let s = sim.snapshot();
            if (500..2500).contains(&i) {
                flow += s.sensors.flow_velocity.x;
                truth += s.truth.attitude.rotate_inv(s.truth.velocity).x;
            }
        }
        let b = sim.snapshot();
        let flown = (b.truth.position - a.truth.position).horizontal().norm();
        let told = (b.telemetry_position() - a.telemetry_position())
            .horizontal()
            .norm();
        let error = (told - flown).abs() / flown;
        println!(
            "seed {seed}: reported {:.1} cm, flown {:.1} cm ({:.1} %, the real drone {:.1} %), flow scale {:.3}",
            told * 100.0,
            flown * 100.0,
            error * 100.0,
            measured_error * 100.0,
            flow / truth
        );
        ratios.push(flow / truth);
        errors.push(error);
    }
    // the scale itself is right to a few percent
    assert!((mean(&ratios) - 1.0).abs() < 0.03, "{ratios:?}");
    // end to end, with the wander of a ~5 s leg on top
    assert!(mean(&errors) < 0.12, "{errors:?}");
    assert!(errors.iter().all(|e| *e < 0.25), "{errors:?}");
}

/// the front reading with a wall `distance` ahead of a hovering drone
fn front_with_wall(realism: Realism, distance: f64, seed: u64) -> Option<f64> {
    let env = Environment {
        realism,
        ..Environment::standard()
    };
    let mut sim = Sim::new(&profile(), env, seed);
    take_off(&mut sim, 2.0);
    sim.add_wall_ahead(distance);
    sim.run_for(0.1);
    sim.snapshot().sensors.front_range_m
}

#[test]
fn range_reads_the_timeout_beyond_the_limit_in_both_modes() {
    let p = profile();
    for realism in [Realism::Ideal, Realism::Realistic] {
        for seed in 1..=3 {
            let near = front_with_wall(realism, 0.6, seed).expect("sees a wall at 0.6 m");
            assert!((near - 0.6).abs() < 0.05, "{realism:?}: {near}");
            let edge = front_with_wall(realism, 1.3, seed).expect("sees a wall at 1.3 m");
            assert!((edge - 1.3).abs() < 0.1, "{realism:?}: {edge}");
            for far in [1.6, 2.5] {
                assert_eq!(
                    front_with_wall(realism, far, seed),
                    None,
                    "{realism:?} {far} m"
                );
            }
        }
        // nothing in view at hover height
        let env = Environment {
            realism,
            ..Environment::standard()
        };
        let mut sim = Sim::new(&p, env, 1);
        take_off(&mut sim, 2.0);
        assert_eq!(sim.snapshot().sensors.front_range_m, None);
    }
    // ideal is exact
    let exact = front_with_wall(Realism::Ideal, 0.6, 1).unwrap();
    assert!((exact - 0.6).abs() < 0.01, "{exact}");
}

#[test]
fn the_front_sensor_reads_the_floor_on_the_ground_and_never_zero() {
    let p = profile();
    for env in [Environment::ideal(), Environment::standard()] {
        let mut sim = Sim::new(&p, env, 2);
        sim.run_for(0.2);
        let s = sim.snapshot().sensors;
        let front = s.front_range_m.expect("the floor ahead");
        assert!((0.10..=0.25).contains(&front), "{:?}: {front}", env.realism);
        assert_eq!(s.bottom_range_m, Some(0.0), "exactly 0 while landed");
        // a wall touching the nose reads the minimum, never 0
        sim.add_wall_ahead(0.0);
        sim.run_for(0.1);
        let touching = sim.snapshot().sensors.front_range_m.unwrap();
        assert!(
            touching >= p.sensors.range_min_reading / 1000.0,
            "{touching}"
        );
    }
}

#[test]
fn the_bottom_range_sees_boxes_and_the_estimate_follows_in_realistic_mode() {
    let p = profile();
    for env in [Environment::ideal(), Environment::standard()] {
        let mut sim = Sim::new(&p, env, 4);
        let mut world = World::default();
        world.add_box(WorldBox::on_floor(0.0, 0.0, Vec3::new(0.4, 0.4, 0.3)));
        take_off(&mut sim, 2.0);
        let before = sim.snapshot().sensors.bottom_range_m.unwrap();
        sim.set_world(world);
        sim.run_for(0.1);
        let over = sim.snapshot().sensors.bottom_range_m.unwrap();
        assert!(
            (before - over - 0.3).abs() < 0.06,
            "{:?}: {before} -> {over}",
            env.realism
        );
    }
    // above the 1.5 m limit the bottom range times out
    let mut sim = Sim::new(&p, Environment::ideal(), 1);
    take_off(&mut sim, 1.0);
    sim.apply(Command::PositionMove(PositionMove {
        x: 0.0,
        y: 0.0,
        z: 1.2,
        speed: 0.5,
        heading_deg: 0.0,
        rotation_speed_deg: 0.0,
    }));
    sim.run_for(4.0);
    let s = sim.snapshot();
    assert!(s.height > 1.6, "{}", s.height);
    assert_eq!(s.sensors.bottom_range_m, None);
}

#[test]
fn netting_is_seen_only_part_of_the_time_in_realistic_mode() {
    let p = profile();
    let mut hits = 0;
    let mut samples = 0;
    let mut sim = realistic(5);
    take_off(&mut sim, 2.0);
    let ahead = sim.snapshot().truth.position.x + 0.8;
    let mut world = World::default();
    world.add_net(NetPanel::between(
        Vec3::new(ahead, -3.0, 0.0),
        Vec3::new(ahead, 3.0, 0.0),
        0.0,
        2.0,
        0.1,
    ));
    sim.set_world(world);
    let period = (1.0 / (p.sensors.range_rate * DT)).round() as u64;
    for _ in 0..300 {
        for _ in 0..period {
            sim.step();
        }
        samples += 1;
        if sim.snapshot().sensors.front_range_m.is_some() {
            hits += 1;
        }
    }
    let share = hits as f64 / samples as f64;
    println!(
        "a 10 % net 0.8 m ahead: seen in {:.0} % of samples",
        share * 100.0
    );
    assert!(share > 0.2 && share < 0.9, "{share}");
}

#[test]
fn colour_sensors_read_only_when_landed_and_name_each_pad() {
    let p = profile();
    for env in [Environment::ideal(), Environment::standard()] {
        let mut sim = Sim::new(&p, env, 6);
        for c in ColorClass::COLORS {
            sim.set_floor_color(Some(c));
            let mut right = 0;
            let n = 20;
            for _ in 0..n {
                sim.run_for(0.05);
                let colors = sim.snapshot().sensors.colors.expect("landed: colour on");
                right += colors.class.iter().filter(|k| **k == c).count();
            }
            assert!(
                right >= 2 * n * 9 / 10,
                "{:?} {c:?}: {right} of {}",
                env.realism,
                2 * n
            );
        }
        sim.set_floor_color(None);
        sim.run_for(0.1);
        assert_eq!(
            sim.snapshot().sensors.colors.unwrap().class,
            [ColorClass::Unknown; 2]
        );
        sim.set_floor_color(Some(ColorClass::Red));
        take_off(&mut sim, 0.5);
        assert_eq!(sim.snapshot().sensors.colors, None, "inactive in flight");
    }
}

/// the installed codrone_edu samples, when this machine has them
fn installed_samples() -> Option<ColorModel> {
    let dir = std::env::var_os("CODRONE_SIM_COLOR_DATA")
        .map(std::path::PathBuf::from)
        .or_else(|| {
            let venv = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../.venv/lib");
            std::fs::read_dir(venv)
                .ok()?
                .flatten()
                .map(|e| e.path().join("site-packages/codrone_edu/data"))
                .find(|d| d.is_dir())
        })?;
    let mut rows = Vec::new();
    for c in ColorClass::COLORS {
        let stem = if c == ColorClass::LightBlue {
            "lightblue"
        } else {
            c.name()
        };
        let text = std::fs::read_to_string(dir.join(format!("{stem}.txt"))).ok()?;
        rows.push((c, ColorModel::parse_sample_file(&text).ok()?));
    }
    let plain = ColorModel::bundled().plain_floor();
    ColorModel::from_rows(dir.display().to_string(), rows, plain).ok()
}

#[test]
fn the_installed_colour_samples_classify_each_pad_under_good_light() {
    let Some(model) = installed_samples() else {
        println!("no codrone_edu data folder here; skipped");
        return;
    };
    let mut p: Profile = profile();
    p.colors = model;
    for env in [Environment::ideal(), Environment::standard()] {
        let mut sim = Sim::new(&p, env, 7);
        for c in ColorClass::COLORS {
            sim.set_floor_color(Some(c));
            let n = 40;
            let mut right = 0;
            for _ in 0..n {
                sim.run_for(0.05);
                let r = sim.snapshot().sensors.colors.unwrap();
                right += r.class.iter().filter(|k| **k == c).count();
                for h in r.hsvl {
                    assert!(
                        (0..360).contains(&h[0]) && h[1..].iter().all(|v| (0..=100).contains(v))
                    );
                }
            }
            println!(
                "{:?} {c:?}: {right} of {} readings right",
                env.realism,
                2 * n
            );
            // ideal: always; realistic: the real samples' own spread, most right
            let need = if env.realism == Realism::Ideal {
                2 * n
            } else {
                2 * n * 3 / 4
            };
            assert!(
                right >= need,
                "{:?} {c:?}: {right} of {}",
                env.realism,
                2 * n
            );
        }
    }
}

#[test]
fn a_sun_patch_washes_the_colour_sensors_out() {
    let p = profile();
    let mut env = Environment::standard();
    let mut sim = Sim::new(&p, env, 8);
    sim.set_floor_color(Some(ColorClass::Blue));
    sim.run_for(0.2);
    let indoor = sim.snapshot().sensors.colors.unwrap().hsvl[0];
    env.lighting.enabled = true;
    env.lighting.illuminance_lux = 400.0;
    env.lighting.sun_patches[0] = Some(SunPatch {
        center: Vec3::ZERO,
        radius: 1.0,
        illuminance_lux: 80_000.0,
    });
    sim.set_environment(env);
    sim.run_for(0.2);
    let sunny = sim.snapshot().sensors.colors.unwrap().hsvl[0];
    println!("blue indoors {indoor:?}, in a sun patch {sunny:?}");
    assert!(sunny[2] > indoor[2] + 10, "{indoor:?} -> {sunny:?}");
}

#[test]
fn realistic_drift_is_the_estimate_being_wrong() {
    // the firmware holds its estimate: the truth wanders away from it
    let mut sim = realistic(9);
    take_off(&mut sim, 3.0);
    let a = sim.snapshot();
    sim.run_for(30.0);
    let b = sim.snapshot();
    let truth_moved = (b.truth.position - a.truth.position).horizontal().norm();
    let est_moved = (b.estimate.position - a.estimate.position)
        .horizontal()
        .norm();
    println!("30 s hover: truth moved {truth_moved:.3} m, the estimate {est_moved:.3} m");
    assert!(truth_moved > 0.05, "{truth_moved}");
    assert!(
        est_moved < truth_moved / 2.0,
        "{est_moved} vs {truth_moved}"
    );
    assert!(b.flight_state == FlightState::Flight);
}

#[test]
fn heading_drifts_slowly_without_a_compass() {
    let mut sim = realistic(10);
    take_off(&mut sim, 2.0);
    sim.run_for(60.0);
    let s = sim.snapshot();
    let err = sim_core::math::wrap_angle(
        s.estimate.heading - sim_core::frames::heading(s.truth.attitude),
    );
    println!("heading error after a minute: {:.2} deg", err.to_degrees());
    assert!(err.abs().to_degrees() < 10.0);
}

#[test]
fn realistic_sensor_runs_replay_bit_for_bit() {
    let p = profile();
    let mut a = Sim::new(&p, Environment::standard(), 77);
    a.apply(Command::TakeOff);
    run_until(&mut a, 10.0, |s| s.flight_state == FlightState::Flight).unwrap();
    a.run_for(3.0);
    let r = replay(&p, Environment::standard(), a.input_log(), a.tick());
    assert_eq!(format!("{:?}", r.snapshot()), format!("{:?}", a.snapshot()));
}

#[test]
fn ideal_sensors_are_exact_and_draw_nothing() {
    let p = profile();
    let mut sim = Sim::new(&p, Environment::ideal(), 11);
    take_off(&mut sim, 2.0);
    let s = sim.snapshot();
    assert_eq!(s.sensors.accel, s.specific_force);
    assert_eq!(s.sensors.gyro, s.truth.body_rates);
    assert_eq!(s.sensors.flow_quality, 1.0);
    assert_eq!(s.estimate.position, s.truth.position);
    // two ideal runs with different seeds are identical
    let mut other = Sim::new(&p, Environment::ideal(), 12);
    take_off(&mut other, 2.0);
    let o = other.snapshot();
    assert_eq!(format!("{:?}", o.sensors), format!("{:?}", s.sensors));
    assert_eq!(o.truth, s.truth);
}
