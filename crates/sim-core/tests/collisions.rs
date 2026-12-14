//! M5 collisions: the drone against the course's solids, nets and floor
//! patches, in both realism modes where it matters.
//!
//! - resting on a cube top (dropped, landed, set down by `place`), the
//!   contact report naming the cube as support
//! - taking off from a cube top
//! - full speed (2.5 m/s) into a pole without tunnelling, into a net that
//!   catches it within a short distance
//! - range sensors seeing cubes and poles, the colour sensors reading a
//!   floor patch and a coloured cube top
//! - Ideal stays clean and runs replay exactly in a world full of solids

mod common;

use common::*;
use sim_core::clock::{DT, ticks};
use sim_core::contact::Support;
use sim_core::environment::{
    Drafts, DroneCondition, Floor, FloorSurface, Lighting, MAX_SUN_PATCHES, SensorBias, SunPatch,
};
use sim_core::{
    ColorClass, Command, ControlMode, ElementId, Environment, FlightState, FloorPatch, PatchShape,
    PositionMove, Quat, Realism, Sim, Snapshot, Solid, SolidKind, SolidShape, Vec3, World,
};

const CUBE: ElementId = 7;
const POLE: ElementId = 3;
const NET: ElementId = 40;
/// the large cube: 17 x 17 x 20 in
const CUBE_SIDE: f64 = 0.4318;
const CUBE_HEIGHT: f64 = 0.508;

fn modes() -> [Environment; 2] {
    [Environment::ideal(), Environment::standard()]
}

/// a rigid box standing on the floor
fn cube(x: f64, y: f64, side: f64, height: f64, element: ElementId) -> Solid {
    Solid {
        shape: SolidShape::Cuboid {
            half: Vec3::new(side / 2.0, side / 2.0, height / 2.0),
        },
        position: Vec3::new(x, y, height / 2.0),
        attitude: Quat::IDENTITY,
        kind: SolidKind::Rigid,
        reflectivity: 1.0,
        color: None,
        element: Some(element),
    }
}

/// a vertical pole (an arch leg, a 1 in pipe) from the floor up
fn pole(x: f64, y: f64, height: f64, radius: f64, element: ElementId) -> Solid {
    Solid {
        shape: SolidShape::Capsule {
            a: Vec3::new(0.0, 0.0, -height / 2.0),
            b: Vec3::new(0.0, 0.0, height / 2.0),
            radius,
        },
        position: Vec3::new(x, y, height / 2.0),
        attitude: Quat::IDENTITY,
        kind: SolidKind::Rigid,
        reflectivity: 1.0,
        color: None,
        element: Some(element),
    }
}

/// a net panel square to x at `x`, across y from -2 to 2, floor to 2.5 m
fn net_across_x(x: f64) -> Solid {
    Solid {
        shape: SolidShape::Cuboid {
            half: Vec3::new(0.002, 2.0, 1.25),
        },
        position: Vec3::new(x, 0.0, 1.25),
        attitude: Quat::IDENTITY,
        kind: SolidKind::Net {
            hit_probability: 0.1,
        },
        reflectivity: 1.0,
        color: None,
        element: Some(NET),
    }
}

fn disc(x: f64, y: f64, radius: f64, color: ColorClass, element: ElementId) -> FloorPatch {
    FloorPatch {
        shape: PatchShape::Disc {
            center: Vec3::new(x, y, 0.0),
            radius,
        },
        thickness: 0.003,
        color: Some(color),
        flow_texture: None,
        ir_reflectivity: None,
        element: Some(element),
    }
}

fn world_with(solids: &[Solid]) -> World {
    let mut w = World::default();
    for s in solids {
        w.add_solid(*s);
    }
    w
}

fn sim_in(env: Environment, world: World, seed: u64) -> Sim {
    let mut sim = Sim::new(&profile(), env, seed);
    sim.set_world(world);
    sim
}

fn mv(x: f64, y: f64, z: f64, speed: f64) -> Command {
    Command::PositionMove(PositionMove {
        x,
        y,
        z,
        speed,
        heading_deg: 0.0,
        rotation_speed_deg: 0.0,
    })
}

/// height of the feet above the floor
fn feet_z(s: &Snapshot) -> f64 {
    s.height
}

fn wait_state(sim: &mut Sim, state: FlightState, max_s: f64) -> f64 {
    run_until(sim, max_s, |s| s.flight_state == state)
        .unwrap_or_else(|| panic!("never reached {state:?}: {:?}", sim.snapshot().flight_state))
}

/// the cube a realistic flight can land on: realistic hover wander (3 to 10
/// cm/s measured, docs/sensors.md) over the seconds of a test flight is
/// about the large cube's half width, so realistic runs use a wider box
/// (a stage); the landing mechanics are the same
fn landing_cube(env: &Environment) -> Solid {
    match env.realism {
        Realism::Ideal => cube(0.0, 0.0, CUBE_SIDE, CUBE_HEIGHT, CUBE),
        Realism::Realistic => cube(0.0, 0.0, 1.0, CUBE_HEIGHT, CUBE),
    }
}

/// from the floor at x = -1 up and over to the box at the origin
fn fly_over_the_cube(sim: &mut Sim) {
    sim.place(-1.0, 0.0, 0.0);
    take_off(sim, 1.0);
    sim.apply(mv(1.0, 0.0, 0.0, 0.7));
    sim.run_for(5.0);
}

#[test]
fn a_drone_dropped_onto_a_cube_top_comes_to_rest_on_it() {
    for env in modes() {
        let mut sim = sim_in(env, world_with(&[landing_cube(&env)]), 21);
        fly_over_the_cube(&mut sim);
        let over = sim.snapshot();
        let SolidShape::Cuboid { half } = landing_cube(&env).shape else {
            unreachable!()
        };
        let c = over.truth.position;
        assert!(
            c.x.abs().max(c.y.abs()) < half.x - 0.08,
            "{:?}: over the cube {c:?}",
            env.realism
        );
        // the bottom range follows the cube top, so the drone climbed over it
        assert!(
            feet_z(&over) > CUBE_HEIGHT + 0.5,
            "{:?}: {}",
            env.realism,
            feet_z(&over)
        );
        sim.apply(Command::EmergencyStop);
        let trace = record(&mut sim, 3.0);
        let impact = trace
            .iter()
            .map(|s| s.contact.impact_speed)
            .fold(0.0, f64::max);
        assert!(impact > 2.5, "{:?}: impact {impact}", env.realism);
        assert!(trace.iter().any(|s| s.contact.touched().any(|e| e == CUBE)));
        let s = sim.snapshot();
        let what = format!("{:?}", env.realism);
        assert_eq!(s.contact.support, Some(Support::Element(CUBE)), "{what}");
        assert!(!s.contact.floor);
        assert!(s.truth.velocity.norm() < 1e-3, "{what}");
        assert_eq!(s.flight_state, FlightState::Ready, "{what}");
        assert!((s.contact.surface_height - CUBE_HEIGHT).abs() < 1e-9);
        assert_eq!(s.contact.elements[0], Some(CUBE));
        assert_eq!(s.contact.elements[1], None);
        if env.realism == Realism::Ideal {
            // a level drop: flat on its feet
            assert!(s.contact.feet_down.iter().all(|d| *d));
            assert!(
                (feet_z(&s) - CUBE_HEIGHT).abs() < 1e-6,
                "resting {}",
                feet_z(&s)
            );
        } else {
            // the realistic drop starts a little tilted and may tumble: on
            // the cube top whatever way up
            assert!(
                (s.truth.position.z - CUBE_HEIGHT).abs() < 0.08,
                "{:?}",
                s.truth.position
            );
        }
    }
}

#[test]
fn land_on_a_cube_ends_ready_on_the_cube_and_takeoff_from_it_works() {
    let p = profile();
    for env in modes() {
        let mut sim = sim_in(env, world_with(&[landing_cube(&env)]), 22);
        fly_over_the_cube(&mut sim);
        // hovering over the cube, the bottom range reads the cube top
        let over = sim.snapshot();
        let range = over.sensors.bottom_range_m.expect("the cube top in reach");
        assert!(
            (range - (feet_z(&over) - CUBE_HEIGHT)).abs() < 0.05,
            "{:?}: range {range} at {}",
            env.realism,
            feet_z(&over)
        );
        assert!((over.estimate.height - range).abs() < 0.08);
        sim.apply(Command::Land);
        wait_state(&mut sim, FlightState::Ready, 6.0);
        // the range sensor's next sample is the landed one
        sim.run_for(0.1);
        let s = sim.snapshot();
        assert_eq!(
            s.contact.support,
            Some(Support::Element(CUBE)),
            "{:?}",
            env.realism
        );
        assert!(
            (feet_z(&s) - CUBE_HEIGHT).abs() < 2e-3,
            "{:?}: {}",
            env.realism,
            feet_z(&s)
        );
        assert!(s.contact.feet_down.iter().all(|d| *d));
        assert_eq!(s.counts.landings, 1);
        assert!(s.estimate.height.abs() < 1e-9, "{}", s.estimate.height);
        assert_eq!(s.sensors.bottom_range_m, Some(0.0), "landed: range off");
        sim.run_for(1.0);
        assert_eq!(sim.snapshot().flight_state, FlightState::Ready);

        // and up again, to the takeoff height above the cube top
        take_off(&mut sim, 2.0);
        let up = sim.snapshot();
        assert_eq!(up.contact.support, None);
        let above = feet_z(&up) - CUBE_HEIGHT;
        assert!(
            (above - p.firmware.takeoff_height).abs() < 0.12,
            "{:?}: {above} above the cube top",
            env.realism
        );
    }
}

#[test]
fn set_down_on_the_large_cube_take_off_and_land_on_it_again() {
    for env in modes() {
        let mut sim = sim_in(
            env,
            world_with(&[cube(0.0, 0.0, CUBE_SIDE, CUBE_HEIGHT, CUBE)]),
            30,
        );
        sim.place(0.0, 0.0, 0.0);
        take_off(&mut sim, 0.5);
        sim.apply(Command::Land);
        wait_state(&mut sim, FlightState::Ready, 6.0);
        let s = sim.snapshot();
        assert_eq!(
            s.contact.support,
            Some(Support::Element(CUBE)),
            "{:?}",
            env.realism
        );
        assert!(
            (feet_z(&s) - CUBE_HEIGHT).abs() < 2e-3,
            "{:?}: {}",
            env.realism,
            feet_z(&s)
        );
    }
}

#[test]
fn place_sets_a_fresh_landed_drone_at_a_pose() {
    let p = profile();
    for env in modes() {
        let world = world_with(&[cube(2.0, 2.0, CUBE_SIDE, CUBE_HEIGHT, CUBE)]);
        let mut sim = sim_in(env, world, 23);
        take_off(&mut sim, 1.0);
        sim.apply(mv(0.5, 0.3, 0.2, 0.5));
        sim.run_for(3.0);
        let before = sim.snapshot();
        sim.place(1.5, -0.5, 1.0);
        let s = sim.snapshot();
        let what = format!("{:?}", env.realism);
        assert_eq!(s.flight_state, FlightState::Ready, "{what}");
        assert_eq!(s.motor_duty, [0.0; 4]);
        assert_eq!(s.motor_speeds, [0.0; 4]);
        let cg = p.airframe.cg_height;
        assert!(
            (s.truth.position - Vec3::new(1.5, -0.5, cg)).norm() < 1e-12,
            "{what}"
        );
        assert!((sim_core::frames::heading(s.truth.attitude) - 1.0).abs() < 1e-12);
        assert_eq!(s.truth.velocity, Vec3::ZERO);
        assert_eq!(s.truth.body_rates, Vec3::ZERO);
        assert_eq!(s.battery.charge, before.battery.charge, "battery unchanged");
        assert_eq!(s.counts.takeoffs, 1, "counters stay");
        assert_eq!(
            s.estimate.position, s.truth.position,
            "{what}: estimator reset"
        );
        assert!(s.telemetry_position().norm() < 1e-12, "{what}");
        assert!(s.telemetry_yaw().abs() < 1e-12);
        assert_eq!(s.contact.support, Some(Support::Floor));
        assert!(s.tick == before.tick);
        // it stays put, then flies again
        sim.run_for(1.0);
        let still = sim.snapshot();
        assert!(
            (still.truth.position - s.truth.position).norm() < 1e-6,
            "{what}"
        );
        assert!(still.telemetry_position().norm() < 0.01, "{what}");
        assert_eq!(still.flight_state, FlightState::Ready);
        take_off(&mut sim, 1.0);
        assert_eq!(sim.snapshot().counts.takeoffs, 2);
        // the takeoff zeroes the frame there again
        assert!(sim.snapshot().telemetry_position().horizontal().norm() < 0.1);

        // set down on the cube: on its top
        sim.place(2.0, 2.0, -0.5);
        let on = sim.snapshot();
        assert!(
            (on.truth.position.z - (CUBE_HEIGHT + cg)).abs() < 1e-12,
            "{what}"
        );
        sim.run_for(0.5);
        let on = sim.snapshot();
        assert_eq!(on.contact.support, Some(Support::Element(CUBE)), "{what}");
        assert!((feet_z(&on) - CUBE_HEIGHT).abs() < 1e-6, "{what}");
        assert_eq!(on.flight_state, FlightState::Ready);
    }
}

/// the hull's half width (airframe.size)
fn half_width() -> f64 {
    profile().airframe.size.x / 2.0
}

/// how deep a vertical line through `at` (x, y) is inside the frame box, m
/// (0 when it misses)
fn axis_in_frame(s: &Snapshot, at: Vec3) -> f64 {
    let p = profile();
    let cg = p.airframe.cg_height;
    let bottom = -cg + p.contact.hull_clearance;
    let top = -cg + p.airframe.size.z;
    let center = s.truth.position
        + s.truth
            .attitude
            .rotate(Vec3::new(0.0, 0.0, (bottom + top) / 2.0));
    let half = Vec3::new(
        p.airframe.size.x / 2.0,
        p.airframe.size.y / 2.0,
        (top - bottom) / 2.0,
    );
    let mut deepest: f64 = 0.0;
    for k in -40..=40 {
        let z = center.z + k as f64 * 0.0025;
        let l = s
            .truth
            .attitude
            .rotate_inv(Vec3::new(at.x, at.y, z) - center);
        let depth = (half.x - l.x.abs())
            .min(half.y - l.y.abs())
            .min(half.z - l.z.abs());
        deepest = deepest.max(depth);
    }
    deepest
}

#[test]
fn full_speed_sideways_into_a_pole_bounces_without_tunnelling() {
    let r = 0.0127;
    for env in modes() {
        let mut sim = sim_in(env, World::default(), 24);
        take_off(&mut sim, 1.0);
        // an arch leg 2.5 m to the left of where the drone hovers
        let start = sim.snapshot().truth.position;
        let leg = Vec3::new(start.x, start.y + 2.5, 0.0);
        sim.set_world(world_with(&[pole(leg.x, leg.y, 2.0, r, POLE)]));
        sim.apply(Command::SetSpeedLevel(3));
        // full roll stick to the left: +y, flying sideways
        sim.apply(sticks(-100.0, 0.0, 0.0, 0.0));
        let mut hit: Option<Snapshot> = None;
        let mut closest = f64::INFINITY;
        let mut fastest: f64 = 0.0;
        let mut bounced = false;
        for _ in 0..ticks(6.0) {
            sim.step();
            let s = sim.snapshot();
            let c = s.truth.position;
            closest = closest.min(Vec3::new(c.x - leg.x, c.y - leg.y, 0.0).norm());
            if hit.is_none() {
                fastest = fastest.max(s.truth.velocity.y);
                if s.contact.touched().any(|e| e == POLE) {
                    hit = Some(s);
                    sim.apply(sticks(0.0, 0.0, 0.0, 0.0));
                }
            } else if s.truth.velocity.y < -0.2 {
                bounced = true;
            }
            // the pole's axis never gets into the frame (the drone may slide
            // past it if it meets it off centre)
            let inside = axis_in_frame(&s, leg);
            assert!(
                inside < 0.004,
                "{:?}: the pole {inside} m into the frame",
                env.realism
            );
        }
        let hit = hit.unwrap_or_else(|| panic!("{:?}: never hit the pole", env.realism));
        assert!(fastest > 2.3, "{:?}: only {fastest} m/s", env.realism);
        assert!(
            hit.contact.impact_speed > 2.0,
            "{:?}: {}",
            env.realism,
            hit.contact.impact_speed
        );
        assert!(bounced, "{:?}: no bounce", env.realism);
        // the frame's side (or, rolled onto its side, its underside) meets it
        assert!(
            closest > r + 0.015,
            "{:?}: {closest} from the axis",
            env.realism
        );
        let _ = half_width();
    }
}

#[test]
fn a_net_catches_a_drone_at_full_speed_within_a_short_distance() {
    for env in modes() {
        let net_x = 3.0;
        let mut sim = sim_in(env, world_with(&[net_across_x(net_x)]), 25);
        take_off(&mut sim, 1.0);
        sim.apply(Command::SetSpeedLevel(3));
        sim.apply(sticks(0.0, 100.0, 0.0, 0.0));
        let mut first: Option<f64> = None;
        let mut fastest: f64 = 0.0;
        let mut deepest = f64::NEG_INFINITY;
        for _ in 0..ticks(6.0) {
            sim.step();
            let s = sim.snapshot();
            if first.is_none() {
                fastest = fastest.max(s.truth.velocity.x);
                if s.contact.net {
                    first = Some(s.truth.position.x);
                    assert!(s.contact.touched().any(|e| e == NET));
                    sim.apply(sticks(0.0, 0.0, 0.0, 0.0));
                }
            }
            deepest = deepest.max(s.truth.position.x);
        }
        let first = first.unwrap_or_else(|| panic!("{:?}: never met the net", env.realism));
        assert!(fastest > 2.3, "{:?}: only {fastest} m/s", env.realism);
        let stretch = deepest - first;
        println!(
            "{:?}: a net caught 2.5 m/s within {stretch:.3} m",
            env.realism
        );
        assert!(
            stretch > 0.03 && stretch < 0.3,
            "{:?}: {stretch}",
            env.realism
        );
        // never through: the centre stays within the stretch of the plane
        assert!(deepest < net_x + 0.25, "{:?}: {deepest}", env.realism);
        let s = sim.snapshot();
        assert!(
            s.truth.position.x < net_x + 0.1,
            "{:?}: {:?}",
            env.realism,
            s.truth.position
        );
    }
}

#[test]
fn range_sensors_see_cubes_and_capsule_poles() {
    let p = profile();
    for env in modes() {
        for (solid, near_face) in [
            (cube(1.4, 0.0, CUBE_SIDE, 2.0, CUBE), 1.4 - CUBE_SIDE / 2.0),
            (pole(1.2, 0.0, 2.0, 0.0127, POLE), 1.2 - 0.0127),
        ] {
            let mut sim = sim_in(env, World::default(), 26);
            take_off(&mut sim, 2.0);
            let start = sim.snapshot().truth.position;
            let mut w = World::default();
            let mut moved = solid;
            moved.position.x += start.x;
            moved.position.y += start.y;
            w.add_solid(moved);
            sim.set_world(w);
            sim.run_for(0.05);
            let s = sim.snapshot();
            let sensor = s.truth.position.x + p.sensors.front_range_offset;
            let want = near_face + start.x - sensor;
            let got = s.sensors.front_range_m.expect("seen");
            assert!(
                (got - want).abs() < 0.04,
                "{:?} {:?}: {got} vs {want}",
                env.realism,
                solid.shape
            );
            assert!((s.front_range.unwrap() - want).abs() < 0.03);
        }
    }
}

#[test]
fn colour_sensors_read_a_red_disc_patch_and_a_coloured_cube_top() {
    for env in modes() {
        let mut w = World::default();
        w.add_patch(disc(1.0, 0.0, 0.3, ColorClass::Red, 11));
        let mut top = cube(-1.0, 1.0, CUBE_SIDE, CUBE_HEIGHT, CUBE);
        top.color = Some(ColorClass::Blue);
        w.add_solid(top);
        let mut sim = sim_in(env, w, 27);
        for (x, y, want) in [
            (1.0, 0.0, ColorClass::Red),
            (-1.0, 1.0, ColorClass::Blue),
            (-1.0, -1.0, ColorClass::Unknown),
        ] {
            sim.place(x, y, 0.3);
            let n = 20;
            let mut right = 0;
            for _ in 0..n {
                sim.run_for(0.05);
                let c = sim.snapshot().sensors.colors.expect("landed: colour on");
                right += c.class.iter().filter(|k| **k == want).count();
            }
            assert!(
                right >= 2 * n * 9 / 10,
                "{:?} {want:?}: {right} of {}",
                env.realism,
                2 * n
            );
            assert_eq!(
                sim_core::sensors::class_under(sim.world(), x, y) == want,
                want != ColorClass::Blue
            );
        }
        // on the pad (a floor patch with an element): floor, and the pad touched
        sim.place(1.0, 0.0, 0.0);
        sim.run_for(0.2);
        let s = sim.snapshot();
        assert!(s.contact.floor);
        assert_eq!(s.contact.support, Some(Support::Element(11)));
        assert!(s.contact.touched().any(|e| e == 11));
        assert!((feet_z(&s) - 0.003).abs() < 1e-6, "{}", feet_z(&s));
    }
}

#[test]
fn the_bottom_range_sees_a_patch_top_and_hovers_the_same_over_it() {
    let mut w = World::default();
    let mut pad = disc(0.0, 0.0, 0.5, ColorClass::Red, 11);
    pad.thickness = 0.02;
    w.add_patch(pad);
    let mut sim = sim_in(Environment::ideal(), w, 28);
    sim.place(0.0, 0.0, 0.0);
    let s = sim.snapshot();
    assert!((s.truth.position.z - (0.02 + profile().airframe.cg_height)).abs() < 1e-12);
    take_off(&mut sim, 2.0);
    let s = sim.snapshot();
    let range = s.sensors.bottom_range_m.unwrap();
    assert!((range - (feet_z(&s) - 0.02)).abs() < 1e-3, "{range}");
    assert!((s.estimate.height - range).abs() < 0.02);
}

/// about an alliance field's worth of solids around the origin: poles,
/// cubes, rings of capsules, net panels, track walls, plus some patches
fn busy_world() -> World {
    let mut w = World::default();
    let mut id = 0;
    let mut next = || {
        id += 1;
        id
    };
    for i in 0..10 {
        let a = i as f64 * 0.63;
        w.add_solid(pole(4.0 * a.cos(), 4.0 * a.sin(), 1.5, 0.0127, next()));
    }
    for i in 0..6 {
        let x = -2.5 + i as f64;
        w.add_solid(cube(x, -3.0, CUBE_SIDE, CUBE_HEIGHT, next()));
    }
    // a keyhole ring of 16 capsules in the y-z plane at x = 2
    let (cx, cz, r) = (2.0, 1.0, 0.4);
    for k in 0..16 {
        let t0 = k as f64 / 16.0 * std::f64::consts::TAU;
        let t1 = (k + 1) as f64 / 16.0 * std::f64::consts::TAU;
        let a = Vec3::new(0.0, r * t0.cos(), r * t0.sin());
        let b = Vec3::new(0.0, r * t1.cos(), r * t1.sin());
        w.add_solid(Solid {
            shape: SolidShape::Capsule { a, b, radius: 0.01 },
            position: Vec3::new(cx, 0.0, cz),
            attitude: Quat::IDENTITY,
            kind: SolidKind::Rigid,
            reflectivity: 0.8,
            color: None,
            element: Some(50),
        });
    }
    // track walls and goals: thin boxes
    for k in 0..60 {
        let x = -3.0 + (k % 20) as f64 * 0.3;
        let y = 3.0 + (k / 20) as f64 * 0.2;
        w.add_solid(Solid {
            shape: SolidShape::Cuboid {
                half: Vec3::new(0.15, 0.005, 0.04),
            },
            position: Vec3::new(x, y, 0.04),
            attitude: Quat::from_euler(0.0, 0.0, 0.1 * k as f64),
            kind: SolidKind::Rigid,
            reflectivity: 0.6,
            color: None,
            element: Some(60 + k / 10),
        });
    }
    for (i, (x, y)) in [(6.0, 0.0), (-6.0, 0.0), (0.0, 6.0), (0.0, -6.0)]
        .into_iter()
        .enumerate()
    {
        let mut n = net_across_x(x);
        n.position.y = y;
        n.attitude = Quat::from_euler(
            0.0,
            0.0,
            if i < 2 {
                0.0
            } else {
                std::f64::consts::FRAC_PI_2
            },
        );
        n.shape = SolidShape::Cuboid {
            half: Vec3::new(0.002, 6.0, 1.25),
        };
        n.element = None;
        w.add_solid(n);
    }
    w.add_solid(Solid {
        shape: SolidShape::Cylinder {
            radius: 0.05,
            half_height: 0.6,
        },
        position: Vec3::new(-1.5, 1.5, 0.6),
        attitude: Quat::IDENTITY,
        kind: SolidKind::Soft,
        reflectivity: 1.0,
        color: None,
        element: Some(90),
    });
    w.add_patch(disc(-1.0, 0.0, 0.3, ColorClass::Red, 91));
    w.add_patch(disc(1.0, 1.0, 0.3, ColorClass::Blue, 92));
    w
}

fn script() -> Vec<(f64, Command)> {
    vec![
        (0.2, Command::TakeOff),
        (4.0, Command::SetSpeedLevel(3)),
        // into the keyhole ring's edge and the pole beyond
        (4.5, sticks(0.0, 80.0, 0.0, 0.0)),
        (6.5, sticks(0.0, 0.0, 0.0, 0.0)),
        (8.0, Command::SetControlMode(ControlMode::Attitude)),
        (8.5, sticks(60.0, 0.0, 0.0, 0.0)),
        (10.0, sticks(0.0, 0.0, 0.0, 0.0)),
        (10.5, Command::SetControlMode(ControlMode::Position)),
        (11.0, mv(-1.0, -1.0, 0.0, 1.0)),
        (16.0, Command::Land),
        (20.0, Command::TakeOff),
        (25.0, Command::EmergencyStop),
    ]
}

fn fly_world(env: Environment, seed: u64) -> (Vec<String>, Sim) {
    let mut sim = sim_in(env, busy_world(), seed);
    let mut prints = Vec::new();
    let mut cmds = script().into_iter().peekable();
    while sim.tick() < ticks(28.0) {
        while let Some((_, c)) = cmds.next_if(|(t, _)| ticks(*t) <= sim.tick()) {
            sim.apply(c);
        }
        sim.step();
        if sim.tick().is_multiple_of(10) {
            prints.push(format!("{:?}", sim.snapshot()));
        }
    }
    (prints, sim)
}

/// every M4 group on at an extreme value (Ideal must ignore them all)
fn extreme_ideal() -> Environment {
    Environment {
        realism: Realism::Ideal,
        drafts: Drafts {
            enabled: true,
            wind: Vec3::new(2.0, -1.5, 0.3),
            gust_strength: 3.0,
            turbulence: 1.5,
            ..Drafts::default()
        },
        lighting: Lighting {
            enabled: true,
            illuminance_lux: 5.0,
            sun_patches: [Some(SunPatch {
                center: Vec3::ZERO,
                radius: 2.0,
                illuminance_lux: 100_000.0,
            }); MAX_SUN_PATCHES],
        },
        floor: Floor {
            enabled: true,
            surface: FloorSurface::DarkCarpet,
        },
        condition: DroneCondition {
            enabled: true,
            vibration: 1.0,
            sensor_bias: SensorBias {
                range_m: 0.05,
                ..SensorBias::default()
            },
            ..DroneCondition::default()
        },
        ..Environment::standard()
    }
}

#[test]
fn ideal_stays_clean_and_runs_replay_exactly_in_a_world_full_of_solids() {
    let (clean, sim) = fly_world(Environment::ideal(), 77);
    let s = sim.snapshot();
    assert!(
        s.counts.takeoffs == 2 && s.counts.landings == 1,
        "{:?}",
        s.counts
    );
    // the script did meet something
    let (extreme, _) = fly_world(extreme_ideal(), 78);
    assert_eq!(clean.len(), extreme.len());
    for (i, (a, b)) in clean.iter().zip(&extreme).enumerate() {
        assert!(a == b, "ideal differs at tick {}:\n{a}\n{b}", (i + 1) * 10);
    }
    // realistic: the same seed and commands replay bit for bit
    let (a, sa) = fly_world(Environment::standard(), 5);
    let mut b = sim_in(Environment::standard(), busy_world(), 5);
    let mut log = sa.input_log().entries.iter().peekable();
    let mut prints = Vec::new();
    while b.tick() < sa.tick() {
        while let Some(e) = log.next_if(|e| e.tick <= b.tick()) {
            b.apply(e.command);
        }
        b.step();
        if b.tick().is_multiple_of(10) {
            prints.push(format!("{:?}", b.snapshot()));
        }
    }
    assert_eq!(a, prints);
}

#[test]
fn the_script_in_the_busy_world_touches_things() {
    let mut sim = sim_in(Environment::ideal(), busy_world(), 3);
    let mut touched = std::collections::BTreeSet::new();
    let mut cmds = script().into_iter().peekable();
    while sim.tick() < ticks(28.0) {
        while let Some((_, c)) = cmds.next_if(|(t, _)| ticks(*t) <= sim.tick()) {
            sim.apply(c);
        }
        sim.step();
        touched.extend(sim.snapshot().contact.touched());
    }
    println!("touched {touched:?}");
    assert!(!touched.is_empty());
}

#[test]
fn the_contact_report_lists_each_element_once_in_order() {
    // resting across two cubes side by side
    let w = world_with(&[cube(0.0, 0.2, 0.4, 0.3, 9), cube(0.0, -0.2, 0.4, 0.3, 4)]);
    let mut sim = sim_in(Environment::ideal(), w, 29);
    sim.place(0.0, 0.0, 0.0);
    sim.run_for(0.5);
    let s = sim.snapshot();
    let got: Vec<ElementId> = s.contact.touched().collect();
    assert_eq!(got, vec![4, 9], "{:?}", s.contact);
    assert!(matches!(s.contact.support, Some(Support::Element(_))));
    assert!((feet_z(&s) - 0.3).abs() < 1e-6);
    assert!(s.on_ground);
    let _ = DT;
}
