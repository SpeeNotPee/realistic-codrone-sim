//! bench: microseconds per physics step for one drone, in hover and during a
//! position move. the spec's budget is 0.2 ms per step on a school laptop.
//! M5 adds an alliance-like course (about 100 solids): hovering among them,
//! over a cube and landed on one (contacts every tick); the M5 budget for a
//! full field with 40 balls is 20 us per step.
//!
//!   cargo run --release -p sim-core --example bench

use sim_core::clock::ticks;
use sim_core::{
    Command, Environment, FlightState, FloorPatch, PatchShape, PositionMove, Profile, Quat, Sim,
    Solid, SolidKind, SolidShape, Vec3, World,
};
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

    // M5: an alliance-like course
    let world = course_world();
    let mut among = Sim::new(&Profile::cde_default(), Environment::standard(), 1);
    among.set_world(world.clone());
    among.place(1.0, 0.5, 0.0);
    take_off(&mut among);
    report(
        &format!("hover, Realistic, {} solids", world.solids().len()),
        time_steps(&mut among, |_, _| {}),
    );
    let mut over = Sim::new(&Profile::cde_default(), Environment::standard(), 1);
    over.set_world(world.clone());
    over.place(-2.5, -3.0, 0.0);
    take_off(&mut over);
    report(
        "hover over a cube, Realistic",
        time_steps(&mut over, |_, _| {}),
    );
    let mut landed = Sim::new(&Profile::cde_default(), Environment::standard(), 1);
    landed.set_world(world);
    landed.place(-2.5, -3.0, 0.0);
    report(
        "landed on a cube, Realistic",
        time_steps(&mut landed, |_, _| {}),
    );

    // M5 game pieces (owner G): 40 balls, 6 switches, 2 blocks, 2 bean bags,
    // the drone hovering 10 cm over a track among the balls (most of them in
    // its wake's reach) and flying along it
    let mut pieces = Sim::new(&Profile::cde_default(), Environment::standard(), 1);
    pieces.set_pieces(&pieces_field());
    take_off(&mut pieces);
    report(
        "hover, Realistic, 40 balls",
        time_steps(&mut pieces, |_, _| {}),
    );
    let mut low = Sim::new(&Profile::cde_default(), Environment::standard(), 1);
    low.set_pieces(&pieces_field());
    take_off(&mut low);
    low.apply(Command::PositionMove(PositionMove {
        z: -0.6,
        speed: 0.5,
        ..PositionMove::default()
    }));
    low.run_for(3.0);
    let leg = PositionMove {
        x: 3.0,
        speed: 0.3,
        ..PositionMove::default()
    };
    let every = ticks(MOVE_RESTART_S);
    let us = time_steps(&mut low, |sim, i| {
        if i.is_multiple_of(every) {
            sim.apply(Command::PositionMove(leg));
        }
    });
    report("low over 40 balls, Realistic", us);
    println!("  pieces after: {:?}", low.snapshot().pieces);
}

/// four tracks with 10 balls each, a goal at every end, two low switches on
/// tracks 1 and 3, two high switches wired to blocks on track 4, two bean
/// bags, two loading stations: the alliance field's piece counts
fn pieces_field() -> sim_core::PieceSetup {
    use sim_core::{
        BallSetup, BeanBagSetup, BlockSetup, GoalSetup, PieceSetup, StationSetup, SwitchKind,
        SwitchSetup, TrackColor, TrackPiece, TrackSegment, TrackSetup, TurnSide,
    };
    let inch = 0.0254;
    let seg = |color| TrackSegment {
        piece: TrackPiece::Straight,
        color,
        side: TurnSide::Left,
    };
    let mut setup = PieceSetup::default();
    for t in 0..4 {
        let y = -1.5 + t as f64;
        let mut segments = vec![seg(TrackColor::Green); 14];
        segments[3] = seg(TrackColor::Blue);
        segments[4] = seg(TrackColor::Yellow);
        setup.tracks.push(TrackSetup {
            id: format!("track_{}", t + 1),
            start: Vec3::new(-2.0, y, 0.0),
            yaw: 0.0,
            segments,
            piece_length: 12.0 * inch,
            turn_radius: 4.0 * inch,
            channel_width: 1.5 * inch,
            channel_depth: 0.5 * inch,
            loading_raise: 0.6 * inch,
        });
        let end = -2.0 + 14.0 * 12.0 * inch;
        setup.goals.push(GoalSetup {
            id: format!("goal_{}", t + 1),
            center: Vec3::new(end - 5.0 * inch + 24.0 * inch / 3f64.sqrt(), y, 0.0),
            yaw: std::f64::consts::PI,
            side_length: 24.0 * inch,
            wall_height: 2.0 * inch,
            wall_thickness: 0.004,
        });
        for k in 0..10 {
            setup.balls.push(BallSetup {
                id: format!("ball_{}", setup.balls.len() + 1),
                track: Some(t),
                at: 1.0 + 0.25 * k as f64,
                position: Vec3::ZERO,
                diameter: 1.65 * inch,
                mass: 0.12 * 0.02835,
            });
        }
    }
    let plate =
        |kind, base: Vec3, yaw: f64, height: f64, rest: f64, travel: f64, wire| SwitchSetup {
            id: String::new(),
            kind,
            base,
            yaw,
            height,
            plate_length: 20.079 * inch,
            plate_width: 9.055 * inch,
            rest_angle: rest,
            travel,
            wire_to: wire,
        };
    let x_blue = -2.0 + 3.5 * 12.0 * inch;
    for t in [0usize, 2] {
        let y = -1.5 + t as f64;
        setup.switches.push(plate(
            SwitchKind::Low,
            Vec3::new(x_blue, y + 0.17, 0.0),
            -std::f64::consts::FRAC_PI_2,
            5.126 * inch,
            0.56,
            1.12,
            None,
        ));
    }
    for (k, x) in [x_blue, x_blue + 1.0].into_iter().enumerate() {
        setup.blocks.push(BlockSetup {
            id: format!("block_{}", k + 1),
            center: Vec3::new(x, 1.5, 0.0),
            yaw: std::f64::consts::FRAC_PI_2,
            length: 3.25 * inch,
            width: 1.25 * inch,
            height: 0.75 * inch,
            mass: 1.55 * 0.02835,
        });
        setup.switches.push(plate(
            SwitchKind::High,
            Vec3::new(x, 2.4, 0.0),
            0.0,
            [43.0, 29.0][k] * inch + 0.15,
            0.0,
            0.785,
            Some(k),
        ));
        setup.bean_bags.push(BeanBagSetup {
            id: format!("bean_bag_{}", k + 1),
            on: Some(setup.switches.len() - 1),
            position: Vec3::ZERO,
            yaw: 0.0,
            size: 2.5 * inch,
            thickness: 0.5 * inch,
            mass: 0.25 * 0.02835,
        });
    }
    for (k, serves) in [vec![0, 1], vec![2, 3]].into_iter().enumerate() {
        setup.stations.push(StationSetup {
            id: format!("loading_{}", k + 1),
            supply: 18,
            serves,
        });
    }
    setup
}

fn take_off(sim: &mut Sim) {
    sim.apply(Command::TakeOff);
    while sim.snapshot().flight_state != FlightState::Flight {
        sim.step();
    }
    sim.run_for(2.0);
}

/// about an alliance field's worth of solids (the counts, not the layout):
/// poles, large cubes, a keyhole ring of 16 capsules, 60 track walls, four
/// perimeter nets, a pillar, and two landing pads
fn course_world() -> World {
    let mut w = World::default();
    let mut id = 0;
    let mut next = || {
        id += 1;
        id
    };
    let rigid = SolidKind::Rigid;
    for i in 0..10 {
        let a = f64::from(i) * 0.63;
        w.add_solid(
            Solid::new(
                SolidShape::Capsule {
                    a: Vec3::new(0.0, 0.0, -0.75),
                    b: Vec3::new(0.0, 0.0, 0.75),
                    radius: 0.0127,
                },
                Vec3::new(4.0 * a.cos(), 4.0 * a.sin(), 0.75),
                Quat::IDENTITY,
                rigid,
            )
            .with_element(next()),
        );
    }
    for i in 0..6 {
        let half = Vec3::new(0.216, 0.216, 0.254);
        w.add_solid(
            Solid::new(
                SolidShape::Cuboid { half },
                Vec3::new(-2.5 + f64::from(i), -3.0, half.z),
                Quat::IDENTITY,
                rigid,
            )
            .with_element(next()),
        );
    }
    for k in 0..16 {
        let t = |k: i32| f64::from(k) / 16.0 * std::f64::consts::TAU;
        let at = |t: f64| Vec3::new(0.0, 0.4 * t.cos(), 0.4 * t.sin());
        w.add_solid(Solid::new(
            SolidShape::Capsule {
                a: at(t(k)),
                b: at(t(k + 1)),
                radius: 0.01,
            },
            Vec3::new(2.0, 0.0, 1.0),
            Quat::IDENTITY,
            rigid,
        ));
    }
    for k in 0..60 {
        w.add_solid(Solid::new(
            SolidShape::Cuboid {
                half: Vec3::new(0.15, 0.005, 0.04),
            },
            Vec3::new(
                -3.0 + f64::from(k % 20) * 0.3,
                3.0 + f64::from(k / 20) * 0.2,
                0.04,
            ),
            Quat::from_euler(0.0, 0.0, 0.1 * f64::from(k)),
            rigid,
        ));
    }
    for (x, y, yaw) in [
        (6.0, 0.0, 0.0),
        (-6.0, 0.0, 0.0),
        (0.0, 6.0, 1.0),
        (0.0, -6.0, 1.0),
    ] {
        w.add_solid(Solid::new(
            SolidShape::Cuboid {
                half: Vec3::new(0.002, 6.0, 1.25),
            },
            Vec3::new(x, y, 1.25),
            Quat::from_euler(0.0, 0.0, yaw * std::f64::consts::FRAC_PI_2),
            SolidKind::Net {
                hit_probability: 0.1,
            },
        ));
    }
    w.add_solid(Solid::new(
        SolidShape::Cylinder {
            radius: 0.05,
            half_height: 0.6,
        },
        Vec3::new(-1.5, 1.5, 0.6),
        Quat::IDENTITY,
        SolidKind::Soft,
    ));
    for (x, y) in [(-1.0, 0.0), (1.0, 1.0)] {
        w.add_patch(FloorPatch {
            shape: PatchShape::Disc {
                center: Vec3::new(x, y, 0.0),
                radius: 0.3,
            },
            thickness: 0.003,
            color: Some(sim_core::ColorClass::Red),
            flow_texture: None,
            ir_reflectivity: None,
            element: Some(next()),
        });
    }
    w
}
