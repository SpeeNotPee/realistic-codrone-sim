//! game pieces (M5, agent G): balls in tracks, goals, zones, loading, low
//! and high switches, blocks and bean bags, moved by the drone's wake and
//! hull, and pushing back. numbers printed with --nocapture feed
//! docs/game-pieces.md.

mod common;

use sim_core::clock::{DT, ticks};
use sim_core::motors::motor_positions;
use sim_core::pieces::{BallPlace, BallSpec, BeanBagView, SwitchView};
use sim_core::{
    BallSetup, BeanBagSetup, BlockSetup, Command, DroneInfluence, Environment, GoalSetup,
    PieceParams, PieceRef, PieceSetup, Pieces, Profile, Quat, Sim, StationSetup, SwitchKind,
    SwitchSetup, TrackColor, TrackPiece, TrackSegment, TrackSetup, TurnSide, Vec3, replay,
};

const IN: f64 = 0.0254;
const RADIUS: f64 = 1.65 * IN / 2.0;

fn straight(color: TrackColor) -> TrackSegment {
    TrackSegment {
        piece: TrackPiece::Straight,
        color,
        side: TurnSide::Left,
    }
}

/// a straight track of `n` 0.3 m pieces along `yaw` from `start`
fn track(start: Vec3, yaw: f64, colors: &[TrackColor], raise: f64) -> TrackSetup {
    TrackSetup {
        id: "track".into(),
        start,
        yaw,
        segments: colors.iter().map(|c| straight(*c)).collect(),
        piece_length: 0.3,
        turn_radius: 0.1,
        channel_width: 1.5 * IN,
        channel_depth: 0.5 * IN,
        loading_raise: raise,
    }
}

fn greens(n: usize) -> Vec<TrackColor> {
    vec![TrackColor::Green; n]
}

fn ball_on(track: usize, at: f64) -> BallSetup {
    BallSetup {
        id: "ball".into(),
        track: Some(track),
        at,
        position: Vec3::ZERO,
        diameter: 2.0 * RADIUS,
        mass: 0.12 * 0.02835,
    }
}

/// a level CoDrone EDU at hover thrust (`thrust` share of its weight) with
/// its feet `bottom` m above the floor at (x, y)
fn drone_at(x: f64, y: f64, bottom: f64, thrust: f64) -> DroneInfluence {
    let p = Profile::cde_default();
    let cg = p.airframe.cg_height;
    let c = Vec3::new(x, y, bottom + cg);
    let rotors = motor_positions(&p.motors, cg).map(|r| c + r);
    let each = thrust * p.airframe.mass * 9.80665 / 4.0;
    let reach = p.motors.arm_offset + p.motors.prop_diameter / 2.0;
    DroneInfluence {
        position: c,
        attitude: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        rotors,
        thrust: [each; 4],
        rotor_radius: p.motors.prop_diameter / 2.0,
        air_density: 1.204,
        hull_min: Vec3::new(-reach, -reach, -cg),
        hull_max: Vec3::new(reach, reach, p.motors.rotor_height - cg + 0.005),
    }
}

/// nobody near: a drone sitting far away with its motors off
fn nobody() -> DroneInfluence {
    drone_at(100.0, 100.0, 0.0, 0.0)
}

fn run(p: &mut Pieces, d: &DroneInfluence, seconds: f64) {
    for _ in 0..ticks(seconds) {
        p.step(d, DT);
    }
}

fn ball_s(p: &Pieces, i: u32) -> f64 {
    match p.snapshot().balls[i as usize].place {
        BallPlace::Track { s, .. } => s,
        other => panic!("ball {i} is {other:?}"),
    }
}

fn ball_pos(p: &Pieces, i: u32) -> Vec3 {
    p.snapshot().pose(PieceRef::Ball(i)).unwrap().0
}

fn bundled() -> PieceParams {
    PieceParams::bundled()
}

// ------------------------------------------------------------------ rolling

#[test]
fn a_ball_on_the_raised_loading_zone_rolls_and_stops_where_rolling_resistance_says() {
    let raise = 0.02;
    let setup = PieceSetup {
        tracks: vec![track(Vec3::ZERO, 0.0, &greens(8), raise)],
        balls: vec![ball_on(0, RADIUS)],
        ..PieceSetup::default()
    };
    let mut p = Pieces::new(&setup, 1);
    let c_rr = bundled().ball.rolling_resistance;
    // energy: what the slope gives minus what rolling resistance takes on
    // the way down, then rolling resistance alone on the flat
    let (s0, len) = (RADIUS, 0.3);
    let z0 = raise * (1.0 - s0 / len);
    let cos_b = 1.0 / (1.0 + (raise / len).powi(2)).sqrt();
    let expect = len + (z0 - c_rr * cos_b * (len - s0)) / c_rr;
    let mut stopped_at = None;
    let mut top_speed = 0.0f64;
    let mut last = ball_s(&p, 0);
    for i in 0..ticks(20.0) {
        p.step(&nobody(), DT);
        let s = ball_s(&p, 0);
        top_speed = top_speed.max((s - last) / DT);
        if s == last && i > 100 && stopped_at.is_none() {
            stopped_at = Some(i as f64 * DT);
        }
        last = s;
    }
    let s = ball_s(&p, 0);
    println!(
        "loading zone roll: raise {raise} m, c_rr {c_rr}: stopped at s = {s:.3} m after {:.2} s, top speed {top_speed:.3} m/s (energy estimate without air drag {expect:.3} m)",
        stopped_at.unwrap_or(f64::NAN)
    );
    assert!(stopped_at.is_some(), "the ball comes to rest");
    // still air drag takes a few percent more
    assert!(s < expect && s > 0.93 * expect, "s {s} vs {expect}");
    assert_eq!(p.counts().out_of_play, 0);
}

#[test]
fn a_ball_on_a_flat_track_stays_put() {
    let setup = PieceSetup {
        tracks: vec![track(Vec3::ZERO, 0.0, &greens(4), 0.0)],
        balls: vec![ball_on(0, 0.6)],
        ..PieceSetup::default()
    };
    let mut p = Pieces::new(&setup, 1);
    let before = p.snapshot();
    run(&mut p, &nobody(), 2.0);
    assert_eq!(p.snapshot(), before);
}

// ------------------------------------------------------------------ loading

#[test]
fn loading_takes_a_ball_from_the_supply_and_puts_it_on_a_loading_zone() {
    let setup = PieceSetup {
        tracks: vec![
            track(Vec3::ZERO, 0.0, &greens(4), 0.015),
            track(Vec3::new(0.0, 1.0, 0.0), 0.0, &greens(4), 0.015),
        ],
        stations: vec![StationSetup {
            id: "loading_1".into(),
            supply: 2,
            serves: vec![0, 1],
        }],
        ..PieceSetup::default()
    };
    let mut p = Pieces::new(&setup, 3);
    assert_eq!(p.counts().supply[0], 2);
    assert_eq!(p.counts().station_count, 1);
    assert!(p.load_ball(0));
    assert_eq!(p.counts().supply[0], 1);
    let snap = p.snapshot();
    assert_eq!(snap.balls.len(), 1);
    let BallPlace::Track { track: t0, s } = snap.balls[0].place else {
        panic!("on a track")
    };
    assert!((RADIUS..=0.3).contains(&s), "in the loading zone: {s}");
    // the next one goes to the emptier zone, the other track
    assert!(p.load_ball(0));
    let BallPlace::Track { track: t1, .. } = p.snapshot().balls[1].place else {
        panic!("on a track")
    };
    assert_ne!(t0, t1);
    assert_eq!(p.counts().supply[0], 0);
    assert!(!p.load_ball(0), "supply used up");
    assert!(!p.load_ball(1), "no such station");
    assert_eq!(p.snapshot().balls.len(), 2);
    // loaded balls roll off the raised zone
    run(&mut p, &nobody(), 3.0);
    assert!(ball_s(&p, 0) > 0.3);
}

#[test]
fn the_same_seed_loads_the_same_spots() {
    let setup = PieceSetup {
        tracks: vec![track(Vec3::ZERO, 0.0, &greens(4), 0.0)],
        stations: vec![StationSetup {
            id: "loading_1".into(),
            supply: 18,
            serves: vec![0],
        }],
        loaded_ball: BallSpec::default(),
        ..PieceSetup::default()
    };
    let spots = |seed| {
        let mut p = Pieces::new(&setup, seed);
        for _ in 0..3 {
            p.load_ball(0);
            run(&mut p, &nobody(), 0.1);
        }
        p.snapshot()
    };
    assert_eq!(spots(5), spots(5));
}

// ------------------------------------------------------------------ wake

/// a ball 1 m along a flat track, the drone hovering `bottom` m up and
/// `offset` m from the ball: behind it along the track (`along`) or beside it
fn push(bottom: f64, offset: f64, along: bool, seconds: f64) -> (f64, f64, Pieces) {
    let setup = PieceSetup {
        tracks: vec![track(Vec3::ZERO, 0.0, &greens(20), 0.0)],
        balls: vec![ball_on(0, 1.0)],
        ..PieceSetup::default()
    };
    let mut p = Pieces::new(&setup, 1);
    let d = if along {
        drone_at(1.0 - offset, 0.0, bottom, 1.0)
    } else {
        drone_at(1.0, offset, bottom, 1.0)
    };
    let mut top = 0.0f64;
    let mut last = ball_pos(&p, 0);
    for _ in 0..ticks(seconds) {
        p.step(&d, DT);
        let now = ball_pos(&p, 0);
        top = top.max((now - last).norm() / DT);
        last = now;
    }
    let moved = (ball_pos(&p, 0) - Vec3::new(1.0, 0.0, 0.0))
        .horizontal()
        .norm();
    (moved, top, p)
}

#[test]
fn a_drone_hovering_low_behind_a_ball_pushes_it_along_the_track() {
    for bottom in [0.05, 0.10, 0.20] {
        let (moved, top, p) = push(bottom, 0.10, true, 3.0);
        println!(
            "hover {:>2.0} cm up, 10 cm behind the ball: moved {moved:.2} m in 3 s, top speed {top:.2} m/s, {:?}",
            bottom * 100.0,
            p.snapshot().balls[0].place
        );
        assert!(ball_s(&p, 0) > 1.05, "pushed away from the drone along +x");
        assert!(top > 0.05 && top < 3.0, "plausible speed {top}");
    }
}

#[test]
fn print_wake_push_beside_the_track() {
    for behind in [true, false] {
        for bottom in [0.05, 0.10, 0.20] {
            let (moved, top, p) = push(bottom, 0.10, behind, 3.0);
            println!(
                "hover {:>2.0} cm up, 10 cm {} the ball: moved {moved:.3} m in 3 s, top speed {top:.2} m/s, {:?}",
                bottom * 100.0,
                if behind { "behind" } else { "beside" },
                p.snapshot().balls[0].place
            );
        }
    }
}

/// numbers for docs/game-pieces.md: a 2 cm probe (a drone with a tiny
/// hull, motors off) sinking at 0.5 mm/s onto a switch, like a spring scale
/// pressed on the plate; the push when the plate first turns half a degree
/// (close to the static breakaway force)
fn breakaway(p: &mut Pieces, at: Vec3) -> f64 {
    // let the plate settle on its stop first
    run(p, &nobody(), 1.0);
    let settled = switch(p, 0).turned;
    let start = at.z + 0.04;
    let mut d = drone_at(at.x, at.y, start, 0.0);
    let cg = d.position.z - start;
    d.hull_min = Vec3::new(-0.01, -0.01, -cg);
    d.hull_max = Vec3::new(0.01, 0.01, 0.0);
    let mut touching = false;
    for _ in 0..ticks(20.0) {
        let r = p.step(&d, DT);
        if switch(p, 0).turned - settled > 0.5f64.to_radians() {
            return r.force.z;
        }
        touching |= r.force.z > 0.0;
        // fast until it touches, then slow
        let speed = if touching { 0.0005 } else { 0.005 };
        d.velocity = Vec3::new(0.0, 0.0, -speed);
        d.position.z -= speed * DT;
        for r in &mut d.rotors {
            r.z -= speed * DT;
        }
    }
    f64::NAN
}

#[test]
fn print_switch_breakaway_push() {
    let s_gate = 0.45;
    let mut p = Pieces::new(&low_switch_field(s_gate), 1);
    let length = 20.079 * IN;
    let base = low_switch_field(s_gate).switches[0].base;
    let out = 0.4 * length * 32f64.to_radians().cos();
    let end_y = base.y + out;
    let end_z = 5.126 * IN + 0.4 * length * 32f64.to_radians().sin();
    let low = breakaway(&mut p, Vec3::new(s_gate, end_y, end_z));
    let setup = high_switch_field(0.4, true);
    let top = pivot_height(&setup);
    let mut p = Pieces::new(&setup, 1);
    let high = breakaway(&mut p, Vec3::new(0.4 + 0.22, 0.7, top));
    println!(
        "push that starts a switch turning (2 cm probe sinking 0.5 mm/s, {:.2} m from the low pivot, 0.22 m from the high one): low {low:.3} N, high (bag end, block on the wire) {high:.3} N; the drone weighs {:.3} N",
        out,
        Profile::cde_default().airframe.mass * 9.80665
    );
    assert!(low > 0.0 && high > 0.0);
}

#[test]
fn a_drone_far_away_or_without_thrust_moves_nothing() {
    let (moved, _, _) = push(0.1, 3.0, true, 1.0);
    assert_eq!(moved, 0.0);
    let setup = PieceSetup {
        tracks: vec![track(Vec3::ZERO, 0.0, &greens(4), 0.0)],
        balls: vec![ball_on(0, 0.6)],
        ..PieceSetup::default()
    };
    let mut p = Pieces::new(&setup, 1);
    run(&mut p, &drone_at(0.5, 0.0, 0.1, 0.0), 1.0);
    assert_eq!(ball_s(&p, 0), 0.6);
}

// ------------------------------------------------------------------ goals and zones

/// a short steep track ending 5 in inside a goal (setup 5.11)
fn goal_field() -> PieceSetup {
    let side = 24.0 * IN;
    let len = 0.9;
    // the goal's corner points back at the track (yaw pi), and the track's
    // end sits 5 in inside that corner
    let corner = len - 5.0 * IN;
    let centre = corner + side / 3f64.sqrt();
    PieceSetup {
        tracks: vec![track(Vec3::ZERO, 0.0, &greens(3), 0.05)],
        goals: vec![GoalSetup {
            id: "goal_1".into(),
            center: Vec3::new(centre, 0.0, 0.0),
            yaw: std::f64::consts::PI,
            side_length: side,
            wall_height: 2.0 * IN,
            wall_thickness: 0.004,
        }],
        balls: vec![ball_on(0, RADIUS)],
        ..PieceSetup::default()
    }
}

#[test]
fn a_ball_rolling_off_the_track_end_lands_in_the_goal_and_counts() {
    let mut p = Pieces::new(&goal_field(), 1);
    assert_eq!(p.counts().goal_count, 1);
    assert_eq!(p.counts().goals[0], 0);
    run(&mut p, &nobody(), 6.0);
    let snap = p.snapshot();
    assert_eq!(
        snap.balls[0].place,
        BallPlace::Goal(0),
        "{:?}",
        snap.balls[0]
    );
    assert_eq!(p.counts().goals[0], 1);
    assert_eq!(p.counts().out_of_play, 0);
    assert_eq!(p.counts().scoring_zone, 0, "in a goal is not in a zone");
    // it stays inside the triangle
    let pos = ball_pos(&p, 0);
    assert!(pos.x > 0.9 - 5.0 * IN && pos.x < 0.9 + 0.6, "{pos:?}");
    run(&mut p, &nobody(), 3.0);
    assert_eq!(p.counts().goals[0], 1);
}

#[test]
fn a_ball_on_the_track_inside_the_goal_already_counts() {
    let mut setup = goal_field();
    setup.tracks[0].loading_raise = 0.0;
    setup.balls = vec![ball_on(0, 0.9 - 0.03), ball_on(0, 0.5)];
    let p = Pieces::new(&setup, 1);
    assert_eq!(p.counts().goals[0], 1);
    assert_eq!(p.snapshot().balls[0].place, BallPlace::Goal(0));
}

#[test]
fn a_ball_off_a_loose_track_end_is_out_of_play() {
    let mut setup = goal_field();
    setup.goals.clear();
    let mut p = Pieces::new(&setup, 1);
    run(&mut p, &nobody(), 6.0);
    assert_eq!(p.snapshot().balls[0].place, BallPlace::Out);
    assert_eq!(p.counts().out_of_play, 1);
}

#[test]
fn the_scoring_zone_counts_balls_on_or_beyond_yellow_and_not_in_a_goal() {
    use TrackColor::*;
    let mut setup = goal_field();
    setup.tracks[0] = track(Vec3::ZERO, 0.0, &[Green, Blue, Yellow, Green, Green], 0.0);
    // the goal sits at the end of this longer track
    setup.goals[0].center.x += 0.6;
    setup.balls = vec![
        ball_on(0, 0.15),       // green before
        ball_on(0, 0.45),       // blue before
        ball_on(0, 0.6 + 0.03), // on yellow
        ball_on(0, 1.2),        // beyond
        ball_on(0, 1.5 - 0.03), // in the goal
    ];
    let mut p = Pieces::new(&setup, 1);
    let c = p.counts();
    assert_eq!(c.scoring_zone, 2);
    assert_eq!(c.goals[0], 1);
    let zone: Vec<bool> = p.snapshot().balls.iter().map(|b| b.scoring_zone).collect();
    assert_eq!(zone, vec![false, false, true, true, false]);
    run(&mut p, &nobody(), 0.5);
    assert_eq!(p.counts(), c);
}

// ------------------------------------------------------------------ switches and blocks

/// a low switch whose -x end lies across a track at s_gate on a slope
fn low_switch_field(s_gate: f64) -> PieceSetup {
    // track along +x, a long first piece sloping down
    let mut t = track(Vec3::ZERO, 0.0, &greens(4), 0.04);
    t.piece_length = 0.6;
    let rest = 32f64.to_radians();
    let length = 20.079 * IN;
    // the plate runs across the track (along +y), its -y end on the track
    let reach = 0.5 * length * rest.cos() - 2.0 * IN;
    PieceSetup {
        tracks: vec![t],
        switches: vec![SwitchSetup {
            id: "low_switch_1".into(),
            kind: SwitchKind::Low,
            base: Vec3::new(s_gate, reach, 0.0),
            yaw: -std::f64::consts::FRAC_PI_2,
            height: 5.126 * IN,
            plate_length: length,
            plate_width: 9.055 * IN,
            rest_angle: rest,
            travel: 2.0 * rest,
            wire_to: None,
        }],
        balls: vec![ball_on(0, RADIUS)],
        ..PieceSetup::default()
    }
}

fn switch(p: &Pieces, i: u32) -> SwitchView {
    p.snapshot().switches[i as usize]
}

/// drone hull pressing straight down onto a point from 3 cm above, sinking
/// at `speed` for `seconds` (never below 1 cm off the floor), motors off
/// (contact only). returns the most upward push the drone felt and the
/// most switch 0 turned
fn press_down(p: &mut Pieces, at: Vec3, speed: f64, seconds: f64) -> (f64, f64) {
    let mut d = drone_at(at.x, at.y, at.z + 0.03, 0.0);
    let mut most_up = 0.0f64;
    let mut most_turned = 0.0f64;
    for _ in 0..ticks(seconds) {
        let r = p.step(&d, DT);
        most_up = most_up.max(r.force.z);
        most_turned = most_turned.max(switch(p, 0).turned);
        let bottom = d.position.z + d.hull_min.z;
        let dz = (speed * DT).min(bottom - 0.01).max(0.0);
        d.velocity = Vec3::new(0.0, 0.0, -dz / DT);
        d.position.z -= dz;
        for r in &mut d.rotors {
            r.z -= dz;
        }
    }
    (most_up, most_turned)
}

#[test]
fn a_low_switch_blocks_its_track_until_tipped_and_then_stays_open() {
    let s_gate = 0.45;
    let mut p = Pieces::new(&low_switch_field(s_gate), 1);
    let sw = switch(&p, 0);
    assert_eq!(sw.kind, SwitchKind::Low);
    assert!(!sw.open, "closed at the start");
    run(&mut p, &nobody(), 3.0);
    let s = ball_s(&p, 0);
    let stop = s_gate - 0.5 * 9.055 * IN - RADIUS;
    assert!((s - stop).abs() < 0.01, "held at the plate: {s} vs {stop}");
    assert!(switch(&p, 0).turned.abs() < 1e-9, "the plate didn't move");
    // press the raised +y end down
    let length = 20.079 * IN;
    let base = low_switch_field(s_gate).switches[0].base;
    let end_y = base.y + 0.4 * length * 32f64.to_radians().cos();
    let end_z = 5.126 * IN + 0.4 * length * 32f64.to_radians().sin();
    let (pushed, turned) = press_down(&mut p, Vec3::new(s_gate, end_y, end_z), 0.15, 2.0);
    println!(
        "low switch: the drone felt up to {pushed:.3} N pressing the plate, it turned {:.0} deg",
        turned.to_degrees()
    );
    assert!(pushed > 0.0);
    // drone gone: it stays open (bistable) and the ball rolls through
    run(&mut p, &nobody(), 3.0);
    let sw = switch(&p, 0);
    assert!(sw.open, "open after tipping: {sw:?}");
    assert!(
        sw.turned > 1.0,
        "tipped over to the other end: {}",
        sw.turned
    );
    assert!(
        ball_s(&p, 0) > s_gate + 0.2,
        "rolled past: {}",
        ball_s(&p, 0)
    );
}

/// a track sloping down past a block across it, and a high switch wired to
/// that block, 0.7 m to the side
fn high_switch_field(block_s: f64, bag: bool) -> PieceSetup {
    let mut t = track(Vec3::ZERO, 0.0, &greens(4), 0.04);
    t.piece_length = 0.6;
    // pivot 15 cm over the 29 in cross pole (setup p34)
    let pole = 29.0 * IN + 0.15;
    PieceSetup {
        tracks: vec![t],
        blocks: vec![BlockSetup {
            id: "block_1".into(),
            center: Vec3::new(block_s, 0.0, 0.0),
            // across the track
            yaw: std::f64::consts::FRAC_PI_2,
            length: 3.25 * IN,
            width: 1.25 * IN,
            height: 0.75 * IN,
            mass: 1.55 * 0.02835,
        }],
        switches: vec![SwitchSetup {
            id: "high_switch_1".into(),
            kind: SwitchKind::High,
            base: Vec3::new(block_s, 0.7, 0.0),
            // plate along x, the wire end (-x) toward the track side
            yaw: 0.0,
            height: pole,
            plate_length: 20.079 * IN,
            plate_width: 9.055 * IN,
            rest_angle: 0.0,
            travel: 45f64.to_radians(),
            wire_to: Some(0),
        }],
        bean_bags: if bag {
            vec![BeanBagSetup {
                id: "bean_bag_1".into(),
                on: Some(0),
                position: Vec3::ZERO,
                yaw: 0.0,
                size: 2.5 * IN,
                thickness: 0.5 * IN,
                mass: 0.25 * 0.02835,
            }]
        } else {
            Vec::new()
        },
        balls: vec![ball_on(0, RADIUS)],
        ..PieceSetup::default()
    }
}

fn pivot_height(setup: &PieceSetup) -> f64 {
    setup.switches[0].height
}

#[test]
fn a_level_high_switch_with_its_bean_bag_stays_put() {
    let setup = high_switch_field(0.4, true);
    let mut p = Pieces::new(&setup, 1);
    run(&mut p, &nobody(), 3.0);
    let sw = switch(&p, 0);
    assert!(sw.turned.abs() < 1e-3, "level: {}", sw.turned);
    assert_eq!(p.counts().bean_bags_cleared, 0);
    assert!(p.snapshot().blocks[0].blocking);
    let bag: BeanBagView = p.snapshot().bean_bags[0];
    assert!(!bag.cleared);
    // the bag rides on the plate, 6 in out on the +x end
    assert!(
        (bag.pose.position.x - (0.4 + 0.152)).abs() < 0.01,
        "{bag:?}"
    );
    assert!(bag.pose.position.z > pivot_height(&setup));
}

#[test]
fn balls_stop_at_a_block_and_pass_once_the_high_switch_pulls_it_off() {
    let block_s = 0.4;
    let setup = high_switch_field(block_s, false);
    let mut p = Pieces::new(&setup, 1);
    assert!(p.snapshot().blocks[0].blocking);
    run(&mut p, &nobody(), 3.0);
    let s = ball_s(&p, 0);
    let stop = block_s - 0.5 * 1.25 * IN - RADIUS;
    assert!((s - stop).abs() < 0.01, "held at the block: {s} vs {stop}");
    // the drone pushes the +x end of the plate down
    let top = pivot_height(&setup);
    let (pushed, turned) = press_down(&mut p, Vec3::new(block_s + 0.2, 0.7, top), 0.15, 2.0);
    println!(
        "high switch: the drone felt up to {pushed:.3} N pressing the plate, it turned up to {:.0} deg, now {:.0} deg",
        turned.to_degrees(),
        switch(&p, 0).turned.to_degrees()
    );
    assert!(turned > 0.3, "tipped: {turned}");
    run(&mut p, &nobody(), 3.0);
    let block = p.snapshot().blocks[0];
    assert!(!block.blocking, "pulled off the track: {block:?}");
    assert!(block.pose.position.y > 0.03, "toward the switch: {block:?}");
    assert!(
        ball_s(&p, 0) > block_s + 0.1,
        "the ball rolled on: {}",
        ball_s(&p, 0)
    );
}

#[test]
fn a_bean_bag_clears_when_its_plate_tips() {
    let setup = high_switch_field(0.4, true);
    let mut p = Pieces::new(&setup, 1);
    let top = pivot_height(&setup);
    press_down(&mut p, Vec3::new(0.4 + 0.22, 0.7, top), 0.15, 2.0);
    run(&mut p, &nobody(), 2.0);
    let bag = p.snapshot().bean_bags[0];
    assert!(bag.cleared, "{bag:?}");
    assert_eq!(p.counts().bean_bags_cleared, 1);
    assert!(bag.pose.position.z < 0.05, "on the floor: {bag:?}");
}

#[test]
fn the_wake_of_a_drone_hovering_over_the_bag_end_tips_a_high_switch() {
    let setup = high_switch_field(0.4, true);
    let mut p = Pieces::new(&setup, 1);
    let top = pivot_height(&setup);
    // hovering 15 cm over the bag end
    let d = drone_at(0.4 + 0.18, 0.7, top + 0.15, 1.0);
    run(&mut p, &d, 3.0);
    let sw = switch(&p, 0);
    let c = p.counts();
    println!(
        "wake over a high switch from 15 cm: turned {:.1} deg, bean bags cleared {}, block blocking {}",
        sw.turned.to_degrees(),
        c.bean_bags_cleared,
        p.snapshot().blocks[0].blocking
    );
    assert!(sw.turned > 0.3, "{sw:?}");
    assert_eq!(c.bean_bags_cleared, 1);
}

#[test]
fn the_drone_feels_a_plate_it_presses_on() {
    let setup = high_switch_field(0.4, false);
    let mut p = Pieces::new(&setup, 1);
    let top = pivot_height(&setup);
    // hull bottom 2 mm into the plate's top, just past the -x end's level
    // stop side (the stop holds the plate, so the plate can't give way)
    let mut d = drone_at(0.4 - 0.15, 0.7, top + 0.002 - 0.002 - 0.001, 0.0);
    d.velocity = Vec3::ZERO;
    let r = p.step(&d, DT);
    assert!(r.force.z > 0.1, "pushed up: {r:?}");
    assert!(r.force.x.abs() < 1e-9 && r.force.y.abs() < 1e-9);
    // a still drone pressing level gets no net twist about x or y beyond
    // what the off-centre touches give, and nothing about z
    assert!(r.torque.z.abs() < 1e-9);
}

// ------------------------------------------------------------------ in the sim

fn field_near_the_drone() -> PieceSetup {
    PieceSetup {
        tracks: vec![
            // starts 10 cm in front of the drone, running away from it
            track(Vec3::new(0.1, 0.0, 0.0), 0.0, &greens(10), 0.0),
            track(Vec3::new(-1.0, 0.5, 0.0), 0.0, &greens(10), 0.015),
        ],
        balls: vec![ball_on(0, 0.06), ball_on(1, 1.2)],
        stations: vec![StationSetup {
            id: "loading_1".into(),
            supply: 18,
            serves: vec![1],
        }],
        ..PieceSetup::default()
    }
}

#[test]
fn empty_pieces_leave_a_run_bit_identical() {
    let run = |pieces: bool| {
        let mut sim = Sim::new(&common::profile(), Environment::standard(), 9);
        if pieces {
            sim.set_pieces(&PieceSetup::default());
        }
        common::take_off(&mut sim, 1.0);
        sim.run_for(1.0);
        format!("{:?}", sim.snapshot())
    };
    assert_eq!(run(false), run(true));
}

#[test]
fn a_drone_taking_off_beside_balls_blows_them_and_the_counts_ride_in_the_snapshot() {
    let mut sim = Sim::new(&common::profile(), Environment::ideal(), 2);
    sim.set_pieces(&field_near_the_drone());
    let before = sim.pieces().snapshot();
    assert_eq!(sim.snapshot().pieces.supply[0], 18);
    common::take_off(&mut sim, 1.0);
    let after = sim.pieces().snapshot();
    let moved = (after.pose(PieceRef::Ball(0)).unwrap().0
        - before.pose(PieceRef::Ball(0)).unwrap().0)
        .norm();
    let s = ball_s(sim.pieces(), 0);
    println!("takeoff with a ball 16 cm ahead on a track: it moved {moved:.3} m (s {s:.3})");
    assert!(s > 0.1, "blown away along the track: {s}");
    assert_eq!(sim.snapshot().pieces, sim.pieces().counts());
}

#[test]
fn load_ball_goes_through_the_input_log_and_replays_exactly() {
    let env = Environment::standard();
    let mut sim = Sim::new(&common::profile(), env, 4);
    sim.set_pieces(&field_near_the_drone());
    sim.apply(Command::TakeOff);
    sim.run_for(0.5);
    assert!(sim.load_ball(0));
    sim.run_for(0.7);
    assert!(sim.load_ball(0));
    assert!(!sim.load_ball(3), "no such station");
    sim.run_for(2.0);
    assert_eq!(sim.snapshot().pieces.supply[0], 16);
    let loads = sim
        .input_log()
        .entries
        .iter()
        .filter(|e| e.command == Command::LoadBall { station: 0 })
        .count();
    assert_eq!(loads, 2);
    // replay: same seed, same pieces, the logged commands on their ticks
    let log = sim.input_log().clone();
    let mut again = Sim::new(&common::profile(), env, log.seed);
    again.set_pieces(&field_near_the_drone());
    let mut entries = log.entries.iter().peekable();
    while again.tick() < sim.tick() {
        while let Some(e) = entries.next_if(|e| e.tick <= again.tick()) {
            again.apply(e.command);
        }
        again.step();
    }
    assert_eq!(again.pieces().snapshot(), sim.pieces().snapshot());
    assert_eq!(
        format!("{:?}", again.snapshot()),
        format!("{:?}", sim.snapshot())
    );
    // without pieces a replay ignores the loads and stays a plain flight
    let plain = replay(&common::profile(), env, &log, 10);
    assert_eq!(plain.pieces().counts().supply[0], 0);
}
