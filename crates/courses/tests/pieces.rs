//! course -> PieceSetup (owner G): unit conversion, id references, the
//! switch conventions of the element library, numbering shared with the
//! visual parts, and the bundled alliance field

use courses::elements::piece_ref;
use courses::pieces::piece_setup;
use courses::{ElementLibrary, LoadedCourse};
use sim_core::pieces::SwitchKind;
use sim_core::{PieceRef, Pieces, TrackColor, TrackPiece, TurnSide};
use std::f64::consts::PI;
use std::path::Path;

const IN: f64 = 0.0254;

/// the field author's library (assets/courses/elements.json), read from disk:
/// `ElementLibrary::bundled()` is empty until it's wired to that file
fn library() -> ElementLibrary {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/elements.json");
    ElementLibrary::load(&path).expect("assets/courses/elements.json loads")
}

fn course(field: &str, elements: &str) -> LoadedCourse {
    let text = format!(
        r#"{{ "format": 1,
  "meta": {{ "name": "t", "kind": "custom", "version": "1", "units": {{ "length": "in", "angle": "deg" }} }},
  "field": {{ {field} }},
  "elements": [{elements}] }}"#
    );
    LoadedCourse::parse_unchecked(&text, None, &library()).expect("course parses")
}

const SMALL: &str = r#"
  { "id": "track_a", "type": "track", "pose": { "x": 100, "y": 10, "yaw": 180 },
    "params": { "segments": [
      { "piece": "straight", "color": "green" },
      { "piece": "straight", "color": "blue" },
      { "piece": "turn45", "color": "blue", "side": "right" },
      { "piece": "straight", "color": "yellow" } ], "loading_raise": 0.75 } },
  { "id": "ball_free", "type": "ball", "pose": { "x": -5, "y": 3 } },
  { "id": "low_a", "type": "low_switch", "pose": { "x": 76, "y": 18, "yaw": 90 } },
  { "id": "goal_a", "type": "goal", "pose": { "x": 20, "y": 0, "yaw": 30 } },
  { "id": "high_a", "type": "high_switch", "pose": { "x": 0, "y": -40, "yaw": 90 },
    "params": { "pole_height": 29, "wire_to": "block_a" } },
  { "id": "block_a", "type": "block", "pose": { "x": 60, "y": 10, "z": 0.5, "yaw": 90 } },
  { "id": "bag_a", "type": "bean_bag", "pose": { "x": 0, "y": -46, "z": 35 }, "params": { "on": "high_a" } },
  { "id": "ball_a", "type": "ball", "pose": { "x": 0, "y": 0 }, "params": { "on": "track_a", "at": 30 } }
"#;

const STATIONS: &str = r#""stations": [
  { "id": "pilot", "kind": "pilot", "center": [-100, 0], "size": [24, 24] },
  { "id": "load_a", "kind": "loading", "center": [110, 10], "size": [24, 24], "supply": 7, "serves": ["track_a"] } ]"#;

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

#[test]
fn an_empty_course_has_no_pieces() {
    let c = course("", "");
    assert!(piece_setup(&c).is_empty());
}

#[test]
fn tracks_come_over_in_si_with_their_segments() {
    let s = piece_setup(&course(STATIONS, SMALL));
    assert_eq!(s.tracks.len(), 1);
    let t = &s.tracks[0];
    assert_eq!(t.id, "track_a");
    assert!(close(t.start.x, 100.0 * IN) && close(t.start.y, 10.0 * IN) && close(t.start.z, 0.0));
    assert!(close(t.yaw, PI));
    assert_eq!(t.segments.len(), 4);
    assert_eq!(t.segments[1].color, TrackColor::Blue);
    assert_eq!(t.segments[2].piece, TrackPiece::Turn45);
    assert_eq!(t.segments[2].side, TurnSide::Right);
    assert_eq!(t.segments[3].color, TrackColor::Yellow);
    // library defaults (assets/courses/elements.json), converted
    assert!(close(t.piece_length, 12.0 * IN));
    assert!(close(t.turn_radius, 3.0 * IN));
    assert!(close(t.channel_width, 1.5 * IN));
    assert!(close(t.channel_depth, 0.5 * IN));
    assert!(close(t.loading_raise, 0.75 * IN));
}

#[test]
fn balls_keep_element_order_and_find_their_track() {
    let s = piece_setup(&course(STATIONS, SMALL));
    assert_eq!(s.balls.len(), 2);
    assert_eq!(s.balls[0].id, "ball_free");
    assert_eq!(s.balls[0].track, None);
    assert!(close(s.balls[0].position.x, -5.0 * IN) && close(s.balls[0].position.y, 3.0 * IN));
    assert_eq!(s.balls[1].track, Some(0));
    assert!(close(s.balls[1].at, 30.0 * IN));
    assert!(close(s.balls[1].diameter, 1.65 * IN));
    assert!(
        (s.balls[1].mass - 0.0034).abs() < 1e-6,
        "{}",
        s.balls[1].mass
    );
    // what the observers load is the library's ball
    assert!(close(s.loaded_ball.diameter, 1.65 * IN));
    assert!((s.loaded_ball.mass - 0.0034).abs() < 1e-6);
}

#[test]
fn switches_share_one_numbering_and_the_high_switch_turns_round() {
    let c = course(STATIONS, SMALL);
    let s = piece_setup(&c);
    assert_eq!(s.switches.len(), 2);
    let (low, high) = (&s.switches[0], &s.switches[1]);
    assert_eq!(low.kind, SwitchKind::Low);
    assert!(close(low.height, 5.126 * IN));
    assert!(close(low.rest_angle, 30f64.to_radians()));
    assert!(close(low.travel, 64f64.to_radians()));
    assert!(close(low.yaw, PI / 2.0));
    assert_eq!(high.kind, SwitchKind::High);
    // the library's +x is the wire end, the sim's the bean bag end
    assert!(close(high.yaw, PI / 2.0 + PI));
    // pivot = cross pole + hanger
    assert!(close(high.height, (29.0 + 5.906) * IN));
    assert_eq!(high.wire_to, Some(0));
    assert_eq!(s.bean_bags[0].on, Some(1));
    // numbering: PieceRef::Switch(n) of element k is setup.switches[n]
    for (k, e) in c.course.elements.iter().enumerate() {
        let id = &e.id;
        match piece_ref(&c, k) {
            Some(PieceRef::Switch(n)) => assert_eq!(&s.switches[n as usize].id, id),
            Some(PieceRef::Ball(n)) => assert_eq!(&s.balls[n as usize].id, id),
            Some(PieceRef::Block(n)) => assert_eq!(&s.blocks[n as usize].id, id),
            Some(PieceRef::BeanBag(n)) => assert_eq!(&s.bean_bags[n as usize].id, id),
            None => {}
        }
    }
}

#[test]
fn goals_blocks_bags_and_stations_come_over() {
    let s = piece_setup(&course(STATIONS, SMALL));
    let g = &s.goals[0];
    assert!(close(g.center.x, 20.0 * IN) && close(g.yaw, 30f64.to_radians()));
    assert!(close(g.side_length, 24.0 * IN));
    let b = &s.blocks[0];
    assert!(close(b.center.z, 0.5 * IN) && close(b.length, 3.25 * IN));
    assert!((b.mass - 0.04394).abs() < 1e-6);
    let bag = &s.bean_bags[0];
    assert!(close(bag.size, 2.5 * IN) && (bag.mass - 0.00709).abs() < 1e-6);
    assert_eq!(
        s.stations.len(),
        1,
        "pilot stations aren't loading stations"
    );
    assert_eq!(s.stations[0].id, "load_a");
    assert_eq!(s.stations[0].supply, 7);
    assert_eq!(s.stations[0].serves, vec![0]);
}

#[test]
fn a_bad_reference_drops_the_link_not_the_piece() {
    let c = course(
        "",
        r#"{ "id": "b1", "type": "ball", "pose": { "x": 1, "y": 2 }, "params": { "on": "nowhere", "at": 3 } },
           { "id": "h1", "type": "high_switch", "pose": { "x": 0, "y": 0 }, "params": { "wire_to": "nothing" } },
           { "id": "bag", "type": "bean_bag", "pose": { "x": 0, "y": 0, "z": 40 }, "params": { "on": "b1" } }"#,
    );
    let s = piece_setup(&c);
    assert_eq!(s.balls.len(), 1);
    assert_eq!(s.balls[0].track, None);
    assert!(close(s.balls[0].position.x, IN));
    assert_eq!(s.switches[0].wire_to, None);
    assert_eq!(s.bean_bags[0].on, None);
    assert!(close(s.bean_bags[0].position.z, 40.0 * IN));
}

/// the bundled alliance field, run through the sim's pieces: every count
/// the setup document gives, every block across track 4, every low switch
/// over a track, and nothing moving without a drone
#[test]
fn the_alliance_field_sets_up_as_the_documents_say() {
    let root =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/fast-track/alliance.json");
    let c = LoadedCourse::load_unchecked(&root, &library()).expect("alliance course loads");
    let s = piece_setup(&c);
    assert_eq!(s.tracks.len(), 4);
    assert_eq!(s.goals.len(), 4);
    assert_eq!(
        s.switches
            .iter()
            .filter(|w| w.kind == SwitchKind::Low)
            .count(),
        4
    );
    assert_eq!(
        s.switches
            .iter()
            .filter(|w| w.kind == SwitchKind::High)
            .count(),
        2
    );
    assert_eq!(s.blocks.len(), 2);
    assert_eq!(s.bean_bags.len(), 2);
    assert!(s.bean_bags.iter().all(|b| b.on.is_some()));
    // setup 5.13: two balls on each of tracks 2 and 3
    for t in [1, 2] {
        assert_eq!(s.balls.iter().filter(|b| b.track == Some(t)).count(), 2);
    }
    // manual v1.2: 18 balls per loading station
    assert_eq!(s.stations.len(), 2);
    assert!(
        s.stations
            .iter()
            .all(|st| st.supply == 18 && st.serves.len() == 2)
    );

    let mut p = Pieces::new(&s, 7);
    let snap = p.snapshot();
    let track_4 = 3;
    for (k, b) in snap.blocks.iter().enumerate() {
        assert_eq!(b.track, Some(track_4), "block {k} lies across track 4");
        assert!(b.blocking);
    }
    // setup 5.3: low switches sit on blue segments; the layout (p40) has
    // two on track 1 and two on track 3
    let mut gated = Vec::new();
    for (k, w) in snap.switches.iter().enumerate() {
        if s.switches[k].kind == SwitchKind::Low {
            assert!(w.track.is_some(), "low switch {k} rests on a track");
            assert!(!w.open, "low switch {k} closes its track at rest");
            gated.push(w.track.unwrap());
        }
    }
    println!("low switches rest on tracks {gated:?}");
    gated.sort();
    assert_eq!(gated, vec![0, 0, 2, 2]);
    let before = p.counts();
    println!("alliance field at the start: {before:?}");
    assert_eq!(before.supply[..2], [18, 18]);
    assert_eq!(before.station_count, 2);
    assert_eq!(before.goal_count, 4);
    assert_eq!(before.bean_bags_cleared, 0);
    assert_eq!(before.out_of_play, 0);
    let still = sim_core::DroneInfluence::absent();
    for _ in 0..1000 {
        p.step(&still, 0.002);
    }
    assert_eq!(p.counts(), before);
    assert!(
        p.snapshot().blocks.iter().all(|b| b.blocking),
        "blocks stay put"
    );
    for k in 0..s.balls.len() {
        assert_eq!(
            p.snapshot().pose(PieceRef::Ball(k as u32)),
            snap.pose(PieceRef::Ball(k as u32)),
            "ball {k} sat still"
        );
    }
}

/// a drone hovering 15 cm over the higher switch's bean bag: the wake tips
/// the plate bean bag end down, the bag slides off and the wire lifts block
/// 1 off track 4. checks the library-to-sim switch convention end to end
#[test]
fn hovering_over_an_alliance_bean_bag_clears_it_and_frees_track_4() {
    use sim_core::motors::motor_positions;
    use sim_core::{DroneInfluence, Profile, Quat, Vec3};
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/fast-track/alliance.json");
    let c = LoadedCourse::load_unchecked(&path, &library()).expect("alliance course loads");
    let s = piece_setup(&c);
    let mut p = Pieces::new(&s, 1);
    let (bag, _) = p.snapshot().pose(PieceRef::BeanBag(0)).expect("bean bag 0");
    let prof = Profile::cde_default();
    let cg = prof.airframe.cg_height;
    let centre = bag + Vec3::new(0.0, 0.0, 0.15 + cg);
    let reach = prof.motors.arm_offset + prof.motors.prop_diameter / 2.0;
    let d = DroneInfluence {
        position: centre,
        attitude: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        rotors: motor_positions(&prof.motors, cg).map(|r| centre + r),
        thrust: [prof.airframe.mass * 9.80665 / 4.0; 4],
        rotor_radius: prof.motors.prop_diameter / 2.0,
        air_density: 1.204,
        hull_min: Vec3::new(-reach, -reach, -cg),
        hull_max: Vec3::new(reach, reach, prof.motors.rotor_height - cg + 0.005),
    };
    for _ in 0..1500 {
        p.step(&d, 0.002);
    }
    let snap = p.snapshot();
    println!(
        "alliance high switch 1 under a hovering drone: turned {:.0} deg, bag cleared {}, block 1 blocking {}",
        snap.switches[0].turned.to_degrees(),
        snap.bean_bags[0].cleared,
        snap.blocks[0].blocking
    );
    assert!(snap.bean_bags[0].cleared);
    assert!(!snap.blocks[0].blocking);
    // the other switch and block are untouched
    assert!(!snap.bean_bags[1].cleared && snap.blocks[1].blocking);
}
