//! a course's game pieces as the sim needs them (tracks, goals, switches,
//! blocks, bean bags, balls, loading stations). owner G.
//!
//! params come from the element library (`LoadedCourse::params`, SI). an
//! element whose params don't resolve falls back to the library defaults so
//! the piece numbering (`elements::piece_ref`: order of that kind in the
//! element list, low and high switches together) never shifts; a broken
//! reference (`on`, `wire_to`, `serves`) drops the link, not the piece. the
//! validator reports both.
//!
//! conventions bridged here:
//!   high switch: the library's local +x is the wire end, the sim's is the
//!   bean bag end, so the yaw turns by half a turn; the sim's `height` is
//!   the pivot axle's, so pole_height + pivot_offset
//!   low switch: the sim finds which end lies over a track itself
//!   block: pose z is its underside (on the rims)

use crate::course::{Element, LoadedCourse, Pose, StationKind};
use crate::library::{ParamValue, Params};
use sim_core::Vec3;
use sim_core::pieces::{
    BallSetup, BallSpec, BeanBagSetup, BlockSetup, GoalSetup, PieceSetup, StationSetup, SwitchKind,
    SwitchSetup, TrackColor, TrackPiece, TrackSegment, TrackSetup, TurnSide,
};
use std::collections::BTreeMap;

/// the sim's pieces for this course (empty when it has none)
pub fn piece_setup(course: &LoadedCourse) -> PieceSetup {
    let units = course.units();
    let elements = &course.course.elements;
    let at = |pose: &Pose| {
        Vec3::new(
            units.length_si(pose.x),
            units.length_si(pose.y),
            units.length_si(pose.z),
        )
    };
    let yaw = |pose: &Pose| units.angle_si(pose.yaw);
    let params = |i: usize| -> Params {
        course.params(i).unwrap_or_else(|_| {
            let bare = Element {
                params: Default::default(),
                ..elements[i].clone()
            };
            course.library.resolve(&bare, units).unwrap_or_default()
        })
    };
    // ids -> index among their own kind, for references
    let index_of = |kinds: &[&str], id: &str| -> Option<usize> {
        if id.is_empty() {
            return None;
        }
        elements
            .iter()
            .filter(|e| kinds.contains(&e.kind.as_str()))
            .position(|e| e.id == id)
    };
    let track_ix = |id: &str| index_of(&["track"], id);
    let switch_ix = |id: &str| index_of(&["low_switch", "high_switch"], id);
    let high_ix = |id: &str| {
        let i = switch_ix(id)?;
        let e = elements.iter().find(|e| e.id == id)?;
        (e.kind == "high_switch").then_some(i)
    };
    let block_ix = |id: &str| index_of(&["block"], id);

    let mut setup = PieceSetup::default();
    for (i, e) in elements.iter().enumerate() {
        match e.kind.as_str() {
            "track" => {
                let p = params(i);
                setup.tracks.push(TrackSetup {
                    id: e.id.clone(),
                    start: at(&e.pose),
                    yaw: yaw(&e.pose),
                    segments: segments(&p),
                    piece_length: len(&p, "piece_length"),
                    turn_radius: len(&p, "turn_radius"),
                    channel_width: len(&p, "channel_width"),
                    channel_depth: len(&p, "channel_depth"),
                    loading_raise: len(&p, "loading_raise"),
                });
            }
            "goal" => {
                let p = params(i);
                setup.goals.push(GoalSetup {
                    id: e.id.clone(),
                    center: at(&e.pose),
                    yaw: yaw(&e.pose),
                    side_length: len(&p, "side_length"),
                    wall_height: len(&p, "wall_height"),
                    wall_thickness: len(&p, "wall_thickness"),
                });
            }
            "low_switch" => {
                let p = params(i);
                setup.switches.push(SwitchSetup {
                    id: e.id.clone(),
                    kind: SwitchKind::Low,
                    base: at(&e.pose),
                    yaw: yaw(&e.pose),
                    height: len(&p, "pivot_height"),
                    plate_length: len(&p, "plate_length"),
                    plate_width: len(&p, "plate_width"),
                    rest_angle: ang(&p, "rest_angle"),
                    travel: ang(&p, "travel"),
                    wire_to: None,
                });
            }
            "high_switch" => {
                let p = params(i);
                setup.switches.push(SwitchSetup {
                    id: e.id.clone(),
                    kind: SwitchKind::High,
                    base: at(&e.pose),
                    yaw: yaw(&e.pose) + std::f64::consts::PI,
                    height: len(&p, "pole_height") + len(&p, "pivot_offset"),
                    plate_length: len(&p, "plate_length"),
                    plate_width: len(&p, "plate_width"),
                    rest_angle: ang(&p, "rest_angle"),
                    travel: ang(&p, "travel"),
                    wire_to: p.choice("wire_to").and_then(block_ix),
                });
            }
            "block" => {
                let p = params(i);
                setup.blocks.push(BlockSetup {
                    id: e.id.clone(),
                    center: at(&e.pose),
                    yaw: yaw(&e.pose),
                    length: len(&p, "length"),
                    width: len(&p, "width"),
                    height: len(&p, "height"),
                    mass: num(&p, "mass"),
                });
            }
            "bean_bag" => {
                let p = params(i);
                setup.bean_bags.push(BeanBagSetup {
                    id: e.id.clone(),
                    on: p.choice("on").and_then(high_ix),
                    position: at(&e.pose),
                    yaw: yaw(&e.pose),
                    size: len(&p, "size"),
                    thickness: len(&p, "thickness"),
                    mass: num(&p, "mass"),
                });
            }
            "ball" => {
                let p = params(i);
                setup.balls.push(BallSetup {
                    id: e.id.clone(),
                    track: p.choice("on").and_then(track_ix),
                    at: len(&p, "at"),
                    position: at(&e.pose),
                    diameter: len(&p, "diameter"),
                    mass: num(&p, "mass"),
                });
            }
            _ => {}
        }
    }
    for st in &course.course.field.stations {
        if st.kind != StationKind::Loading {
            continue;
        }
        setup.stations.push(StationSetup {
            id: st.id.clone(),
            supply: st.supply.unwrap_or(0),
            serves: st.serves.iter().filter_map(|id| track_ix(id)).collect(),
        });
    }
    // what the observers load: the library's ball
    let ball = course
        .library
        .resolve(
            &Element {
                id: "loaded_ball".into(),
                kind: "ball".into(),
                pose: Pose {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    yaw: 0.0,
                },
                params: Default::default(),
                source: None,
                cite: Vec::new(),
                note: None,
            },
            units,
        )
        .unwrap_or_default();
    if ball.length("diameter").is_some() {
        setup.loaded_ball = BallSpec {
            diameter: len(&ball, "diameter"),
            mass: num(&ball, "mass"),
        };
    }
    setup
}

fn len(p: &Params, name: &str) -> f64 {
    p.length(name).unwrap_or(0.0)
}

fn ang(p: &Params, name: &str) -> f64 {
    p.angle(name).unwrap_or(0.0)
}

fn num(p: &Params, name: &str) -> f64 {
    p.number(name).unwrap_or(0.0)
}

fn segments(p: &Params) -> Vec<TrackSegment> {
    let text = |item: &BTreeMap<String, ParamValue>, key: &str| match item.get(key) {
        Some(ParamValue::Choice(s)) | Some(ParamValue::Text(s)) => Some(s.clone()),
        _ => None,
    };
    p.list("segments")
        .unwrap_or(&[])
        .iter()
        .map(|item| TrackSegment {
            piece: match text(item, "piece").as_deref() {
                Some("turn45") => TrackPiece::Turn45,
                Some("turn90") => TrackPiece::Turn90,
                Some("turn180") => TrackPiece::Turn180,
                _ => TrackPiece::Straight,
            },
            color: match text(item, "color").as_deref() {
                Some("blue") => TrackColor::Blue,
                Some("yellow") => TrackColor::Yellow,
                _ => TrackColor::Green,
            },
            side: match text(item, "side").as_deref() {
                Some("right") => TurnSide::Right,
                _ => TurnSide::Left,
            },
        })
        .collect()
}
