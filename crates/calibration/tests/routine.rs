//! the calibration routine: the bundled file's content and the hard limits
//! `Routine::check` enforces (contract section 5).

use calibration::routine::{
    Axis, Direction, Limits, Phase, Routine, Segment, SegmentKind, segment_id,
};
use std::collections::BTreeMap;

fn bundled() -> Routine {
    Routine::bundled()
}

fn seg(id: &str, kind: SegmentKind) -> Segment {
    Segment {
        id: id.into(),
        kind,
    }
}

fn step(id: &str, axis: Axis, amount: i8, duration_s: f64) -> Segment {
    seg(
        id,
        SegmentKind::Step {
            axis,
            amount,
            duration_s,
            rest_s: 2.5,
        },
    )
}

fn flight(id: &str, middle: Vec<Segment>) -> Phase {
    let mut segments = vec![seg("takeoff", SegmentKind::Takeoff)];
    segments.extend(middle);
    segments.push(seg("land", SegmentKind::Land));
    Phase {
        id: id.into(),
        title: id.into(),
        instructions: String::new(),
        flight: true,
        min_battery: 50.0,
        segments,
    }
}

fn routine(phases: Vec<Phase>) -> Routine {
    Routine {
        format: 1,
        name: "test".into(),
        area_m: [3.0, 3.0],
        checklist: vec![],
        phases,
    }
}

fn speed(level: u8) -> Segment {
    seg("speed", SegmentKind::Speed { level })
}

fn check_err(r: &Routine) -> String {
    r.check().expect_err("the check should refuse this routine")
}

// ---------------------------------------------------------------- bundled content

#[test]
fn the_bundled_routine_passes_its_own_check() {
    bundled().check().unwrap();
}

#[test]
fn every_flight_phase_starts_with_takeoff_and_lands_before_any_truth() {
    for p in bundled().phases.iter().filter(|p| p.flight) {
        assert!(
            matches!(p.segments[0].kind, SegmentKind::Takeoff),
            "{} starts with {:?}",
            p.id,
            p.segments[0].kind
        );
        let land = p
            .segments
            .iter()
            .position(|s| matches!(s.kind, SegmentKind::Land))
            .unwrap_or_else(|| panic!("{} has no land", p.id));
        assert!(
            p.segments[land + 1..]
                .iter()
                .all(|s| matches!(s.kind, SegmentKind::Truth { .. })),
            "{}: only truth segments may follow the landing",
            p.id
        );
    }
}

#[test]
fn flight_phases_need_at_least_40_percent_and_the_battery_phase_lands_at_35() {
    let r = bundled();
    for p in r.phases.iter().filter(|p| p.flight) {
        assert!(
            p.min_battery >= 40.0,
            "{} min_battery {}",
            p.id,
            p.min_battery
        );
    }
    let battery = r.phase("battery").expect("a battery phase");
    let until: Vec<f64> = battery
        .segments
        .iter()
        .filter_map(|s| match s.kind {
            SegmentKind::Hover { until_battery, .. } => until_battery,
            _ => None,
        })
        .collect();
    assert_eq!(until, vec![35.0]);
}

#[test]
fn the_routine_has_every_part_the_spec_asks_for() {
    let r = bundled();
    let hover = r.phase("hover").unwrap();
    assert!(
        hover
            .segments
            .iter()
            .any(|s| matches!(s.kind, SegmentKind::Hover { duration_s, .. } if duration_s == 20.0))
    );
    let takeoffs = r
        .phases
        .iter()
        .filter(|p| p.id.starts_with("takeoff-land"))
        .count();
    assert!(takeoffs >= 2, "{takeoffs} takeoff-land phases");
    // a steps phase per level and axis, flown at that level
    for level in 1..=3u8 {
        for axis in ["pitch", "roll", "yaw", "throttle"] {
            let id = format!("steps-s{level}-{axis}");
            let p = r.phase(&id).unwrap_or_else(|| panic!("no phase {id}"));
            assert!(
                p.segments
                    .iter()
                    .any(|s| matches!(s.kind, SegmentKind::Speed { level: l } if l == level)),
                "{id} doesn't set speed level {level}"
            );
        }
    }
    // turns of 90, 180 and 360 both ways
    let turns = r.phase("turns").unwrap();
    for d in [90.0, 180.0, 360.0, -90.0, -180.0, -360.0] {
        assert!(
            turns
                .segments
                .iter()
                .any(|s| matches!(s.kind, SegmentKind::Turn { degrees, .. } if degrees == d)),
            "no {d} degree turn"
        );
    }
    // captures
    for (id, n) in [
        ("capture-color", 9),
        ("capture-range-front", 15),
        ("capture-range-bottom", 5),
    ] {
        let p = r.phase(id).unwrap_or_else(|| panic!("no phase {id}"));
        assert!(!p.flight);
        assert_eq!(p.segments.len(), n, "{id}");
    }
    assert!(r.phase("capture-controller").is_some());
}

#[test]
fn moves_cover_50_100_200_cm_in_four_directions_with_three_100_cm_truths_each() {
    let r = bundled();
    for dir in [
        Direction::Forward,
        Direction::Backward,
        Direction::Left,
        Direction::Right,
    ] {
        let mut hundreds = 0;
        for dist in [50.0, 100.0, 200.0] {
            // the measured move: the one a truth segment points at
            let phases: Vec<&Phase> = r
                .phases
                .iter()
                .filter(|p| {
                    p.segments.iter().any(|s| {
                        let SegmentKind::Truth { move_segment } = &s.kind else {
                            return false;
                        };
                        p.segments.iter().any(|m| {
                            &m.id == move_segment
                                && matches!(m.kind, SegmentKind::Move { direction, distance_cm, .. }
                                    if direction == dir && distance_cm == dist)
                        })
                    })
                })
                .collect();
            assert!(!phases.is_empty(), "no measured {dist} cm {dir:?} move");
            if dist == 100.0 {
                hundreds += phases.len();
            }
        }
        assert!(hundreds >= 3, "{dir:?}: {hundreds} measured 100 cm moves");
    }
}

#[test]
fn step_pulses_come_in_plus_minus_pairs_with_alternating_signs_and_long_rests() {
    let r = bundled();
    for p in r.phases.iter().filter(|p| p.id.starts_with("steps-")) {
        let pulses: Vec<(i8, f64, f64)> = p
            .segments
            .iter()
            .filter_map(|s| match s.kind {
                SegmentKind::Step {
                    amount,
                    duration_s,
                    rest_s,
                    ..
                } => Some((amount, duration_s, rest_s)),
                _ => None,
            })
            .collect();
        assert!(!pulses.is_empty(), "{}", p.id);
        for w in pulses.windows(2) {
            assert_ne!(
                w[0].0.signum(),
                w[1].0.signum(),
                "{}: signs alternate",
                p.id
            );
        }
        let mut plus: Vec<(i8, u64)> = pulses
            .iter()
            .filter(|s| s.0 > 0)
            .map(|s| (s.0, s.1.to_bits()))
            .collect();
        let mut minus: Vec<(i8, u64)> = pulses
            .iter()
            .filter(|s| s.0 < 0)
            .map(|s| (-s.0, s.1.to_bits()))
            .collect();
        plus.sort();
        minus.sort();
        assert_eq!(plus, minus, "{}: every pulse is flown both ways", p.id);
        assert!(pulses.iter().all(|s| s.2 >= 2.5), "{}: rest >= 2.5 s", p.id);
    }
}

#[test]
fn step_phases_stay_under_about_90_s_of_flight() {
    let r = bundled();
    for p in r.phases.iter().filter(|p| p.id.starts_with("steps-")) {
        let t: f64 = p
            .segments
            .iter()
            .map(|s| match s.kind {
                SegmentKind::Step {
                    duration_s, rest_s, ..
                } => duration_s + rest_s,
                SegmentKind::Hover { duration_s, .. } => duration_s,
                _ => 0.0,
            })
            .sum();
        assert!(t <= 80.0, "{}: {t} s of pulses and hovers", p.id);
    }
}

#[test]
fn the_predicted_path_of_every_bundled_flight_stays_inside_the_limits() {
    let r = bundled();
    let lim = Limits::cde_default();
    let mut peak_xy: f64 = 0.0;
    for p in r.phases.iter().filter(|p| p.flight) {
        let path = p.predict(&lim);
        assert_eq!(path.len(), p.segments.len(), "{}", p.id);
        for pt in &path {
            assert!(pt.x.abs() <= lim.max_excursion_m + 1e-9, "{} {pt:?}", p.id);
            assert!(pt.y.abs() <= lim.max_excursion_m + 1e-9, "{} {pt:?}", p.id);
            peak_xy = peak_xy.max(pt.x.abs()).max(pt.y.abs());
            if pt.airborne {
                assert!(pt.z >= lim.min_height_m - 1e-9, "{} {pt:?}", p.id);
                assert!(pt.z <= lim.max_height_m + 1e-9, "{} {pt:?}", p.id);
            }
        }
        // every flight ends back on the floor
        let last = path.iter().rev().find(|pt| !pt.airborne).unwrap();
        assert_eq!(last.z, 0.0);
    }
    // the moves use the full allowance
    assert!((peak_xy - 1.0).abs() < 1e-9, "peak {peak_xy}");
}

#[test]
fn the_prediction_uses_the_published_speeds() {
    let lim = Limits::cde_default();
    assert_eq!(lim.top_speed, 2.5);
    assert_eq!(lim.speed_levels, [0.3, 0.7, 1.0]);
    assert_eq!(lim.coast_s, 0.5);
    // 50 % pitch for 1.5 s at S1: 2.5 * 0.3 * 0.5 * (1.5 + 0.5) = 0.75 m forward
    let p = flight("x", vec![speed(1), step("p", Axis::Pitch, 50, 1.5)]);
    let path = p.predict(&lim);
    assert!((path[2].x - 0.75).abs() < 1e-12, "{:?}", path[2]);
    assert!(path[2].y.abs() < 1e-12);
    // roll right is -y
    let p = flight("x", vec![speed(1), step("r", Axis::Roll, 50, 1.5)]);
    assert!((p.predict(&lim)[2].y + 0.75).abs() < 1e-12);
}

#[test]
fn segment_ids_join_phase_and_segment() {
    assert_eq!(
        segment_id("steps-s2-pitch", "pitch+50-0.5"),
        "steps-s2-pitch.pitch+50-0.5"
    );
    for p in &bundled().phases {
        for s in &p.segments {
            assert!(!s.id.contains('.'), "{}.{} has a dot", p.id, s.id);
            assert!(!s.id.contains(','), "{}.{} has a comma", p.id, s.id);
        }
        assert!(!p.id.contains('.') && !p.id.contains(','), "{}", p.id);
    }
}

#[test]
fn the_bundled_file_round_trips_through_json() {
    let r = bundled();
    let text = serde_json::to_string_pretty(&r).unwrap();
    assert_eq!(Routine::parse(&text).unwrap(), r);
}

// ---------------------------------------------------------------- refusals

#[test]
fn a_flight_phase_without_takeoff_first_is_refused() {
    let mut p = flight("a", vec![]);
    p.segments.remove(0);
    p.segments.insert(
        0,
        seg(
            "h",
            SegmentKind::Hover {
                duration_s: 1.0,
                until_battery: None,
            },
        ),
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a") && e.contains("takeoff"), "{e}");
}

#[test]
fn a_flight_phase_without_a_landing_is_refused() {
    let mut p = flight("a", vec![]);
    p.segments.pop();
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("land"), "{e}");
}

#[test]
fn only_truth_may_follow_the_landing() {
    let mut p = flight("a", vec![]);
    p.segments.push(seg(
        "h",
        SegmentKind::Hover {
            duration_s: 1.0,
            until_battery: None,
        },
    ));
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("land"), "{e}");
}

#[test]
fn two_takeoffs_in_one_phase_are_refused() {
    let p = flight(
        "a",
        vec![
            seg("land2", SegmentKind::Land),
            seg("takeoff2", SegmentKind::Takeoff),
        ],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("one flight") || e.contains("takeoff"), "{e}");
}

#[test]
fn a_low_start_battery_is_refused() {
    let mut p = flight("a", vec![]);
    p.min_battery = 30.0;
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("min_battery"), "{e}");
}

#[test]
fn hovering_below_the_owners_battery_floor_is_refused() {
    let p = flight(
        "a",
        vec![seg(
            "h",
            SegmentKind::Hover {
                duration_s: 300.0,
                until_battery: Some(30.0),
            },
        )],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("until_battery"), "{e}");
}

#[test]
fn a_full_stick_pitch_pulse_at_s3_breaks_the_excursion_limit() {
    let p = flight("a", vec![speed(3), step("p", Axis::Pitch, 100, 1.5)]);
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a.p") && e.contains("1.0 m"), "{e}");
}

#[test]
fn a_step_before_any_speed_segment_is_judged_at_s3() {
    // 25 % for 1.5 s: 0.375 m at S1 but 1.25 m at S3
    let p = flight("a", vec![step("p", Axis::Pitch, 25, 1.5)]);
    assert!(check_err(&routine(vec![p])).contains("a.p"));
    let p = flight("a", vec![speed(1), step("p", Axis::Pitch, 25, 1.5)]);
    routine(vec![p]).check().unwrap();
}

#[test]
fn pulses_add_up_across_a_phase() {
    // 0.75 m each at S1: two forward pulses end 1.5 m out
    let p = flight(
        "a",
        vec![
            speed(1),
            step("p1", Axis::Pitch, 50, 1.5),
            step("p2", Axis::Pitch, 50, 1.5),
        ],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a.p2"), "{e}");
}

#[test]
fn a_yaw_turn_rotates_later_pulses() {
    // a 90 degree turn left turns a forward pulse into a +y one
    let lim = Limits::cde_default();
    let p = flight(
        "a",
        vec![
            speed(1),
            seg(
                "t",
                SegmentKind::Turn {
                    degrees: 90.0,
                    rest_s: 1.0,
                },
            ),
            step("p", Axis::Pitch, 50, 1.5),
        ],
    );
    let path = p.predict(&lim);
    assert!(
        path[3].x.abs() < 1e-9 && (path[3].y - 0.75).abs() < 1e-9,
        "{:?}",
        path[3]
    );
}

#[test]
fn a_200_cm_move_from_the_mark_is_refused() {
    let p = flight(
        "a",
        vec![seg(
            "m",
            SegmentKind::Move {
                direction: Direction::Forward,
                distance_cm: 200.0,
                speed_m_s: 0.5,
                rest_s: 1.0,
            },
        )],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a.m"), "{e}");
}

#[test]
fn climbing_above_2_m_is_refused() {
    // S3 full throttle for 1.5 s: 1.0 m/s * 2.0 s on top of the 0.75 m takeoff
    // (after a small first pulse pair, which the sign rule wants)
    let p = flight(
        "a",
        vec![
            speed(3),
            step("probe", Axis::Throttle, 25, 0.5),
            step("probe-back", Axis::Throttle, -25, 0.5),
            step("z", Axis::Throttle, 100, 1.5),
        ],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a.z") && e.contains("height"), "{e}");
}

#[test]
fn descending_below_40_cm_is_refused() {
    // S1 full throttle down for 1.5 s: 0.3 m/s * 2.0 s below 0.75 m
    let p = flight(
        "a",
        vec![
            speed(1),
            step("probe", Axis::Throttle, 25, 0.5),
            step("probe-back", Axis::Throttle, -25, 0.5),
            step("z", Axis::Throttle, -100, 1.5),
        ],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a.z") && e.contains("height"), "{e}");
}

#[test]
fn a_short_rest_after_a_pulse_is_refused() {
    let p = flight(
        "a",
        vec![
            speed(1),
            seg(
                "p",
                SegmentKind::Step {
                    axis: Axis::Pitch,
                    amount: 25,
                    duration_s: 0.5,
                    rest_s: 1.0,
                },
            ),
        ],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("rest"), "{e}");
}

#[test]
fn a_truth_for_a_missing_move_is_refused() {
    let mut p = flight("a", vec![]);
    p.segments.push(seg(
        "truth",
        SegmentKind::Truth {
            move_segment: "nope".into(),
        },
    ));
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("nope"), "{e}");
}

#[test]
fn captures_and_flying_do_not_mix() {
    let capture = || {
        seg(
            "c",
            SegmentKind::Capture {
                capture: calibration::routine::CaptureKind::Color,
                label: "c".into(),
                prompt: "p".into(),
                duration_s: 1.0,
                params: BTreeMap::new(),
            },
        )
    };
    let p = flight("a", vec![capture()]);
    assert!(check_err(&routine(vec![p])).contains("capture"));
    let p = Phase {
        id: "b".into(),
        title: "b".into(),
        instructions: String::new(),
        flight: false,
        min_battery: 0.0,
        segments: vec![capture(), seg("takeoff", SegmentKind::Takeoff)],
    };
    assert!(check_err(&routine(vec![p])).contains("b.takeoff"));
}

#[test]
fn bad_values_are_refused() {
    for bad in [
        SegmentKind::Speed { level: 4 },
        SegmentKind::Hover {
            duration_s: f64::NAN,
            until_battery: None,
        },
        SegmentKind::Step {
            axis: Axis::Yaw,
            amount: 0,
            duration_s: 0.5,
            rest_s: 2.5,
        },
        SegmentKind::Step {
            axis: Axis::Yaw,
            amount: -128,
            duration_s: 0.5,
            rest_s: 2.5,
        },
        SegmentKind::Move {
            direction: Direction::Forward,
            distance_cm: 50.0,
            speed_m_s: 3.0,
            rest_s: 1.0,
        },
        SegmentKind::Turn {
            degrees: 720.0,
            rest_s: 1.0,
        },
    ] {
        let p = flight("a", vec![speed(1), seg("x", bad.clone())]);
        assert!(
            check_err(&routine(vec![p])).contains("a.x"),
            "{bad:?} was accepted"
        );
    }
}

#[test]
fn the_first_throttle_pulse_must_be_safe_with_either_stick_sign() {
    // the throttle sign was never checked on hardware: +100 % for 1.5 s at
    // S1 climbs 0.6 m as assumed, but would end 0.15 m high if reversed
    let p = flight(
        "a",
        vec![
            speed(1),
            step("up", Axis::Throttle, 100, 1.5),
            step("down", Axis::Throttle, -100, 1.5),
        ],
    );
    let e = check_err(&routine(vec![p]));
    assert!(e.contains("a.up") && e.contains("sign"), "{e}");
    // a small first pulse is fine, the big ones may follow
    let p = flight(
        "a",
        vec![
            speed(1),
            step("probe", Axis::Throttle, 25, 0.5),
            step("probe-back", Axis::Throttle, -25, 0.5),
            step("up", Axis::Throttle, 100, 1.5),
            step("down", Axis::Throttle, -100, 1.5),
        ],
    );
    routine(vec![p]).check().unwrap();
}
