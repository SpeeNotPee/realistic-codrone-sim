//! the validator: one test per rule, each with the path the problem names.
//! fixtures are inline (inches and degrees)

use courses::course::{CourseError, LoadedCourse};
use courses::library::ElementLibrary;
use courses::validate::{Problem, Severity, validate};

const LIBRARY: &str = r#"{
  "format": 1,
  "units": { "length": "in", "angle": "deg" },
  "sources": { "manual": { "title": "Manual" } },
  "types": {
    "arch_gate": { "label": "Arch gate", "kit": "field", "params": {
      "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
      "outer_width": { "kind": "length", "default": 102, "min": 10, "max": 200 },
      "outer_height": { "kind": "length", "default": 74 },
      "inner_width": { "kind": "length", "default": 60 },
      "inner_height": { "kind": "length", "default": 63 },
      "wire_span": { "kind": "length", "default": 102 },
      "band_depth": { "kind": "length", "default": 2 },
      "foot_span": { "kind": "length", "default": 24 } } },
    "pillar": { "label": "Pillar", "kit": "game", "params": {
      "height": { "kind": "length", "default": 12 },
      "diameter": { "kind": "length", "default": 3 } } },
    "cube": { "label": "Cube", "kit": "field", "params": {
      "size": { "kind": "choice", "choices": ["large", "small"], "default": "large" },
      "width": { "kind": "length", "default": 17, "follows": "size", "defaults": { "large": 17, "small": 12 } },
      "height": { "kind": "length", "default": 20, "follows": "size", "defaults": { "large": 20, "small": 13 } },
      "open_sides": { "kind": "bool", "default": true, "follows": "size", "defaults": { "large": true, "small": false } } } },
    "landing_pad": { "label": "Landing pad", "kit": "field", "params": {
      "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
      "outer_diameter": { "kind": "length", "default": 30 },
      "bullseye_diameter": { "kind": "length", "default": 10 },
      "thickness": { "kind": "length", "default": 0.25 } } },
    "track": { "label": "Track", "kit": "game", "params": {
      "segments": { "kind": "list", "default": [ { "piece": "straight", "color": "green" }, { "piece": "straight", "color": "yellow" } ] },
      "piece_length": { "kind": "length", "default": 24 },
      "turn_radius": { "kind": "length", "default": 12 },
      "channel_width": { "kind": "length", "default": 2.5 },
      "channel_depth": { "kind": "length", "default": 1 },
      "loading_raise": { "kind": "length", "default": 0 } } },
    "ball": { "label": "Ball", "kit": "game", "params": {
      "diameter": { "kind": "length", "default": 1.65 },
      "on": { "kind": "text", "default": "" },
      "at": { "kind": "length", "default": 0 } } },
    "bean_bag": { "label": "Bean bag", "kit": "game", "params": {
      "size": { "kind": "length", "default": 2.5 },
      "thickness": { "kind": "length", "default": 0.75 },
      "on": { "kind": "text", "default": "" } } },
    "high_switch": { "label": "High switch", "kit": "game", "params": {
      "pole_height": { "kind": "length", "default": 48 },
      "plate_length": { "kind": "length", "default": 7 },
      "plate_width": { "kind": "length", "default": 5.5 },
      "level_plate_length": { "kind": "length", "default": 6 },
      "level_plate_width": { "kind": "length", "default": 6 },
      "rest_angle": { "kind": "angle", "default": 0 },
      "travel": { "kind": "angle", "default": 30 },
      "wire_to": { "kind": "text", "default": "" } } },
    "block": { "label": "Block", "kit": "game", "params": {
      "length": { "kind": "length", "default": 3.25 },
      "width": { "kind": "length", "default": 1.25 },
      "height": { "kind": "length", "default": 0.75 } } },
    "zone": { "label": "Zone", "kit": "marker", "params": {
      "size_x": { "kind": "length", "default": 24 },
      "size_y": { "kind": "length", "default": 24 },
      "bottom": { "kind": "length", "default": 0 },
      "top": { "kind": "length", "default": 48 } } }
  }
}"#;

fn library() -> ElementLibrary {
    ElementLibrary::parse(LIBRARY).unwrap()
}

/// a course: `kind`, then the bodies of "elements", "stations" and "start"
fn course_with(
    kind: &str,
    elements: &str,
    stations: &str,
    start: &str,
    extra: &str,
) -> LoadedCourse {
    let text = format!(
        r#"{{ "format": 1,
  "meta": {{ "name": "t", "kind": "{kind}", "version": "1", "units": {{ "length": "in", "angle": "deg" }},
            "sources": {{ "manual": {{ "title": "Manual" }} }} }},
  "field": {{ "perimeter": {{ "size": [240, 240], "center": [0, 0], "source": "official", "cite": [{{ "doc": "manual", "page": 40 }}] }},
             "net": {{ "height": 120, "ir_hit_probability": 0.1 }},
             "stations": [{stations}] }},
  "elements": [{elements}],
  "start": [{start}]{extra} }}"#
    );
    LoadedCourse::parse_unchecked(&text, None, &library())
        .unwrap_or_else(|e| panic!("fixture parses: {e}\n{text}"))
}

fn course(elements: &str) -> LoadedCourse {
    course_with(
        "custom",
        elements,
        "",
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }"#,
        "",
    )
}

fn errors(c: &LoadedCourse) -> Vec<Problem> {
    validate(c)
        .into_iter()
        .filter(|p| p.severity == Severity::Error)
        .collect()
}

fn has(problems: &[Problem], at: &str, words: &str) -> bool {
    problems
        .iter()
        .any(|p| p.at == at && p.message.contains(words))
}

#[test]
fn a_clean_course_has_no_problems() {
    let c = course(
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0 } },
           { "id": "pad", "type": "landing_pad", "pose": { "x": 60, "y": 0 } }"#,
    );
    assert_eq!(validate(&c), vec![]);
}

#[test]
fn an_unknown_element_type_is_an_error_at_its_type() {
    let c = course(r#"{ "id": "x", "type": "trampoline", "pose": { "x": 0, "y": 0 } }"#);
    let e = errors(&c);
    assert!(
        has(
            &e,
            "elements[0] (x).type",
            "unknown element type \"trampoline\""
        ),
        "{e:?}"
    );
}

#[test]
fn param_problems_name_the_param() {
    let c = course(
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0 }, "params": { "color": "green" } },
           { "id": "a2", "type": "arch_gate", "pose": { "x": 0, "y": 100 }, "params": { "outer_width": "wide", "colour": "red" } },
           { "id": "a3", "type": "arch_gate", "pose": { "x": 0, "y": -100 }, "params": { "outer_width": 300 } }"#,
    );
    let e = errors(&c);
    assert!(
        has(
            &e,
            "elements[0] (arch_red).params.color",
            "\"green\" is not one of red, blue"
        ),
        "{e:?}"
    );
    assert!(
        has(&e, "elements[1] (a2).params.outer_width", "wants a length"),
        "{e:?}"
    );
    assert!(
        has(
            &e,
            "elements[1] (a2).params.colour",
            "isn't a param of arch_gate"
        ),
        "{e:?}"
    );
    assert!(
        has(
            &e,
            "elements[2] (a3).params.outer_width",
            "above the maximum 200"
        ),
        "{e:?}"
    );
}

#[test]
fn list_params_are_checked_item_by_item() {
    let c = course(
        r#"{ "id": "t", "type": "track", "pose": { "x": 0, "y": 0 }, "params": { "segments": [
             { "piece": "straight", "color": "green" },
             { "piece": "turn45", "color": "purple" },
             { "piece": "turn180", "color": "blue" } ] } }"#,
    );
    let e = errors(&c);
    assert!(
        has(&e, "elements[0] (t).params.segments[1].color", "not one of"),
        "{e:?}"
    );
    assert!(
        has(
            &e,
            "elements[0] (t).params.segments[2].side",
            "needs a side"
        ),
        "{e:?}"
    );
}

#[test]
fn duplicate_ids_are_errors() {
    let c = course_with(
        "custom",
        r#"{ "id": "p", "type": "pillar", "pose": { "x": 0, "y": 0 } },
           { "id": "p", "type": "pillar", "pose": { "x": 50, "y": 0 } }"#,
        r#"{ "id": "pilot", "kind": "pilot", "center": [-150, 0], "size": [36, 96] },
           { "id": "pilot", "kind": "observer", "center": [-150, 100], "size": [36, 36] }"#,
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }, { "drone": 1, "pose": { "x": -100, "y": 30 } }"#,
        "",
    );
    let e = errors(&c);
    assert!(
        has(&e, "elements[1] (p).id", "duplicate element id"),
        "{e:?}"
    );
    assert!(
        has(&e, "field.stations[1] (pilot).id", "duplicate station id"),
        "{e:?}"
    );
    assert!(has(&e, "start[1]", "drone 1 has two starts"), "{e:?}");
}

#[test]
fn ids_need_no_dots_because_trigger_ids_use_them() {
    let c = course(r#"{ "id": "arch.red", "type": "pillar", "pose": { "x": 0, "y": 0 } }"#);
    assert!(has(&errors(&c), "elements[0] (arch.red).id", "'.'"));
}

#[test]
fn overlapping_elements_are_errors() {
    let c = course(
        r#"{ "id": "p1", "type": "pillar", "pose": { "x": 0, "y": 0 } },
           { "id": "p2", "type": "pillar", "pose": { "x": 2, "y": 0 } },
           { "id": "p3", "type": "pillar", "pose": { "x": 3.4, "y": 30 } },
           { "id": "p4", "type": "pillar", "pose": { "x": 0, "y": 30 } }"#,
    );
    let e = errors(&c);
    assert!(
        has(&e, "elements[1] (p2)", "overlaps elements[0] (p1)"),
        "{e:?}"
    );
    // touching within the tolerance is fine (3 in pillars 3.4 in apart overlap by nothing)
    assert!(
        !e.iter()
            .any(|p| p.at.contains("p3") || p.message.contains("p3")),
        "{e:?}"
    );
}

#[test]
fn intended_overlaps_are_allowed() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 } },
           { "id": "ball_1", "type": "ball", "pose": { "x": 0, "y": 0 }, "params": { "on": "track_1", "at": 10 } },
           { "id": "block_1", "type": "block", "pose": { "x": 30, "y": 0 } },
           { "id": "high_switch_1", "type": "high_switch", "pose": { "x": 0, "y": 80 } },
           { "id": "bean_bag_1", "type": "bean_bag", "pose": { "x": 0, "y": 80 }, "params": { "on": "high_switch_1" } },
           { "id": "cube", "type": "cube", "pose": { "x": 80, "y": 0 } },
           { "id": "pad", "type": "landing_pad", "pose": { "x": 80, "y": 0, "z": 20 } }"#,
    );
    assert_eq!(errors(&c), vec![]);
}

#[test]
fn piece_references_must_name_the_right_elements() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 } },
           { "id": "ball_1", "type": "ball", "pose": { "x": 0, "y": 0 }, "params": { "on": "track_9" } },
           { "id": "ball_2", "type": "ball", "pose": { "x": 0, "y": 0 }, "params": { "on": "track_1", "at": 100 } },
           { "id": "bean_bag_1", "type": "bean_bag", "pose": { "x": 0, "y": 80 }, "params": { "on": "track_1" } },
           { "id": "high_switch_1", "type": "high_switch", "pose": { "x": 0, "y": -80 }, "params": { "wire_to": "block_9" } }"#,
    );
    let e = errors(&c);
    assert!(
        has(&e, "elements[1] (ball_1).params.on", "no track \"track_9\""),
        "{e:?}"
    );
    assert!(
        has(
            &e,
            "elements[2] (ball_2).params.at",
            "beyond the end of track_1"
        ),
        "{e:?}"
    );
    assert!(
        has(
            &e,
            "elements[3] (bean_bag_1).params.on",
            "no high_switch \"track_1\""
        ),
        "{e:?}"
    );
    assert!(
        has(
            &e,
            "elements[4] (high_switch_1).params.wire_to",
            "no element \"block_9\""
        ),
        "{e:?}"
    );
}

#[test]
fn a_station_inside_the_field_is_an_error() {
    let c = course_with(
        "custom",
        "",
        r#"{ "id": "pilot", "kind": "pilot", "center": [-138, 0], "size": [36, 96] },
           { "id": "inside", "kind": "observer", "center": [0, 0], "size": [36, 36] },
           { "id": "loading_1", "kind": "loading", "center": [138, 100], "size": [36, 36], "serves": ["track_7"] }"#,
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }"#,
        "",
    );
    let e = errors(&c);
    assert!(
        has(&e, "field.stations[1] (inside)", "inside the field"),
        "{e:?}"
    );
    assert!(!e.iter().any(|p| p.at.contains("(pilot)")), "{e:?}");
    assert!(
        has(
            &e,
            "field.stations[2] (loading_1).serves",
            "no track \"track_7\""
        ),
        "{e:?}"
    );
}

#[test]
fn a_start_outside_the_field_or_inside_a_solid_is_an_error() {
    let c = course_with(
        "custom",
        r#"{ "id": "cube", "type": "cube", "pose": { "x": 50, "y": 0 } }"#,
        "",
        r#"{ "drone": 1, "pose": { "x": -130, "y": 0 } },
           { "drone": 2, "pose": { "x": 50, "y": 0 } },
           { "drone": 3, "pose": { "x": 50, "y": 0, "z": 20 } },
           { "drone": 4, "pose": { "x": -100, "y": 0 }, "battery": 120 }"#,
        "",
    );
    let e = errors(&c);
    assert!(has(&e, "start[0] (drone 1)", "outside the field"), "{e:?}");
    // the middle of the large cube is open: inside the cube, not in a solid
    assert!(!e.iter().any(|p| p.at == "start[1] (drone 2)"), "{e:?}");
    assert!(
        !e.iter().any(|p| p.at == "start[2] (drone 3)"),
        "on top of it is fine: {e:?}"
    );
    assert!(has(&e, "start[3] (drone 4).battery", "0 to 100"), "{e:?}");
    let c = course_with(
        "custom",
        r#"{ "id": "p", "type": "pillar", "pose": { "x": 50, "y": 0 } }"#,
        "",
        r#"{ "drone": 1, "pose": { "x": 50, "y": 0.5 } }"#,
        "",
    );
    assert!(has(
        &errors(&c),
        "start[0] (drone 1)",
        "inside elements[0] (p)"
    ));
}

#[test]
fn competition_courses_cite_every_element_station_perimeter_and_start() {
    let c = course_with(
        "competition",
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0 }, "source": "figure" },
           { "id": "pad", "type": "landing_pad", "pose": { "x": 60, "y": 0 }, "source": "figure", "cite": [{ "doc": "setup", "page": 7 }] },
           { "id": "p", "type": "pillar", "pose": { "x": 0, "y": 60 }, "source": "assumed", "note": "why" }"#,
        r#"{ "id": "pilot", "kind": "pilot", "center": [-138, 0], "size": [36, 96], "source": "official", "cite": [{ "doc": "manual", "page": 30 }] }"#,
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }"#,
        "",
    );
    let all = validate(&c);
    let e = errors(&c);
    assert!(
        has(&e, "elements[0] (arch_red).cite", "no citation"),
        "{all:?}"
    );
    assert!(
        has(
            &e,
            "elements[1] (pad).cite[0]",
            "\"setup\" isn't a key of meta.sources"
        ),
        "{all:?}"
    );
    assert!(has(&e, "start[0] (drone 1).cite", "no citation"), "{all:?}");
    assert!(
        !e.iter()
            .any(|p| p.at.contains("(pilot)") || p.at.starts_with("field.perimeter")),
        "{e:?}"
    );
    // assumed values are warnings, and need no page
    assert!(!e.iter().any(|p| p.at.contains("(p)")), "{e:?}");
    assert!(
        all.iter().any(|p| p.severity == Severity::Warning
            && p.at == "elements[2] (p)"
            && p.message.contains("assumed")),
        "{all:?}"
    );
    // a custom course needs none of that
    let custom = course_with(
        "custom",
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0 } }"#,
        "",
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }"#,
        "",
    );
    assert_eq!(validate(&custom), vec![]);
}

const RULES_NAMING: &str = r#", "rules": { "format": 1, "mission": "test", "name": "Test", "version": "1",
  "timing": { "length": { "value": 60, "unit": "s" }, "countdown": { "value": 3, "unit": "s" } },
  "tasks": [ { "id": "hold", "label": "Hold", "points": 1, "kind": { "hold": { "zone": "box.zone", "seconds": 5 } } } ] }"#;

#[test]
fn rules_may_only_name_triggers_some_element_offers() {
    let without = course_with(
        "custom",
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0 } }"#,
        "",
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }"#,
        RULES_NAMING,
    );
    assert!(
        has(&errors(&without), "rules", "\"box.zone\""),
        "{:?}",
        validate(&without)
    );
    let with = course_with(
        "custom",
        r#"{ "id": "box", "type": "zone", "pose": { "x": 0, "y": 0 } }"#,
        "",
        r#"{ "drone": 1, "pose": { "x": -100, "y": 0 } }"#,
        RULES_NAMING,
    );
    assert_eq!(errors(&with), vec![]);
}

#[test]
fn without_a_perimeter_a_competition_start_stays_within_the_elements() {
    let solo = |kind: &str, x: f64| {
        let text = format!(
            r#"{{ "format": 1,
          "meta": {{ "name": "t", "kind": "{kind}", "version": "1", "units": {{ "length": "in", "angle": "deg" }} }},
          "field": {{}},
          "elements": [ {{ "id": "pad", "type": "landing_pad", "pose": {{ "x": 0, "y": 0 }}, "source": "assumed" }},
                        {{ "id": "p", "type": "pillar", "pose": {{ "x": 100, "y": 0 }}, "source": "assumed" }} ],
          "start": [ {{ "drone": 1, "pose": {{ "x": {x}, "y": 0 }}, "source": "assumed" }} ] }}"#
        );
        LoadedCourse::parse_unchecked(&text, None, &library()).unwrap()
    };
    assert!(has(
        &errors(&solo("competition", -40.0)),
        "start[0] (drone 1)",
        "outside the field"
    ));
    assert_eq!(errors(&solo("competition", 50.0)), vec![]);
    // a drill may start anywhere
    assert_eq!(errors(&solo("drill", -40.0)), vec![]);
}

#[test]
fn field_numbers_out_of_range_are_errors() {
    let text = r#"{ "format": 1,
      "meta": { "name": "t", "kind": "custom", "version": "1", "units": { "length": "in", "angle": "deg" } },
      "field": { "perimeter": { "size": [0, 240] }, "net": { "height": 120, "ir_hit_probability": 1.5 } } }"#;
    let c = LoadedCourse::parse_unchecked(text, None, &library()).unwrap();
    let e = errors(&c);
    assert!(has(&e, "field.perimeter.size", "positive"), "{e:?}");
    assert!(has(&e, "field.net.ir_hit_probability", "0 to 1"), "{e:?}");
}

#[test]
fn load_fails_on_errors_with_each_problem_as_a_line() {
    let text = r#"{ "format": 1,
      "meta": { "name": "t", "kind": "custom", "version": "1", "units": { "length": "in", "angle": "deg" } },
      "field": {},
      "elements": [ { "id": "x", "type": "trampoline", "pose": { "x": 0, "y": 0 } } ] }"#;
    match LoadedCourse::parse(text, None, &library()) {
        Err(CourseError::Invalid(lines)) => {
            assert_eq!(lines.len(), 1, "{lines:?}");
            assert!(
                lines[0].starts_with("error: elements[0] (x).type: unknown element type"),
                "{lines:?}"
            );
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn warnings_do_not_fail_a_load() {
    let text = r#"{ "format": 1,
      "meta": { "name": "t", "kind": "competition", "version": "1", "units": { "length": "in", "angle": "deg" } },
      "field": {},
      "elements": [ { "id": "p", "type": "pillar", "pose": { "x": 0, "y": 0 }, "source": "assumed", "note": "why" } ] }"#;
    let c = LoadedCourse::parse(text, None, &library()).expect("warnings only");
    assert!(!c.problems().is_empty());
}
