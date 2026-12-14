//! course file format: loading (rules resolution, errors with a json path
//! and a line), the canonical writer (lossless and stable) and the bundled
//! files under assets/courses. fixtures are inline so these tests don't
//! depend on the field author's numbers

use courses::course::{Course, CourseError, LoadedCourse, RulesRef};
use courses::library::ElementLibrary;
use std::path::{Path, PathBuf};

const LIBRARY: &str = r#"{
  "format": 1,
  "units": { "length": "in", "angle": "deg" },
  "types": {
    "pillar": { "label": "Pillar", "kit": "game", "params": {
      "height": { "kind": "length", "default": 12, "source": "assumed", "note": "test" },
      "diameter": { "kind": "length", "default": 3, "source": "assumed", "note": "test" } } },
    "zone": { "label": "Zone", "kit": "marker", "params": {
      "size_x": { "kind": "length", "default": 24 },
      "size_y": { "kind": "length", "default": 24 },
      "bottom": { "kind": "length", "default": 0 },
      "top": { "kind": "length", "default": 48 } } },
    "track": { "label": "Track", "kit": "game", "params": {
      "segments": { "kind": "list", "default": [] },
      "piece_length": { "kind": "length", "default": 24 },
      "turn_radius": { "kind": "length", "default": 12 },
      "channel_width": { "kind": "length", "default": 3 },
      "channel_depth": { "kind": "length", "default": 1 },
      "loading_raise": { "kind": "length", "default": 0 } } }
  }
}"#;

/// the smallest rules file the scoring rules accept
pub const RULES: &str = r#"{ "format": 1, "mission": "test", "name": "Test", "version": "1",
  "timing": { "length": { "value": 60.0, "unit": "s" }, "countdown": { "value": 3, "unit": "s" } },
  "tasks": [ { "id": "hold", "label": "Hold", "points": 1, "kind": { "hold": { "zone": "z.zone", "seconds": 5 } } } ] }"#;

fn library() -> ElementLibrary {
    ElementLibrary::parse(LIBRARY).expect("test library parses")
}

const COURSE: &str = r#"{
  "format": 1,
  "meta": {
    "name": "Test course",
    "kind": "custom",
    "version": "0.1.0",
    "units": { "length": "in", "angle": "deg" },
    "sources": { "manual": { "title": "Manual", "version": "1.2" } }
  },
  "field": {
    "perimeter": { "size": [240, 240], "center": [0, 0] },
    "net": { "height": 120, "ir_hit_probability": 0.1 },
    "stations": [ { "id": "pilot", "kind": "pilot", "center": [-140, 0], "size": [36, 96], "eye_height": 62.5 } ]
  },
  "elements": [
    { "id": "p1", "type": "pillar", "pose": { "x": 10, "y": -20.25, "yaw": 90 }, "params": { "height": 14.0, "diameter": 3 } },
    { "id": "z", "type": "zone", "pose": { "x": 50, "y": 0 }, "params": { "top": 40 }, "cite": [ { "doc": "manual", "page": 12 } ] },
    { "id": "t", "type": "track", "pose": { "x": -60, "y": 60 }, "params": { "segments": [ { "piece": "straight", "color": "green" }, { "side": "left", "piece": "turn45", "color": "yellow" } ] } }
  ],
  "start": [ { "drone": 1, "pose": { "x": -100, "y": 0, "yaw": 0 }, "battery": 100 } ]
}"#;

fn parse(text: &str) -> Result<LoadedCourse, CourseError> {
    LoadedCourse::parse(text, None, &library())
}

/// a fresh folder under the temp dir for one test
fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("courses-format-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn a_course_parses_with_its_values_in_file_units() {
    let c = parse(COURSE).expect("parses");
    assert_eq!(c.course.elements.len(), 3);
    let p1 = &c.course.elements[0];
    assert_eq!(p1.pose.x, 10.0);
    assert_eq!(p1.pose.yaw, 90.0, "angles stay in file units");
    assert_eq!(p1.params["height"], serde_json::json!(14));
    assert_eq!(c.course.field.stations[0].eye_height, Some(62.5));
    assert!(c.rules.is_none());
    assert!(c.path.is_none());
}

#[test]
fn saving_and_loading_gives_the_same_course() {
    let c = parse(COURSE).unwrap();
    let text = c.to_json();
    let again = parse(&text).expect("saved text parses");
    assert_eq!(again.course, c.course);
    // stable: saving again gives the same bytes
    assert_eq!(again.to_json(), text);
}

#[test]
fn the_canonical_text_is_pretty_with_two_spaces_and_a_trailing_newline() {
    let text = parse(COURSE).unwrap().to_json();
    assert!(text.ends_with("}\n"), "{text}");
    assert!(!text.ends_with("\n\n"));
    assert!(
        text.starts_with("{\n  \"format\": 1,\n  \"meta\": "),
        "{text}"
    );
    for line in text.lines() {
        let indent = line.len() - line.trim_start().len();
        assert_eq!(indent % 2, 0, "odd indent: {line:?}");
        assert!(!line.contains('\t'));
        assert!(
            line.len() <= 100 || !line.trim_start().starts_with(['{', '[']),
            "{line}"
        );
    }
    // whole numbers without a fraction, short objects on one line
    // (z is left out when it's 0: elements stand on the floor)
    assert!(
        text.contains(r#""pose": { "x": 10, "y": -20.25, "yaw": 90 }"#),
        "{text}"
    );
    assert!(!text.contains("14.0"), "{text}");
    assert!(
        text.contains(r#""cite": [{ "doc": "manual", "page": 12 }]"#),
        "{text}"
    );
}

#[test]
fn params_keep_their_file_values_and_are_written_in_name_order() {
    let c = parse(COURSE).unwrap();
    let text = c.to_json();
    // diameter before height, side before piece in a segment: sorted
    let d = text.find(r#""diameter": 3"#).expect("diameter written");
    let h = text
        .find(r#""height": 14"#)
        .expect("height written as file value");
    assert!(d < h, "{text}");
    assert!(
        text.contains(r#"{ "color": "yellow", "piece": "turn45", "side": "left" }"#),
        "{text}"
    );
}

#[test]
fn awkward_numbers_survive_the_round_trip_bit_for_bit() {
    let mut c = parse(COURSE).unwrap();
    let values = [
        0.1,
        1.0 / 3.0,
        -0.0,
        1e-9,
        123_456_789.123_456_79,
        2.5e17,
        -7.0,
    ];
    for (i, v) in values.iter().enumerate() {
        c.course.elements[0].pose.x = *v;
        c.course.elements[0]
            .params
            .insert(format!("extra_{i}"), serde_json::json!(*v));
    }
    let text = c.to_json();
    let back: Course = serde_json::from_str(&text).unwrap();
    assert_eq!(back.elements[0].pose.x.to_bits(), (-7.0f64).to_bits());
    let again = LoadedCourse::parse_unchecked(&text, None, &library()).unwrap();
    assert_eq!(again.to_json(), text);
    for (i, v) in values.iter().enumerate() {
        let got = again.course.elements[0].params[&format!("extra_{i}")]
            .as_f64()
            .unwrap();
        assert_eq!(got, *v, "extra_{i}");
    }
}

#[test]
fn a_bad_value_is_reported_with_its_json_path_and_line() {
    let bad = COURSE.replace(r#""x": 50, "y": 0"#, r#""x": "fifty", "y": 0"#);
    let err = parse(&bad).unwrap_err();
    let CourseError::Format(msg) = &err else {
        panic!("{err:?}")
    };
    assert!(msg.contains("elements[1].pose.x"), "{msg}");
    assert!(msg.contains("line 17"), "{msg}");
    assert!(msg.contains("column"), "{msg}");
}

#[test]
fn an_unknown_field_is_a_format_error_naming_it() {
    let bad = COURSE.replace(
        r#""kind": "custom","#,
        r#""kind": "custom", "colour": "red","#,
    );
    let msg = parse(&bad).unwrap_err().to_string();
    assert!(msg.contains("meta"), "{msg}");
    assert!(msg.contains("colour"), "{msg}");
}

#[test]
fn a_newer_format_is_refused_by_number() {
    let bad = COURSE.replace(r#""format": 1"#, r#""format": 2"#);
    let msg = parse(&bad).unwrap_err().to_string();
    assert!(msg.contains("format 2"), "{msg}");
}

#[test]
fn a_rules_path_is_resolved_from_the_course_folder() {
    let dir = scratch("rules-path");
    std::fs::create_dir_all(dir.join("rules")).unwrap();
    std::fs::create_dir_all(dir.join("fields")).unwrap();
    std::fs::write(dir.join("rules/r.json"), RULES).unwrap();
    let text = COURSE.replace(r#""start": ["#, r#""rules": "../rules/r.json", "start": ["#);
    let path = dir.join("fields/c.json");
    std::fs::write(&path, &text).unwrap();
    let c = LoadedCourse::load(&path, &library()).expect("loads");
    assert_eq!(c.path.as_deref(), Some(path.as_path()));
    assert!(c.rules.is_some());
    assert_eq!(c.rules_path(), Some(dir.join("fields/../rules/r.json")));
    assert_eq!(
        c.course.rules,
        Some(RulesRef::Path("../rules/r.json".into()))
    );
    // the same text parsed with the folder given
    let p = LoadedCourse::parse(&text, Some(&dir.join("fields")), &library()).unwrap();
    assert_eq!(p.rules, c.rules);
    // the path is kept as written on save
    assert!(c.to_json().contains(r#""rules": "../rules/r.json""#));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_missing_rules_file_is_an_io_error_with_its_path() {
    let dir = scratch("rules-missing");
    let text = COURSE.replace(r#""start": ["#, r#""rules": "nope.json", "start": ["#);
    let err = LoadedCourse::parse(&text, Some(&dir), &library()).unwrap_err();
    match err {
        CourseError::Io(p, _) => assert_eq!(p, dir.join("nope.json")),
        other => panic!("{other:?}"),
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_rules_path_without_a_folder_is_refused() {
    let text = COURSE.replace(r#""start": ["#, r#""rules": "r.json", "start": ["#);
    let msg = parse(&text).unwrap_err().to_string();
    assert!(msg.contains("rules"), "{msg}");
}

#[test]
fn inline_rules_are_parsed_and_written_back() {
    let text = COURSE.replace(r#""start": ["#, &format!(r#""rules": {RULES}, "start": ["#));
    let c = parse(&text).unwrap();
    assert!(matches!(c.course.rules, Some(RulesRef::Inline(_))));
    assert!(c.rules.is_some());
    let again = parse(&c.to_json()).unwrap();
    assert_eq!(again.course, c.course);
    assert_eq!(again.rules, c.rules);
}

#[test]
fn load_refuses_a_course_that_breaks_a_rule_but_the_unchecked_parse_keeps_it() {
    let dup = COURSE.replace(r#""id": "z""#, r#""id": "p1""#);
    match parse(&dup) {
        Err(CourseError::Invalid(list)) => {
            assert!(list.iter().any(|m| m.contains("p1")), "{list:?}")
        }
        other => panic!("{other:?}"),
    }
    let c = LoadedCourse::parse_unchecked(&dup, None, &library()).expect("editor opens it");
    assert!(
        c.problems()
            .iter()
            .any(|p| p.severity == courses::validate::Severity::Error)
    );
}

#[test]
fn an_unreadable_course_file_is_an_io_error() {
    let missing = Path::new("/definitely/not/here.json");
    match LoadedCourse::load(missing, &library()) {
        Err(CourseError::Io(p, _)) => assert_eq!(p, missing),
        other => panic!("{other:?}"),
    }
}

#[test]
fn save_writes_the_canonical_text() {
    let dir = scratch("save");
    let c = parse(COURSE).unwrap();
    let path = dir.join("saved.json");
    c.save(&path).unwrap();
    assert_eq!(std::fs::read_to_string(&path).unwrap(), c.to_json());
    let back = LoadedCourse::load(&path, &library()).unwrap();
    assert_eq!(back.course, c.course);
    let _ = std::fs::remove_dir_all(&dir);
}

/// every course file under assets/courses (none yet while the field
/// author is still writing them: then this checks nothing)
fn bundled_course_files() -> Vec<PathBuf> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses");
    let mut out = Vec::new();
    let mut stack = vec![root];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&dir) else {
            continue;
        };
        for e in entries.flatten() {
            let p = e.path();
            if p.is_dir() {
                if !p.ends_with("schema") && !p.ends_with("rules") {
                    stack.push(p);
                }
            } else if p.extension().is_some_and(|x| x == "json") {
                let Ok(text) = std::fs::read_to_string(&p) else {
                    continue;
                };
                let v: serde_json::Value = serde_json::from_str(&text).unwrap_or_default();
                if v.get("meta").is_some() && v.get("field").is_some() {
                    out.push(p);
                }
            }
        }
    }
    out.sort();
    out
}

fn bundled_library() -> ElementLibrary {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/elements.json");
    if path.exists() {
        ElementLibrary::load(&path).expect("assets/courses/elements.json loads")
    } else {
        ElementLibrary::bundled()
    }
}

#[test]
fn every_bundled_course_survives_save_and_reload() {
    let lib = bundled_library();
    let files = bundled_course_files();
    if files.is_empty() {
        eprintln!("no course files under assets/courses yet");
    }
    for path in files {
        let c = LoadedCourse::load_unchecked(&path, &lib)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let text = c.to_json();
        let dir = path.parent().unwrap();
        let again = LoadedCourse::parse_unchecked(&text, Some(dir), &lib)
            .unwrap_or_else(|e| panic!("{} saved: {e}", path.display()));
        assert_eq!(again.course, c.course, "{}", path.display());
        assert_eq!(again.rules, c.rules, "{}", path.display());
        assert_eq!(again.to_json(), text, "{} not stable", path.display());
    }
}
