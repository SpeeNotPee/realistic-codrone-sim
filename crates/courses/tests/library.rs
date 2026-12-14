//! the element library: loading, the bundled copy, its own checks and the
//! resolved params (library defaults merged with an element's overrides,
//! type checked and in SI)

use courses::course::{CourseError, Element, Pose};
use courses::library::{ElementLibrary, PINNED, ParamValue};
use courses::units::{AngleUnit, LengthUnit, Units};
use std::path::Path;

const IN: f64 = 0.0254;

const LIBRARY: &str = r#"{
  "format": 1,
  "units": { "length": "in", "angle": "deg" },
  "sources": { "manual": { "title": "Manual", "version": "1.2" } },
  "types": {
    "cube": { "label": "Cube", "kit": "field", "params": {
      "size": { "kind": "choice", "choices": ["large", "small"], "default": "large" },
      "width": { "kind": "length", "default": 17, "follows": "size", "defaults": { "large": 17, "small": 12 }, "min": 1, "max": 48 },
      "height": { "kind": "length", "default": 20, "follows": "size", "defaults": { "large": 20, "small": 13 } },
      "open_sides": { "kind": "bool", "default": true, "follows": "size", "defaults": { "large": true, "small": false } } } },
    "spiral": { "label": "Spiral", "kit": "game", "params": {
      "rings": { "kind": "list", "default": [
        { "outer_diameter": 12, "inner_diameter": 9, "center_height": 20, "yaw": 90 } ] },
      "stand": { "kind": "choice", "choices": ["pole"], "default": "pole" } } },
    "ball": { "label": "Ball", "kit": "game", "params": {
      "diameter": { "kind": "length", "default": 1.65, "source": "official", "cite": [{ "doc": "manual", "page": 15, "section": "1.5.3" }] },
      "on": { "kind": "choice", "default": "" },
      "at": { "kind": "length", "default": 0 },
      "mass": { "kind": "number", "unit": "g", "default": 3.4 },
      "count": { "kind": "count", "default": 2 } } }
  }
}"#;

fn library() -> ElementLibrary {
    ElementLibrary::parse(LIBRARY).expect("parses")
}

fn element(kind: &str, params: serde_json::Value) -> Element {
    Element {
        id: "e".into(),
        kind: kind.into(),
        pose: Pose {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
        },
        params: params.as_object().cloned().unwrap_or_default(),
        source: None,
        cite: Vec::new(),
        note: None,
    }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-12
}

#[test]
fn defaults_come_in_si() {
    let p = library()
        .resolve(&element("ball", serde_json::json!({})), Units::INCH_DEG)
        .unwrap();
    assert!(close(p.length("diameter").unwrap(), 1.65 * IN));
    assert_eq!(p.choice("on"), Some(""));
    assert!(close(p.number("mass").unwrap(), 0.0034), "grams to kg");
    assert_eq!(p.count("count"), Some(2));
    assert_eq!(p.get("nothing"), None);
}

#[test]
fn overrides_are_in_the_courses_units() {
    let cm = Units {
        length: LengthUnit::Cm,
        angle: AngleUnit::Rad,
    };
    let p = library()
        .resolve(
            &element(
                "ball",
                serde_json::json!({ "diameter": 4.0, "on": "track_1" }),
            ),
            cm,
        )
        .unwrap();
    assert!(close(p.length("diameter").unwrap(), 0.04));
    assert_eq!(
        p.choice("on"),
        Some("track_1"),
        "a choice without choices takes any id"
    );
}

#[test]
fn a_param_can_follow_a_choice_for_its_default() {
    let lib = library();
    let small = lib
        .resolve(
            &element("cube", serde_json::json!({ "size": "small" })),
            Units::INCH_DEG,
        )
        .unwrap();
    assert!(close(small.length("width").unwrap(), 12.0 * IN));
    assert!(close(small.length("height").unwrap(), 13.0 * IN));
    assert_eq!(small.flag("open_sides"), Some(false));
    let large = lib
        .resolve(&element("cube", serde_json::json!({})), Units::INCH_DEG)
        .unwrap();
    assert!(close(large.length("width").unwrap(), 17.0 * IN));
    assert_eq!(large.flag("open_sides"), Some(true));
    // an explicit value wins over the size's default
    let wide = lib
        .resolve(
            &element("cube", serde_json::json!({ "size": "small", "width": 14 })),
            Units::INCH_DEG,
        )
        .unwrap();
    assert!(close(wide.length("width").unwrap(), 14.0 * IN));
}

#[test]
fn list_items_are_typed_and_converted() {
    let p = library()
        .resolve(&element("spiral", serde_json::json!({})), Units::INCH_DEG)
        .unwrap();
    let rings = p.list("rings").unwrap();
    assert_eq!(rings.len(), 1);
    assert_eq!(rings[0]["outer_diameter"], ParamValue::Length(12.0 * IN));
    let ParamValue::Angle(yaw) = rings[0]["yaw"] else {
        panic!()
    };
    assert!(close(yaw, std::f64::consts::FRAC_PI_2));
    assert!(
        !rings[0].contains_key("offset_x"),
        "optional fields stay out"
    );
}

#[test]
fn bad_params_are_errors_with_their_place() {
    let lib = library();
    let cm = Units {
        length: LengthUnit::Cm,
        angle: AngleUnit::Deg,
    };
    let errs = lib
        .resolve(
            &element(
                "cube",
                serde_json::json!({ "size": "huge", "width": 130, "open_sides": "yes", "colour": 1 }),
            ),
            cm,
        )
        .unwrap_err();
    let text: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
    let has = |at: &str, w: &str| text.iter().any(|t| t.starts_with(at) && t.contains(w));
    assert!(
        has("params.size", "\"huge\" is not one of large, small"),
        "{text:?}"
    );
    // 130 cm is above 48 in
    assert!(has("params.width", "above the maximum 48"), "{text:?}");
    assert!(has("params.open_sides", "wants true or false"), "{text:?}");
    assert!(has("params.colour", "isn't a param of cube"), "{text:?}");
    let ok = lib.resolve(&element("cube", serde_json::json!({ "width": 120 })), cm);
    assert!(ok.is_ok(), "120 cm is below 48 in: {ok:?}");
    let spiral = lib
        .resolve(
            &element("spiral", serde_json::json!({ "rings": [ { "outer_diameter": 12, "center_height": "x", "size": 3 } ] })),
            Units::INCH_DEG,
        )
        .unwrap_err();
    let text: Vec<String> = spiral.iter().map(|e| e.to_string()).collect();
    assert!(
        text.iter()
            .any(|t| t.starts_with("params.rings[0].inner_diameter: missing")),
        "{text:?}"
    );
    assert!(
        text.iter()
            .any(|t| t.starts_with("params.rings[0].center_height: wants a length")),
        "{text:?}"
    );
    assert!(
        text.iter().any(|t| t.starts_with("params.rings[0].size")),
        "{text:?}"
    );
    let unknown = lib
        .resolve(&element("rocket", serde_json::json!({})), Units::INCH_DEG)
        .unwrap_err();
    assert_eq!(unknown[0].at, "type");
    let count = lib.resolve(
        &element("ball", serde_json::json!({ "count": 2.5 })),
        Units::INCH_DEG,
    );
    assert!(count.is_err());
}

#[test]
fn the_library_checks_itself() {
    let mut lib = library();
    assert_eq!(lib.check(), Vec::<String>::new());
    let ball = lib.types.get_mut("ball").unwrap();
    ball.params.remove("at");
    ball.params.get_mut("diameter").unwrap().default = serde_json::json!("big");
    ball.params.get_mut("mass").unwrap().unit = Some("stone".into());
    ball.params.get_mut("diameter").unwrap().cite[0].doc = "setup".into();
    let cube = lib.types.get_mut("cube").unwrap();
    cube.params.get_mut("width").unwrap().follows = Some("height".into());
    cube.params
        .get_mut("height")
        .unwrap()
        .defaults
        .insert("tiny".into(), serde_json::json!(3));
    let problems = lib.check();
    let has = |w: &str| problems.iter().any(|p| p.contains(w));
    assert!(has("types.ball: no param \"at\""), "{problems:?}");
    assert!(
        has("types.ball.params.diameter.default: wants a length"),
        "{problems:?}"
    );
    assert!(
        has("types.ball.params.mass.unit: unknown unit \"stone\""),
        "{problems:?}"
    );
    assert!(
        has("types.ball.params.diameter.cite: unknown document \"setup\""),
        "{problems:?}"
    );
    assert!(
        has("types.cube.params.width.follows: \"height\" isn't a choice param"),
        "{problems:?}"
    );
    assert!(
        has("types.cube.params.height.defaults.tiny: \"tiny\" isn't a choice of size"),
        "{problems:?}"
    );
}

#[test]
fn a_library_file_loads_and_its_problems_fail_the_load() {
    let dir = std::env::temp_dir().join(format!("courses-library-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let good = dir.join("good.json");
    std::fs::write(&good, LIBRARY).unwrap();
    assert_eq!(ElementLibrary::load(&good).unwrap(), library());
    let bad = dir.join("bad.json");
    std::fs::write(
        &bad,
        LIBRARY.replace(r#""default": 1.65"#, r#""default": "big""#),
    )
    .unwrap();
    match ElementLibrary::load(&bad) {
        Err(CourseError::Invalid(list)) => assert!(list[0].contains("diameter"), "{list:?}"),
        other => panic!("{other:?}"),
    }
    let broken = dir.join("broken.json");
    std::fs::write(
        &broken,
        LIBRARY.replace(r#""kit": "game""#, r#""kit": "toys""#),
    )
    .unwrap();
    match ElementLibrary::load(&broken) {
        Err(CourseError::Format(m)) => {
            assert!(m.contains("types.spiral.kit") && m.contains("line"), "{m}")
        }
        other => panic!("{other:?}"),
    }
    assert!(matches!(
        ElementLibrary::load(&dir.join("missing.json")),
        Err(CourseError::Io(..))
    ));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_library_saves_and_reloads_without_loss() {
    let lib = library();
    let text = lib.to_json();
    let back = ElementLibrary::parse(&text).unwrap();
    assert_eq!(back, lib);
    assert_eq!(back.to_json(), text);
    assert!(text.ends_with("}\n"));
}

#[test]
fn another_library_format_is_refused() {
    let err =
        ElementLibrary::parse(&LIBRARY.replace(r#""format": 1"#, r#""format": 3"#)).unwrap_err();
    assert!(err.contains("format 3"), "{err}");
}

fn library_file() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/elements.json")
}

#[test]
fn the_bundled_library_is_the_assets_file() {
    let bundled = ElementLibrary::bundled();
    assert_eq!(bundled.format, 1);
    let path = library_file();
    if !path.exists() {
        eprintln!("assets/courses/elements.json isn't there yet");
        return;
    }
    let file = ElementLibrary::load(&path).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(bundled, file, "bundled() is include_str of the assets file");
    for (t, _) in PINNED {
        assert!(file.types.contains_key(*t), "the library has no {t}");
    }
    // stable: the canonical writer leaves a loaded library as it is
    let again = ElementLibrary::parse(&file.to_json()).unwrap();
    assert_eq!(again, file);
}
