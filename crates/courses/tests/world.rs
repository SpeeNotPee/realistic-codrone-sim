//! building a sim world from a course: every element's solids and floor
//! patches, and the perimeter net

use courses::course::LoadedCourse;
use courses::library::ElementLibrary;
use courses::world::build_world;
use sim_core::{ColorClass, SolidKind, Vec3, World};

const LIBRARY: &str = r#"{
  "format": 1,
  "units": { "length": "in", "angle": "deg" },
  "types": {
    "pillar": { "label": "Pillar", "kit": "game", "params": {
      "height": { "kind": "length", "default": 12 },
      "diameter": { "kind": "length", "default": 3 } } },
    "landing_pad": { "label": "Landing pad", "kit": "field", "params": {
      "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
      "outer_diameter": { "kind": "length", "default": 30 },
      "bullseye_diameter": { "kind": "length", "default": 10 },
      "thickness": { "kind": "length", "default": 0.25 } } },
    "wall": { "label": "Wall", "kit": "marker", "params": {
      "width": { "kind": "length", "default": 48 },
      "height": { "kind": "length", "default": 36 },
      "thickness": { "kind": "length", "default": 1 } } }
  }
}"#;

fn course(field: &str, elements: &str) -> LoadedCourse {
    let text = format!(
        r#"{{ "format": 1,
  "meta": {{ "name": "t", "kind": "custom", "version": "1", "units": {{ "length": "in", "angle": "deg" }} }},
  "field": {field},
  "elements": [{elements}] }}"#
    );
    let lib = ElementLibrary::parse(LIBRARY).unwrap();
    LoadedCourse::parse_unchecked(&text, None, &lib).unwrap()
}

#[test]
fn an_empty_course_is_an_empty_world() {
    let w = build_world(&course("{}", ""));
    assert!(w.is_empty());
    assert_eq!(w, World::default());
}

#[test]
fn solids_and_patches_carry_their_element_index() {
    let w = build_world(&course(
        "{}",
        r#"{ "id": "pad", "type": "landing_pad", "pose": { "x": 0, "y": 0 }, "params": { "color": "blue" } },
           { "id": "p", "type": "pillar", "pose": { "x": 50, "y": 0 } },
           { "id": "w", "type": "wall", "pose": { "x": 100, "y": 0 } }"#,
    ));
    assert_eq!(w.solids().len(), 2);
    assert_eq!(w.solids()[0].element, Some(1));
    assert_eq!(w.solids()[1].element, Some(2));
    assert_eq!(w.solids()[0].kind, SolidKind::Soft);
    assert_eq!(w.patches().len(), 2);
    assert!(w.patches().iter().all(|p| p.element == Some(0)));
    assert!(
        w.patches()
            .iter()
            .all(|p| p.color == Some(ColorClass::Blue))
    );
    assert!(w.nets().is_empty(), "no perimeter, no net");
    // no floor-wide colour: away from the patches the floor is bare
    assert_eq!(w.floor_color(-5.0, -5.0), None);
}

#[test]
fn an_element_whose_params_dont_resolve_adds_nothing() {
    let w = build_world(&course(
        "{}",
        r#"{ "id": "p", "type": "pillar", "pose": { "x": 0, "y": 0 }, "params": { "height": "tall" } },
           { "id": "q", "type": "pillar", "pose": { "x": 50, "y": 0 } }"#,
    ));
    assert_eq!(w.solids().len(), 1);
    assert_eq!(w.solids()[0].element, Some(1), "indices stay the course's");
}

#[test]
fn the_perimeter_net_stands_on_the_field_edges() {
    let w = build_world(&course(
        r#"{ "perimeter": { "size": [240, 120], "center": [20, 0] },
             "net": { "height": 100, "ir_hit_probability": 0.25 } }"#,
        "",
    ));
    assert_eq!(w.nets().len(), 4);
    let (hx, hy) = (120.0 * 0.0254, 60.0 * 0.0254);
    let cx = 20.0 * 0.0254;
    for n in w.nets() {
        assert_eq!(n.hit_probability, 0.25);
        assert!((n.height - 2.54).abs() < 1e-9);
        assert!((n.center.z - 1.27).abs() < 1e-9);
    }
    let mut widths: Vec<f64> = w.nets().iter().map(|n| n.width).collect();
    widths.sort_by(f64::total_cmp);
    assert!(
        (widths[0] - 2.0 * hy).abs() < 1e-9 && (widths[3] - 2.0 * hx).abs() < 1e-9,
        "{widths:?}"
    );
    // from the centre a ray meets the net at the edge (geometry: nets count)
    let o = Vec3::new(cx, 0.0, 0.5);
    let ahead = w.ray(o, Vec3::X).unwrap();
    assert!((ahead - (hx - 0.002)).abs() < 1e-6, "{ahead}");
    let left = w.ray(o, Vec3::Y).unwrap();
    assert!((left - (hy - 0.002)).abs() < 1e-6, "{left}");
    // over the net nothing
    assert!(w.ray(Vec3::new(cx, 0.0, 3.0), Vec3::X).is_none());
}

#[test]
fn a_turned_perimeter_turns_its_net() {
    let w = build_world(&course(
        r#"{ "perimeter": { "size": [100, 100], "yaw": 45 }, "net": { "height": 50, "ir_hit_probability": 0.1 } }"#,
        "",
    ));
    // the corner points along +x now: half the diagonal away
    let d = w.ray(Vec3::new(0.0, 0.0, 0.3), Vec3::X).unwrap();
    assert!((d - 50.0 * 0.0254 * 2f64.sqrt()).abs() < 0.01, "{d}");
}

#[test]
fn a_perimeter_without_a_net_adds_no_panels() {
    let w = build_world(&course(r#"{ "perimeter": { "size": [240, 240] } }"#, ""));
    assert!(w.is_empty());
}

/// the solid count of a field drives the cost of a physics step (contract:
/// about 100 solids for a full alliance field)
const SOLID_BUDGET: usize = 160;

#[test]
fn the_bundled_fields_build_worlds_within_the_solid_budget() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses");
    let lib = ElementLibrary::bundled();
    for name in [
        "fast-track/solo-piloting.json",
        "fast-track/solo-autonomous.json",
        "fast-track/alliance.json",
        "free-flight.json",
    ] {
        let path = dir.join(name);
        if !path.exists() {
            eprintln!("{name} isn't there yet");
            continue;
        }
        let c = LoadedCourse::load(&path, &lib).unwrap_or_else(|e| panic!("{name}: {e}"));
        let w = build_world(&c);
        let mut per: std::collections::BTreeMap<&str, usize> = Default::default();
        for s in w.solids() {
            *per.entry(c.course.elements[s.element.unwrap() as usize].kind.as_str())
                .or_default() += 1;
        }
        eprintln!(
            "{name}: {} solids {per:?}, {} patches, {} nets, {} triggers, {} visual parts",
            w.solids().len(),
            w.patches().len(),
            w.nets().len(),
            courses::elements::course_triggers(&c).len(),
            courses::elements::course_visuals(&c).len()
        );
        assert!(
            w.solids().len() <= SOLID_BUDGET,
            "{name}: {} solids",
            w.solids().len()
        );
    }
}
