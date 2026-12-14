//! element geometry: solids, floor patches, scoring triggers and visual
//! parts for every element type of the M5 contract (3.2), in the world
//! frame and SI after the element's pose. the library here is a test
//! fixture (round numbers in inches), not the field author's data

use courses::course::{Element, LoadedCourse};
use courses::elements::{self, Geometry};
use courses::library::ElementLibrary;
use courses::triggers::{Aperture, Area, LandingSurface, TriggerKind};
use courses::visual::{Material, VisualShape};
use sim_core::{ColorClass, PatchShape, PieceRef, SolidKind, SolidShape, Vec3};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

const IN: f64 = 0.0254;

pub const LIBRARY: &str = r#"{
  "format": 1,
  "units": { "length": "in", "angle": "deg" },
  "types": {
    "arch_gate": { "label": "Arch gate", "kit": "field", "params": {
      "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
      "outer_width": { "kind": "length", "default": 102 },
      "outer_height": { "kind": "length", "default": 74 },
      "inner_width": { "kind": "length", "default": 60 },
      "inner_height": { "kind": "length", "default": 63 },
      "wire_span": { "kind": "length", "default": 102 },
      "band_depth": { "kind": "length", "default": 2 },
      "foot_span": { "kind": "length", "default": 24 } } },
    "keyhole_gate": { "label": "Keyhole gate", "kit": "field", "params": {
      "color": { "kind": "choice", "choices": ["yellow", "green"], "default": "green" },
      "outer_diameter": { "kind": "length", "default": 30 },
      "inner_diameter": { "kind": "length", "default": 24 },
      "center_height": { "kind": "length", "default": 60 },
      "stand": { "kind": "choice", "choices": ["tripod", "base", "none"], "default": "tripod" },
      "stand_offset": { "kind": "length", "default": 0 } } },
    "spiral": { "label": "Spiral", "kit": "game", "params": {
      "rings": { "kind": "list", "default": [
        { "outer_diameter": 12, "inner_diameter": 9, "center_height": 20, "offset_x": 0, "offset_y": 6, "yaw": 0 },
        { "outer_diameter": 12, "inner_diameter": 9, "center_height": 35, "offset_x": 6, "offset_y": 0, "yaw": 90 },
        { "outer_diameter": 12, "inner_diameter": 9, "center_height": 50, "offset_x": 0, "offset_y": -6, "yaw": 180 } ] },
      "stand": { "kind": "choice", "choices": ["pole"], "default": "pole" } } },
    "cube": { "label": "Cube", "kit": "field", "params": {
      "size": { "kind": "choice", "choices": ["large", "small"], "default": "large" },
      "width": { "kind": "length", "default": 17, "follows": "size", "defaults": { "large": 17, "small": 12 } },
      "height": { "kind": "length", "default": 20, "follows": "size", "defaults": { "large": 20, "small": 13 } },
      "open_sides": { "kind": "bool", "default": true, "follows": "size", "defaults": { "large": true, "small": false } },
      "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" } } },
    "landing_pad": { "label": "Landing pad", "kit": "field", "params": {
      "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
      "outer_diameter": { "kind": "length", "default": 30 },
      "bullseye_diameter": { "kind": "length", "default": 10 },
      "thickness": { "kind": "length", "default": 0.25 },
      "mount": { "kind": "choice", "choices": ["floor", "vertical"], "default": "floor" },
      "center_height": { "kind": "length", "default": 0 } } },
    "programming_mat": { "label": "Mat", "kit": "field", "params": {
      "length": { "kind": "length", "default": 96 },
      "width": { "kind": "length", "default": 42 },
      "thickness": { "kind": "length", "default": 0.125 } } },
    "tunnel": { "label": "Tunnel", "kit": "field", "params": {
      "diameter": { "kind": "length", "default": 23.5 },
      "length": { "kind": "length", "default": 19 },
      "bottom_height": { "kind": "length", "default": 40 },
      "axis": { "kind": "choice", "choices": ["vertical", "horizontal"], "default": "vertical" } } },
    "pillar": { "label": "Pillar", "kit": "game", "params": {
      "height": { "kind": "length", "default": 12 },
      "diameter": { "kind": "length", "default": 3 },
      "axis": { "kind": "choice", "choices": ["vertical", "horizontal"], "default": "vertical" } } },
    "track": { "label": "Track", "kit": "game", "params": {
      "segments": { "kind": "list", "default": [ { "piece": "straight", "color": "green" } ] },
      "piece_length": { "kind": "length", "default": 24 },
      "turn_radius": { "kind": "length", "default": 12 },
      "channel_width": { "kind": "length", "default": 2.5 },
      "channel_depth": { "kind": "length", "default": 1 },
      "loading_raise": { "kind": "length", "default": 1 } } },
    "goal": { "label": "Goal", "kit": "game", "params": {
      "side_length": { "kind": "length", "default": 24 },
      "wall_height": { "kind": "length", "default": 2 },
      "wall_thickness": { "kind": "length", "default": 0.2 } } },
    "low_switch": { "label": "Low switch", "kit": "game", "params": {
      "plate_color": { "kind": "choice", "choices": ["red_white", "green_black"], "default": "red_white" },
      "plate_length": { "kind": "length", "default": 7 },
      "plate_width": { "kind": "length", "default": 5.5 },
      "pivot_height": { "kind": "length", "default": 2 },
      "rest_angle": { "kind": "angle", "default": 10 },
      "travel": { "kind": "angle", "default": 20 },
      "base_length": { "kind": "length", "default": 11 },
      "base_width": { "kind": "length", "default": 6.5 } } },
    "high_switch": { "label": "High switch", "kit": "game", "params": {
      "pole_height": { "kind": "length", "default": 48 },
      "pivot_offset": { "kind": "length", "default": 6 },
      "wire_length": { "kind": "length", "default": 62 },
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
    "bean_bag": { "label": "Bean bag", "kit": "game", "params": {
      "size": { "kind": "length", "default": 2.5 },
      "thickness": { "kind": "length", "default": 0.75 },
      "on": { "kind": "text", "default": "" },
      "mass": { "kind": "number", "unit": "g", "default": 7 } } },
    "ball": { "label": "Ball", "kit": "game", "params": {
      "diameter": { "kind": "length", "default": 1.65 },
      "on": { "kind": "choice", "default": "" },
      "at": { "kind": "length", "default": 0 } } },
    "zone": { "label": "Zone", "kit": "marker", "params": {
      "size_x": { "kind": "length", "default": 24 },
      "size_y": { "kind": "length", "default": 24 },
      "bottom": { "kind": "length", "default": 0 },
      "top": { "kind": "length", "default": 48 } } },
    "wall": { "label": "Wall", "kit": "marker", "params": {
      "width": { "kind": "length", "default": 48 },
      "height": { "kind": "length", "default": 36 },
      "thickness": { "kind": "length", "default": 1 } } },
    "color_card": { "label": "Colour card", "kit": "marker", "params": {
      "color": { "kind": "choice", "choices": ["white", "red", "yellow", "green", "light_blue", "blue", "purple", "black"], "default": "red" },
      "length": { "kind": "length", "default": 12 },
      "width": { "kind": "length", "default": 8 } } },
    "blackout_curtain": { "label": "Blackout curtain", "kit": "field", "params": {
      "width": { "kind": "length", "default": 96 },
      "height": { "kind": "length", "default": 72 } } }
  }
}"#;

fn library() -> ElementLibrary {
    ElementLibrary::parse(LIBRARY).expect("fixture library parses")
}

/// a custom course (inches, degrees) with these elements as json objects
fn course(elements: &str) -> LoadedCourse {
    let text = format!(
        r#"{{ "format": 1,
  "meta": {{ "name": "t", "kind": "custom", "version": "1", "units": {{ "length": "in", "angle": "deg" }} }},
  "field": {{}},
  "elements": [{elements}] }}"#
    );
    LoadedCourse::parse_unchecked(&text, None, &library()).expect("fixture course parses")
}

fn geo(c: &LoadedCourse, i: usize) -> Geometry {
    elements::geometry(c, &c.course.elements[i], i as u32).expect("params resolve")
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

fn vclose(a: Vec3, b: Vec3) -> bool {
    (a - b).norm() < 1e-9
}

fn trigger<'a>(g: &'a Geometry, id: &str) -> &'a TriggerKind {
    &g.triggers
        .iter()
        .find(|t| t.id == id)
        .unwrap_or_else(|| {
            panic!(
                "no trigger {id} in {:?}",
                g.triggers.iter().map(|t| &t.id).collect::<Vec<_>>()
            )
        })
        .kind
}

/// is a world point inside a solid (cuboid, cylinder or capsule)
fn inside(s: &sim_core::Solid, p: Vec3) -> bool {
    let l = s.attitude.rotate_inv(p - s.position);
    match s.shape {
        SolidShape::Cuboid { half } => {
            l.x.abs() <= half.x && l.y.abs() <= half.y && l.z.abs() <= half.z
        }
        SolidShape::Cylinder {
            radius,
            half_height,
        } => l.z.abs() <= half_height && l.horizontal().norm() <= radius,
        SolidShape::Capsule { a, b, radius } => {
            let ab = b - a;
            let t = ((l - a).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0);
            (l - (a + ab * t)).norm() <= radius
        }
    }
}

#[test]
fn an_arch_gate_offers_its_inner_opening_as_the_under_gate() {
    let c = course(
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 100, "y": 50, "yaw": 90 } }"#,
    );
    let g = geo(&c, 0);
    assert_eq!(g.triggers.len(), 1);
    assert_eq!(g.triggers[0].element, "arch_red");
    let TriggerKind::Gate {
        center,
        normal,
        up,
        aperture,
    } = trigger(&g, "arch_red.under")
    else {
        panic!()
    };
    assert!(vclose(*center, Vec3::new(100.0 * IN, 50.0 * IN, 0.0)));
    // yaw 90: the pass direction is the course's +y
    assert!(vclose(*normal, Vec3::Y), "{normal:?}");
    assert!(vclose(*up, Vec3::Z));
    let Aperture::Arch { half_width, height } = aperture else {
        panic!("{aperture:?}")
    };
    assert!(close(*half_width, 30.0 * IN));
    assert!(close(*height, 63.0 * IN));
}

#[test]
fn nothing_solid_of_an_arch_is_inside_its_opening_and_all_of_it_is_inside_the_outline() {
    let c = course(r#"{ "id": "a", "type": "arch_gate", "pose": { "x": 0, "y": 0 } }"#);
    let g = geo(&c, 0);
    assert!(
        g.solids.iter().any(|s| s.kind == SolidKind::Soft),
        "fabric band"
    );
    assert!(g.solids.iter().all(|s| s.element == Some(0)));
    // a grid over the inner half ellipse (a hair inside it)
    let (a, b) = (30.0 * IN * 0.99, 63.0 * IN * 0.99);
    for i in -20..=20 {
        for j in 1..=40 {
            let y = a * f64::from(i) / 20.0;
            let z = b * f64::from(j) / 40.0;
            if (y / a).powi(2) + (z / b).powi(2) >= 1.0 {
                continue;
            }
            for x in [-0.5 * IN, 0.0, 0.5 * IN] {
                let p = Vec3::new(x, y, z);
                assert!(
                    !g.solids.iter().any(|s| inside(s, p)),
                    "solid in the opening at {p:?}"
                );
            }
        }
    }
    // the band reaches the outer outline: a point just under its top is solid
    let top = Vec3::new(0.0, 0.0, 74.0 * IN - 2.0 * IN);
    assert!(g.solids.iter().any(|s| inside(s, top)), "band at the top");
    // and nothing pokes out of the outer half ellipse (band depth aside)
    let (oa, ob) = (51.0 * IN * 1.02, 74.0 * IN * 1.02);
    for s in &g.solids {
        let p = s.position;
        assert!(
            (p.y / oa).powi(2) + (p.z / ob).powi(2) <= 1.0 || p.z < 0.1,
            "solid outside the outline at {p:?}"
        );
    }
}

#[test]
fn an_arch_draws_a_fabric_band_in_its_colour() {
    let c = course(
        r#"{ "id": "arch_blue", "type": "arch_gate", "pose": { "x": 0, "y": 0 }, "params": { "color": "blue" } }"#,
    );
    let g = geo(&c, 0);
    let bands: Vec<_> = g
        .visuals
        .iter()
        .filter(|v| matches!(v.shape, VisualShape::Band { .. }))
        .collect();
    assert!(!bands.is_empty());
    for b in bands {
        assert_eq!(b.material, Material::Fabric);
        assert!(b.color[2] > b.color[0], "blue: {:?}", b.color);
        assert_eq!(b.element, "arch_blue");
        assert_eq!(b.piece, None);
    }
}

#[test]
fn a_keyhole_offers_through_and_the_over_band_between_10_and_2_oclock() {
    let c = course(
        r#"{ "id": "keyhole_green", "type": "keyhole_gate", "pose": { "x": 10, "y": 0, "yaw": 180 } }"#,
    );
    let g = geo(&c, 0);
    let ring = Vec3::new(10.0 * IN, 0.0, 60.0 * IN);
    let TriggerKind::Gate {
        center,
        normal,
        aperture,
        up,
    } = trigger(&g, "keyhole_green.through")
    else {
        panic!()
    };
    assert!(vclose(*center, ring));
    assert!(vclose(*normal, -Vec3::X), "{normal:?}");
    assert!(vclose(*up, Vec3::Z));
    assert_eq!(*aperture, Aperture::Circle { radius: 12.0 * IN });
    let TriggerKind::Gate {
        center,
        normal,
        aperture,
        ..
    } = trigger(&g, "keyhole_green.over")
    else {
        panic!()
    };
    assert!(vclose(*center, ring));
    // over the top comes back the other way
    assert!(vclose(*normal, Vec3::X), "{normal:?}");
    let Aperture::Sector {
        inner,
        outer,
        from,
        to,
    } = *aperture
    else {
        panic!("{aperture:?}")
    };
    assert!(close(inner, 15.0 * IN));
    assert!(close(outer, (15.0 + 24.0) * IN));
    assert!(close(from, -PI / 3.0) && close(to, PI / 3.0));
}

#[test]
fn a_keyhole_ring_leaves_its_opening_free_and_stands_on_a_pole() {
    let c = course(r#"{ "id": "k", "type": "keyhole_gate", "pose": { "x": 0, "y": 0 } }"#);
    let g = geo(&c, 0);
    let ring = Vec3::new(0.0, 0.0, 60.0 * IN);
    // points across the opening, a hair inside the inner radius
    for k in 0..72 {
        let a = f64::from(k) * PI / 36.0;
        for r in [0.0, 6.0, 11.8] {
            let p = ring + Vec3::new(0.0, r * IN * a.cos(), r * IN * a.sin());
            assert!(!g.solids.iter().any(|s| inside(s, p)), "{p:?}");
        }
        // the ring itself, at its mid radius
        let p = ring + Vec3::new(0.0, 13.5 * IN * a.cos(), 13.5 * IN * a.sin());
        assert!(g.solids.iter().any(|s| inside(s, p)), "ring at {p:?}");
    }
    // under the ring there's a pole
    assert!(
        g.solids
            .iter()
            .any(|s| inside(s, Vec3::new(0.0, 0.0, 30.0 * IN)))
    );
    let torus = g
        .visuals
        .iter()
        .find(|v| matches!(v.shape, VisualShape::Torus { .. }))
        .expect("a torus");
    let VisualShape::Torus { major, minor } = torus.shape else {
        unreachable!()
    };
    assert!(close(major, 13.5 * IN) && close(minor, 1.5 * IN));
    // the torus lies in the y-z plane: its own z is the pass direction
    assert!(vclose(torus.attitude.rotate(Vec3::Z), Vec3::X));
}

#[test]
fn a_spiral_has_three_mini_gates_through_each_rings_inner_circle() {
    let c =
        course(r#"{ "id": "spiral", "type": "spiral", "pose": { "x": 0, "y": 0, "yaw": 90 } }"#);
    let g = geo(&c, 0);
    let expect = [
        (Vec3::new(-6.0, 0.0, 20.0), Vec3::Y),
        (Vec3::new(0.0, 6.0, 35.0), -Vec3::X),
        (Vec3::new(6.0, 0.0, 50.0), -Vec3::Y),
    ];
    for (i, (c_in, n)) in expect.iter().enumerate() {
        let TriggerKind::Gate {
            center,
            normal,
            aperture,
            ..
        } = trigger(&g, &format!("spiral.mini_{}", i + 1))
        else {
            panic!()
        };
        assert!(vclose(*center, *c_in * IN), "{i}: {center:?}");
        assert!(vclose(*normal, *n), "{i}: {normal:?}");
        assert_eq!(*aperture, Aperture::Circle { radius: 4.5 * IN });
    }
    assert_eq!(g.triggers.len(), 3);
    assert!(!g.solids.is_empty());
}

#[test]
fn a_large_cube_can_be_flown_through_and_landed_on() {
    let c =
        course(r#"{ "id": "cube_large", "type": "cube", "pose": { "x": 20, "y": 0, "yaw": 45 } }"#);
    let g = geo(&c, 0);
    let TriggerKind::Landing { area, z, surface } = trigger(&g, "cube_large.top") else {
        panic!()
    };
    assert_eq!(*surface, LandingSurface::CubeTop);
    assert!(close(*z, 20.0 * IN));
    let Area::Rect { center, half, yaw } = area else {
        panic!("{area:?}")
    };
    assert!(vclose(*center, Vec3::new(20.0 * IN, 0.0, 20.0 * IN)));
    assert!(close(half[0], 8.5 * IN) && close(half[1], 8.5 * IN));
    assert!(close(*yaw, FRAC_PI_4));
    let TriggerKind::Volume { center, half, .. } = trigger(&g, "cube_large.through") else {
        panic!()
    };
    assert!(vclose(*center, Vec3::new(20.0 * IN, 0.0, 10.0 * IN)));
    assert!(vclose(*half, Vec3::new(8.5, 8.5, 10.0) * IN));
    // the top is solid right under its surface, the middle is open
    let top = Vec3::new(20.0 * IN, 0.0, 20.0 * IN - 0.001);
    assert!(g.solids.iter().any(|s| inside(s, top)));
    let middle = Vec3::new(20.0 * IN, 0.0, 10.0 * IN);
    assert!(!g.solids.iter().any(|s| inside(s, middle)));
    // through a side opening (along the cube's own x) is open too
    let side = Vec3::new(
        20.0 * IN + 8.5 * IN * FRAC_PI_4.cos(),
        8.5 * IN * FRAC_PI_4.sin(),
        10.0 * IN,
    );
    assert!(!g.solids.iter().any(|s| inside(s, side)), "open side");
}

#[test]
fn a_small_cube_takes_its_size_defaults_and_has_closed_sides() {
    let c = course(
        r#"{ "id": "cube_small", "type": "cube", "pose": { "x": 0, "y": 0 }, "params": { "size": "small" } }"#,
    );
    let g = geo(&c, 0);
    let TriggerKind::Landing { area, z, .. } = trigger(&g, "cube_small.top") else {
        panic!()
    };
    assert!(close(*z, 13.0 * IN));
    let Area::Rect { half, .. } = area else {
        panic!()
    };
    assert!(close(half[0], 6.0 * IN));
    assert!(
        !g.triggers.iter().any(|t| t.id == "cube_small.through"),
        "closed sides: nothing to fly through"
    );
    let side = Vec3::new(6.0 * IN - 0.001, 0.0, 6.0 * IN);
    assert!(g.solids.iter().any(|s| inside(s, side)), "closed side wall");
}

#[test]
fn a_landing_pad_is_a_disc_with_a_bullseye() {
    let c = course(
        r#"{ "id": "landing_pad", "type": "landing_pad", "pose": { "x": -10, "y": 5 }, "params": { "color": "blue" } }"#,
    );
    let g = geo(&c, 0);
    let at = Vec3::new(-10.0 * IN, 5.0 * IN, 0.0);
    for (id, r, s) in [
        ("landing_pad.pad", 15.0, LandingSurface::Pad),
        ("landing_pad.bullseye", 5.0, LandingSurface::Bullseye),
    ] {
        let TriggerKind::Landing { area, z, surface } = trigger(&g, id) else {
            panic!()
        };
        assert_eq!(*surface, s);
        assert!(close(*z, 0.25 * IN));
        let Area::Disc { center, radius } = area else {
            panic!()
        };
        assert!(vclose(center.horizontal(), at), "{center:?}");
        assert!(close(*radius, r * IN));
    }
    assert!(g.solids.is_empty(), "a pad is flat");
    assert!(g.patches.iter().any(
        |p| matches!(p.shape, PatchShape::Disc { radius, .. } if close(radius, 15.0 * IN))
            && p.color == Some(ColorClass::Blue)
    ));
    assert!(
        g.patches
            .iter()
            .any(|p| matches!(p.shape, PatchShape::Disc { radius, .. } if close(radius, 5.0 * IN)))
    );
    assert!(
        g.patches
            .iter()
            .all(|p| close(p.thickness, 0.25 * IN) && p.element == Some(0))
    );
}

#[test]
fn a_programming_mat_is_a_turned_floor_patch() {
    let c = course(
        r#"{ "id": "mat_1", "type": "programming_mat", "pose": { "x": 0, "y": 0, "yaw": 90 } }"#,
    );
    let g = geo(&c, 0);
    assert!(g.triggers.is_empty() && g.solids.is_empty());
    assert_eq!(g.patches.len(), 1);
    let PatchShape::Rect { half, yaw, .. } = g.patches[0].shape else {
        panic!()
    };
    assert!(close(half[0], 48.0 * IN) && close(half[1], 21.0 * IN));
    assert!(close(yaw, FRAC_PI_2));
    assert!(!g.visuals.is_empty());
}

#[test]
fn a_vertical_tunnel_is_passed_from_top_to_bottom() {
    let c = course(r#"{ "id": "tunnel", "type": "tunnel", "pose": { "x": 0, "y": 0 } }"#);
    let g = geo(&c, 0);
    for (id, z) in [("tunnel.top", 59.0), ("tunnel.bottom", 40.0)] {
        let TriggerKind::Gate {
            center,
            normal,
            aperture,
            ..
        } = trigger(&g, id)
        else {
            panic!()
        };
        assert!(
            vclose(*center, Vec3::new(0.0, 0.0, z * IN)),
            "{id} {center:?}"
        );
        assert!(vclose(*normal, -Vec3::Z));
        assert_eq!(*aperture, Aperture::Circle { radius: 11.75 * IN });
    }
    let TriggerKind::Volume { center, half, .. } = trigger(&g, "tunnel.through") else {
        panic!()
    };
    assert!(vclose(*center, Vec3::new(0.0, 0.0, 49.5 * IN)));
    assert!(vclose(*half, Vec3::new(11.75, 11.75, 9.5) * IN));
    // the inside is open, the wall is soft
    assert!(
        !g.solids
            .iter()
            .any(|s| inside(s, Vec3::new(0.0, 0.0, 49.5 * IN)))
    );
    assert!(
        !g.solids
            .iter()
            .any(|s| inside(s, Vec3::new(0.0, 0.0, 20.0 * IN))),
        "nothing under the opening"
    );
    assert!(g.solids.iter().any(|s| s.kind == SolidKind::Soft));
}

#[test]
fn a_horizontal_tunnel_is_passed_along_its_x() {
    let c = course(
        r#"{ "id": "t", "type": "tunnel", "pose": { "x": 0, "y": 0, "yaw": 90 }, "params": { "axis": "horizontal", "bottom_height": 10 } }"#,
    );
    let g = geo(&c, 0);
    let TriggerKind::Gate { center, normal, .. } = trigger(&g, "t.top") else {
        panic!()
    };
    // entry at the -x end of its own frame: course -y after yaw 90
    assert!(vclose(*normal, Vec3::Y), "{normal:?}");
    assert!(
        vclose(*center, Vec3::new(0.0, -9.5 * IN, (10.0 + 11.75) * IN)),
        "{center:?}"
    );
}

#[test]
fn a_pillar_is_a_soft_standing_cylinder() {
    let c = course(r#"{ "id": "pillar_1", "type": "pillar", "pose": { "x": 4, "y": 4 } }"#);
    let g = geo(&c, 0);
    assert_eq!(g.solids.len(), 1);
    let s = g.solids[0];
    assert_eq!(
        s.shape,
        SolidShape::Cylinder {
            radius: 1.5 * IN,
            half_height: 6.0 * IN
        }
    );
    assert!(vclose(s.position, Vec3::new(4.0, 4.0, 6.0) * IN));
    assert!(g.triggers.is_empty());
}

#[test]
fn a_track_follows_its_segments_and_colours_its_pieces() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 }, "params": { "loading_raise": 0, "segments": [
          { "piece": "straight", "color": "green" },
          { "piece": "turn45", "color": "blue", "side": "left" },
          { "piece": "turn180", "color": "yellow", "side": "right" } ] } }"#,
    );
    let path = elements::track_path(&c, 0).expect("a track path");
    assert_eq!(path.segments.len(), 3);
    let r = 12.0 * IN;
    assert!(close(path.length(), 24.0 * IN + r * FRAC_PI_4 + r * PI));
    // after the straight: at x = 24 in heading +x
    let s1 = &path.segments[1];
    assert!(vclose(s1.start, Vec3::new(24.0 * IN, 0.0, 0.0)));
    assert!(close(s1.start_heading, 0.0));
    assert!(close(s1.end_heading, FRAC_PI_4));
    // a left turn of 45 degrees around a centre at +y
    let end = Vec3::new(
        24.0 * IN + r * FRAC_PI_4.sin(),
        r * (1.0 - FRAC_PI_4.cos()),
        0.0,
    );
    assert!(vclose(s1.end, end), "{:?} vs {end:?}", s1.end);
    // the right 180 turns back: heading 45 - 180
    assert!(close(path.segments[2].end_heading, FRAC_PI_4 - PI));
    let (p, h) = path.point_at(12.0 * IN);
    assert!(vclose(p, Vec3::new(12.0 * IN, 0.0, 0.0)) && close(h, 0.0));
    // yellow pieces are scoring zones; patches carry the colours
    let g = geo(&c, 0);
    assert!(
        g.patches
            .iter()
            .any(|p| p.color == Some(ColorClass::Yellow))
    );
    assert!(g.patches.iter().any(|p| p.color == Some(ColorClass::Green)));
    let channels: Vec<_> = g
        .visuals
        .iter()
        .filter(|v| matches!(v.shape, VisualShape::Channel { .. }))
        .collect();
    assert_eq!(channels.len(), 3);
    assert!(g.solids.iter().all(|s| s.kind == SolidKind::Rigid));
    assert!(!g.solids.is_empty());
}

#[test]
fn straight_runs_of_a_track_merge_into_one_solid() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 }, "params": { "loading_raise": 0, "segments": [
          { "piece": "straight", "color": "green" }, { "piece": "straight", "color": "green" },
          { "piece": "straight", "color": "yellow" }, { "piece": "turn90", "color": "yellow", "side": "left" },
          { "piece": "straight", "color": "yellow" } ] } }"#,
    );
    let g = geo(&c, 0);
    // three straights in a row, two chords of the turn, the last straight
    assert_eq!(g.solids.len(), 4, "{:?}", g.solids);
    let SolidShape::Cuboid { half } = g.solids[0].shape else {
        panic!()
    };
    assert!(close(half.x, 36.0 * IN), "{half:?}");
    // patches merge only within a colour
    let green: Vec<_> = g
        .patches
        .iter()
        .filter(|p| p.color == Some(ColorClass::Green))
        .collect();
    assert_eq!(green.len(), 1);
    let PatchShape::Rect { half, .. } = green[0].shape else {
        panic!()
    };
    assert!(close(half[0], 24.0 * IN));
    // green run, yellow straight, two turn chords, last straight
    assert_eq!(g.patches.len(), 5);
}

#[test]
fn a_raised_loading_zone_starts_high_and_ends_on_the_floor() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 }, "params": { "loading_raise": 2, "segments": [
          { "piece": "straight", "color": "green" }, { "piece": "straight", "color": "green" } ] } }"#,
    );
    let path = elements::track_path(&c, 0).unwrap();
    assert!(close(path.segments[0].start.z, 2.0 * IN));
    assert!(close(path.segments[0].end.z, 0.0));
    assert!(close(path.segments[1].start.z, 0.0));
}

#[test]
fn a_goal_is_a_triangle_of_three_walls_with_a_corner_along_x() {
    let c = course(r#"{ "id": "goal_1", "type": "goal", "pose": { "x": 0, "y": 0 } }"#);
    let g = geo(&c, 0);
    assert_eq!(g.solids.len(), 3);
    let circum = 24.0 * IN / 3f64.sqrt();
    // the corner on +x is walled, the centroid open
    let c0 = Vec3::new(circum, 0.0, IN);
    let c1 = Vec3::new(
        circum * (2.0 * PI / 3.0).cos(),
        circum * (2.0 * PI / 3.0).sin(),
        IN,
    );
    let near_corner = c0 + (c1 - c0) * 0.02;
    assert!(g.solids.iter().any(|s| inside(s, near_corner)));
    assert!(!g.solids.iter().any(|s| inside(s, Vec3::new(0.0, 0.0, IN))));
    // the wall opposite the corner is at -inradius
    let inr = circum / 2.0;
    assert!(g.solids.iter().any(|s| inside(s, Vec3::new(-inr, 0.0, IN))));
}

#[test]
fn switches_blocks_bean_bags_and_balls_are_pieces_numbered_in_element_order() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 }, "params": { "loading_raise": 0, "segments": [ { "piece": "straight", "color": "green" }, { "piece": "straight", "color": "yellow" } ] } },
           { "id": "low_switch_1", "type": "low_switch", "pose": { "x": 0, "y": 30 } },
           { "id": "high_switch_1", "type": "high_switch", "pose": { "x": 60, "y": 60 } },
           { "id": "ball_1", "type": "ball", "pose": { "x": 0, "y": 0 }, "params": { "on": "track_1", "at": 30 } },
           { "id": "ball_2", "type": "ball", "pose": { "x": 5, "y": 5 } },
           { "id": "block_1", "type": "block", "pose": { "x": 20, "y": 0 } },
           { "id": "bean_bag_1", "type": "bean_bag", "pose": { "x": 60, "y": 54 }, "params": { "on": "high_switch_1" } },
           { "id": "low_switch_2", "type": "low_switch", "pose": { "x": 0, "y": -30 } }"#,
    );
    let expect = [
        None,
        Some(PieceRef::Switch(0)),
        Some(PieceRef::Switch(1)),
        Some(PieceRef::Ball(0)),
        Some(PieceRef::Ball(1)),
        Some(PieceRef::Block(0)),
        Some(PieceRef::BeanBag(0)),
        Some(PieceRef::Switch(2)),
    ];
    for (i, e) in expect.iter().enumerate() {
        assert_eq!(elements::piece_ref(&c, i), *e, "element {i}");
        if let Some(p) = e {
            let g = geo(&c, i);
            assert!(
                g.visuals.iter().any(|v| v.piece == Some(*p)),
                "{i}: a visual for {p:?}"
            );
            if !matches!(p, PieceRef::Switch(_)) {
                assert!(
                    g.solids.is_empty(),
                    "{i}: moving pieces aren't world solids"
                );
            }
        }
    }
    // the ball on the track sits in the channel 30 in along it
    let ball = geo(&c, 3)
        .visuals
        .into_iter()
        .find(|v| v.piece.is_some())
        .unwrap();
    assert!(
        vclose(ball.position, Vec3::new(30.0, 0.0, 0.825) * IN),
        "{:?}",
        ball.position
    );
    // a ball on its own pose rests on the floor
    let free = geo(&c, 4)
        .visuals
        .into_iter()
        .find(|v| v.piece.is_some())
        .unwrap();
    assert!(vclose(free.position, Vec3::new(5.0, 5.0, 0.825) * IN));
    // the bean bag lies on the high switch's plate where its pose says
    let bag = geo(&c, 6)
        .visuals
        .into_iter()
        .find(|v| v.piece.is_some())
        .unwrap();
    assert!(
        close(bag.position.x, 60.0 * IN) && close(bag.position.y, 54.0 * IN),
        "{:?}",
        bag.position
    );
    // plate top: pole 48 + pivot 6 in, on the axle, plus half the bag
    let top = 54.0 * IN + 0.0107 + 0.004;
    assert!(
        (bag.position.z - (top + 0.375 * IN)).abs() < 1e-3,
        "{:?}",
        bag.position
    );
    // a high switch hangs on a cross pole (across its own y), no pole from the floor
    let hs = geo(&c, 2);
    let solid_at = |p: Vec3| hs.solids.iter().any(|s| inside(s, p));
    assert!(solid_at(Vec3::new(60.0, 62.0, 48.0) * IN), "cross pole");
    assert!(!solid_at(Vec3::new(60.0, 60.0, 24.0) * IN));
}

#[test]
fn a_ball_wider_than_the_channel_rides_on_its_rims() {
    let c = course(
        r#"{ "id": "track_1", "type": "track", "pose": { "x": 0, "y": 0 }, "params": { "loading_raise": 0, "channel_width": 1.5, "channel_depth": 0.5 } },
           { "id": "ball_1", "type": "ball", "pose": { "x": 0, "y": 0 }, "params": { "on": "track_1", "at": 6 } }"#,
    );
    let ball = geo(&c, 1).visuals.into_iter().next().unwrap();
    let z = 0.5 + (0.825f64.powi(2) - 0.75f64.powi(2)).sqrt();
    assert!(
        vclose(ball.position, Vec3::new(6.0, 0.0, z) * IN),
        "{:?}",
        ball.position
    );
}

#[test]
fn a_switch_plate_rests_at_its_angle() {
    let c = course(r#"{ "id": "low_switch_1", "type": "low_switch", "pose": { "x": 0, "y": 0 } }"#);
    let g = geo(&c, 0);
    let plate = g.visuals.iter().find(|v| v.piece.is_some()).unwrap();
    // a seesaw lying on its axle: a positive rest angle puts its +x end
    // down (the end on the track)
    let tip = plate.attitude.rotate(Vec3::X);
    assert!(close(tip.z, -(10f64).to_radians().sin()), "{tip:?}");
    let up = plate.attitude.rotate(Vec3::Z);
    let expect = Vec3::new(0.0, 0.0, 2.0 * IN) + up * (0.0107 + 0.002);
    assert!(vclose(plate.position, expect), "{:?}", plate.position);
    // the support under the pivot is solid, the plate isn't (a piece)
    assert!(g.solids.iter().any(|s| inside(s, Vec3::new(0.0, 0.0, IN))));
}

#[test]
fn a_vertical_landing_pad_hangs_at_its_height_and_offers_no_landing() {
    let c = course(
        r#"{ "id": "landing_pad_1", "type": "landing_pad", "pose": { "x": 10, "y": 0, "yaw": 90 }, "params": { "mount": "vertical", "center_height": 47.5 } }"#,
    );
    let g = geo(&c, 0);
    assert!(g.triggers.is_empty() && g.patches.is_empty());
    assert_eq!(g.solids.len(), 1);
    let s = g.solids[0];
    assert!(vclose(s.position, Vec3::new(10.0, 0.0, 47.5) * IN));
    // a disc across its own x: after yaw 90 its face looks along the course's y
    assert!(
        vclose(s.attitude.rotate(Vec3::Z).horizontal(), Vec3::Y)
            || vclose(s.attitude.rotate(Vec3::Z).horizontal(), -Vec3::Y)
    );
    assert!(inside(&s, Vec3::new(10.0, 0.0, 60.0) * IN));
    assert!(!inside(&s, Vec3::new(10.0, 0.0, 64.0) * IN));
}

#[test]
fn a_pillar_can_lie_along_its_x() {
    let c = course(
        r#"{ "id": "pillar_2", "type": "pillar", "pose": { "x": 0, "y": 0, "z": 0.5 }, "params": { "axis": "horizontal" } }"#,
    );
    let g = geo(&c, 0);
    let s = g.solids[0];
    assert!(
        vclose(s.position, Vec3::new(0.0, 0.0, 2.0) * IN),
        "{:?}",
        s.position
    );
    assert!(inside(&s, Vec3::new(5.9, 0.0, 2.0) * IN));
    assert!(!inside(&s, Vec3::new(0.0, 0.0, 4.0) * IN));
}

#[test]
fn a_keyhole_beside_its_pole_hangs_on_a_bracket() {
    let c = course(
        r#"{ "id": "keyhole_yellow", "type": "keyhole_gate", "pose": { "x": 0, "y": 0 }, "params": { "center_height": 34, "stand_offset": -16 } }"#,
    );
    let g = geo(&c, 0);
    let solid_at = |p: Vec3| g.solids.iter().any(|s| inside(s, p));
    assert!(
        solid_at(Vec3::new(0.0, -16.0, 20.0) * IN),
        "the pole beside the ring"
    );
    assert!(
        !solid_at(Vec3::new(0.0, 0.0, 10.0) * IN),
        "nothing under the ring"
    );
    assert!(solid_at(Vec3::new(0.0, -15.5, 34.0) * IN), "the bracket");
}

#[test]
fn a_zone_offers_its_box() {
    let c = course(
        r#"{ "id": "hover", "type": "zone", "pose": { "x": 0, "y": 0, "yaw": 30 }, "params": { "bottom": 20, "top": 40 } }"#,
    );
    let g = geo(&c, 0);
    let TriggerKind::Zone { center, half, yaw } = trigger(&g, "hover.zone") else {
        panic!()
    };
    assert!(vclose(*center, Vec3::new(0.0, 0.0, 30.0 * IN)));
    assert!(vclose(*half, Vec3::new(12.0, 12.0, 10.0) * IN));
    assert!(close(*yaw, 30f64.to_radians()));
    assert!(g.solids.is_empty());
    assert!(g.visuals.iter().all(|v| v.material == Material::Marker));
}

#[test]
fn a_wall_faces_along_its_x() {
    let c = course(r#"{ "id": "w", "type": "wall", "pose": { "x": 100, "y": 0 } }"#);
    let g = geo(&c, 0);
    assert_eq!(g.solids.len(), 1);
    assert_eq!(g.solids[0].kind, SolidKind::Rigid);
    assert_eq!(
        g.solids[0].shape,
        SolidShape::Cuboid {
            half: Vec3::new(0.5, 24.0, 18.0) * IN
        }
    );
}

#[test]
fn a_colour_card_is_a_coloured_landing_rect() {
    let c = course(
        r#"{ "id": "card", "type": "color_card", "pose": { "x": 0, "y": 0 }, "params": { "color": "light_blue" } }"#,
    );
    let g = geo(&c, 0);
    assert_eq!(g.patches.len(), 1);
    assert_eq!(g.patches[0].color, Some(ColorClass::LightBlue));
    let TriggerKind::Landing { area, surface, .. } = trigger(&g, "card.pad") else {
        panic!()
    };
    assert_eq!(*surface, LandingSurface::Pad);
    assert!(
        matches!(area, Area::Rect { half, .. } if close(half[0], 6.0 * IN) && close(half[1], 4.0 * IN))
    );
}

#[test]
fn a_blackout_curtain_is_a_soft_panel_across_y() {
    let c =
        course(r#"{ "id": "curtain", "type": "blackout_curtain", "pose": { "x": 0, "y": 0 } }"#);
    let g = geo(&c, 0);
    assert_eq!(g.solids.len(), 1);
    assert_eq!(g.solids[0].kind, SolidKind::Soft);
    let SolidShape::Cuboid { half } = g.solids[0].shape else {
        panic!()
    };
    assert!(close(half.y, 48.0 * IN) && close(half.z, 36.0 * IN) && half.x < 0.05);
}

#[test]
fn every_pinned_type_has_some_geometry() {
    for (t, _) in courses::library::PINNED {
        let c = course(&format!(
            r#"{{ "id": "x", "type": "{t}", "pose": {{ "x": 0, "y": 0 }} }}"#
        ));
        let g = geo(&c, 0);
        assert!(!g.visuals.is_empty(), "{t}: nothing to draw");
        for v in &g.visuals {
            assert_eq!(v.element, "x");
            assert!(v.position.x.is_finite() && v.position.z.is_finite(), "{t}");
        }
        assert!(
            g.solids.iter().all(|s| s.element == Some(0)),
            "{t}: solids carry the element index"
        );
    }
}

#[test]
fn the_course_helpers_collect_every_element() {
    let c = course(
        r#"{ "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0 } },
           { "id": "pad", "type": "landing_pad", "pose": { "x": 50, "y": 0 } },
           { "id": "bad", "type": "pillar", "pose": { "x": 0, "y": 0 }, "params": { "height": "tall" } }"#,
    );
    let ids: Vec<String> = elements::course_triggers(&c)
        .into_iter()
        .map(|t| t.id)
        .collect();
    assert_eq!(ids, ["arch_red.under", "pad.pad", "pad.bullseye"]);
    let visuals = elements::course_visuals(&c);
    assert!(visuals.iter().any(|v| v.element == "arch_red"));
    assert!(visuals.iter().any(|v| v.element == "pad"));
    // an element whose params don't resolve has no geometry (the validator says why)
    assert!(!visuals.iter().any(|v| v.element == "bad"));
    assert!(elements::geometry(&c, &c.course.elements[2], 2).is_err());
    let e: &Element = &c.course.elements[1];
    assert_eq!(elements::triggers(&c, e).len(), 2);
    assert!(elements::solids(&c, e, 1).is_empty());
    assert_eq!(elements::patches(&c, e, 1).len(), 2);
}

#[test]
fn params_in_other_units_give_the_same_geometry() {
    let lib = library();
    let text = r#"{ "format": 1,
      "meta": { "name": "t", "kind": "custom", "version": "1", "units": { "length": "cm", "angle": "rad" } },
      "field": {},
      "elements": [ { "id": "p", "type": "pillar", "pose": { "x": 254, "y": 0, "yaw": 1.5707963267948966 }, "params": { "height": 30.48 } } ] }"#;
    let c = LoadedCourse::parse_unchecked(text, None, &lib).unwrap();
    let g = elements::geometry(&c, &c.course.elements[0], 0).unwrap();
    let SolidShape::Cylinder {
        radius,
        half_height,
    } = g.solids[0].shape
    else {
        panic!()
    };
    // the course says 30.48 cm, the library default 3 in for the diameter
    assert!(close(half_height, 0.1524) && close(radius, 1.5 * IN));
    assert!(vclose(g.solids[0].position, Vec3::new(2.54, 0.0, 0.1524)));
}
