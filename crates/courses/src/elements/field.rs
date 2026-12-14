//! field kit and marker elements: cube, landing_pad, programming_mat,
//! pillar, zone, wall, color_card, blackout_curtain

use super::{Builder, DARK, color_class, rgba, rot_y};
use crate::triggers::{Area, LandingSurface, TriggerKind};
use crate::visual::{Material, VisualShape};
use sim_core::{PatchShape, Quat, SolidKind, SolidShape, Vec3};
use std::f64::consts::FRAC_PI_2;

/// assumed: the border around a pop-up cube's open side, as a share of its
/// width (manual figure 1.5.2 shows wide openings with a fabric border)
const CUBE_BORDER_SHARE: f64 = 0.2;
/// assumed: a closed cube side (fabric over a wire frame), m
const CUBE_WALL: f64 = 0.0127;
/// assumed: the coloured rings printed on a landing pad, m (drawing only)
const PAD_RIM: f64 = 0.019;
/// assumed: a colour card's thickness when the library gives none, m
const CARD_THICKNESS: f64 = 0.0005;
/// assumed: blackout curtain cloth thickness, m
const CURTAIN_THICKNESS: f64 = 0.01;
/// how far above a surface its printing is drawn, m (no z fighting)
const PRINT_LIFT: f64 = 0.0005;

const MARKER: [f32; 4] = [0.2, 0.6, 1.0, 0.25];
const MAT: [f32; 4] = [0.45, 0.45, 0.45, 1.0];
const FOAM: [f32; 4] = [0.85, 0.85, 0.8, 1.0];
const WALL: [f32; 4] = [0.8, 0.8, 0.78, 1.0];

fn box_part(
    b: &mut Builder,
    center: Vec3,
    half: Vec3,
    kind: SolidKind,
    color: [f32; 4],
    m: Material,
) {
    b.cuboid(center, half, Quat::IDENTITY, kind);
    b.visual(
        VisualShape::Cuboid { half },
        center,
        Quat::IDENTITY,
        color,
        m,
    );
}

pub(crate) fn cube(b: &mut Builder) {
    let (w, h) = (b.len("width"), b.len("height"));
    let hw = w / 2.0;
    let open = b.p.flag("open_sides").unwrap_or(false);
    // drawn like the photo (large red, small blue) unless the library has a colour
    let look =
        b.p.choice("color")
            .unwrap_or(if b.choice("size") == "small" {
                "blue"
            } else {
                "red"
            });
    let col = rgba(look);
    // the library's colour is the frame's, for drawing: not a colour target
    let class = None;
    let border = (w * CUBE_BORDER_SHARE).min(h / 3.0);
    let top_t = if open { border } else { CUBE_WALL.min(h) };
    let top_half = Vec3::new(hw, hw, top_t / 2.0);
    let top_c = Vec3::new(0.0, 0.0, h - top_t / 2.0);
    b.solid(
        SolidShape::Cuboid { half: top_half },
        top_c,
        Quat::IDENTITY,
        SolidKind::Soft,
        class,
    );
    b.visual(
        VisualShape::Cuboid { half: top_half },
        top_c,
        Quat::IDENTITY,
        col,
        Material::Fabric,
    );
    let below = h - top_t;
    if open {
        // corner posts and a rail along the bottom of each side
        for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let c = Vec3::new(
                sx * (hw - border / 2.0),
                sy * (hw - border / 2.0),
                below / 2.0,
            );
            box_part(
                b,
                c,
                Vec3::new(border / 2.0, border / 2.0, below / 2.0),
                SolidKind::Soft,
                col,
                Material::Fabric,
            );
        }
        for k in 0..4 {
            let a = f64::from(k) * std::f64::consts::FRAC_PI_2;
            let (c, s) = (a.cos().round(), a.sin().round());
            let center = Vec3::new(
                c * (hw - CUBE_WALL / 2.0),
                s * (hw - CUBE_WALL / 2.0),
                border / 2.0,
            );
            let half = Vec3::new(
                (c.abs() * CUBE_WALL + s.abs() * (2.0 * hw - 2.0 * border)) / 2.0,
                (s.abs() * CUBE_WALL + c.abs() * (2.0 * hw - 2.0 * border)) / 2.0,
                border / 2.0,
            );
            box_part(b, center, half, SolidKind::Soft, col, Material::Fabric);
        }
    } else {
        for k in 0..4 {
            let a = f64::from(k) * std::f64::consts::FRAC_PI_2;
            let (c, s) = (a.cos().round(), a.sin().round());
            let center = Vec3::new(
                c * (hw - CUBE_WALL / 2.0),
                s * (hw - CUBE_WALL / 2.0),
                below / 2.0,
            );
            let half = Vec3::new(
                (c.abs() * CUBE_WALL + s.abs() * w) / 2.0,
                (s.abs() * CUBE_WALL + c.abs() * w) / 2.0,
                below / 2.0,
            );
            box_part(b, center, half, SolidKind::Soft, col, Material::Fabric);
        }
    }
    let top = b.world(Vec3::new(0.0, 0.0, h));
    b.trigger(
        "top",
        TriggerKind::Landing {
            area: Area::Rect {
                center: top,
                half: [hw, hw],
                yaw: b.yaw,
            },
            z: top.z,
            surface: LandingSurface::CubeTop,
        },
    );
    if open {
        let kind = TriggerKind::Volume {
            center: b.world(Vec3::new(0.0, 0.0, h / 2.0)),
            half: Vec3::new(hw, hw, h / 2.0),
            yaw: b.yaw,
        };
        b.trigger("through", kind);
    }
}

pub(crate) fn landing_pad(b: &mut Builder) {
    let (od, bd, t) = (
        b.len("outer_diameter"),
        b.len("bullseye_diameter"),
        b.len("thickness"),
    );
    let name = b.choice("color").to_string();
    let (class, col) = (color_class(&name), rgba(&name));
    if b.p.choice("mount") == Some("vertical") {
        // hung on a stand, facing along its x: no landing target
        let c = Vec3::new(0.0, 0.0, b.len("center_height"));
        let shape = SolidShape::Cylinder {
            radius: od / 2.0,
            half_height: t / 2.0,
        };
        let att = rot_y(FRAC_PI_2);
        b.solid(shape, c, att, SolidKind::Soft, None);
        b.visual(
            VisualShape::Cylinder {
                radius: od / 2.0,
                half_height: t / 2.0,
            },
            c,
            att,
            DARK,
            Material::Vinyl,
        );
        for side in [1.0, -1.0] {
            for r in [od / 2.0, bd / 2.0] {
                b.visual(
                    VisualShape::Annulus {
                        inner: (r - PAD_RIM).max(0.0),
                        outer: r,
                    },
                    c + Vec3::new(side * (t / 2.0 + PRINT_LIFT), 0.0, 0.0),
                    rot_y(side * FRAC_PI_2),
                    col,
                    Material::Vinyl,
                );
            }
        }
        return;
    }
    let center = b.world(Vec3::ZERO);
    for r in [od / 2.0, bd / 2.0] {
        b.patch(PatchShape::Disc { center, radius: r }, t, class);
    }
    let surface = b.world(Vec3::new(0.0, 0.0, t));
    for (trig, r, s) in [
        ("pad", od / 2.0, LandingSurface::Pad),
        ("bullseye", bd / 2.0, LandingSurface::Bullseye),
    ] {
        let kind = TriggerKind::Landing {
            area: Area::Disc {
                center: surface,
                radius: r,
            },
            z: surface.z,
            surface: s,
        };
        b.trigger(trig, kind);
    }
    b.visual(
        VisualShape::Cylinder {
            radius: od / 2.0,
            half_height: t / 2.0,
        },
        Vec3::new(0.0, 0.0, t / 2.0),
        Quat::IDENTITY,
        DARK,
        Material::Vinyl,
    );
    for r in [od / 2.0, bd / 2.0] {
        b.visual(
            VisualShape::Annulus {
                inner: (r - PAD_RIM).max(0.0),
                outer: r,
            },
            Vec3::new(0.0, 0.0, t + PRINT_LIFT),
            Quat::IDENTITY,
            col,
            Material::Vinyl,
        );
    }
}

pub(crate) fn programming_mat(b: &mut Builder) {
    let (l, w, t) = (b.len("length"), b.len("width"), b.len("thickness"));
    let shape = PatchShape::Rect {
        center: b.world(Vec3::ZERO),
        half: [l / 2.0, w / 2.0],
        yaw: b.yaw,
    };
    b.patch(shape, t, None);
    b.visual(
        VisualShape::Cuboid {
            half: Vec3::new(l / 2.0, w / 2.0, t.max(PRINT_LIFT) / 2.0),
        },
        Vec3::new(0.0, 0.0, t / 2.0),
        Quat::IDENTITY,
        MAT,
        Material::Vinyl,
    );
}

pub(crate) fn pillar(b: &mut Builder) {
    let (h, d) = (b.len("height"), b.len("diameter"));
    let shape = SolidShape::Cylinder {
        radius: d / 2.0,
        half_height: h / 2.0,
    };
    // standing, or lying along its x (on a track)
    let (c, att) = if b.p.choice("axis") == Some("horizontal") {
        (Vec3::new(0.0, 0.0, d / 2.0), rot_y(FRAC_PI_2))
    } else {
        (Vec3::new(0.0, 0.0, h / 2.0), Quat::IDENTITY)
    };
    b.solid(shape, c, att, SolidKind::Soft, None);
    let col = b.p.choice("color").map_or(FOAM, rgba);
    b.visual(
        VisualShape::Cylinder {
            radius: d / 2.0,
            half_height: h / 2.0,
        },
        c,
        att,
        col,
        Material::Foam,
    );
}

pub(crate) fn zone(b: &mut Builder) {
    let (sx, sy) = (b.len("size_x"), b.len("size_y"));
    let (lo, hi) = (b.len("bottom"), b.len("top"));
    let half = Vec3::new(sx / 2.0, sy / 2.0, (hi - lo).abs() / 2.0);
    let c = Vec3::new(0.0, 0.0, (lo + hi) / 2.0);
    let kind = TriggerKind::Zone {
        center: b.world(c),
        half,
        yaw: b.yaw,
    };
    b.trigger("zone", kind);
    b.visual(
        VisualShape::Cuboid { half },
        c,
        Quat::IDENTITY,
        MARKER,
        Material::Marker,
    );
}

pub(crate) fn wall(b: &mut Builder) {
    let (w, h, t) = (b.len("width"), b.len("height"), b.len("thickness"));
    let half = Vec3::new(t / 2.0, w / 2.0, h / 2.0);
    box_part(
        b,
        Vec3::new(0.0, 0.0, h / 2.0),
        half,
        SolidKind::Rigid,
        WALL,
        Material::Plastic,
    );
}

pub(crate) fn color_card(b: &mut Builder) {
    let (l, w) = (b.len("length"), b.len("width"));
    let t = b.p.length("thickness").unwrap_or(CARD_THICKNESS);
    let name = b.choice("color").to_string();
    let half = [l / 2.0, w / 2.0];
    let shape = PatchShape::Rect {
        center: b.world(Vec3::ZERO),
        half,
        yaw: b.yaw,
    };
    b.patch(shape, t, color_class(&name));
    let surface = b.world(Vec3::new(0.0, 0.0, t));
    let kind = TriggerKind::Landing {
        area: Area::Rect {
            center: surface,
            half,
            yaw: b.yaw,
        },
        z: surface.z,
        surface: LandingSurface::Pad,
    };
    b.trigger("pad", kind);
    b.visual(
        VisualShape::Cuboid {
            half: Vec3::new(l / 2.0, w / 2.0, t.max(PRINT_LIFT) / 2.0),
        },
        Vec3::new(0.0, 0.0, t / 2.0),
        Quat::IDENTITY,
        rgba(&name),
        Material::Vinyl,
    );
}

pub(crate) fn blackout_curtain(b: &mut Builder) {
    let (w, h) = (b.len("width"), b.len("height"));
    let half = Vec3::new(CURTAIN_THICKNESS / 2.0, w / 2.0, h / 2.0);
    box_part(
        b,
        Vec3::new(0.0, 0.0, h / 2.0),
        half,
        SolidKind::Soft,
        DARK,
        Material::Fabric,
    );
}
