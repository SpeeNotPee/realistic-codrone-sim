//! gates: arch_gate, keyhole_gate, spiral (three mini keyholes), tunnel.
//!
//! shapes (assumed, see docs/courses.md): the arch's outer and inner
//! outlines are half ellipses standing on the floor (the shape the scoring
//! aperture `Arch` uses), the fabric band between them a chain of soft
//! boxes that never reach into the inner opening. keyhole rings are a
//! chain of capsules around the ring (a polygon whose sides touch the mid
//! radius). the tunnel is a ring of soft staves around an open middle

use super::{Builder, DARK, METAL, PVC, rgba, rot_x, rot_y, rot_z};
use crate::library::ParamValue;
use crate::triggers::{Aperture, TriggerKind};
use crate::visual::{Material, VisualShape};
use sim_core::{SolidKind, Vec3};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI};

/// boxes along an arch's band
const ARCH_SEGMENTS: usize = 12;
/// band pieces drawn along an arch (visual only, costs nothing in the sim)
const ARCH_VISUAL_SEGMENTS: usize = 48;
/// capsules around a keyhole ring (fewer around the small spiral rings,
/// below `SMALL_RING` mid radius, to keep the solid count down)
const RING_SEGMENTS: usize = 12;
const SMALL_RING_SEGMENTS: usize = 8;
const SMALL_RING: f64 = 0.25;
/// staves around a tunnel
const TUNNEL_STAVES: usize = 8;
/// assumed: the tension wire runs this far above the floor between the
/// feet (manual figure 1.5.2 shows it just above the floor), m
const WIRE_HEIGHT: f64 = 0.0254;
/// assumed: tension wire radius, m
const WIRE_RADIUS: f64 = 0.0015;
/// assumed: arch feet are bars of this radius along x, m
const FOOT_RADIUS: f64 = 0.0127;
/// assumed: stand poles (keyholes, spiral, tunnel), radius m (a 1 in pipe)
pub(crate) const POLE_RADIUS: f64 = 0.0127;
/// assumed: tripod legs reach this far out from the pole on the floor, m
const LEG_SPREAD: f64 = 0.3;
/// assumed: tripod legs meet the pole this high, m
const LEG_TOP: f64 = 0.3;
/// assumed: the band over a keyhole that counts for a loop reaches this
/// far beyond the ring's outer edge, in (contract 3.2: C picks it); a
/// library param `over_reach` overrides it
const OVER_REACH_IN: f64 = 24.0;
/// assumed: tunnel wall (fabric over a wire rim) thickness, m
const TUNNEL_WALL: f64 = 0.01;
/// assumed: keyhole base disc (stand "base"), radius and height, m
const BASE_RADIUS: f64 = 0.2;
const BASE_HEIGHT: f64 = 0.02;

pub(crate) fn arch_gate(b: &mut Builder) {
    let (ao, bo) = (b.len("outer_width") / 2.0, b.len("outer_height"));
    let (ai, bi) = (b.len("inner_width") / 2.0, b.len("inner_height"));
    let depth = b.len("band_depth").max(0.002);
    let color = rgba(b.choice("color"));
    let inner = |t: f64| Vec3::new(0.0, ai * t.cos(), bi * t.sin());
    let outer = |t: f64| Vec3::new(0.0, ao * t.cos(), bo * t.sin());
    let n = ARCH_SEGMENTS;
    for k in 0..n {
        let t0 = PI * k as f64 / n as f64;
        let t1 = PI * (k + 1) as f64 / n as f64;
        let (i0, i1, o0, o1) = (inner(t0), inner(t1), outer(t0), outer(t1));
        let chord = i1 - i0;
        let len = chord.norm();
        if len <= 0.0 {
            continue;
        }
        let d = chord / len;
        // outward normal in the y-z plane
        let mut nrm = Vec3::new(0.0, -d.z, d.y);
        if nrm.dot((i0 + i1) * 0.5) < 0.0 {
            nrm = -nrm;
        }
        // the inner arc bulges past its chord by up to the sagitta: start
        // the box there so nothing reaches into the opening
        let s_in = (0..=16)
            .map(|j| (inner(t0 + (t1 - t0) * f64::from(j) / 16.0) - i0).dot(nrm))
            .fold(0.0, f64::max);
        let s_out = (o0 - i0).dot(nrm).min((o1 - i0).dot(nrm));
        if s_out <= s_in {
            continue;
        }
        let lo = (o0 - i0).dot(d).min(0.0);
        let hi = (o1 - i0).dot(d).max(len);
        let center = i0 + d * ((lo + hi) / 2.0) + nrm * ((s_in + s_out) / 2.0);
        let half = Vec3::new(depth / 2.0, (hi - lo) / 2.0, (s_out - s_in) / 2.0);
        b.cuboid(center, half, rot_x(d.z.atan2(d.y)), SolidKind::Soft);
    }
    // the band drawn along its middle line, as wide as it is there. finer than
    // the solids: each piece has one width, so few pieces show steps
    let mid = |t: f64| (inner(t) + outer(t)) * 0.5;
    let nv = ARCH_VISUAL_SEGMENTS;
    for k in 0..nv {
        let t0 = PI * k as f64 / nv as f64;
        let t1 = PI * (k + 1) as f64 / nv as f64;
        let tm = (t0 + t1) / 2.0;
        b.visual(
            VisualShape::Band {
                path: vec![mid(t0), mid(tm), mid(t1)],
                width: (outer(tm) - inner(tm)).norm(),
                thickness: depth,
            },
            Vec3::ZERO,
            sim_core::Quat::IDENTITY,
            color,
            Material::Fabric,
        );
    }
    let ws = b.len("wire_span") / 2.0;
    let fs = b.len("foot_span") / 2.0;
    let wire = [
        Vec3::new(0.0, -ws, WIRE_HEIGHT),
        Vec3::new(0.0, ws, WIRE_HEIGHT),
    ];
    b.capsule(wire[0], wire[1], WIRE_RADIUS, SolidKind::Rigid);
    tube(b, wire.to_vec(), WIRE_RADIUS);
    for y in [-ws, ws] {
        let (a, c) = (
            Vec3::new(-fs, y, FOOT_RADIUS),
            Vec3::new(fs, y, FOOT_RADIUS),
        );
        if fs > 0.0 {
            b.capsule(a, c, FOOT_RADIUS, SolidKind::Rigid);
            tube(b, vec![a, c], FOOT_RADIUS);
        }
    }
    let kind = TriggerKind::Gate {
        center: b.world(Vec3::ZERO),
        normal: b.dir(Vec3::X),
        up: Vec3::Z,
        aperture: Aperture::Arch {
            half_width: ai,
            height: bi,
        },
    };
    b.trigger("under", kind);
}

fn tube(b: &mut Builder, path: Vec<Vec3>, radius: f64) {
    b.visual(
        VisualShape::Tube { path, radius },
        Vec3::ZERO,
        sim_core::Quat::IDENTITY,
        METAL,
        Material::Metal,
    );
}

/// a ring standing in the plane across its pass direction (local x turned
/// `yaw`), centre `c`: capsules for the solids, a torus to draw
fn ring(b: &mut Builder, c: Vec3, yaw: f64, od: f64, id: f64, color: [f32; 4]) {
    let r_mid = (od + id) / 4.0;
    let r_tube = ((od - id) / 4.0).max(0.002);
    let n = if r_mid < SMALL_RING {
        SMALL_RING_SEGMENTS
    } else {
        RING_SEGMENTS
    };
    // vertices out at r_mid / cos(pi/n): the sides touch the mid radius
    let rv = r_mid / (PI / n as f64).cos();
    let q = rot_z(yaw);
    let at = |k: usize| {
        let a = 2.0 * PI * k as f64 / n as f64;
        c + q.rotate(Vec3::new(0.0, rv * a.cos(), rv * a.sin()))
    };
    for k in 0..n {
        b.capsule(at(k), at(k + 1), r_tube, SolidKind::Soft);
    }
    b.visual(
        VisualShape::Torus {
            major: r_mid,
            minor: r_tube,
        },
        c,
        q * rot_y(FRAC_PI_2),
        color,
        Material::Fabric,
    );
}

/// a stand from the floor up to `top` under local point (x, y)
fn stand(b: &mut Builder, kind: &str, x: f64, y: f64, top: f64) {
    if kind == "none" || top <= 0.0 {
        return;
    }
    let (foot, head) = (Vec3::new(x, y, 0.0), Vec3::new(x, y, top));
    b.capsule(foot, head, POLE_RADIUS, SolidKind::Rigid);
    tube(b, vec![foot, head], POLE_RADIUS);
    match kind {
        "base" => b.visual(
            VisualShape::Cylinder {
                radius: BASE_RADIUS,
                half_height: BASE_HEIGHT / 2.0,
            },
            Vec3::new(x, y, BASE_HEIGHT / 2.0),
            sim_core::Quat::IDENTITY,
            DARK,
            Material::Metal,
        ),
        "pole" => {}
        _ => {
            // tripod legs (drawn only: they lie low and thin)
            let leg_top = LEG_TOP.min(top);
            for k in 0..3 {
                let a = 2.0 * PI * f64::from(k) / 3.0;
                let f = Vec3::new(x + LEG_SPREAD * a.cos(), y + LEG_SPREAD * a.sin(), 0.0);
                tube(b, vec![Vec3::new(x, y, leg_top), f], POLE_RADIUS * 0.6);
            }
        }
    }
}

pub(crate) fn keyhole_gate(b: &mut Builder) {
    let (od, id, ch) = (
        b.len("outer_diameter"),
        b.len("inner_diameter"),
        b.len("center_height"),
    );
    let c = Vec3::new(0.0, 0.0, ch);
    let color = rgba(b.choice("color"));
    ring(b, c, 0.0, od, id, color);
    let st = b.choice("stand").to_string();
    // the pole under the ring, or beside it with a bracket (stand_offset
    // along the ring's own y)
    let off = b.p.length("stand_offset").unwrap_or(0.0);
    if off == 0.0 {
        stand(b, &st, 0.0, 0.0, ch - od / 2.0);
    } else {
        stand(b, &st, 0.0, off, ch);
        let edge = off.signum() * od / 2.0;
        if st != "none" && off.abs() > od / 2.0 {
            let (a, e) = (Vec3::new(0.0, off, ch), Vec3::new(0.0, edge, ch));
            b.capsule(a, e, POLE_RADIUS, SolidKind::Rigid);
            tube(b, vec![a, e], POLE_RADIUS);
        }
    }
    let reach =
        b.p.length("over_reach")
            .unwrap_or_else(|| crate::units::Units::INCH_DEG.length_si(OVER_REACH_IN));
    let (center, normal) = (b.world(c), b.dir(Vec3::X));
    b.trigger(
        "through",
        TriggerKind::Gate {
            center,
            normal,
            up: Vec3::Z,
            aperture: Aperture::Circle { radius: id / 2.0 },
        },
    );
    b.trigger(
        "over",
        TriggerKind::Gate {
            center,
            normal: -normal,
            up: Vec3::Z,
            aperture: Aperture::Sector {
                inner: od / 2.0,
                outer: od / 2.0 + reach,
                from: -PI / 3.0,
                to: PI / 3.0,
            },
        },
    );
}

fn ring_len(r: &BTreeMap<String, ParamValue>, name: &str) -> f64 {
    match r.get(name) {
        Some(ParamValue::Length(v) | ParamValue::Angle(v)) => *v,
        _ => 0.0,
    }
}

pub(crate) fn spiral(b: &mut Builder) {
    let rings: Vec<BTreeMap<String, ParamValue>> =
        b.p.list("rings").map(<[_]>::to_vec).unwrap_or_default();
    let color = b.p.choice("color").map_or(PVC, rgba);
    let st = b.choice("stand").to_string();
    let mut pole_top: f64 = 0.0;
    for (i, r) in rings.iter().enumerate() {
        let (od, id) = (ring_len(r, "outer_diameter"), ring_len(r, "inner_diameter"));
        let c = Vec3::new(
            ring_len(r, "offset_x"),
            ring_len(r, "offset_y"),
            ring_len(r, "center_height"),
        );
        let yaw = ring_len(r, "yaw");
        ring(b, c, yaw, od, id, color);
        let bottom = c.z - od / 2.0;
        pole_top = pole_top.max(bottom);
        // an arm from the support pole to the ring's lowest point
        if st != "none" && c.horizontal().norm() > POLE_RADIUS {
            let (a, e) = (Vec3::new(0.0, 0.0, bottom), Vec3::new(c.x, c.y, bottom));
            b.capsule(a, e, POLE_RADIUS, SolidKind::Rigid);
            tube(b, vec![a, e], POLE_RADIUS);
        }
        let kind = TriggerKind::Gate {
            center: b.world(c),
            normal: b.dir(rot_z(yaw).rotate(Vec3::X)),
            up: Vec3::Z,
            aperture: Aperture::Circle { radius: id / 2.0 },
        };
        b.trigger(&format!("mini_{}", i + 1), kind);
    }
    stand(b, &st, 0.0, 0.0, pole_top);
}

pub(crate) fn tunnel(b: &mut Builder) {
    let (d, len, bottom) = (b.len("diameter"), b.len("length"), b.len("bottom_height"));
    let r = d / 2.0;
    let n = TUNNEL_STAVES;
    let rs = r + TUNNEL_WALL / 2.0;
    let chord = 2.0 * (r + TUNNEL_WALL) * (PI / n as f64).tan();
    let vertical = b.choice("axis") != "horizontal";
    let circle = Aperture::Circle { radius: r };
    let st = b.p.choice("stand").unwrap_or("tripod").to_string();
    if vertical {
        let (z0, z1) = (bottom, bottom + len);
        for k in 0..n {
            let a = 2.0 * PI * k as f64 / n as f64;
            let c = Vec3::new(rs * a.cos(), rs * a.sin(), (z0 + z1) / 2.0);
            let half = Vec3::new(TUNNEL_WALL / 2.0, chord / 2.0, len / 2.0);
            b.cuboid(c, half, rot_z(a), SolidKind::Soft);
            b.visual(
                VisualShape::Cuboid { half },
                c,
                rot_z(a),
                DARK,
                Material::Fabric,
            );
        }
        for z in [z0, z1] {
            rim(b, Vec3::new(0.0, 0.0, z), sim_core::Quat::IDENTITY, r);
        }
        // the stand beside the tube, so nothing stands under the bottom
        let x = -(r + TUNNEL_WALL + POLE_RADIUS);
        stand(b, &st, x, 0.0, z0 + len / 2.0);
        let up = b.dir(Vec3::X);
        for (name, z) in [("top", z1), ("bottom", z0)] {
            let kind = TriggerKind::Gate {
                center: b.world(Vec3::new(0.0, 0.0, z)),
                normal: -Vec3::Z,
                up,
                aperture: circle,
            };
            b.trigger(name, kind);
        }
        let kind = TriggerKind::Volume {
            center: b.world(Vec3::new(0.0, 0.0, (z0 + z1) / 2.0)),
            half: Vec3::new(r, r, len / 2.0),
            yaw: b.yaw,
        };
        b.trigger("through", kind);
    } else {
        let zc = bottom + r;
        for k in 0..n {
            let a = 2.0 * PI * k as f64 / n as f64;
            let att = rot_x(a);
            let c = Vec3::new(0.0, 0.0, zc) + att.rotate(Vec3::Z) * rs;
            let half = Vec3::new(len / 2.0, chord / 2.0, TUNNEL_WALL / 2.0);
            b.cuboid(c, half, att, SolidKind::Soft);
            b.visual(VisualShape::Cuboid { half }, c, att, DARK, Material::Fabric);
        }
        for x in [-len / 2.0, len / 2.0] {
            rim(b, Vec3::new(x, 0.0, zc), rot_y(FRAC_PI_2), r);
        }
        stand(b, &st, 0.0, 0.0, bottom - TUNNEL_WALL);
        for (name, x) in [("top", -len / 2.0), ("bottom", len / 2.0)] {
            let kind = TriggerKind::Gate {
                center: b.world(Vec3::new(x, 0.0, zc)),
                normal: b.dir(Vec3::X),
                up: Vec3::Z,
                aperture: circle,
            };
            b.trigger(name, kind);
        }
        let kind = TriggerKind::Volume {
            center: b.world(Vec3::new(0.0, 0.0, zc)),
            half: Vec3::new(len / 2.0, r, r),
            yaw: b.yaw,
        };
        b.trigger("through", kind);
    }
}

fn rim(b: &mut Builder, c: Vec3, att: sim_core::Quat, r: f64) {
    b.visual(
        VisualShape::Torus {
            major: r + TUNNEL_WALL / 2.0,
            minor: TUNNEL_WALL / 2.0,
        },
        c,
        att,
        METAL,
        Material::Metal,
    );
}
