//! Fast Track game elements: track, goal, low_switch, high_switch, block,
//! bean_bag, ball. switch plates, blocks, bean bags and balls are game
//! pieces: drawn with a `PieceRef`, never world solids (the pieces model
//! moves them and pushes back)

use super::{Builder, METAL, PVC, color_class, rgba, rot_y, rot_z};
use crate::library::{ParamValue, Params};
use crate::visual::{Material, VisualShape};
use sim_core::{PatchShape, Quat, Solid, SolidKind, SolidShape, Vec3};
use std::f64::consts::PI;

/// assumed: switch plates (corrugated plastic) are this thick, m
const PLATE_THICKNESS: f64 = 0.004;
/// assumed: switch axles and the low switch's support are 1/2 in PVC
/// pipe (0.84 in outside diameter; radius, m)
const PVC_RADIUS: f64 = 0.0107;
/// track turns are cut into chords of at most this angle for solids and
/// patches, rad (45 deg)
const CHORD_ANGLE: f64 = PI / 4.0;
/// and drawn with a point every 7.5 deg
const DRAW_ANGLE: f64 = PI / 24.0;

const WOOD: [f32; 4] = [0.72, 0.52, 0.3, 1.0];

/// one track piece's centre line on the channel floor, world frame, m
#[derive(Clone, Debug, PartialEq)]
pub struct TrackSegment {
    /// straight, turn45, turn90 or turn180
    pub piece: String,
    /// green, blue or yellow (yellow pieces are scoring zones)
    pub color: String,
    pub start: Vec3,
    pub end: Vec3,
    /// direction of travel, rad from the course x (unwrapped along the path)
    pub start_heading: f64,
    pub end_heading: f64,
    pub length: f64,
    /// turns: the arc's centre (at the start's height), radius and signed
    /// sweep (left positive); straights: None, 0, 0
    pub center: Option<Vec3>,
    pub radius: f64,
    pub sweep: f64,
}

impl TrackSegment {
    /// point and heading `s` m along this piece (clamped)
    pub fn point_at(&self, s: f64) -> (Vec3, f64) {
        let f = if self.length > 0.0 {
            (s / self.length).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let z = self.start.z + (self.end.z - self.start.z) * f;
        match self.center {
            None => {
                let p = self.start + (self.end - self.start) * f;
                (p, self.start_heading)
            }
            Some(c) => {
                let h = self.start_heading + self.sweep * f;
                let sgn = self.sweep.signum();
                let p = c - left(h) * (sgn * self.radius);
                (Vec3::new(p.x, p.y, z), h)
            }
        }
    }
}

/// the centre line of a whole track, from its loading zone end
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrackPath {
    pub segments: Vec<TrackSegment>,
    pub channel_width: f64,
    pub channel_depth: f64,
}

impl TrackPath {
    pub fn length(&self) -> f64 {
        self.segments.iter().map(|s| s.length).sum()
    }

    /// point and heading `s` m along the path from its start (clamped to
    /// the ends)
    pub fn point_at(&self, s: f64) -> (Vec3, f64) {
        let mut rest = s.max(0.0);
        for seg in &self.segments {
            if rest <= seg.length {
                return seg.point_at(rest);
            }
            rest -= seg.length;
        }
        match self.segments.last() {
            Some(seg) => seg.point_at(seg.length),
            None => (Vec3::ZERO, 0.0),
        }
    }
}

fn left(h: f64) -> Vec3 {
    Vec3::new(-h.sin(), h.cos(), 0.0)
}

fn seg_str<'a>(m: &'a std::collections::BTreeMap<String, ParamValue>, k: &str) -> &'a str {
    match m.get(k) {
        Some(ParamValue::Choice(s) | ParamValue::Text(s)) => s,
        _ => "",
    }
}

/// a track's path from its params, the element's origin (world) and yaw
pub(crate) fn path_of(p: &Params, origin: Vec3, yaw: f64) -> TrackPath {
    let len = p.length("piece_length").unwrap_or(0.0);
    let r = p.length("turn_radius").unwrap_or(0.0);
    let raise = p.length("loading_raise").unwrap_or(0.0);
    let mut pos = origin + Vec3::new(0.0, 0.0, raise);
    let mut h = yaw;
    let mut out = TrackPath {
        segments: Vec::new(),
        channel_width: p.length("channel_width").unwrap_or(0.0),
        channel_depth: p.length("channel_depth").unwrap_or(0.0),
    };
    for (i, seg) in p.list("segments").unwrap_or(&[]).iter().enumerate() {
        let piece = seg_str(seg, "piece").to_string();
        let z_end = if i == 0 { origin.z } else { pos.z };
        let deg = match piece.as_str() {
            "turn45" => 45.0,
            "turn90" => 90.0,
            "turn180" => 180.0,
            _ => 0.0,
        };
        let s = TrackSegment {
            piece,
            color: seg_str(seg, "color").to_string(),
            start: pos,
            end: pos,
            start_heading: h,
            end_heading: h,
            length: 0.0,
            center: None,
            radius: 0.0,
            sweep: 0.0,
        };
        let s = if deg == 0.0 {
            let mut end = pos + Vec3::new(h.cos(), h.sin(), 0.0) * len;
            end.z = z_end;
            TrackSegment {
                end,
                length: len,
                ..s
            }
        } else {
            let sgn = if seg_str(seg, "side") == "right" {
                -1.0
            } else {
                1.0
            };
            let sweep = sgn * f64::from(deg as i32).to_radians();
            let c = pos + left(h) * (sgn * r);
            let mut end = c - left(h + sweep) * (sgn * r);
            end.z = z_end;
            TrackSegment {
                end,
                end_heading: h + sweep,
                length: r * sweep.abs(),
                center: Some(c),
                radius: r,
                sweep,
                ..s
            }
        };
        pos = s.end;
        h = s.end_heading;
        out.segments.push(s);
    }
    out
}

/// a straight stretch of track for solids and patches
#[derive(Clone)]
struct Chord {
    a: Vec3,
    e: Vec3,
    /// added at each end (turn chords overlap at the outer edge)
    extra: f64,
    color: String,
}

impl Chord {
    fn heading(&self) -> f64 {
        let d = self.e - self.a;
        d.y.atan2(d.x)
    }

    /// the next chord continues this one in a straight line
    fn continues(&self, next: &Chord) -> bool {
        let (d0, d1) = (self.e - self.a, next.e - next.a);
        let (n0, n1) = (d0.norm(), d1.norm());
        n0 > 0.0 && n1 > 0.0 && (next.a - self.e).norm() < 1e-9 && (d0 / n0 - d1 / n1).norm() < 1e-9
    }
}

/// merge runs of chords that continue each other (`same` decides who may join)
fn merged(chords: &[Chord], same: impl Fn(&Chord, &Chord) -> bool) -> Vec<Chord> {
    let mut out: Vec<Chord> = Vec::new();
    for c in chords {
        match out.last_mut() {
            Some(last) if last.continues(c) && same(last, c) => {
                last.e = c.e;
                last.extra = last.extra.max(c.extra);
            }
            _ => out.push(c.clone()),
        }
    }
    out
}

pub(crate) fn track(b: &mut Builder) {
    let path = path_of(b.p, b.origin, b.yaw);
    let (cw, cd) = (path.channel_width, path.channel_depth);
    let mut chords = Vec::new();
    for seg in &path.segments {
        let n = ((seg.sweep.abs() / CHORD_ANGLE).ceil() as usize).max(1);
        for k in 0..n {
            let (a, _) = seg.point_at(seg.length * k as f64 / n as f64);
            let (e, _) = seg.point_at(seg.length * (k + 1) as f64 / n as f64);
            if (e - a).horizontal().norm() <= 0.0 {
                continue;
            }
            chords.push(Chord {
                a,
                e,
                extra: cw / 2.0 * (seg.sweep.abs() / n as f64 / 2.0).tan(),
                color: seg.color.clone(),
            });
        }
    }
    // one patch per run of one colour, one solid per straight run
    for c in merged(&chords, |x, y| x.color == y.color) {
        let mid = (c.a + c.e) * 0.5;
        b.g.patches.push(sim_core::FloorPatch {
            shape: PatchShape::Rect {
                center: mid,
                half: [(c.e - c.a).horizontal().norm() / 2.0 + c.extra, cw / 2.0],
                yaw: c.heading(),
            },
            thickness: cd + mid.z,
            color: color_class(&c.color),
            flow_texture: b.p.number("flow_texture"),
            ir_reflectivity: b.p.number("ir_reflectivity"),
            element: Some(b.index),
        });
    }
    for c in merged(&chords, |_, _| true) {
        let d = c.e - c.a;
        let flat = d.horizontal().norm();
        let mid = (c.a + c.e) * 0.5;
        b.g.solids.push(Solid {
            shape: SolidShape::Cuboid {
                half: Vec3::new(flat / 2.0 + c.extra, cw / 2.0, cd / 2.0),
            },
            position: mid + Vec3::new(0.0, 0.0, cd / 2.0),
            attitude: rot_z(c.heading()) * rot_y(-d.z.atan2(flat)),
            kind: SolidKind::Rigid,
            reflectivity: b.p.number("reflectivity").unwrap_or(1.0),
            color: None,
            element: Some(b.index),
        });
    }
    for seg in &path.segments {
        let steps = ((seg.sweep.abs() / DRAW_ANGLE).ceil() as usize).max(1);
        let path: Vec<Vec3> = (0..=steps)
            .map(|k| seg.point_at(seg.length * k as f64 / steps as f64).0 - seg.start)
            .collect();
        b.visual_world(
            VisualShape::Channel {
                path,
                width: cw,
                depth: cd,
            },
            seg.start,
            Quat::IDENTITY,
            rgba(&seg.color),
            Material::Plastic,
            None,
        );
    }
}

pub(crate) fn goal(b: &mut Builder) {
    let (side, wh, wt) = (
        b.len("side_length"),
        b.len("wall_height"),
        b.len("wall_thickness"),
    );
    let rc = side / 3f64.sqrt();
    let corner = |k: i32| {
        let a = 2.0 * PI * f64::from(k) / 3.0;
        Vec3::new(rc * a.cos(), rc * a.sin(), 0.0)
    };
    for k in 0..3 {
        let (a, e) = (corner(k), corner(k + 1));
        let mid = (a + e) * 0.5 + Vec3::new(0.0, 0.0, wh / 2.0);
        let d = e - a;
        let att = rot_z(d.y.atan2(d.x));
        let half = Vec3::new(side / 2.0, wt / 2.0, wh / 2.0);
        b.cuboid(mid, half, att, SolidKind::Rigid);
        b.visual(
            VisualShape::Cuboid { half },
            mid,
            att,
            PVC,
            Material::Plastic,
        );
    }
}

/// a switch plate lying on its axle at `pivot`, turned `att`: the plate's
/// centre (element frame)
fn plate_center(pivot: Vec3, att: Quat) -> Vec3 {
    pivot + att.rotate(Vec3::new(0.0, 0.0, PVC_RADIUS + PLATE_THICKNESS / 2.0))
}

pub(crate) fn low_switch(b: &mut Builder) {
    let (pl, pw, ph) = (
        b.len("plate_length"),
        b.len("plate_width"),
        b.len("pivot_height"),
    );
    // the library: rest_angle tilts the plate's +x end down
    let rest = b.ang("rest_angle");
    let pivot = Vec3::new(0.0, 0.0, ph);
    b.capsule(Vec3::ZERO, pivot, PVC_RADIUS, SolidKind::Rigid);
    // drawn: the pole, the pvc base frame, the axle
    let pvc = |b: &mut Builder, path: Vec<Vec3>| {
        b.visual(
            VisualShape::Tube {
                path,
                radius: PVC_RADIUS,
            },
            Vec3::ZERO,
            Quat::IDENTITY,
            PVC,
            Material::Plastic,
        );
    };
    pvc(b, vec![Vec3::new(0.0, 0.0, PVC_RADIUS), pivot]);
    let bl = b.p.length("base_length").unwrap_or(pw) / 2.0;
    let bw = b.p.length("base_width").unwrap_or(pw) / 2.0;
    pvc(
        b,
        vec![
            Vec3::new(bl, bw, PVC_RADIUS),
            Vec3::new(-bl, bw, PVC_RADIUS),
            Vec3::new(-bl, -bw, PVC_RADIUS),
            Vec3::new(bl, -bw, PVC_RADIUS),
            Vec3::new(bl, bw, PVC_RADIUS),
        ],
    );
    let s = pw / 2.0;
    pvc(
        b,
        vec![
            pivot - Vec3::new(0.0, s, 0.0),
            pivot + Vec3::new(0.0, s, 0.0),
        ],
    );
    let piece = b.piece();
    let col = rgba(b.choice("plate_color"));
    let att = rot_y(rest);
    b.visual_piece(
        VisualShape::Cuboid {
            half: Vec3::new(pl / 2.0, pw / 2.0, PLATE_THICKNESS / 2.0),
        },
        plate_center(pivot, att),
        att,
        col,
        Material::Plastic,
        piece,
    );
}

/// a high switch's pivot axle (element frame)
fn high_pivot(p: &Params) -> Vec3 {
    let h = p.length("pole_height").unwrap_or(0.0);
    Vec3::new(0.0, 0.0, h + p.length("pivot_offset").unwrap_or(0.0))
}

pub(crate) fn high_switch(b: &mut Builder) {
    let h = b.len("pole_height");
    let (pl, pw) = (b.len("plate_length"), b.len("plate_width"));
    let (ll, lw) = (b.len("level_plate_length"), b.len("level_plate_width"));
    let rest = b.ang("rest_angle");
    let pivot = high_pivot(b.p);
    let r = super::gates::POLE_RADIUS;
    // the cross pole of the stand it hangs on, across its own y (only the
    // stretch under the switch: the rest belongs to the stand), and the
    // hanger up to the axle
    let half = pw.max(lw) / 2.0;
    let (a, e) = (Vec3::new(0.0, -half, h), Vec3::new(0.0, half, h));
    b.capsule(a, e, r, SolidKind::Rigid);
    let top = Vec3::new(0.0, 0.0, h);
    if pivot.z > h {
        b.capsule(top, pivot, r / 2.0, SolidKind::Rigid);
    }
    for (path, radius) in [(vec![a, e], r), (vec![top, pivot], r / 2.0)] {
        b.visual(
            VisualShape::Tube { path, radius },
            Vec3::ZERO,
            Quat::IDENTITY,
            METAL,
            Material::Metal,
        );
    }
    // the level plate under the plate's +x half keeps that end from
    // tipping down (fixed to the hanger)
    let level = Vec3::new(ll / 2.0, 0.0, pivot.z + PVC_RADIUS - PLATE_THICKNESS / 2.0);
    let level_half = Vec3::new(ll / 2.0, lw / 2.0, PLATE_THICKNESS / 2.0);
    b.cuboid(level, level_half, Quat::IDENTITY, SolidKind::Rigid);
    b.visual(
        VisualShape::Cuboid { half: level_half },
        level,
        Quat::IDENTITY,
        PVC,
        Material::Plastic,
    );
    // the switch plate: a seesaw on the axle, +x end toward the wired block
    let piece = b.piece();
    let att = rot_y(rest);
    b.visual_piece(
        VisualShape::Cuboid {
            half: Vec3::new(pl / 2.0, pw / 2.0, PLATE_THICKNESS / 2.0),
        },
        plate_center(pivot, att),
        att,
        rgba("green"),
        Material::Plastic,
        piece,
    );
}

pub(crate) fn block(b: &mut Builder) {
    let (l, w, h) = (b.len("length"), b.len("width"), b.len("height"));
    let piece = b.piece();
    b.visual_piece(
        VisualShape::Cuboid {
            half: Vec3::new(l / 2.0, w / 2.0, h / 2.0),
        },
        Vec3::new(0.0, 0.0, h / 2.0),
        Quat::IDENTITY,
        WOOD,
        Material::Wood,
        piece,
    );
}

pub(crate) fn bean_bag(b: &mut Builder) {
    let (size, t) = (b.len("size"), b.len("thickness"));
    let on = b.choice("on").to_string();
    // on a switch: where its pose says, on the switch plate's top
    let mut rest = b.world(Vec3::ZERO);
    if let Some(z) = high_switch_top(b, &on, rest) {
        rest.z = z;
    }
    let piece = b.piece();
    let q = b.q;
    b.visual_world(
        VisualShape::Cuboid {
            half: Vec3::new(size / 2.0, size / 2.0, t / 2.0),
        },
        rest + Vec3::new(0.0, 0.0, t / 2.0),
        q,
        rgba("yellow"),
        Material::Cloth,
        piece,
    );
}

/// the height of high switch `id`'s plate top over world point `at`
/// (None if there's no such high switch)
fn high_switch_top(b: &Builder, id: &str, at: Vec3) -> Option<f64> {
    if id.is_empty() {
        return None;
    }
    let (_, e) = b.course.element(id)?;
    if e.kind != "high_switch" {
        return None;
    }
    let p = b.course.library.resolve(e, b.course.units()).ok()?;
    let origin = super::origin_of(b.course, e);
    let q = rot_z(b.course.units().angle_si(e.pose.yaw));
    let att = rot_y(p.angle("rest_angle").unwrap_or(0.0));
    // the plate's top plane through its centre, in the switch's frame
    let pivot = high_pivot(&p);
    let n = att.rotate(Vec3::Z);
    let c = plate_center(pivot, att) + n * (PLATE_THICKNESS / 2.0);
    let local = q.rotate_inv(at - origin);
    if n.z.abs() < 1e-6 {
        return None;
    }
    // n . (x - c) = 0 at the bag's local x, y
    let z = c.z - (n.x * (local.x - c.x) + n.y * (local.y - c.y)) / n.z;
    Some(origin.z + z)
}

pub(crate) fn ball(b: &mut Builder) {
    let r = b.len("diameter") / 2.0;
    let on = b.choice("on").to_string();
    let along = b.len("at");
    let on_track = b
        .course
        .element(&on)
        .and_then(|(i, _)| super::track_path(b.course, i))
        .map(|path| {
            let (p, _) = path.point_at(along);
            // a ball wider than the channel rides on its rims
            let half_w = path.channel_width / 2.0;
            let lift = if r > half_w {
                path.channel_depth + (r * r - half_w * half_w).sqrt()
            } else {
                r
            };
            p + Vec3::new(0.0, 0.0, lift)
        });
    let center = on_track.unwrap_or_else(|| b.world(Vec3::new(0.0, 0.0, r)));
    let piece = b.piece();
    b.visual_world(
        VisualShape::Sphere { radius: r },
        center,
        Quat::IDENTITY,
        rgba("yellow"),
        Material::Plastic,
        piece,
    );
}
