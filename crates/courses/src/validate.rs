//! checks beyond the format: unknown types and params, duplicate ids,
//! overlapping elements, stations and starts, missing citations in official
//! courses, references between elements, rules that name triggers nobody
//! offers. owner C. every rule and its message is listed in docs/courses.md
//!
//! overlaps: each element's solids (and its game pieces' bodies) are boxes
//! (capsules and cylinders by their bounding box); two elements overlap
//! when some pair of their boxes intersects deeper than `OVERLAP_TOLERANCE`
//! (separating axis test). pairs of types meant to touch are allowed
//! (`ALLOWED_OVERLAPS`); pads, mats and cards are flat patches and never
//! overlap anything

use crate::course::{Cite, CourseKind, LoadedCourse, Source};
use crate::elements::{self, Geometry};
use crate::visual::VisualShape;
use sim_core::{Quat, SolidShape, Vec3};
use std::collections::BTreeSet;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    Error,
    Warning,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Problem {
    pub severity: Severity,
    /// where: "elements[3] (arch_red).params.color", "start[0]", ...
    pub at: String,
    pub message: String,
}

impl std::fmt::Display for Problem {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let level = match self.severity {
            Severity::Error => "error",
            Severity::Warning => "warning",
        };
        write!(f, "{level}: {}: {}", self.at, self.message)
    }
}

/// boxes may intersect this deep before they overlap, m (half an inch:
/// placement in the documents is only good to a few inches anyway)
pub const OVERLAP_TOLERANCE: f64 = 0.0127;

/// pairs of element types that are meant to touch or overlap
pub const ALLOWED_OVERLAPS: &[(&str, &str)] = &[
    // balls and blocks sit in a track's channel
    ("ball", "track"),
    ("block", "track"),
    // a low switch rests in contact with a track; a track ends in a goal
    ("low_switch", "track"),
    ("goal", "track"),
    ("ball", "goal"),
    // bean bags lie on a high switch's level plate
    ("bean_bag", "high_switch"),
    // pillars lie or stand on tracks (setup 5.4)
    ("pillar", "track"),
    // landing pads hang on keyhole stands (alliance, setup 5.7)
    ("keyhole_gate", "landing_pad"),
    // tracks run into and past each other at the loading zones
    ("track", "track"),
];

/// how far outside the field (or the solo field's element bounds) a start
/// may be, m
const FIELD_TOLERANCE: f64 = 0.0254;

/// a start pose is tested this high above its floor point, m (under the
/// drone's centre, clear of thin floor solids)
const START_PROBE: f64 = 0.02;

pub fn validate(c: &LoadedCourse) -> Vec<Problem> {
    let mut v = Check {
        c,
        out: Vec::new(),
        geometry: Vec::new(),
    };
    v.library();
    v.field();
    v.elements();
    v.overlaps();
    v.stations();
    v.starts();
    v.citations();
    v.rules();
    v.out
}

struct Check<'a> {
    c: &'a LoadedCourse,
    out: Vec<Problem>,
    /// each element's geometry (None: params didn't resolve)
    geometry: Vec<Option<Geometry>>,
}

fn el(i: usize, id: &str) -> String {
    format!("elements[{i}] ({id})")
}

impl Check<'_> {
    fn error(&mut self, at: impl Into<String>, message: impl Into<String>) {
        self.out.push(Problem {
            severity: Severity::Error,
            at: at.into(),
            message: message.into(),
        });
    }

    fn warn(&mut self, at: impl Into<String>, message: impl Into<String>) {
        self.out.push(Problem {
            severity: Severity::Warning,
            at: at.into(),
            message: message.into(),
        });
    }

    fn library(&mut self) {
        for p in self.c.library.check() {
            self.warn("library", p);
        }
    }

    fn field(&mut self) {
        let f = &self.c.course.field;
        if let Some(p) = &f.perimeter
            && !(p.size[0] > 0.0 && p.size[1] > 0.0)
        {
            self.error("field.perimeter.size", "both sizes must be positive");
        }
        if let Some(n) = &f.net {
            if !positive(n.height) {
                self.error("field.net.height", "must be positive");
            }
            if !(0.0..=1.0).contains(&n.ir_hit_probability) {
                self.error("field.net.ir_hit_probability", "must be 0 to 1");
            }
        }
        if let Some(h) = f.flight_zone_height
            && !positive(h)
        {
            self.error("field.flight_zone_height", "must be positive");
        }
        if let Some(l) = f.lighting_lux
            && (l.is_nan() || l < 0.0)
        {
            self.error("field.lighting_lux", "can't be negative");
        }
    }

    fn elements(&mut self) {
        let c = self.c;
        let units = c.units();
        let mut seen = BTreeSet::new();
        for (i, e) in c.course.elements.iter().enumerate() {
            let at = el(i, &e.id);
            if e.id.is_empty() {
                self.error(format!("{at}.id"), "empty id");
            } else if e.id.contains('.') || e.id.contains(char::is_whitespace) {
                self.error(
                    format!("{at}.id"),
                    "ids can't contain '.' or spaces (trigger ids are <element id>.<name>)",
                );
            }
            if !seen.insert(e.id.as_str()) {
                self.error(
                    format!("{at}.id"),
                    format!("duplicate element id \"{}\"", e.id),
                );
            }
            match c.library.resolve(e, units) {
                Err(list) => {
                    for p in list {
                        self.error(format!("{at}.{}", p.at), p.message);
                    }
                    self.geometry.push(None);
                }
                Ok(params) => {
                    self.references(i, &params);
                    self.geometry.push(elements::geometry(c, e, i as u32).ok());
                }
            }
        }
    }

    /// element ids named in params: a ball's track, a bean bag's high
    /// switch, a high switch's wired block
    fn references(&mut self, i: usize, p: &crate::library::Params) {
        let c = self.c;
        let e = &c.course.elements[i];
        let at = el(i, &e.id);
        let kind_of = |id: &str| c.element(id).map(|(_, x)| x.kind.as_str());
        match e.kind.as_str() {
            "ball" => {
                let on = p.choice("on").unwrap_or("");
                if on.is_empty() {
                    return;
                }
                match c.element(on) {
                    Some((ti, t)) if t.kind == "track" => {
                        let at_len = p.length("at").unwrap_or(0.0);
                        let len = elements::track_path(c, ti)
                            .map(|t| t.length())
                            .unwrap_or(0.0);
                        if at_len < 0.0 || at_len > len + FIELD_TOLERANCE {
                            self.error(
                                format!("{at}.params.at"),
                                format!("beyond the end of {on}"),
                            );
                        }
                    }
                    _ => self.error(
                        format!("{at}.params.on"),
                        format!("no track \"{on}\" in this course"),
                    ),
                }
            }
            "bean_bag" => {
                let on = p.choice("on").unwrap_or("");
                if !on.is_empty() && kind_of(on) != Some("high_switch") {
                    self.error(
                        format!("{at}.params.on"),
                        format!("no high_switch \"{on}\" in this course"),
                    );
                }
            }
            "high_switch" => {
                let to = p.choice("wire_to").unwrap_or("");
                if !to.is_empty() && kind_of(to).is_none() {
                    self.error(
                        format!("{at}.params.wire_to"),
                        format!("no element \"{to}\" in this course"),
                    );
                }
            }
            _ => {}
        }
    }

    fn overlaps(&mut self) {
        let list = &self.c.course.elements;
        let boxes: Vec<Vec<Obb>> = self
            .geometry
            .iter()
            .map(|g| g.as_ref().map(bodies).unwrap_or_default())
            .collect();
        let mut found = Vec::new();
        for i in 0..list.len() {
            for j in (i + 1)..list.len() {
                if allowed(&list[i].kind, &list[j].kind) {
                    continue;
                }
                let deep = boxes[i]
                    .iter()
                    .flat_map(|a| boxes[j].iter().map(move |b| a.penetration(b)))
                    .fold(f64::NEG_INFINITY, f64::max);
                if deep > OVERLAP_TOLERANCE {
                    found.push((j, i, deep));
                }
            }
        }
        for (j, i, deep) in found {
            self.error(
                el(j, &list[j].id),
                format!(
                    "overlaps {} by {:.1} cm (move one, or the pair of types isn't meant to touch)",
                    el(i, &list[i].id),
                    deep * 100.0
                ),
            );
        }
    }

    fn stations(&mut self) {
        let c = self.c;
        let u = c.units();
        let field = c.course.field.perimeter.as_ref().map(|p| {
            let [x, y] = u.point_si(p.center);
            Obb::flat(Vec3::new(x, y, 0.0), u.point_si(p.size), u.angle_si(p.yaw))
        });
        let tracks: BTreeSet<&str> = c
            .course
            .elements
            .iter()
            .filter(|e| e.kind == "track")
            .map(|e| e.id.as_str())
            .collect();
        let mut seen = BTreeSet::new();
        for (i, s) in c.course.field.stations.iter().enumerate() {
            let at = format!("field.stations[{i}] ({})", s.id);
            if !seen.insert(s.id.as_str()) {
                self.error(
                    format!("{at}.id"),
                    format!("duplicate station id \"{}\"", s.id),
                );
            }
            if !(s.size[0] > 0.0 && s.size[1] > 0.0) {
                self.error(format!("{at}.size"), "both sizes must be positive");
            }
            if let Some(h) = s.eye_height
                && !positive(h)
            {
                self.error(format!("{at}.eye_height"), "must be positive");
            }
            for t in &s.serves {
                if !tracks.contains(t.as_str()) {
                    self.error(
                        format!("{at}.serves"),
                        format!("no track \"{t}\" in this course"),
                    );
                }
            }
            if let Some(f) = &field {
                let [x, y] = u.point_si(s.center);
                let b = Obb::flat(Vec3::new(x, y, 0.0), u.point_si(s.size), u.angle_si(s.yaw));
                if b.penetration(f) > FIELD_TOLERANCE {
                    self.error(
                        at,
                        "inside the field (stations stand outside the perimeter)",
                    );
                }
            }
        }
    }

    fn starts(&mut self) {
        let c = self.c;
        let u = c.units();
        let perimeter = c.course.field.perimeter.as_ref();
        // the solo field has no perimeter: its elements' outer edges bound it
        // (competition courses only; a drill or a custom course may start
        // anywhere)
        let bounds = if c.course.meta.kind == CourseKind::Competition {
            element_bounds(&self.geometry)
        } else {
            None
        };
        let solids: Vec<(usize, Obb)> = self
            .geometry
            .iter()
            .enumerate()
            .flat_map(|(i, g)| {
                g.iter()
                    .flat_map(|g| g.solids.iter())
                    .map(move |s| (i, Obb::of_solid(s)))
            })
            .collect();
        let mut drones = BTreeSet::new();
        for (k, s) in c.course.start.iter().enumerate() {
            let at = format!("start[{k}] (drone {})", s.drone);
            if s.drone == 0 {
                self.error(format!("{at}.drone"), "drones are numbered from 1");
            }
            if !drones.insert(s.drone) {
                self.error(
                    format!("start[{k}]"),
                    format!("drone {} has two starts", s.drone),
                );
            }
            if let Some(b) = s.battery
                && !(0.0..=100.0).contains(&b)
            {
                self.error(format!("{at}.battery"), "must be 0 to 100 (%)");
            }
            let p = Vec3::new(
                u.length_si(s.pose.x),
                u.length_si(s.pose.y),
                u.length_si(s.pose.z),
            );
            let inside_field = match (perimeter, bounds) {
                (Some(f), _) => {
                    let [cx, cy] = u.point_si(f.center);
                    let [sx, sy] = u.point_si(f.size);
                    let local = rot(-u.angle_si(f.yaw)).rotate(p - Vec3::new(cx, cy, 0.0));
                    local.x.abs() <= sx / 2.0 + FIELD_TOLERANCE
                        && local.y.abs() <= sy / 2.0 + FIELD_TOLERANCE
                }
                (None, Some((lo, hi))) => {
                    p.x >= lo.x - FIELD_TOLERANCE
                        && p.x <= hi.x + FIELD_TOLERANCE
                        && p.y >= lo.y - FIELD_TOLERANCE
                        && p.y <= hi.y + FIELD_TOLERANCE
                }
                (None, None) => true,
            };
            if !inside_field {
                self.error(at.clone(), "outside the field");
            }
            let probe = p + Vec3::new(0.0, 0.0, START_PROBE);
            if let Some((i, _)) = solids.iter().find(|(_, b)| b.contains(probe)) {
                let e = &c.course.elements[*i];
                self.error(at, format!("inside {}", el(*i, &e.id)));
            }
        }
    }

    fn citations(&mut self) {
        let c = self.c;
        let competition = c.course.meta.kind == CourseKind::Competition;
        let mut items: Vec<(String, Option<Source>, &Vec<Cite>, bool)> = Vec::new();
        if let Some(p) = &c.course.field.perimeter {
            items.push(("field.perimeter".into(), p.source, &p.cite, true));
        }
        if let Some(n) = &c.course.field.net {
            items.push(("field.net".into(), n.source, &n.cite, false));
        }
        items.push(("field".into(), None, &c.course.field.cite, false));
        for (i, s) in c.course.field.stations.iter().enumerate() {
            items.push((
                format!("field.stations[{i}] ({})", s.id),
                s.source,
                &s.cite,
                true,
            ));
        }
        for (i, e) in c.course.elements.iter().enumerate() {
            items.push((el(i, &e.id), e.source, &e.cite, true));
        }
        for (k, s) in c.course.start.iter().enumerate() {
            items.push((
                format!("start[{k}] (drone {})", s.drone),
                s.source,
                &s.cite,
                true,
            ));
        }
        for (at, source, cites, required) in items {
            for (n, ci) in cites.iter().enumerate() {
                if !c.course.meta.sources.contains_key(&ci.doc) {
                    self.error(
                        format!("{at}.cite[{n}]"),
                        format!("\"{}\" isn't a key of meta.sources", ci.doc),
                    );
                }
            }
            if !competition {
                continue;
            }
            match source {
                Some(Source::Assumed) => self.warn(
                    at.clone(),
                    "assumed value in a competition course (a field check until a document or a measurement gives it)",
                ),
                None if required => self.warn(at.clone(), "no source (official, figure, measured or assumed)"),
                _ => {}
            }
            if required && cites.is_empty() && source != Some(Source::Assumed) {
                self.error(
                    format!("{at}.cite"),
                    "no citation (competition courses cite a page for every element, station, perimeter and start)",
                );
            }
        }
    }

    fn rules(&mut self) {
        let Some(rules) = &self.c.rules else {
            return;
        };
        let offered: BTreeSet<String> = self
            .geometry
            .iter()
            .flatten()
            .flat_map(|g| g.triggers.iter().map(|t| t.id.clone()))
            .collect();
        for t in crate::scoring::referenced_triggers(rules) {
            if !offered.contains(&t) {
                self.error(
                    "rules",
                    format!("names trigger \"{t}\", which no element of the course offers"),
                );
            }
        }
    }
}

/// false for NaN too
fn positive(v: f64) -> bool {
    v > 0.0
}

fn allowed(a: &str, b: &str) -> bool {
    ALLOWED_OVERLAPS
        .iter()
        .any(|(x, y)| (*x == a && *y == b) || (*x == b && *y == a))
}

fn rot(yaw: f64) -> Quat {
    Quat::from_axis_angle(Vec3::Z, yaw)
}

/// the xy box around every solid and patch, None without any
fn element_bounds(geometry: &[Option<Geometry>]) -> Option<(Vec3, Vec3)> {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, 0.0);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, 0.0);
    let mut any = false;
    let mut grow = |b: &Obb| {
        let (l, h) = b.aabb();
        lo = Vec3::new(lo.x.min(l.x), lo.y.min(l.y), 0.0);
        hi = Vec3::new(hi.x.max(h.x), hi.y.max(h.y), 0.0);
        any = true;
    };
    for g in geometry.iter().flatten() {
        for s in &g.solids {
            grow(&Obb::of_solid(s));
        }
        for p in &g.patches {
            grow(&Obb::of_patch(p));
        }
    }
    any.then_some((lo, hi))
}

/// what of an element can collide: its solids and its pieces' bodies
fn bodies(g: &Geometry) -> Vec<Obb> {
    let mut out: Vec<Obb> = g.solids.iter().map(Obb::of_solid).collect();
    for v in g.visuals.iter().filter(|v| v.piece.is_some()) {
        let half = match &v.shape {
            VisualShape::Cuboid { half } => *half,
            VisualShape::Sphere { radius } => Vec3::new(*radius, *radius, *radius),
            VisualShape::Cylinder {
                radius,
                half_height,
            } => Vec3::new(*radius, *radius, *half_height),
            _ => continue,
        };
        out.push(Obb::new(v.position, v.attitude, half));
    }
    out
}

/// an oriented box
#[derive(Clone, Copy, Debug)]
struct Obb {
    c: Vec3,
    axes: [Vec3; 3],
    half: [f64; 3],
}

impl Obb {
    fn new(c: Vec3, q: Quat, half: Vec3) -> Obb {
        Obb {
            c,
            axes: [q.rotate(Vec3::X), q.rotate(Vec3::Y), q.rotate(Vec3::Z)],
            half: [half.x.abs(), half.y.abs(), half.z.abs()],
        }
    }

    /// a floor rectangle as a thin slab (stations, the perimeter)
    fn flat(c: Vec3, size: [f64; 2], yaw: f64) -> Obb {
        Obb::new(c, rot(yaw), Vec3::new(size[0] / 2.0, size[1] / 2.0, 0.5))
    }

    fn of_solid(s: &sim_core::Solid) -> Obb {
        match s.shape {
            SolidShape::Cuboid { half } => Obb::new(s.position, s.attitude, half),
            SolidShape::Cylinder {
                radius,
                half_height,
            } => Obb::new(
                s.position,
                s.attitude,
                Vec3::new(radius, radius, half_height),
            ),
            SolidShape::Capsule { a, b, radius } => {
                let c = s.position + s.attitude.rotate((a + b) * 0.5);
                let d = s.attitude.rotate(b - a);
                let len = d.norm();
                let u = if len > 0.0 { d / len } else { Vec3::Z };
                // any two directions across the axis
                let helper = if u.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
                let v = u.cross(helper);
                let v = v / v.norm();
                let w = u.cross(v);
                Obb {
                    c,
                    axes: [u, v, w],
                    half: [len / 2.0 + radius, radius, radius],
                }
            }
        }
    }

    fn of_patch(p: &sim_core::FloorPatch) -> Obb {
        match p.shape {
            sim_core::PatchShape::Disc { center, radius } => {
                Obb::flat(center, [2.0 * radius; 2], 0.0)
            }
            sim_core::PatchShape::Ring { center, outer, .. } => {
                Obb::flat(center, [2.0 * outer; 2], 0.0)
            }
            sim_core::PatchShape::Rect { center, half, yaw } => {
                Obb::flat(center, [2.0 * half[0], 2.0 * half[1]], yaw)
            }
        }
    }

    fn aabb(&self) -> (Vec3, Vec3) {
        let mut e = [0.0; 3];
        for (k, axis) in self.axes.iter().enumerate() {
            e[0] += (axis.x * self.half[k]).abs();
            e[1] += (axis.y * self.half[k]).abs();
            e[2] += (axis.z * self.half[k]).abs();
        }
        let e = Vec3::new(e[0], e[1], e[2]);
        (self.c - e, self.c + e)
    }

    fn radius_along(&self, l: Vec3) -> f64 {
        (0..3)
            .map(|k| self.half[k] * self.axes[k].dot(l).abs())
            .sum()
    }

    /// how deep two boxes intersect (separating axis test): the smallest
    /// overlap over all 15 axes, <= 0 when they're apart
    fn penetration(&self, o: &Obb) -> f64 {
        let mut axes: Vec<Vec3> = Vec::with_capacity(15);
        axes.extend(self.axes);
        axes.extend(o.axes);
        for a in self.axes {
            for b in o.axes {
                let x = a.cross(b);
                let n = x.norm();
                if n > 1e-6 {
                    axes.push(x / n);
                }
            }
        }
        let d = o.c - self.c;
        axes.iter()
            .map(|l| self.radius_along(*l) + o.radius_along(*l) - d.dot(*l).abs())
            .fold(f64::INFINITY, f64::min)
    }

    fn contains(&self, p: Vec3) -> bool {
        let d = p - self.c;
        (0..3).all(|k| d.dot(self.axes[k]).abs() <= self.half[k])
    }
}
