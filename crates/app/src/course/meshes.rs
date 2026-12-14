//! meshes for the element library's visual parts (courses::visual) and the
//! look of each part material. a part's mesh is built in the part's own
//! frame with sim axes (x forward, y left, z up, metres), then mapped to
//! bevy's axes once (`frames::position`), so `part_transform` places it.
//! the editor (U2) builds its element previews with these too. owner U1
//!
//! pure geometry first (`geometry`, tested), bevy meshes and materials on top.

use crate::frames;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use courses::VisualPart;
use courses::visual::{Material as PartMaterial, Rgba, VisualShape};
use sim_core::Vec3 as V;

/// segments around a full turn (cylinders, discs, tori, spheres)
const ROUND: usize = 32;
/// segments around a torus's tube
const TORUS_MINOR: usize = 12;
/// segments around a swept tube (poles, wires): thin, so fewer
const TUBE_ROUND: usize = 12;
/// latitude rows of a sphere
const SPHERE_ROWS: usize = 16;
/// path points closer than this are one point
const SAME_POINT_M: f64 = 1e-9;

/// triangles in the part's own frame, sim axes, metres. counter clockwise
/// seen from the side the normals point to
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Geometry {
    pub positions: Vec<V>,
    pub normals: Vec<V>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<u32>,
}

impl Geometry {
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    /// (min, max) corner of the vertices
    #[cfg(test)]
    pub fn bounds(&self) -> (V, V) {
        let mut lo = V::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = V::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &self.positions {
            lo = V::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = V::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        (lo, hi)
    }

    /// the same triangles placed at `position`, turned by `attitude`
    pub fn placed(&self, position: V, attitude: sim_core::Quat) -> Geometry {
        Geometry {
            positions: self
                .positions
                .iter()
                .map(|p| attitude.rotate(*p) + position)
                .collect(),
            normals: self.normals.iter().map(|n| attitude.rotate(*n)).collect(),
            uvs: self.uvs.clone(),
            indices: self.indices.clone(),
        }
    }

    /// add another geometry's triangles (one mesh for many parts)
    pub fn append(&mut self, other: &Geometry) {
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(&other.positions);
        self.normals.extend_from_slice(&other.normals);
        self.uvs.extend_from_slice(&other.uvs);
        self.indices.extend(other.indices.iter().map(|i| i + base));
    }

    fn vertex(&mut self, p: V, n: V, uv: [f32; 2]) -> u32 {
        self.positions.push(p);
        self.normals.push(n);
        self.uvs.push(uv);
        (self.positions.len() - 1) as u32
    }

    /// a triangle facing along `n`: the winding follows the normal
    fn tri(&mut self, a: u32, b: u32, c: u32, n: V) {
        let (pa, pb, pc) = (
            self.positions[a as usize],
            self.positions[b as usize],
            self.positions[c as usize],
        );
        if (pb - pa).cross(pc - pa).dot(n) >= 0.0 {
            self.indices.extend([a, b, c]);
        } else {
            self.indices.extend([a, c, b]);
        }
    }

    /// a quad a b c d in cyclic order
    fn quad(&mut self, a: u32, b: u32, c: u32, d: u32, n: V) {
        self.tri(a, b, c, n);
        self.tri(a, c, d, n);
    }

    /// (cols + 1) x (rows + 1) vertices laid out row by row from `first`,
    /// two triangles per cell, each cell facing its vertices' mean normal
    fn grid(&mut self, first: u32, cols: usize, rows: usize) {
        let w = (cols + 1) as u32;
        for r in 0..rows as u32 {
            for c in 0..cols as u32 {
                let a = first + r * w + c;
                let (b, d) = (a + 1, a + w);
                let e = d + 1;
                let n = self.normals[a as usize]
                    + self.normals[b as usize]
                    + self.normals[d as usize]
                    + self.normals[e as usize];
                self.quad(a, b, e, d, n);
            }
        }
    }
}

fn unit(v: V) -> V {
    let n = v.norm();
    if n > 0.0 { v / n } else { v }
}

fn axis(i: usize) -> V {
    match i % 3 {
        0 => V::new(1.0, 0.0, 0.0),
        1 => V::new(0.0, 1.0, 0.0),
        _ => V::new(0.0, 0.0, 1.0),
    }
}

fn comp(v: V, i: usize) -> f64 {
    match i % 3 {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// the geometry of one shape in its own frame
pub fn geometry(shape: &VisualShape) -> Geometry {
    match shape {
        VisualShape::Cuboid { half } => cuboid(*half),
        VisualShape::Cylinder {
            radius,
            half_height,
        } => cylinder(*radius, *half_height),
        VisualShape::Torus { major, minor } => torus(*major, *minor),
        VisualShape::Disc { radius } => annulus(0.0, *radius),
        VisualShape::Annulus { inner, outer } => annulus(*inner, *outer),
        VisualShape::Sphere { radius } => sphere(*radius),
        VisualShape::Band {
            path,
            width,
            thickness,
        } => band(path, *width, *thickness),
        VisualShape::Tube { path, radius } => tube(path, *radius),
        VisualShape::Channel { path, width, depth } => channel(path, *width, *depth),
    }
}

fn cuboid(half: V) -> Geometry {
    let mut g = Geometry::default();
    for i in 0..3 {
        for sign in [1.0, -1.0] {
            let n = axis(i) * sign;
            let (u, w) = (axis(i + 1), axis(i + 2));
            let (hu, hw) = (comp(half, i + 1), comp(half, i + 2));
            let centre = n * comp(half, i);
            // uv: u along the next axis, v along the one after (the top face
            // maps x to u and y to v, the mat print relies on it)
            let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(su, sw)| {
                g.vertex(
                    centre + u * (hu * su) + w * (hw * sw),
                    n,
                    [((su + 1.0) / 2.0) as f32, ((sw + 1.0) / 2.0) as f32],
                )
            });
            g.quad(corners[0], corners[1], corners[2], corners[3], n);
        }
    }
    g
}

fn ring_dir(i: usize, n: usize) -> V {
    let a = std::f64::consts::TAU * i as f64 / n as f64;
    V::new(a.cos(), a.sin(), 0.0)
}

fn cylinder(radius: f64, half_height: f64) -> Geometry {
    let mut g = Geometry::default();
    let z = axis(2);
    let first = g.positions.len() as u32;
    for (row, h) in [-half_height, half_height].into_iter().enumerate() {
        for i in 0..=ROUND {
            let d = ring_dir(i, ROUND);
            g.vertex(d * radius + z * h, d, [i as f32 / ROUND as f32, row as f32]);
        }
    }
    g.grid(first, ROUND, 1);
    for (h, n) in [(half_height, z), (-half_height, -z)] {
        cap(&mut g, z * h, n, radius, 0.0);
    }
    g
}

/// a flat ring (or a disc when inner is 0) around `centre` in the x-y plane
/// facing `n` (+z or -z)
fn cap(g: &mut Geometry, centre: V, n: V, outer: f64, inner: f64) {
    let uv = |d: V, r: f64| {
        [
            (0.5 + d.x * r / (2.0 * outer)) as f32,
            (0.5 + d.y * r / (2.0 * outer)) as f32,
        ]
    };
    if inner <= 0.0 {
        let c = g.vertex(centre, n, [0.5, 0.5]);
        let first = g.positions.len() as u32;
        for i in 0..ROUND {
            let d = ring_dir(i, ROUND);
            g.vertex(centre + d * outer, n, uv(d, outer));
        }
        for i in 0..ROUND as u32 {
            let next = (i + 1) % ROUND as u32;
            g.tri(c, first + i, first + next, n);
        }
    } else {
        let first = g.positions.len() as u32;
        for r in [inner, outer] {
            for i in 0..=ROUND {
                let d = ring_dir(i, ROUND);
                g.vertex(centre + d * r, n, uv(d, r));
            }
        }
        g.grid(first, ROUND, 1);
    }
}

fn annulus(inner: f64, outer: f64) -> Geometry {
    let mut g = Geometry::default();
    if outer <= 0.0 {
        return g;
    }
    let z = axis(2);
    // both faces: flat parts are seen from either side (a mat from above, a
    // standing ring from the front and the back)
    cap(&mut g, V::new(0.0, 0.0, 0.0), z, outer, inner.max(0.0));
    cap(&mut g, V::new(0.0, 0.0, 0.0), -z, outer, inner.max(0.0));
    g
}

fn torus(major: f64, minor: f64) -> Geometry {
    let mut g = Geometry::default();
    let first = g.positions.len() as u32;
    for j in 0..=TORUS_MINOR {
        let phi = std::f64::consts::TAU * j as f64 / TORUS_MINOR as f64;
        for i in 0..=ROUND {
            let d = ring_dir(i, ROUND);
            let n = d * phi.cos() + axis(2) * phi.sin();
            g.vertex(
                d * major + n * minor,
                n,
                [i as f32 / ROUND as f32, j as f32 / TORUS_MINOR as f32],
            );
        }
    }
    g.grid(first, ROUND, TORUS_MINOR);
    g
}

fn sphere(radius: f64) -> Geometry {
    let mut g = Geometry::default();
    let first = g.positions.len() as u32;
    for j in 0..=SPHERE_ROWS {
        let lat =
            -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * j as f64 / SPHERE_ROWS as f64;
        for i in 0..=ROUND {
            let d = ring_dir(i, ROUND);
            let n = d * lat.cos() + axis(2) * lat.sin();
            g.vertex(
                n * radius,
                n,
                [i as f32 / ROUND as f32, j as f32 / SPHERE_ROWS as f32],
            );
        }
    }
    g.grid(first, ROUND, SPHERE_ROWS);
    g
}

/// the path without repeated points
fn clean(path: &[V]) -> Vec<V> {
    let mut out: Vec<V> = Vec::with_capacity(path.len());
    for p in path {
        if out.last().is_none_or(|q| (*p - *q).norm() > SAME_POINT_M) {
            out.push(*p);
        }
    }
    out
}

/// the path's tangent at each point (mean of the two segments around it)
fn tangents(p: &[V], closed: bool) -> Vec<V> {
    let n = p.len();
    (0..n)
        .map(|i| {
            let prev = if i > 0 {
                Some(p[i - 1])
            } else if closed {
                Some(p[n - 2])
            } else {
                None
            };
            let next = if i + 1 < n {
                Some(p[i + 1])
            } else if closed {
                Some(p[1])
            } else {
                None
            };
            let t = match (prev, next) {
                (Some(a), Some(b)) => unit(p[i] - a) + unit(b - p[i]),
                (None, Some(b)) => b - p[i],
                (Some(a), None) => p[i] - a,
                (None, None) => axis(0),
            };
            unit(t)
        })
        .collect()
}

fn is_closed(p: &[V]) -> bool {
    p.len() > 3 && (p[0] - p[p.len() - 1]).norm() < 1e-6
}

/// distance along the path at each point
fn arc_lengths(p: &[V]) -> Vec<f64> {
    let mut s = vec![0.0; p.len()];
    for i in 1..p.len() {
        s[i] = s[i - 1] + (p[i] - p[i - 1]).norm();
    }
    s
}

/// any unit vector square to `t`
fn perpendicular(t: V) -> V {
    let a = (0..3)
        .min_by(|&i, &j| comp(t, i).abs().total_cmp(&comp(t, j).abs()))
        .map_or(axis(2), axis);
    unit(a - t * t.dot(a))
}

/// normal of the plane the path lies in (newell's method). a straight path
/// has none: then the plane holds the path and the up axis (a strip lying
/// flat), or x for a vertical path
pub fn path_plane_normal(p: &[V]) -> V {
    let c = p.iter().fold(V::new(0.0, 0.0, 0.0), |a, b| a + *b) / p.len().max(1) as f64;
    let mut n = V::new(0.0, 0.0, 0.0);
    for w in p.windows(2) {
        n += (w[0] - c).cross(w[1] - c);
    }
    let span = p
        .first()
        .zip(p.last())
        .map_or(0.0, |(a, b)| (*b - *a).norm())
        .max(1e-9);
    if n.norm() > 1e-6 * span * span {
        return unit(n);
    }
    let t = unit(p[p.len() - 1] - p[0]);
    let up = axis(2);
    let flat = up - t * t.dot(up);
    if flat.norm() > 0.1 {
        unit(flat)
    } else {
        unit(axis(0) - t * t.dot(axis(0)))
    }
}

/// a flat strip: `width` across the path inside the path's plane,
/// `thickness` out of the plane, centred on the path
fn band(path: &[V], width: f64, thickness: f64) -> Geometry {
    let p = clean(path);
    let mut g = Geometry::default();
    if p.len() < 2 {
        return g;
    }
    let closed = is_closed(&p);
    let t = tangents(&p, closed);
    let s = arc_lengths(&p);
    let len = s[s.len() - 1].max(1e-9);
    let n = path_plane_normal(&p);
    let w: Vec<V> = t.iter().map(|ti| unit(n.cross(*ti))).collect();
    let (hw, ht) = (width / 2.0, thickness / 2.0);
    let rows = p.len() - 1;
    // the two faces, then the two edges
    for (sign, edge) in [(1.0, false), (-1.0, false), (1.0, true), (-1.0, true)] {
        let first = g.positions.len() as u32;
        for i in 0..p.len() {
            let v = (s[i] / len) as f32;
            if edge {
                let normal = w[i] * sign;
                let base = p[i] + w[i] * (hw * sign);
                g.vertex(base - n * ht, normal, [0.0, v]);
                g.vertex(base + n * ht, normal, [1.0, v]);
            } else {
                let normal = n * sign;
                let base = p[i] + n * (ht * sign);
                g.vertex(base - w[i] * hw, normal, [0.0, v]);
                g.vertex(base + w[i] * hw, normal, [1.0, v]);
            }
        }
        g.grid(first, 1, rows);
    }
    if !closed {
        for (i, out) in [(0, -t[0]), (p.len() - 1, t[p.len() - 1])] {
            let c = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(a, b)| {
                g.vertex(
                    p[i] + w[i] * (hw * a) + n * (ht * b),
                    out,
                    [((a + 1.0) / 2.0) as f32, ((b + 1.0) / 2.0) as f32],
                )
            });
            g.quad(c[0], c[1], c[2], c[3], out);
        }
    }
    g
}

/// a round tube along the path (rotation minimising frames, so it doesn't
/// twist), capped at both ends unless the path is closed
fn tube(path: &[V], radius: f64) -> Geometry {
    let p = clean(path);
    let mut g = Geometry::default();
    if p.len() < 2 || radius <= 0.0 {
        return g;
    }
    let closed = is_closed(&p);
    let t = tangents(&p, closed);
    let s = arc_lengths(&p);
    let len = s[s.len() - 1].max(1e-9);
    let mut normal = perpendicular(t[0]);
    let first = g.positions.len() as u32;
    for i in 0..p.len() {
        let projected = normal - t[i] * t[i].dot(normal);
        normal = if projected.norm() > 1e-6 {
            unit(projected)
        } else {
            perpendicular(t[i])
        };
        let b = t[i].cross(normal);
        for k in 0..=TUBE_ROUND {
            let a = std::f64::consts::TAU * k as f64 / TUBE_ROUND as f64;
            let d = normal * a.cos() + b * a.sin();
            g.vertex(
                p[i] + d * radius,
                d,
                [k as f32 / TUBE_ROUND as f32, (s[i] / len) as f32],
            );
        }
    }
    g.grid(first, TUBE_ROUND, p.len() - 1);
    if !closed {
        // flat end caps, from the end rings
        for (i, out) in [(0usize, -t[0]), (p.len() - 1, t[p.len() - 1])] {
            let ring = first + (i * (TUBE_ROUND + 1)) as u32;
            let c = g.vertex(p[i], out, [0.5, 0.5]);
            let cap_first = g.positions.len() as u32;
            for k in 0..TUBE_ROUND as u32 {
                let q = g.positions[(ring + k) as usize];
                g.vertex(q, out, [0.5, 0.5]);
            }
            for k in 0..TUBE_ROUND as u32 {
                let next = (k + 1) % TUBE_ROUND as u32;
                g.tri(c, cap_first + k, cap_first + next, out);
            }
        }
    }
    g
}

/// an open u channel along a floor path: a floor `width` wide and two side
/// walls `depth` high, open on top. thin sheets, both faces drawn
fn channel(path: &[V], width: f64, depth: f64) -> Geometry {
    let p = clean(path);
    let mut g = Geometry::default();
    if p.len() < 2 {
        return g;
    }
    let closed = is_closed(&p);
    let t = tangents(&p, closed);
    let s = arc_lengths(&p);
    let len = s[s.len() - 1].max(1e-9);
    let up_axis = axis(2);
    // left of the path (horizontal) and the channel's up (square to the path,
    // so a ramp tilts the channel with it)
    let left: Vec<V> = t
        .iter()
        .map(|ti| {
            let l = up_axis.cross(*ti);
            if l.norm() > 1e-6 { unit(l) } else { axis(1) }
        })
        .collect();
    let up: Vec<V> = t
        .iter()
        .zip(&left)
        .map(|(ti, l)| unit(ti.cross(*l)))
        .collect();
    let hw = width / 2.0;
    // (from, to, inner normal) of each sheet in the cross-section, as
    // functions of the point index
    type Corner = fn(V, V, f64, f64) -> V;
    type Inner = fn(V, V) -> V;
    let lb: Corner = |l, _u, hw, _d| l * hw;
    let lt: Corner = |l, u, hw, d| l * hw + u * d;
    let rb: Corner = |l, _u, hw, _d| l * -hw;
    let rt: Corner = |l, u, hw, d| l * -hw + u * d;
    let sheets: [(Corner, Corner, Inner); 3] = [
        (rb, lb, |_l, u| u),
        (lb, lt, |l, _u| -l),
        (rb, rt, |l, _u| l),
    ];
    for (from, to, inner) in sheets {
        for side in [1.0, -1.0] {
            let first = g.positions.len() as u32;
            for i in 0..p.len() {
                let n = inner(left[i], up[i]) * side;
                let v = (s[i] / len) as f32;
                g.vertex(p[i] + from(left[i], up[i], hw, depth), n, [0.0, v]);
                g.vertex(p[i] + to(left[i], up[i], hw, depth), n, [1.0, v]);
            }
            g.grid(first, 1, p.len() - 1);
        }
    }
    g
}

/// a bevy mesh from sim-axis geometry
pub fn to_mesh(g: &Geometry) -> Mesh {
    let positions: Vec<[f32; 3]> = g
        .positions
        .iter()
        .map(|p| frames::position(*p).to_array())
        .collect();
    let normals: Vec<[f32; 3]> = g
        .normals
        .iter()
        .map(|n| frames::position(*n).normalize_or_zero().to_array())
        .collect();
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, g.uvs.clone())
    .with_inserted_indices(Indices::U32(g.indices.clone()))
}

/// the mesh of one part in the part's own frame; place it with
/// `part_transform`. paths with fewer than two points give an empty mesh
pub fn part_mesh(part: &VisualPart) -> Mesh {
    to_mesh(&geometry(&part.shape))
}

/// where a part sits in the bevy world
pub fn part_transform(part: &VisualPart) -> Transform {
    Transform::from_translation(frames::position(part.position))
        .with_rotation(frames::rotation(part.attitude))
}

/// how a part material is drawn (pure, so it's testable). colours are the
/// part's own: field elements keep their real colours
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Look {
    pub color: Rgba,
    pub roughness: f32,
    pub metallic: f32,
    pub reflectance: f32,
    /// blended (see-through) instead of opaque
    pub blend: bool,
    pub unlit: bool,
    pub double_sided: bool,
    pub texture: Option<PrintKind>,
    /// drawn in the training view only
    pub training_only: bool,
}

/// procedural textures some materials carry
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PrintKind {
    /// the printed grid of a programming mat
    MatPrint,
    /// netting: cords on transparent
    Net,
    /// a woven look for fabric and cloth
    Weave,
}

/// share of a marker's colour that shows (they're hints, not objects)
pub const MARKER_ALPHA: f32 = 0.3;
/// most a net shows of its colour between the cords
pub const NET_ALPHA: f32 = 0.35;

/// the look of a material with this colour. `print` asks for the
/// programming mat print on vinyl (the caller knows the element type)
pub fn look(material: PartMaterial, color: Rgba, print: bool) -> Look {
    let base = Look {
        color,
        roughness: 0.8,
        metallic: 0.0,
        reflectance: 0.3,
        blend: color[3] < 0.999,
        unlit: false,
        double_sided: false,
        texture: None,
        training_only: false,
    };
    match material {
        PartMaterial::Fabric => Look {
            roughness: 0.9,
            double_sided: true,
            texture: Some(PrintKind::Weave),
            ..base
        },
        PartMaterial::Plastic => Look {
            roughness: 0.45,
            reflectance: 0.4,
            double_sided: true,
            ..base
        },
        PartMaterial::Metal => Look {
            roughness: 0.35,
            metallic: 0.8,
            reflectance: 0.5,
            ..base
        },
        PartMaterial::Foam => Look {
            roughness: 1.0,
            reflectance: 0.15,
            ..base
        },
        // vinyl lies flat; glossy enough to read as printed plastic sheet,
        // rough enough not to wash out under the overhead light
        PartMaterial::Vinyl => Look {
            roughness: 0.5,
            reflectance: 0.35,
            texture: print.then_some(PrintKind::MatPrint),
            ..base
        },
        PartMaterial::Net => Look {
            color: [color[0], color[1], color[2], color[3].min(NET_ALPHA)],
            blend: true,
            unlit: true,
            double_sided: true,
            texture: Some(PrintKind::Net),
            ..base
        },
        PartMaterial::Wood => Look {
            roughness: 0.75,
            ..base
        },
        PartMaterial::Cloth => Look {
            roughness: 1.0,
            reflectance: 0.1,
            texture: Some(PrintKind::Weave),
            ..base
        },
        PartMaterial::Marker => Look {
            color: [color[0], color[1], color[2], color[3].min(MARKER_ALPHA)],
            blend: true,
            unlit: true,
            double_sided: true,
            training_only: true,
            ..base
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> V {
        V::new(x, y, z)
    }

    fn arch(r: f64, n: usize) -> Vec<V> {
        // half circle standing in the y-z plane, feet on the floor
        (0..=n)
            .map(|i| {
                let a = std::f64::consts::PI * i as f64 / n as f64;
                v(0.0, r * a.cos(), r * a.sin())
            })
            .collect()
    }

    fn every_shape() -> Vec<(&'static str, VisualShape)> {
        vec![
            (
                "cuboid",
                VisualShape::Cuboid {
                    half: v(0.5, 0.2, 0.1),
                },
            ),
            (
                "cylinder",
                VisualShape::Cylinder {
                    radius: 0.1,
                    half_height: 0.5,
                },
            ),
            (
                "torus",
                VisualShape::Torus {
                    major: 0.4,
                    minor: 0.02,
                },
            ),
            ("disc", VisualShape::Disc { radius: 0.3 }),
            (
                "annulus",
                VisualShape::Annulus {
                    inner: 0.1,
                    outer: 0.3,
                },
            ),
            ("sphere", VisualShape::Sphere { radius: 0.05 }),
            (
                "band",
                VisualShape::Band {
                    path: arch(1.2, 24),
                    width: 0.2,
                    thickness: 0.05,
                },
            ),
            (
                "tube",
                VisualShape::Tube {
                    path: vec![v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0)],
                    radius: 0.01,
                },
            ),
            (
                "channel",
                VisualShape::Channel {
                    path: vec![v(0.0, 0.0, 0.0), v(0.5, 0.0, 0.0), v(1.0, 0.3, 0.0)],
                    width: 0.1,
                    depth: 0.04,
                },
            ),
        ]
    }

    #[test]
    fn every_shape_gives_sane_triangles() {
        for (name, shape) in every_shape() {
            let g = geometry(&shape);
            let n = g.positions.len();
            assert!(!g.is_empty(), "{name}: no triangles");
            assert_eq!(g.indices.len() % 3, 0, "{name}");
            assert_eq!(g.normals.len(), n, "{name}");
            assert_eq!(g.uvs.len(), n, "{name}");
            assert!(
                g.indices.iter().all(|&i| (i as usize) < n),
                "{name}: index out of range"
            );
            for p in &g.positions {
                assert!(
                    p.x.is_finite() && p.y.is_finite() && p.z.is_finite(),
                    "{name}"
                );
            }
            for nn in &g.normals {
                assert!((nn.norm() - 1.0).abs() < 1e-9, "{name}: normal {nn:?}");
            }
            for uv in &g.uvs {
                assert!(
                    uv.iter().all(|c| (0.0..=1.0).contains(c)),
                    "{name}: uv {uv:?}"
                );
            }
            // every triangle faces the way its vertex normals point
            for t in g.indices.chunks(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| i as usize);
                let face = (g.positions[b] - g.positions[a]).cross(g.positions[c] - g.positions[a]);
                let mean = g.normals[a] + g.normals[b] + g.normals[c];
                assert!(face.dot(mean) >= -1e-12, "{name}: a triangle faces inward");
            }
            let mesh = to_mesh(&g);
            assert_eq!(mesh.count_vertices(), n, "{name}");
            assert_eq!(
                mesh.indices().map(Indices::len),
                Some(g.indices.len()),
                "{name}"
            );
        }
    }

    fn close(a: V, b: V) -> bool {
        (a - b).norm() < 1e-9
    }

    #[test]
    fn solids_have_their_sizes() {
        let (lo, hi) = geometry(&VisualShape::Cuboid {
            half: v(0.5, 0.2, 0.1),
        })
        .bounds();
        assert!(close(lo, v(-0.5, -0.2, -0.1)) && close(hi, v(0.5, 0.2, 0.1)));
        let (lo, hi) = geometry(&VisualShape::Cylinder {
            radius: 0.1,
            half_height: 0.5,
        })
        .bounds();
        assert!(close(hi, v(0.1, hi.y, 0.5)) && (lo.z + 0.5).abs() < 1e-12);
        assert!(hi.y <= 0.1 && hi.y > 0.099);
        let (lo, hi) = geometry(&VisualShape::Torus {
            major: 0.4,
            minor: 0.02,
        })
        .bounds();
        assert!((hi.x - 0.42).abs() < 1e-9 && (lo.x + 0.42).abs() < 1e-9);
        assert!((hi.z - 0.02).abs() < 1e-3 && (lo.z + 0.02).abs() < 1e-3);
        let g = geometry(&VisualShape::Sphere { radius: 0.05 });
        assert!(g.positions.iter().all(|p| (p.norm() - 0.05).abs() < 1e-12));
    }

    #[test]
    fn closed_solids_face_outward() {
        for shape in [
            VisualShape::Cuboid {
                half: v(0.5, 0.2, 0.1),
            },
            VisualShape::Cylinder {
                radius: 0.1,
                half_height: 0.5,
            },
            VisualShape::Sphere { radius: 0.3 },
        ] {
            let g = geometry(&shape);
            for t in g.indices.chunks(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| g.positions[i as usize]);
                let face = (b - a).cross(c - a);
                let centre = (a + b + c) / 3.0;
                assert!(face.dot(centre) >= -1e-12, "{shape:?}");
            }
        }
    }

    #[test]
    fn flat_shapes_are_flat_with_a_hole_where_asked() {
        let g = geometry(&VisualShape::Annulus {
            inner: 0.1,
            outer: 0.3,
        });
        assert!(g.positions.iter().all(|p| p.z == 0.0));
        for p in &g.positions {
            let r = p.x.hypot(p.y);
            assert!((0.1 - 1e-9..=0.3 + 1e-9).contains(&r), "{r}");
        }
        // both faces
        assert!(g.normals.iter().any(|n| n.z > 0.5) && g.normals.iter().any(|n| n.z < -0.5));
        let d = geometry(&VisualShape::Disc { radius: 0.3 });
        assert!(
            d.positions.iter().any(|p| p.norm() == 0.0),
            "a disc has its centre"
        );
    }

    #[test]
    fn a_band_lies_in_its_paths_plane_with_its_thickness_out_of_it() {
        // an arch in the y-z plane: the face points along x
        let path = arch(1.0, 32);
        assert!((path_plane_normal(&path).x.abs() - 1.0).abs() < 1e-9);
        let g = geometry(&VisualShape::Band {
            path,
            width: 0.2,
            thickness: 0.06,
        });
        let (lo, hi) = g.bounds();
        assert!((hi.x - 0.03).abs() < 1e-9 && (lo.x + 0.03).abs() < 1e-9);
        // outer edge at r + w/2, inner at r - w/2
        let rmax = g
            .positions
            .iter()
            .map(|p| p.y.hypot(p.z))
            .fold(0.0, f64::max);
        let rmin = g
            .positions
            .iter()
            .map(|p| p.y.hypot(p.z))
            .fold(9.0, f64::min);
        assert!(
            (rmax - 1.1).abs() < 1e-3 && (rmin - 0.9).abs() < 1e-2,
            "{rmin} {rmax}"
        );
        // a straight band lies flat on the floor
        let flat = geometry(&VisualShape::Band {
            path: vec![v(0.0, 0.0, 0.0), v(2.0, 0.0, 0.0)],
            width: 0.5,
            thickness: 0.01,
        });
        let (lo, hi) = flat.bounds();
        assert!((hi.y - 0.25).abs() < 1e-9 && (hi.z - 0.005).abs() < 1e-9 && lo.x == 0.0);
    }

    #[test]
    fn a_tube_follows_its_path_at_its_radius() {
        let path = vec![v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0)];
        let g = geometry(&VisualShape::Tube {
            path: path.clone(),
            radius: 0.02,
        });
        let seg_dist = |p: V, a: V, b: V| {
            let d = b - a;
            let t = ((p - a).dot(d) / d.dot(d)).clamp(0.0, 1.0);
            (p - (a + d * t)).norm()
        };
        for p in &g.positions {
            let d = path
                .windows(2)
                .map(|w| seg_dist(*p, w[0], w[1]))
                .fold(f64::INFINITY, f64::min);
            // the mitred corner ring sits a little further out
            assert!(d <= 0.02 * 1.5 + 1e-9, "{d}");
        }
        // a closed loop has no caps: every vertex is on the surface
        let ring: Vec<V> = (0..=16)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / 16.0;
                v(a.cos(), a.sin(), 0.5)
            })
            .collect();
        let g = geometry(&VisualShape::Tube {
            path: ring,
            radius: 0.01,
        });
        assert!(
            g.positions
                .iter()
                .all(|p| (p.x.hypot(p.y) - 1.0).abs() < 0.0101)
        );
    }

    #[test]
    fn a_channel_is_open_on_top() {
        let g = geometry(&VisualShape::Channel {
            path: vec![v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0)],
            width: 0.1,
            depth: 0.04,
        });
        let (lo, hi) = g.bounds();
        assert!(close(lo, v(0.0, -0.05, 0.0)) && close(hi, v(1.0, 0.05, 0.04)));
        // nothing spans the top: no triangle has all its corners at the rim
        for t in g.indices.chunks(3) {
            assert!(
                !t.iter()
                    .all(|&i| (g.positions[i as usize].z - 0.04).abs() < 1e-9),
                "a lid"
            );
        }
        // a ramp tilts the channel with it
        let ramp = geometry(&VisualShape::Channel {
            path: vec![v(0.0, 0.0, 0.0), v(1.0, 0.0, 1.0)],
            width: 0.1,
            depth: 0.04,
        });
        assert!(
            ramp.bounds().0.x < -0.02,
            "the walls lean back with the ramp"
        );
    }

    #[test]
    fn degenerate_paths_give_nothing() {
        for shape in [
            VisualShape::Band {
                path: vec![v(1.0, 0.0, 0.0)],
                width: 0.1,
                thickness: 0.1,
            },
            VisualShape::Tube {
                path: vec![v(1.0, 0.0, 0.0), v(1.0, 0.0, 0.0)],
                radius: 0.1,
            },
            VisualShape::Channel {
                path: vec![],
                width: 0.1,
                depth: 0.1,
            },
        ] {
            assert!(geometry(&shape).is_empty(), "{shape:?}");
        }
    }

    #[test]
    fn placed_parts_merge_into_one_geometry() {
        let a = geometry(&VisualShape::Cuboid {
            half: v(0.5, 0.5, 0.5),
        });
        let turn = sim_core::Quat::from_axis_angle(v(0.0, 0.0, 1.0), std::f64::consts::FRAC_PI_2);
        let b = a.placed(v(10.0, 0.0, 0.0), turn);
        let (lo, hi) = b.bounds();
        assert!(close(lo, v(9.5, -0.5, -0.5)) && close(hi, v(10.5, 0.5, 0.5)));
        // the +x face's normal now points along +y
        let i = a.normals.iter().position(|n| n.x > 0.9).unwrap();
        assert!(close(b.normals[i], v(0.0, 1.0, 0.0)));
        let mut m = a.clone();
        m.append(&b);
        assert_eq!(m.positions.len(), 2 * a.positions.len());
        assert_eq!(m.indices.len(), 2 * a.indices.len());
        assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len()));
        assert_eq!(
            m.indices[a.indices.len()],
            a.indices[0] + a.positions.len() as u32
        );
    }

    #[test]
    fn meshes_use_bevys_axes() {
        // a box long along sim x is long along bevy z
        let mesh = to_mesh(&geometry(&VisualShape::Cuboid {
            half: v(1.0, 0.1, 0.2),
        }));
        let Some(bevy::mesh::VertexAttributeValues::Float32x3(p)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("positions")
        };
        let max = |i: usize| p.iter().map(|q| q[i]).fold(f32::MIN, f32::max);
        assert!((max(2) - 1.0).abs() < 1e-6 && (max(0) - 0.1).abs() < 1e-6);
        assert!((max(1) - 0.2).abs() < 1e-6);
    }

    #[test]
    fn looks_follow_the_material() {
        let red = [0.8, 0.1, 0.1, 1.0];
        let net = look(PartMaterial::Net, [0.1, 0.1, 0.1, 1.0], false);
        assert!(net.blend && net.color[3] <= NET_ALPHA && net.texture == Some(PrintKind::Net));
        let marker = look(PartMaterial::Marker, red, false);
        assert!(marker.blend && marker.training_only && marker.color[3] <= MARKER_ALPHA);
        assert!(look(PartMaterial::Metal, red, false).metallic > 0.5);
        assert_eq!(
            look(PartMaterial::Vinyl, red, true).texture,
            Some(PrintKind::MatPrint)
        );
        assert_eq!(look(PartMaterial::Vinyl, red, false).texture, None);
        for m in [
            PartMaterial::Fabric,
            PartMaterial::Plastic,
            PartMaterial::Metal,
            PartMaterial::Foam,
            PartMaterial::Vinyl,
            PartMaterial::Wood,
            PartMaterial::Cloth,
        ] {
            let l = look(m, red, false);
            assert!(!l.blend && !l.training_only, "{m:?}");
            // real colours, and never a mirror under the overhead light
            assert_eq!(&l.color[..3], &red[..3]);
            assert!(l.roughness >= 0.3, "{m:?}");
        }
        // a translucent colour asks for blending whatever the material
        assert!(look(PartMaterial::Plastic, [1.0, 1.0, 1.0, 0.5], false).blend);
    }
}
