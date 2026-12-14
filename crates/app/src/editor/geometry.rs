//! plane geometry of the editor in the course's units: grid and angle
//! snapping, track paths and their connectors, element footprints for
//! picking and outlines. pure, no bevy

use std::f64::consts::{PI, TAU};

/// a point and a heading on the floor (course units, yaw in radians)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame2 {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Frame2 {
    pub fn new(x: f64, y: f64, yaw: f64) -> Frame2 {
        Frame2 { x, y, yaw }
    }

    /// a point given in this frame, in the parent's frame
    pub fn apply(&self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [self.x + c * p[0] - s * p[1], self.y + s * p[0] + c * p[1]]
    }

    /// a parent point in this frame
    pub fn inverse_apply(&self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        let (dx, dy) = (p[0] - self.x, p[1] - self.y);
        [c * dx + s * dy, -s * dx + c * dy]
    }

    /// `child` given in this frame, in the parent's frame
    pub fn compose(&self, child: Frame2) -> Frame2 {
        let [x, y] = self.apply([child.x, child.y]);
        Frame2::new(x, y, wrap_rad(self.yaw + child.yaw))
    }
}

/// nearest multiple of `step` (no snapping for a step <= 0)
pub fn snap(v: f64, step: f64) -> f64 {
    if step > 0.0 && step.is_finite() {
        let s = (v / step).round() * step;
        // keep -0 out of the files
        if s == 0.0 { 0.0 } else { s }
    } else {
        v
    }
}

/// an angle into (-half turn, half turn], `full` = one turn in the same unit
pub fn wrap_angle(a: f64, full: f64) -> f64 {
    let half = full / 2.0;
    let w = (a + half).rem_euclid(full) - half;
    if w <= -half + 1e-12 { w + full } else { w }
}

pub fn wrap_rad(a: f64) -> f64 {
    wrap_angle(a, TAU)
}

/// snap to `step` and wrap, both in the course's angle unit
pub fn snap_angle(a: f64, step: f64, full: f64) -> f64 {
    let w = wrap_angle(snap(a, step), full);
    // clean float noise off snapped values (89.99999 -> 90)
    if step > 0.0 { snap(w, step) } else { w }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Piece {
    Straight,
    Turn45,
    /// gone from the v1.2 layout, still a piece the library knows
    Turn90,
    Turn180,
}

impl Piece {
    /// the turn's angle, rad
    fn angle(self) -> f64 {
        match self {
            Piece::Straight => 0.0,
            Piece::Turn45 => PI / 4.0,
            Piece::Turn90 => PI / 2.0,
            Piece::Turn180 => PI,
        }
    }
}

/// one track segment: the piece and, for turns, which way it turns
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment {
    pub piece: Piece,
    pub left: bool,
}

impl Segment {
    /// from a segments entry `{piece, color, side}`; unknown pieces are None
    pub fn from_json(v: &super::json::Value) -> Option<Segment> {
        let piece = match v.get("piece")?.as_str()? {
            "straight" => Piece::Straight,
            "turn45" => Piece::Turn45,
            "turn90" => Piece::Turn90,
            "turn180" => Piece::Turn180,
            _ => return None,
        };
        let left = v.get("side").and_then(|s| s.as_str()) != Some("right");
        Some(Segment { piece, left })
    }
}

/// points along a track's centre line in its own frame (start at the
/// origin heading +x) and the frame at its far end. turns are arcs of
/// `turn_radius` on the centre line
pub fn track_path(
    segments: &[Segment],
    piece_length: f64,
    turn_radius: f64,
) -> (Vec<[f64; 2]>, Frame2) {
    let mut at = Frame2::new(0.0, 0.0, 0.0);
    let mut points = vec![[0.0, 0.0]];
    for seg in segments {
        match seg.piece {
            Piece::Straight => {
                at = at.compose(Frame2::new(piece_length, 0.0, 0.0));
                points.push([at.x, at.y]);
            }
            turn => {
                let angle = turn.angle();
                let s = if seg.left { 1.0 } else { -1.0 };
                // about one point per 15 degrees
                let steps = ((angle / (PI / 12.0)).round() as u32).max(2);
                let start = at;
                for i in 1..=steps {
                    let t = angle * f64::from(i) / f64::from(steps);
                    // arc around the centre (0, s r) in the start frame
                    let local = Frame2::new(
                        turn_radius * t.sin(),
                        s * turn_radius * (1.0 - t.cos()),
                        s * t,
                    );
                    at = start.compose(local);
                    points.push([at.x, at.y]);
                }
            }
        }
    }
    (points, at)
}

/// what an element covers on the floor, in its own frame
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Rect {
        hx: f64,
        hy: f64,
    },
    Circle {
        r: f64,
    },
    /// equilateral triangle around its centroid, one corner on +x
    Triangle {
        r: f64,
    },
    /// a strip along a polyline (tracks)
    Path {
        points: Vec<[f64; 2]>,
        half_width: f64,
    },
}

impl Shape {
    /// floor area, to prefer the smaller of two overlapping hits
    pub fn area(&self) -> f64 {
        match self {
            Shape::Rect { hx, hy } => 4.0 * hx * hy,
            Shape::Circle { r } => PI * r * r,
            Shape::Triangle { r } => 3.0 * 3f64.sqrt() / 4.0 * r * r,
            Shape::Path { points, half_width } => {
                let len: f64 = points.windows(2).map(|w| dist(w[0], w[1])).sum();
                len * 2.0 * half_width
            }
        }
    }

    /// is a point (in the shape's frame) inside
    pub fn contains(&self, p: [f64; 2]) -> bool {
        match self {
            Shape::Rect { hx, hy } => p[0].abs() <= *hx && p[1].abs() <= *hy,
            Shape::Circle { r } => p[0].hypot(p[1]) <= *r,
            Shape::Triangle { r } => {
                let c = triangle(*r);
                (0..3).all(|i| {
                    let (a, b) = (c[i], c[(i + 1) % 3]);
                    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0.0
                })
            }
            Shape::Path { points, half_width } => points
                .windows(2)
                .any(|w| segment_distance(p, w[0], w[1]) <= *half_width),
        }
    }

    /// a closed outline (or the centre line for paths), in the shape's frame
    pub fn outline(&self) -> Vec<[f64; 2]> {
        match self {
            Shape::Rect { hx, hy } => vec![
                [*hx, *hy],
                [-*hx, *hy],
                [-*hx, -*hy],
                [*hx, -*hy],
                [*hx, *hy],
            ],
            Shape::Circle { r } => (0..=32)
                .map(|i| {
                    let a = TAU * f64::from(i) / 32.0;
                    [r * a.cos(), r * a.sin()]
                })
                .collect(),
            Shape::Triangle { r } => {
                let c = triangle(*r);
                vec![c[0], c[1], c[2], c[0]]
            }
            Shape::Path { points, .. } => points.clone(),
        }
    }
}

fn triangle(r: f64) -> [[f64; 2]; 3] {
    let corner = |a: f64| [r * a.cos(), r * a.sin()];
    [corner(0.0), corner(TAU / 3.0), corner(2.0 * TAU / 3.0)]
}

pub fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    dist(p, [a[0] + t * dx, a[1] + t * dy])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn grid_and_angle_snapping() {
        assert_eq!(snap(7.4, 6.0), 6.0);
        assert_eq!(snap(9.1, 6.0), 12.0);
        assert_eq!(snap(-2.9, 6.0), 0.0);
        assert!(snap(-2.9, 6.0).is_sign_positive());
        assert_eq!(snap(7.4, 0.0), 7.4);
        assert_eq!(snap_angle(52.0, 15.0, 360.0), 45.0);
        assert_eq!(snap_angle(200.0, 45.0, 360.0), 180.0);
        assert_eq!(snap_angle(220.0, 45.0, 360.0), -135.0);
        assert_eq!(snap_angle(181.0, 90.0, 360.0), 180.0);
        assert_eq!(snap_angle(-180.0, 90.0, 360.0), 180.0);
        assert_eq!(wrap_angle(370.0, 360.0), 10.0);
        assert!(close(wrap_rad(3.0 * PI), PI));
    }

    #[test]
    fn frames_compose_and_invert() {
        let f = Frame2::new(10.0, 5.0, PI / 2.0);
        let p = f.apply([2.0, 0.0]);
        assert!(close(p[0], 10.0) && close(p[1], 7.0));
        let back = f.inverse_apply(p);
        assert!(close(back[0], 2.0) && close(back[1], 0.0));
        let g = f.compose(Frame2::new(1.0, 0.0, PI / 2.0));
        assert!(close(g.x, 10.0) && close(g.y, 6.0) && close(g.yaw, PI));
    }

    #[test]
    fn track_paths_end_where_the_pieces_say() {
        let s = |piece, left| Segment { piece, left };
        let (pts, end) = track_path(&[s(Piece::Straight, true); 2], 12.0, 10.0);
        assert_eq!(pts.len(), 3);
        assert!(close(end.x, 24.0) && close(end.y, 0.0) && close(end.yaw, 0.0));
        // a left u-turn of radius 10 comes back 20 to the left, heading -x
        let (_, end) = track_path(&[s(Piece::Turn180, true)], 12.0, 10.0);
        assert!(close(end.x, 0.0) && close(end.y, 20.0) && close(end.yaw.abs(), PI));
        // two right 45s make a right 90
        let (_, end) = track_path(&[s(Piece::Turn45, false); 2], 12.0, 10.0);
        assert!(close(end.x, 10.0) && close(end.y, -10.0) && close(end.yaw, -PI / 2.0));
        let (_, e90) = track_path(&[s(Piece::Turn90, false)], 12.0, 10.0);
        assert!(close(e90.x, end.x) && close(e90.y, end.y) && close(e90.yaw, end.yaw));
    }

    #[test]
    fn shapes_contain_and_measure() {
        let r = Shape::Rect { hx: 2.0, hy: 1.0 };
        assert!(r.contains([1.9, -0.9]) && !r.contains([2.1, 0.0]));
        assert_eq!(r.area(), 8.0);
        let c = Shape::Circle { r: 1.0 };
        assert!(c.contains([0.6, 0.6]) && !c.contains([0.8, 0.8]));
        let t = Shape::Triangle { r: 10.0 };
        assert!(t.contains([0.0, 0.0]) && t.contains([9.0, 0.0]) && !t.contains([-6.0, 0.0]));
        let p = Shape::Path {
            points: vec![[0.0, 0.0], [10.0, 0.0]],
            half_width: 1.0,
        };
        assert!(p.contains([5.0, 0.9]) && !p.contains([5.0, 1.1]) && !p.contains([11.5, 0.0]));
        assert_eq!(p.area(), 20.0);
        assert_eq!(r.outline().len(), 5);
    }
}
