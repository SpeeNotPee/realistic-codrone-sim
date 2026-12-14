//! track paths: the centreline of a track built from its pieces (straights
//! and turns), walked by arc length s from the loading zone end (s = 0) to
//! the goal end. the first piece is lifted at its start by the loading
//! raise (an unconnected piece under it, manual 1.5.3 "loading zone"), so
//! it slopes down to the floor over its length.

use super::{TrackColor, TrackPiece, TrackSetup, TurnSide};
use crate::math::Vec3;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq)]
struct PathPiece {
    s0: f64,
    len: f64,
    start: [f64; 2],
    heading: f64,
    /// signed, left turns positive, 1/m (0 for a straight)
    curvature: f64,
    color: TrackColor,
}

impl PathPiece {
    fn point(&self, d: f64) -> ([f64; 2], f64) {
        let h = self.heading;
        let k = self.curvature;
        if k == 0.0 {
            (
                [self.start[0] + d * h.cos(), self.start[1] + d * h.sin()],
                h,
            )
        } else {
            let h1 = h + k * d;
            (
                [
                    self.start[0] + (h1.sin() - h.sin()) / k,
                    self.start[1] - (h1.cos() - h.cos()) / k,
                ],
                h1,
            )
        }
    }

    /// arc length along this piece of the closest point to (x, y), and the
    /// signed left offset
    fn project(&self, x: f64, y: f64) -> (f64, f64) {
        if self.curvature == 0.0 {
            let (c, s) = (self.heading.cos(), self.heading.sin());
            let dx = x - self.start[0];
            let dy = y - self.start[1];
            let d = (dx * c + dy * s).clamp(0.0, self.len);
            let ([px, py], _) = self.point(d);
            let off = -(x - px) * s + (y - py) * c;
            (d, off)
        } else {
            let k = self.curvature;
            let r = 1.0 / k.abs();
            let side = k.signum();
            // centre of the turn, to the left for left turns
            let cx = self.start[0] - side * r * self.heading.sin();
            let cy = self.start[1] + side * r * self.heading.cos();
            let a0 = (self.start[1] - cy).atan2(self.start[0] - cx);
            let a = (y - cy).atan2(x - cx);
            // swept angle from the start in the turn's direction
            let mut swept = side * (a - a0);
            swept = swept.rem_euclid(2.0 * PI);
            let total = self.len / r;
            if swept > total {
                // past the end or before the start: nearer end
                let before = 2.0 * PI - swept;
                swept = if swept - total < before { total } else { 0.0 };
            }
            let d = swept * r;
            let dist = ((x - cx).powi(2) + (y - cy).powi(2)).sqrt();
            // left offset: for a left turn the centre is left, so being
            // nearer the centre is to the left
            let off = side * (r - dist);
            let ([px, py], _) = self.point(d);
            let on = ((x - px).powi(2) + (y - py).powi(2)).sqrt();
            (
                d,
                if on > off.abs() + 1e-9 {
                    off.signum() * on
                } else {
                    off
                },
            )
        }
    }
}

/// the ball's fit in the channel: how far sideways it can go and how much it
/// rises before it rolls over a rim
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelFit {
    /// ball centre above the track's base line when centred, m
    pub rest: f64,
    /// sideways travel of the centre to the rim, m
    pub escape: f64,
    /// rise of the centre at the rim, m
    pub rise: f64,
    /// rim height above the track's base line
    pub rim: f64,
}

impl ChannelFit {
    /// a circular channel through the rims and the bottom (width w, depth d)
    /// holding a ball of radius r; `base` = plastic under the channel
    pub fn new(width: f64, depth: f64, radius: f64, base: f64) -> ChannelFit {
        let w = width.max(1e-3);
        let d = depth.max(1e-4);
        let half = 0.5 * w;
        let rc = (half * half + d * d) / (2.0 * d);
        if radius < rc {
            // the ball sits in the bottom and rolls up the curved wall
            let rho = rc - radius;
            let sin_rim = (half / rc).min(1.0);
            let cos_rim = (1.0 - sin_rim * sin_rim).sqrt();
            ChannelFit {
                rest: base + radius,
                escape: rho * sin_rim,
                rise: rho * (1.0 - cos_rim),
                rim: base + d,
            }
        } else if radius > half {
            // the ball bridges the channel, resting on both rims; it rocks
            // over one rim to leave
            let up = (radius * radius - half * half).sqrt();
            ChannelFit {
                rest: base + d + up,
                escape: half,
                rise: radius - up,
                rim: base + d,
            }
        } else {
            // ball narrower than the channel but flatter than its curve:
            // sits on the bottom, the wall stops it at the rim
            ChannelFit {
                rest: base + radius,
                escape: half - radius * 0.5,
                rise: d,
                rim: base + d,
            }
        }
    }

    /// centre height above the base line at sideways offset y
    pub fn height(&self, y: f64) -> f64 {
        let k = y / self.escape;
        self.rest + self.rise * k * k
    }

    /// d height / dy
    pub fn slope(&self, y: f64) -> f64 {
        2.0 * self.rise * y / (self.escape * self.escape)
    }
}

/// a track's centreline in the world
#[derive(Clone, Debug, PartialEq)]
pub struct TrackPath {
    pieces: Vec<PathPiece>,
    length: f64,
    base_z: f64,
    raise: f64,
    raise_len: f64,
    pub width: f64,
    pub depth: f64,
}

impl TrackPath {
    pub fn new(t: &TrackSetup) -> TrackPath {
        let mut pieces = Vec::with_capacity(t.segments.len());
        let mut s = 0.0;
        let mut at = [t.start.x, t.start.y];
        let mut heading = t.yaw;
        let r = t.turn_radius.max(1e-3);
        for seg in &t.segments {
            let (len, curvature) = match seg.piece {
                TrackPiece::Straight => (t.piece_length.max(0.0), 0.0),
                turn => {
                    let angle = match turn {
                        TrackPiece::Turn45 => PI / 4.0,
                        TrackPiece::Turn90 => PI / 2.0,
                        _ => PI,
                    };
                    let k = match seg.side {
                        TurnSide::Left => 1.0 / r,
                        TurnSide::Right => -1.0 / r,
                    };
                    (angle * r, k)
                }
            };
            let p = PathPiece {
                s0: s,
                len,
                start: at,
                heading,
                curvature,
                color: seg.color,
            };
            let (end, h) = p.point(len);
            at = end;
            heading = h;
            s += len;
            pieces.push(p);
        }
        let raise_len = pieces.first().map(|p| p.len).unwrap_or(0.0);
        TrackPath {
            pieces,
            length: s,
            base_z: t.start.z,
            raise: t.loading_raise.max(0.0),
            raise_len,
            width: t.channel_width,
            depth: t.channel_depth,
        }
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    /// length of the loading zone (the first, raised piece)
    pub fn loading_length(&self) -> f64 {
        self.raise_len
    }

    fn piece(&self, s: f64) -> &PathPiece {
        let i = self.pieces.partition_point(|p| p.s0 <= s);
        &self.pieces[i.saturating_sub(1).min(self.pieces.len() - 1)]
    }

    /// floor point (x, y) and heading at arc length s. past the ends the
    /// path carries on straight
    pub fn at(&self, s: f64) -> (Vec3, f64) {
        if self.pieces.is_empty() {
            return (Vec3::new(0.0, 0.0, self.base_z), 0.0);
        }
        let p = self.piece(s);
        let d = s - p.s0;
        let ([x, y], h) = if d > p.len {
            let ([x, y], h) = p.point(p.len);
            ([x + (d - p.len) * h.cos(), y + (d - p.len) * h.sin()], h)
        } else if d < 0.0 {
            let ([x, y], h) = p.point(0.0);
            ([x + d * h.cos(), y + d * h.sin()], h)
        } else {
            p.point(d)
        };
        (Vec3::new(x, y, self.base_z), h)
    }

    /// signed curvature at s (left turns positive)
    pub fn curvature(&self, s: f64) -> f64 {
        if self.pieces.is_empty() || s < 0.0 || s > self.length {
            return 0.0;
        }
        self.piece(s).curvature
    }

    /// height of the channel's base line above the floor at s (the loading
    /// zone slope), and its slope dz/ds
    pub fn base(&self, s: f64) -> (f64, f64) {
        if self.raise > 0.0 && self.raise_len > 0.0 && s < self.raise_len {
            let k = self.raise / self.raise_len;
            (
                self.base_z + self.raise - k * s.max(0.0),
                if s < 0.0 { 0.0 } else { -k },
            )
        } else {
            (self.base_z, 0.0)
        }
    }

    pub fn color(&self, s: f64) -> Option<TrackColor> {
        if self.pieces.is_empty() || s < 0.0 || s > self.length {
            return None;
        }
        Some(self.piece(s).color)
    }

    /// start of the first piece of this colour
    pub fn first(&self, color: TrackColor) -> Option<f64> {
        self.pieces.iter().find(|p| p.color == color).map(|p| p.s0)
    }

    /// the closest centreline point to (x, y): arc length, signed left
    /// offset and distance
    pub fn project(&self, x: f64, y: f64) -> Option<(f64, f64, f64)> {
        let mut best: Option<(f64, f64, f64)> = None;
        for p in &self.pieces {
            let (d, off) = p.project(x, y);
            let ([px, py], _) = p.point(d);
            let dist = ((x - px).powi(2) + (y - py).powi(2)).sqrt();
            if best.is_none_or(|b| dist < b.2) {
                best = Some((p.s0 + d, off, dist));
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pieces::TrackSegment;

    fn seg(piece: TrackPiece, side: TurnSide) -> TrackSegment {
        TrackSegment {
            piece,
            color: TrackColor::Green,
            side,
        }
    }

    fn track(segments: Vec<TrackSegment>) -> TrackPath {
        TrackPath::new(&TrackSetup {
            id: "t".into(),
            start: Vec3::new(1.0, 2.0, 0.0),
            yaw: 0.0,
            segments,
            piece_length: 0.3,
            turn_radius: 0.1,
            channel_width: 0.04,
            channel_depth: 0.012,
            loading_raise: 0.015,
        })
    }

    #[test]
    fn straights_and_turns_add_up() {
        use TrackPiece::*;
        let t = track(vec![
            seg(Straight, TurnSide::Left),
            seg(Turn180, TurnSide::Left),
            seg(Straight, TurnSide::Left),
        ]);
        let half = PI * 0.1;
        assert!((t.length() - (0.6 + half)).abs() < 1e-12);
        let (p, h) = t.at(0.3 + half);
        // a left u-turn of radius 0.1 ends 0.2 to the left, heading back
        assert!(
            (p.x - 1.3).abs() < 1e-9 && (p.y - 2.2).abs() < 1e-9,
            "{p:?}"
        );
        assert!((h - PI).abs() < 1e-9);
        let (end, _) = t.at(t.length());
        assert!((end.x - 1.0).abs() < 1e-9 && (end.y - 2.2).abs() < 1e-9);
        assert!(t.curvature(0.35) > 0.0 && t.curvature(0.1) == 0.0);
        // right 45 then a straight goes down and right
        let r = track(vec![
            seg(Turn45, TurnSide::Right),
            seg(Straight, TurnSide::Left),
        ]);
        let (e, h) = r.at(r.length());
        assert!((h + PI / 4.0).abs() < 1e-9);
        assert!(e.y < 2.0 && e.x > 1.0);
    }

    #[test]
    fn projection_finds_arc_length_and_side() {
        use TrackPiece::*;
        let t = track(vec![
            seg(Straight, TurnSide::Left),
            seg(Turn90, TurnSide::Left),
            seg(Straight, TurnSide::Left),
        ]);
        for s in [0.05, 0.2, 0.33, 0.4, 0.5, 0.7] {
            let (p, h) = t.at(s);
            for off in [-0.01, 0.0, 0.015] {
                let q = p + Vec3::new(-h.sin(), h.cos(), 0.0) * off;
                let (ps, poff, dist) = t.project(q.x, q.y).unwrap();
                assert!((ps - s).abs() < 1e-9, "s {s} -> {ps}");
                assert!((poff - off).abs() < 1e-9, "off {off} -> {poff}");
                assert!((dist - off.abs()).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn the_loading_zone_slopes_down_over_the_first_piece() {
        use TrackPiece::*;
        let t = track(vec![
            seg(Straight, TurnSide::Left),
            seg(Straight, TurnSide::Left),
        ]);
        assert_eq!(t.base(0.0), (0.015, -0.05));
        let (z, k) = t.base(0.15);
        assert!((z - 0.0075).abs() < 1e-12 && k == -0.05);
        assert_eq!(t.base(0.3), (0.0, 0.0));
        assert_eq!(t.base(0.5), (0.0, 0.0));
    }

    #[test]
    fn a_ball_wider_than_the_channel_rides_on_the_rims() {
        // 41.9 mm ball, 38 mm wide 12.7 mm deep channel
        let r = 0.04191 / 2.0;
        let f = ChannelFit::new(0.038, 0.0127, r, 0.002);
        assert!((f.escape - 0.019).abs() < 1e-12);
        let up = (r * r - 0.019f64 * 0.019).sqrt();
        assert!((f.rest - (0.002 + 0.0127 + up)).abs() < 1e-12);
        assert!((f.rise - (r - up)).abs() < 1e-12);
        // a deep round channel holds it in the bottom
        let g = ChannelFit::new(0.06, 0.02, r, 0.0);
        assert_eq!(g.rest, r);
        assert!(g.escape > 0.0 && g.rise > 0.0 && g.rise < 0.02);
        assert!((g.height(g.escape) - (g.rest + g.rise)).abs() < 1e-12);
    }
}
