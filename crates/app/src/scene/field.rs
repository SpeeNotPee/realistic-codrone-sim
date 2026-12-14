//! where the field is in the sim frame: the official perimeter or a course's
//! field, its pilot station's eye, and where the gym goes around it. pure,
//! tested; the cameras, the grid and the room read it (`ActiveField`).
//!
//! the scene file's field has its origin at the drone's start; a course has
//! its own origin (`meta.frame`). the gym keeps its place relative to the
//! field: it moves by `room_offset` so it sits around the course's field the
//! way it sits around the scene file's.

use super::layout::Scene;
use bevy::prelude::*;
use courses::{LoadedCourse, StationKind};

/// a field without a perimeter (the solo field) is framed by its elements
/// plus this margin, m (assumed: room for a drone flying round the outer
/// elements in the cameras' framing)
pub const OPEN_FIELD_MARGIN_M: f64 = 0.6;

#[derive(Resource, Debug, Clone, PartialEq)]
pub struct ActiveField {
    /// the field along x and y, sim frame, m
    pub x: (f64, f64),
    pub y: (f64, f64),
    /// the main pilot station's eye on the floor (x, y)
    pub eye_xy: [f64; 2],
    /// the course's eye height, None = the scene file's
    pub eye_height: Option<f64>,
    /// how far the gym moves from where the scene file puts it, sim x, y
    pub room_offset: [f64; 2],
    /// a course's field (false: the scene file's)
    pub from_course: bool,
}

impl ActiveField {
    /// the scene file's field (no course loaded)
    pub fn from_scene(s: &Scene) -> ActiveField {
        let eye = s.pilot_eye(None);
        ActiveField {
            x: s.field_x_range(),
            y: s.field_y_range(),
            eye_xy: [eye[0], eye[1]],
            eye_height: None,
            room_offset: [0.0, 0.0],
            from_course: false,
        }
    }

    /// a course's field: its perimeter, or the extent of its elements and
    /// starts when it has none. `points` are extra floor points that must be
    /// inside (the drawn parts' positions)
    pub fn from_course(s: &Scene, course: &LoadedCourse, points: &[[f64; 2]]) -> ActiveField {
        let c = &course.course;
        let u = c.meta.units;
        let len = |v: f64| u.length_si(v);
        let (x, y) = match &c.field.perimeter {
            Some(p) => {
                // a turned perimeter is framed by its bounding box
                let (hx, hy) = (len(p.size[0]) / 2.0, len(p.size[1]) / 2.0);
                let yaw = u.angle_si(p.yaw);
                let (ex, ey) = (
                    hx * yaw.cos().abs() + hy * yaw.sin().abs(),
                    hx * yaw.sin().abs() + hy * yaw.cos().abs(),
                );
                let (cx, cy) = (len(p.center[0]), len(p.center[1]));
                ((cx - ex, cx + ex), (cy - ey, cy + ey))
            }
            None => {
                let mut all: Vec<[f64; 2]> = points.to_vec();
                all.extend(c.elements.iter().map(|e| [len(e.pose.x), len(e.pose.y)]));
                all.extend(c.start.iter().map(|st| [len(st.pose.x), len(st.pose.y)]));
                if all.is_empty() {
                    all.push([0.0, 0.0]);
                }
                let m = OPEN_FIELD_MARGIN_M;
                let fold = |i: usize| {
                    all.iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                            (lo.min(p[i]), hi.max(p[i]))
                        })
                };
                let (x, y) = (fold(0), fold(1));
                ((x.0 - m, x.1 + m), (y.0 - m, y.1 + m))
            }
        };
        let pilot = c
            .field
            .stations
            .iter()
            .find(|st| st.kind == StationKind::Pilot);
        let (eye_xy, eye_height) = match pilot {
            Some(st) => (
                [len(st.center[0]), len(st.center[1])],
                st.eye_height.map(len),
            ),
            // no station: behind the near edge, in line with the first start
            None => {
                let sy = c
                    .start
                    .first()
                    .map_or((y.0 + y.1) / 2.0, |st| len(st.pose.y));
                ([x.0 - s.station_depth / 2.0, sy], None)
            }
        };
        // the scene file's field centre lands on this field's centre
        let (sx, sy) = s.field_centre();
        let centre = ((x.0 + x.1) / 2.0, (y.0 + y.1) / 2.0);
        ActiveField {
            x,
            y,
            eye_xy,
            eye_height,
            room_offset: [centre.0 - sx, centre.1 - sy],
            from_course: true,
        }
    }

    /// a course's field, framed with its drawn parts (see `from_course`)
    pub fn for_course(s: &Scene, course: &LoadedCourse) -> ActiveField {
        let points: Vec<[f64; 2]> = crate::course::scene::course_parts(course)
            .iter()
            .map(|p| [p.position.x, p.position.y])
            .collect();
        ActiveField::from_course(s, course, &points)
    }

    pub fn centre(&self) -> (f64, f64) {
        ((self.x.0 + self.x.1) / 2.0, (self.y.0 + self.y.1) / 2.0)
    }

    /// the longer side, m
    pub fn extent(&self) -> f64 {
        (self.x.1 - self.x.0).max(self.y.1 - self.y.0)
    }

    /// the pilot's eye (sim frame). eye height: the pilot's own setting,
    /// else the course's station, else the scene file's
    pub fn pilot_eye(&self, s: &Scene, pilot_eye_height: Option<f64>) -> [f64; 3] {
        let h = pilot_eye_height.or(self.eye_height).unwrap_or(s.eye_height);
        [self.eye_xy[0], self.eye_xy[1], h]
    }

    /// does the gym (moved by the offset) hold the field and the eye, with
    /// the bleachers clear of the field
    pub fn fits_gym(&self, s: &Scene) -> bool {
        let (gx0, gx1) = s.gym_x_range();
        let (gy0, gy1) = s.gym_y_range();
        let [ox, oy] = self.room_offset;
        let stands = f64::from(s.bleacher_rows) * s.bleacher_row_depth;
        let inside =
            |x: f64, y: f64| x > gx0 + ox && x < gx1 + ox && y > gy0 + oy && y < gy1 + oy - stands;
        inside(self.x.0, self.y.0)
            && inside(self.x.1, self.y.1)
            && inside(self.eye_xy[0], self.eye_xy[1])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::layout::FREE_FLIGHT_TOML;

    fn scene() -> Scene {
        Scene::from_toml(FREE_FLIGHT_TOML).unwrap()
    }

    fn course(json: &str) -> LoadedCourse {
        let course: courses::Course = serde_json::from_str(json).unwrap();
        LoadedCourse {
            course,
            rules: None,
            library: courses::ElementLibrary::parse(
                r#"{"format":1,"units":{"length":"in","angle":"deg"}}"#,
            )
            .unwrap(),
            path: None,
        }
    }

    const NETTED: &str = r#"{
        "format": 1,
        "meta": { "name": "t", "kind": "custom", "version": "1", "units": { "length": "in", "angle": "deg" } },
        "field": {
            "perimeter": { "size": [240, 240], "center": [0, 0] },
            "net": { "height": 120, "ir_hit_probability": 0.1 },
            "stations": [ { "id": "pilot", "kind": "pilot", "center": [-150, 10], "size": [36, 96], "eye_height": 62 } ]
        },
        "start": [ { "drone": 1, "pose": { "x": -100, "y": 0 } } ]
    }"#;

    #[test]
    fn the_scene_files_field_is_the_default() {
        let s = scene();
        let f = ActiveField::from_scene(&s);
        assert_eq!(f.x, s.field_x_range());
        assert_eq!(f.room_offset, [0.0, 0.0]);
        assert_eq!(f.pilot_eye(&s, None), s.pilot_eye(None));
        assert!(f.fits_gym(&s));
    }

    #[test]
    fn a_netted_course_is_framed_by_its_perimeter_and_eyed_from_its_station() {
        let s = scene();
        let f = ActiveField::from_course(&s, &course(NETTED), &[]);
        let half = 120.0 * 0.0254;
        assert!((f.x.0 + half).abs() < 1e-9 && (f.y.1 - half).abs() < 1e-9);
        let eye = f.pilot_eye(&s, None);
        assert!((eye[0] + 150.0 * 0.0254).abs() < 1e-9 && (eye[1] - 0.254).abs() < 1e-9);
        assert!((eye[2] - 62.0 * 0.0254).abs() < 1e-9);
        // the pilot's own eye height wins over the course's
        assert_eq!(f.pilot_eye(&s, Some(1.7))[2], 1.7);
        // the gym moved so its field centre is this field's centre
        let (sx, sy) = s.field_centre();
        assert!((f.room_offset[0] + sx).abs() < 1e-9 && (f.room_offset[1] + sy).abs() < 1e-9);
        assert!(f.fits_gym(&s));
        assert!((f.extent() - 2.0 * half).abs() < 1e-9);
    }

    #[test]
    fn an_open_field_is_framed_by_its_elements_and_starts() {
        let s = scene();
        let json = r#"{
            "format": 1,
            "meta": { "name": "t", "kind": "drill", "version": "1", "units": { "length": "m", "angle": "deg" } },
            "field": {},
            "elements": [ { "id": "a", "type": "pillar", "pose": { "x": 3, "y": -1 } } ],
            "start": [ { "drone": 1, "pose": { "x": 0, "y": 0 } } ]
        }"#;
        let f = ActiveField::from_course(&s, &course(json), &[[1.0, 2.0]]);
        let m = OPEN_FIELD_MARGIN_M;
        assert!((f.x.0 + m).abs() < 1e-9 && (f.x.1 - 3.0 - m).abs() < 1e-9);
        assert!((f.y.0 + 1.0 + m).abs() < 1e-9 && (f.y.1 - 2.0 - m).abs() < 1e-9);
        // no pilot station: behind the near edge in line with the start
        let eye = f.pilot_eye(&s, None);
        assert!(eye[0] < f.x.0 && eye[1] == 0.0 && eye[2] == s.eye_height);
    }
}
