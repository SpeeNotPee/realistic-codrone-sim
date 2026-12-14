//! the editing model: a course being edited, the operations on it as plain
//! functions (place, move, rotate, duplicate, delete, params and colours,
//! stations and starts, ids), grid / angle / track connector snapping and
//! an undo stack. pure: no bevy, no files. the ui calls `EditorDoc::edit`
//! with one of the `ops` functions

use super::adapter;
use super::geometry::{self, Frame2, Segment, Shape};
use super::json::Value;
use super::params::{self, Scale};
use courses::scoring::Rules;
use courses::{
    Course, Element, ElementLibrary, LoadedCourse, Pose, RulesRef, Source, Start, Station,
    StationKind,
};
use std::path::{Path, PathBuf};

/// undo steps kept
const UNDO_DEPTH: usize = 200;

/// snapping, all in the open course's units (angles in its angle unit)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snap {
    /// grid size, 0 = off
    pub grid: f64,
    /// angle step, 0 = off
    pub angle: f64,
    /// a track's start snaps to another track's free end (and its end to a
    /// free start) within this distance, 0 = off
    pub connector: f64,
}

impl Snap {
    pub const OFF: Snap = Snap {
        grid: 0.0,
        angle: 0.0,
        connector: 0.0,
    };
}

/// what's selected: an element, a station or a start spot (by index)
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Sel {
    Element(usize),
    Station(usize),
    Start(usize),
}

#[derive(Clone, Debug, PartialEq)]
struct State {
    course: Course,
    rules: Option<Rules>,
}

/// a course open in the editor
#[derive(Clone, Debug)]
pub struct EditorDoc {
    pub course: Course,
    /// the rules in effect: inline, or read from the referenced file
    pub rules: Option<Rules>,
    pub library: ElementLibrary,
    /// the file it was opened from or last saved to
    pub path: Option<PathBuf>,
    saved: State,
    /// the file's bytes as opened or last saved
    saved_text: Option<String>,
    undo: Vec<State>,
    redo: Vec<State>,
    /// a drag in progress: all its moves are one undo step
    gesture: bool,
    /// new from a template, never written anywhere
    untitled: bool,
    /// counts changes (edits, undo, redo), for whoever caches derived data
    revision: u64,
}

impl EditorDoc {
    pub fn new(loaded: LoadedCourse, path: Option<PathBuf>, text: Option<String>) -> EditorDoc {
        let saved = State {
            course: loaded.course.clone(),
            rules: loaded.rules.clone(),
        };
        EditorDoc {
            course: loaded.course,
            rules: loaded.rules,
            library: loaded.library,
            path,
            saved,
            saved_text: text,
            undo: Vec::new(),
            redo: Vec::new(),
            gesture: false,
            untitled: false,
            revision: 0,
        }
    }

    /// open course file text (`path` = where it lives, for the rules file)
    pub fn open_text(
        text: &str,
        path: Option<&Path>,
        library: &ElementLibrary,
    ) -> Result<EditorDoc, String> {
        let base = path.and_then(Path::parent);
        let loaded = adapter::parse_course(text, base, library)?;
        Ok(EditorDoc::new(
            loaded,
            path.map(Path::to_path_buf),
            Some(text.to_string()),
        ))
    }

    pub fn open(path: &Path, library: &ElementLibrary) -> Result<EditorDoc, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        EditorDoc::open_text(&text, Some(path), library)
    }

    /// a new, unsaved course
    pub fn untitled(course: Course, library: &ElementLibrary) -> EditorDoc {
        let rules = match &course.rules {
            Some(RulesRef::Inline(r)) => Some((**r).clone()),
            _ => None,
        };
        let mut doc = EditorDoc::new(
            LoadedCourse {
                course,
                rules,
                library: library.clone(),
                path: None,
            },
            None,
            None,
        );
        doc.untitled = true;
        doc
    }

    /// the course as the loader would hand it out (for validate, visuals,
    /// the sim)
    pub fn loaded(&self) -> LoadedCourse {
        LoadedCourse {
            course: self.course.clone(),
            rules: self.rules.clone(),
            library: self.library.clone(),
            path: self.path.clone(),
        }
    }

    pub fn scale(&self) -> Scale {
        Scale::of(&self.course, &self.library)
    }

    fn state(&self) -> State {
        State {
            course: self.course.clone(),
            rules: self.rules.clone(),
        }
    }

    fn restore(&mut self, s: State) {
        self.course = s.course;
        self.rules = s.rules;
    }

    /// changes so far (edits, undo, redo): derived data older than this is stale
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// edited since opened or saved
    pub fn dirty(&self) -> bool {
        self.untitled || self.course != self.saved.course || self.rules != self.saved.rules
    }

    /// the rules changed and live in their own file
    pub fn rules_file_dirty(&self) -> bool {
        matches!(self.course.rules, Some(RulesRef::Path(_))) && self.rules != self.saved.rules
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// run one operation as one undo step. a failed operation leaves the
    /// course as it was, and one that changes nothing leaves no step
    pub fn edit<R>(
        &mut self,
        f: impl FnOnce(&mut Course, &ElementLibrary) -> Result<R, String>,
    ) -> Result<R, String> {
        let before = self.state();
        let out = f(&mut self.course, &self.library);
        match out {
            Err(e) => {
                self.restore(before);
                Err(e)
            }
            Ok(r) => {
                if self.state() != before {
                    self.revision += 1;
                    if !self.gesture {
                        self.push_undo(before);
                    }
                }
                Ok(r)
            }
        }
    }

    fn push_undo(&mut self, s: State) {
        self.undo.push(s);
        if self.undo.len() > UNDO_DEPTH {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    /// start a drag: the edits until `end_gesture` are one undo step
    pub fn begin_gesture(&mut self) {
        if !self.gesture {
            let s = self.state();
            self.push_undo(s);
            self.gesture = true;
        }
    }

    pub fn end_gesture(&mut self) {
        if self.gesture {
            self.gesture = false;
            // a click without a move leaves no step
            if self.undo.last().is_some_and(|s| *s == self.state()) {
                self.undo.pop();
            }
        }
    }

    pub fn undo(&mut self) -> bool {
        self.end_gesture();
        let Some(s) = self.undo.pop() else {
            return false;
        };
        let now = self.state();
        self.redo.push(now);
        self.restore(s);
        self.revision += 1;
        true
    }

    pub fn redo(&mut self) -> bool {
        let Some(s) = self.redo.pop() else {
            return false;
        };
        let now = self.state();
        self.undo.push(now);
        self.restore(s);
        self.revision += 1;
        true
    }

    /// replace the rules (inline ones stay inline, a rules file is written
    /// on save)
    pub fn set_rules(&mut self, rules: Rules) {
        let before = self.state();
        if let Some(RulesRef::Inline(r)) = &mut self.course.rules {
            **r = rules.clone();
        } else if self.course.rules.is_none() {
            self.course.rules = Some(RulesRef::Inline(Box::new(rules.clone())));
        }
        self.rules = Some(rules);
        if self.state() != before {
            self.revision += 1;
            if !self.gesture {
                self.push_undo(before);
            }
        }
    }

    /// switch where the rules come from: a rules file (a path relative to
    /// the course file, with the rules read from it), inline, or none. one
    /// undo step
    pub fn set_rules_ref(&mut self, r: Option<RulesRef>, rules: Option<Rules>) {
        let before = self.state();
        self.course.rules = r;
        self.rules = rules;
        if self.state() != before {
            self.revision += 1;
            if !self.gesture {
                self.push_undo(before);
            }
        }
    }

    /// where the referenced rules file is, if the rules live in one
    pub fn rules_file(&self) -> Option<PathBuf> {
        match &self.course.rules {
            Some(RulesRef::Path(p)) => Some(match self.path.as_ref().and_then(|c| c.parent()) {
                Some(dir) => dir.join(p),
                None => PathBuf::from(p),
            }),
            _ => None,
        }
    }

    /// the course file's text to save to `target`. unedited and in the same
    /// place it's the bytes as opened; otherwise the canonical json, with a
    /// relative rules path rebased to the new folder (or the rules embedded)
    pub fn save_plan(&self, target: &Path, embed_rules: bool) -> SavePlan {
        let same_place = self.path.as_deref() == Some(target);
        if same_place
            && !self.dirty()
            && let Some(text) = &self.saved_text
        {
            return SavePlan {
                course: self.course.clone(),
                text: text.clone(),
                rules_file: None,
            };
        }
        let mut course = self.course.clone();
        let mut rules_file = None;
        if let Some(RulesRef::Path(rel)) = &self.course.rules {
            let old = self.rules_file().unwrap_or_else(|| PathBuf::from(rel));
            if embed_rules {
                if let Some(r) = &self.rules {
                    course.rules = Some(RulesRef::Inline(Box::new(r.clone())));
                }
            } else {
                if !same_place {
                    let dir = target.parent().unwrap_or(Path::new(""));
                    course.rules = Some(RulesRef::Path(relative_path(&old, dir)));
                }
                if self.rules_file_dirty()
                    && let Some(r) = &self.rules
                {
                    rules_file = Some((old, adapter::rules_to_json(r)));
                }
            }
        }
        let text = adapter::course_to_json(&LoadedCourse {
            course: course.clone(),
            rules: self.rules.clone(),
            library: self.library.clone(),
            path: Some(target.to_path_buf()),
        });
        SavePlan {
            course,
            text,
            rules_file,
        }
    }

    /// after the plan's files were written
    pub fn saved_as(&mut self, target: &Path, plan: SavePlan) {
        self.course = plan.course;
        self.path = Some(target.to_path_buf());
        self.saved = self.state();
        self.saved_text = Some(plan.text);
        self.untitled = false;
    }

    /// write the course (and an edited rules file) to `target`
    pub fn save(&mut self, target: &Path, embed_rules: bool) -> Result<(), String> {
        let plan = self.save_plan(target, embed_rules);
        if let Some(dir) = target.parent()
            && !dir.as_os_str().is_empty()
        {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        if let Some((p, text)) = &plan.rules_file {
            std::fs::write(p, text).map_err(|e| format!("{}: {e}", p.display()))?;
        }
        std::fs::write(target, &plan.text).map_err(|e| format!("{}: {e}", target.display()))?;
        self.saved_as(target, plan);
        Ok(())
    }
}

/// what a save writes
#[derive(Clone, Debug, PartialEq)]
pub struct SavePlan {
    /// the course as saved (rules path rebased or embedded)
    pub course: Course,
    pub text: String,
    /// an edited rules file: where and what
    pub rules_file: Option<(PathBuf, String)>,
}

/// `to` relative to the folder `from_dir`, with `/` separators; absolute
/// when they share no root (another drive)
pub fn relative_path(to: &Path, from_dir: &Path) -> String {
    let abs = |p: &Path| {
        if p.is_absolute() {
            p.to_path_buf()
        } else {
            std::env::current_dir().unwrap_or_default().join(p)
        }
    };
    // lexical: `.` dropped, `..` folds into the part before it
    let norm = |p: PathBuf| -> Vec<std::ffi::OsString> {
        let mut out: Vec<std::ffi::OsString> = Vec::new();
        for c in p.components() {
            match c {
                std::path::Component::CurDir => {}
                std::path::Component::ParentDir
                    if out.len() > 1 && out.last().is_some_and(|l| l != "..") =>
                {
                    out.pop();
                }
                c => out.push(c.as_os_str().to_os_string()),
            }
        }
        out
    };
    let (to, from) = (norm(abs(to)), norm(abs(from_dir)));
    if to.first() != from.first() {
        return to
            .iter()
            .collect::<PathBuf>()
            .to_string_lossy()
            .replace('\\', "/");
    }
    let common = to.iter().zip(&from).take_while(|(a, b)| a == b).count();
    let mut parts: Vec<String> = vec!["..".into(); from.len() - common];
    parts.extend(
        to[common..]
            .iter()
            .map(|c| c.to_string_lossy().into_owned()),
    );
    parts.join("/")
}

/// what a validation problem's `at` points to ("elements[3] (arch_red)...",
/// "start[0]", "field.stations[1]")
pub fn problem_target(at: &str) -> Option<Sel> {
    let index = |key: &str| -> Option<usize> {
        let i = at.find(key)? + key.len();
        let rest = &at[i..];
        let end = rest.find(']')?;
        rest[..end].trim().parse().ok()
    };
    if let Some(i) = index("elements[") {
        return Some(Sel::Element(i));
    }
    if let Some(i) = index("stations[") {
        return Some(Sel::Station(i));
    }
    index("start[").map(Sel::Start)
}

/// `<base>_<n>` with the smallest n >= `first` nobody uses (`base` itself
/// when `first` is 0 and it's free)
pub fn unique_id(taken: impl Fn(&str) -> bool, base: &str, first: u32) -> String {
    if first == 0 && !taken(base) {
        return base.to_string();
    }
    (first.max(1)..)
        .map(|n| format!("{base}_{n}"))
        .find(|id| !taken(id))
        .expect("some suffix is free")
}

/// an id without its `_<n>` suffix: "track_2" -> "track", "arch_red" -> "arch_red"
pub fn id_base(id: &str) -> &str {
    match id.rsplit_once('_') {
        Some((base, n))
            if !base.is_empty() && !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) =>
        {
            base
        }
        _ => id,
    }
}

/// ids are referenced by rules as `<id>.<trigger>`: no dots, no spaces
pub fn check_id(id: &str) -> Result<(), String> {
    if id.is_empty() {
        return Err("an id can't be empty".into());
    }
    if id
        .chars()
        .any(|c| c == '.' || c.is_whitespace() || c == '"')
    {
        return Err(format!("{id:?}: an id can't hold dots, quotes or spaces"));
    }
    Ok(())
}

/// the floor footprint of an element in its own frame, course units
pub fn element_shape(course: &Course, lib: &ElementLibrary, el: &Element) -> Shape {
    let p = |name: &str| params::resolved_f64(course, lib, el, name).filter(|v| *v > 0.0);
    let first = |names: &[&str]| names.iter().find_map(|n| p(n));
    let scale_m = course.meta.units.length.metres();
    // something pickable when a type gives no size: 6 in across
    let min = 0.0762 / scale_m;
    let rect = |hx: Option<f64>, hy: Option<f64>| Shape::Rect {
        hx: hx.unwrap_or(min).max(min / 2.0),
        hy: hy.unwrap_or(min).max(min / 2.0),
    };
    let circle = |d: Option<f64>| Shape::Circle {
        r: d.map_or(min, |d| d / 2.0).max(min / 2.0),
    };
    let half = |v: Option<f64>| v.map(|v| v / 2.0);
    match el.kind.as_str() {
        "arch_gate" => rect(
            half(first(&["foot_span", "band_depth"])),
            half(first(&["outer_width", "inner_width"])),
        ),
        "keyhole_gate" => rect(
            half(first(&["stand_depth"]).or(p("outer_diameter").map(|d| d * 0.25))),
            half(p("outer_diameter")),
        ),
        "spiral" => {
            let rings = params::resolved(course, lib, el, "rings");
            let r = rings
                .as_ref()
                .and_then(Value::as_array)
                .map(|rs| {
                    rs.iter()
                        .map(|r| {
                            let g = |k: &str| r.get(k).and_then(Value::as_f64).unwrap_or(0.0);
                            g("outer_diameter") / 2.0 + g("offset_x").hypot(g("offset_y"))
                        })
                        .fold(0.0, f64::max)
                })
                .filter(|r| *r > 0.0);
            circle(r.map(|r| r * 2.0))
        }
        "cube" => {
            let w = p("width");
            rect(half(w), half(w))
        }
        "landing_pad" => circle(p("outer_diameter")),
        "programming_mat" | "color_card" => rect(half(p("length")), half(p("width"))),
        "tunnel" => {
            let vertical = params::resolved(course, lib, el, "axis")
                .and_then(|v| v.as_str().map(str::to_string))
                .is_none_or(|a| a == "vertical");
            if vertical {
                circle(p("diameter"))
            } else {
                rect(half(p("length")), half(p("diameter")))
            }
        }
        "pillar" | "ball" => circle(p("diameter")),
        "goal" => Shape::Triangle {
            r: p("side_length").map_or(min, |s| s / 3f64.sqrt()),
        },
        "low_switch" | "high_switch" => rect(half(p("plate_length")), half(p("plate_width"))),
        "block" => rect(half(p("length")), half(p("width"))),
        "bean_bag" => {
            let s = p("size");
            rect(half(s), half(s))
        }
        "zone" => rect(half(p("size_x")), half(p("size_y"))),
        "wall" => rect(half(p("thickness")), half(p("width"))),
        "blackout_curtain" => rect(Some(min / 2.0), half(p("width"))),
        "track" => match track_local(course, lib, el) {
            Some((points, _)) => Shape::Path {
                points,
                half_width: p("channel_width").map_or(min / 2.0, |w| w / 2.0),
            },
            None => circle(None),
        },
        _ => rect(
            half(first(&[
                "length",
                "size_x",
                "outer_width",
                "width",
                "diameter",
                "outer_diameter",
                "size",
            ])),
            half(first(&[
                "width",
                "size_y",
                "outer_width",
                "length",
                "diameter",
                "outer_diameter",
                "size",
            ])),
        ),
    }
}

/// a pose as a floor frame (yaw in radians)
pub fn pose_frame(course: &Course, pose: &Pose) -> Frame2 {
    Frame2::new(pose.x, pose.y, course.meta.units.angle_si(pose.yaw))
}

/// a track's centre line in its own frame and the frame at its far end
pub fn track_local(
    course: &Course,
    lib: &ElementLibrary,
    el: &Element,
) -> Option<(Vec<[f64; 2]>, Frame2)> {
    if el.kind != "track" {
        return None;
    }
    let segs: Vec<Segment> = params::resolved(course, lib, el, "segments")?
        .as_array()?
        .iter()
        .filter_map(Segment::from_json)
        .collect();
    let len = params::resolved_f64(course, lib, el, "piece_length")?;
    let radius = params::resolved_f64(course, lib, el, "turn_radius").unwrap_or(len);
    Some(geometry::track_path(&segs, len, radius))
}

/// a track's start and end frames on the floor
pub fn track_ends(course: &Course, lib: &ElementLibrary, el: &Element) -> Option<(Frame2, Frame2)> {
    let (_, end) = track_local(course, lib, el)?;
    let start = pose_frame(course, &el.pose);
    Some((start, start.compose(end)))
}

/// where a track should go when its start (at `want`) comes near another
/// track's free end, or its end near another's free start: the pose that
/// joins them, aligned. None when nothing is within `radius`
pub fn connector_snap(
    course: &Course,
    lib: &ElementLibrary,
    moving: usize,
    want: Frame2,
    radius: f64,
) -> Option<Frame2> {
    if radius <= 0.0 {
        return None;
    }
    let me = course.elements.get(moving)?;
    let (_, rel_end) = track_local(course, lib, me)?;
    let ends: Vec<(usize, Frame2, Frame2)> = course
        .elements
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != moving)
        .filter_map(|(i, e)| track_ends(course, lib, e).map(|(s, t)| (i, s, t)))
        .collect();
    let eps = 1e-6 * radius.max(1.0);
    let joined = |p: Frame2, q: Frame2| geometry::dist([p.x, p.y], [q.x, q.y]) < eps;
    let my_end = want.compose(rel_end);
    let mut best: Option<(f64, Frame2)> = None;
    let mut consider = |d: f64, pose: Frame2| {
        if d <= radius && best.is_none_or(|(b, _)| d < b) {
            best = Some((d, pose));
        }
    };
    for &(j, start, end) in &ends {
        // my start onto j's end, if no other track starts there
        if !ends.iter().any(|&(k, s, _)| k != j && joined(s, end)) {
            consider(geometry::dist([want.x, want.y], [end.x, end.y]), end);
        }
        // my end onto j's start, if no other track ends there
        if !ends.iter().any(|&(k, _, t)| k != j && joined(t, start)) {
            let yaw = geometry::wrap_rad(start.yaw - rel_end.yaw);
            let back = Frame2::new(0.0, 0.0, yaw).apply([rel_end.x, rel_end.y]);
            let pose = Frame2::new(start.x - back[0], start.y - back[1], yaw);
            consider(
                geometry::dist([my_end.x, my_end.y], [start.x, start.y]),
                pose,
            );
        }
    }
    best.map(|(_, f)| f)
}

/// the element, station or start under a floor point (course units): the
/// one with the smallest footprint wins, stations and starts before
/// elements
pub fn pick(course: &Course, lib: &ElementLibrary, at: [f64; 2]) -> Option<Sel> {
    fn take(best: &mut Option<(f64, Sel)>, area: f64, s: Sel) {
        if best.is_none_or(|(a, _)| area < a) {
            *best = Some((area, s));
        }
    }
    let mut best: Option<(f64, Sel)> = None;
    let scale_m = course.meta.units.length.metres();
    let marker = 0.12 / scale_m;
    for (i, st) in course.start.iter().enumerate() {
        if geometry::dist(at, [st.pose.x, st.pose.y]) <= marker {
            take(&mut best, 0.0, Sel::Start(i));
        }
    }
    for (i, st) in course.field.stations.iter().enumerate() {
        let f = Frame2::new(
            st.center[0],
            st.center[1],
            course.meta.units.angle_si(st.yaw),
        );
        let shape = Shape::Rect {
            hx: st.size[0] / 2.0,
            hy: st.size[1] / 2.0,
        };
        if shape.contains(f.inverse_apply(at)) {
            take(&mut best, 0.0, Sel::Station(i));
        }
    }
    if best.is_some() {
        return best.map(|(_, s)| s);
    }
    for (i, el) in course.elements.iter().enumerate() {
        let shape = element_shape(course, lib, el);
        if shape.contains(pose_frame(course, &el.pose).inverse_apply(at)) {
            take(&mut best, shape.area(), Sel::Element(i));
        }
    }
    best.map(|(_, s)| s)
}

/// the operations. each takes the course (and the library) and either
/// changes it or says why not
pub mod ops {
    use super::*;

    fn element(course: &mut Course, i: usize) -> Result<&mut Element, String> {
        course
            .elements
            .get_mut(i)
            .ok_or_else(|| format!("no element {i}"))
    }

    fn grid(p: [f64; 2], snap: &Snap) -> [f64; 2] {
        [
            geometry::snap(p[0], snap.grid),
            geometry::snap(p[1], snap.grid),
        ]
    }

    fn full(course: &Course) -> f64 {
        params::full_turn(course.meta.units.angle)
    }

    /// a new element of a library type at a floor point
    pub fn place(
        course: &mut Course,
        lib: &ElementLibrary,
        kind: &str,
        at: [f64; 2],
        yaw: f64,
        snap: &Snap,
    ) -> Result<usize, String> {
        if !lib.types.contains_key(kind) {
            return Err(format!("the library has no element type {kind:?}"));
        }
        let id = unique_id(|id| course.elements.iter().any(|e| e.id == id), kind, 1);
        let [x, y] = grid(at, snap);
        let yaw = geometry::snap_angle(yaw, snap.angle, full(course));
        course.elements.push(Element {
            id,
            kind: kind.to_string(),
            pose: Pose { x, y, z: 0.0, yaw },
            params: Default::default(),
            source: None,
            cite: Vec::new(),
            note: None,
        });
        let i = course.elements.len() - 1;
        if let Some(f) = connector_snap(
            course,
            lib,
            i,
            pose_frame(course, &course.elements[i].pose),
            snap.connector,
        ) {
            set_frame(course, i, f);
        }
        Ok(i)
    }

    fn set_frame(course: &mut Course, i: usize, f: Frame2) {
        let yaw = f.yaw / course.meta.units.angle.radians();
        let full = full(course);
        let e = &mut course.elements[i];
        e.pose.x = f.x;
        e.pose.y = f.y;
        e.pose.yaw = geometry::wrap_angle(yaw, full);
    }

    /// move an element's origin to a floor point: on the grid, or onto a
    /// track connector when one is near
    pub fn move_element(
        course: &mut Course,
        lib: &ElementLibrary,
        i: usize,
        to: [f64; 2],
        snap: &Snap,
    ) -> Result<(), String> {
        let yaw = element(course, i)?.pose.yaw;
        let want = Frame2::new(to[0], to[1], course.meta.units.angle_si(yaw));
        if let Some(f) = connector_snap(course, lib, i, want, snap.connector) {
            set_frame(course, i, f);
            return Ok(());
        }
        let [x, y] = grid(to, snap);
        let e = element(course, i)?;
        e.pose.x = x;
        e.pose.y = y;
        Ok(())
    }

    /// turn an element to `yaw` (course angle unit), snapped to the step
    pub fn rotate_element(
        course: &mut Course,
        i: usize,
        yaw: f64,
        snap: &Snap,
    ) -> Result<(), String> {
        let full = full(course);
        element(course, i)?.pose.yaw = geometry::snap_angle(yaw, snap.angle, full);
        Ok(())
    }

    /// a copy with a new id. a track's copy joins the original's end,
    /// anything else lands one offset along +x and +y
    pub fn duplicate(
        course: &mut Course,
        lib: &ElementLibrary,
        i: usize,
        offset: f64,
        snap: &Snap,
    ) -> Result<usize, String> {
        let src = course
            .elements
            .get(i)
            .ok_or_else(|| format!("no element {i}"))?
            .clone();
        let mut copy = src.clone();
        copy.id = unique_id(
            |id| course.elements.iter().any(|e| e.id == id),
            id_base(&src.id),
            2,
        );
        let end = track_ends(course, lib, &src).map(|(_, end)| end);
        match end {
            Some(end) => {
                copy.pose.x = end.x;
                copy.pose.y = end.y;
                copy.pose.yaw =
                    geometry::wrap_angle(end.yaw / course.meta.units.angle.radians(), full(course));
            }
            None => {
                let [x, y] = grid([src.pose.x + offset, src.pose.y + offset], snap);
                copy.pose.x = x;
                copy.pose.y = y;
            }
        }
        course.elements.push(copy);
        Ok(course.elements.len() - 1)
    }

    pub fn delete(course: &mut Course, sel: Sel) -> Result<(), String> {
        match sel {
            Sel::Element(i) if i < course.elements.len() => {
                course.elements.remove(i);
            }
            Sel::Station(i) if i < course.field.stations.len() => {
                course.field.stations.remove(i);
            }
            Sel::Start(i) if i < course.start.len() => {
                course.start.remove(i);
            }
            _ => return Err(format!("nothing to delete at {sel:?}")),
        }
        Ok(())
    }

    /// set a parameter (course units), checked against the library
    pub fn set_param(
        course: &mut Course,
        lib: &ElementLibrary,
        i: usize,
        name: &str,
        value: Value,
    ) -> Result<(), String> {
        let kind = element(course, i)?.kind.clone();
        let spec = params::spec(lib, &kind, name)
            .ok_or_else(|| format!("{kind} has no parameter {name:?}"))?;
        let v = params::check(name, spec, &value, Scale::of(course, lib))?;
        element(course, i)?.params.insert(name.to_string(), v);
        Ok(())
    }

    /// back to the library's default
    pub fn reset_param(course: &mut Course, i: usize, name: &str) -> Result<(), String> {
        element(course, i)?.params.remove(name);
        Ok(())
    }

    /// set the element's colour parameter (color, plate_color, ...)
    pub fn set_color(
        course: &mut Course,
        lib: &ElementLibrary,
        i: usize,
        color: &str,
    ) -> Result<(), String> {
        let kind = element(course, i)?.kind.clone();
        let name = lib
            .types
            .get(&kind)
            .and_then(params::color_param)
            .ok_or_else(|| format!("{kind} has no colour"))?
            .to_string();
        set_param(course, lib, i, &name, super::super::json::string(color))
    }

    pub fn rename_element(course: &mut Course, i: usize, id: &str) -> Result<(), String> {
        check_id(id)?;
        if course
            .elements
            .iter()
            .enumerate()
            .any(|(j, e)| j != i && e.id == id)
        {
            return Err(format!("another element is already called {id:?}"));
        }
        element(course, i)?.id = id.to_string();
        Ok(())
    }

    pub fn rename_station(course: &mut Course, i: usize, id: &str) -> Result<(), String> {
        check_id(id)?;
        if course
            .field
            .stations
            .iter()
            .enumerate()
            .any(|(j, s)| j != i && s.id == id)
        {
            return Err(format!("another station is already called {id:?}"));
        }
        course
            .field
            .stations
            .get_mut(i)
            .ok_or("no such station")?
            .id = id.to_string();
        Ok(())
    }

    /// default station sizes (assumed, see `add_station`), m
    const PILOT_SIZE_M: [f64; 2] = [0.9144, 2.4384];
    const LOADING_SIZE_M: [f64; 2] = [0.6096, 0.6096];
    const EYE_HEIGHT_M: f64 = 1.6;

    pub fn add_station(course: &mut Course, kind: StationKind, at: [f64; 2], snap: &Snap) -> usize {
        let base = match kind {
            StationKind::Pilot => "pilot",
            StationKind::Observer => "observer",
            StationKind::Loading => "loading",
        };
        let m = course.meta.units.length.metres();
        let size_m = if kind == StationKind::Loading {
            LOADING_SIZE_M
        } else {
            PILOT_SIZE_M
        };
        let [x, y] = grid(at, snap);
        course.field.stations.push(Station {
            id: unique_id(|id| course.field.stations.iter().any(|s| s.id == id), base, 0),
            kind,
            center: [x, y],
            size: [size_m[0] / m, size_m[1] / m],
            yaw: 0.0,
            eye_height: (kind == StationKind::Pilot).then_some(EYE_HEIGHT_M / m),
            team: None,
            supply: None,
            serves: Vec::new(),
            source: Some(Source::Assumed),
            cite: Vec::new(),
            note: Some(
                "placed in the course editor: 3' x 8' (loading 2' x 2'), eye height 1.6 m are the editor's defaults"
                    .into(),
            ),
        });
        course.field.stations.len() - 1
    }

    /// a start spot for the next drone number
    pub fn add_start(course: &mut Course, at: [f64; 2], snap: &Snap) -> usize {
        let drone = course.start.iter().map(|s| s.drone).max().unwrap_or(0) + 1;
        let [x, y] = grid(at, snap);
        course.start.push(Start {
            drone,
            pose: Pose {
                x,
                y,
                z: 0.0,
                yaw: 0.0,
            },
            battery: None,
            source: None,
            cite: Vec::new(),
            note: None,
        });
        course.start.len() - 1
    }

    /// where a selection is and which way it faces (course units)
    pub fn pose_of(course: &Course, sel: Sel) -> Option<([f64; 2], f64)> {
        match sel {
            Sel::Element(i) => course
                .elements
                .get(i)
                .map(|e| ([e.pose.x, e.pose.y], e.pose.yaw)),
            Sel::Station(i) => course.field.stations.get(i).map(|s| (s.center, s.yaw)),
            Sel::Start(i) => course
                .start
                .get(i)
                .map(|s| ([s.pose.x, s.pose.y], s.pose.yaw)),
        }
    }

    /// move anything selectable (elements snap to connectors too)
    pub fn move_to(
        course: &mut Course,
        lib: &ElementLibrary,
        sel: Sel,
        to: [f64; 2],
        snap: &Snap,
    ) -> Result<(), String> {
        match sel {
            Sel::Element(i) => move_element(course, lib, i, to, snap),
            Sel::Station(i) => {
                let p = grid(to, snap);
                course
                    .field
                    .stations
                    .get_mut(i)
                    .ok_or("no such station")?
                    .center = p;
                Ok(())
            }
            Sel::Start(i) => {
                let [x, y] = grid(to, snap);
                let s = course.start.get_mut(i).ok_or("no such start")?;
                s.pose.x = x;
                s.pose.y = y;
                Ok(())
            }
        }
    }

    pub fn rotate_to(course: &mut Course, sel: Sel, yaw: f64, snap: &Snap) -> Result<(), String> {
        if let Sel::Element(i) = sel {
            return rotate_element(course, i, yaw, snap);
        }
        let yaw = geometry::snap_angle(yaw, snap.angle, full(course));
        match sel {
            Sel::Element(_) => {}
            Sel::Station(i) => {
                course
                    .field
                    .stations
                    .get_mut(i)
                    .ok_or("no such station")?
                    .yaw = yaw
            }
            Sel::Start(i) => course.start.get_mut(i).ok_or("no such start")?.pose.yaw = yaw,
        }
        Ok(())
    }

    /// turn by `delta` from where it faces now
    pub fn rotate_by(course: &mut Course, sel: Sel, delta: f64, snap: &Snap) -> Result<(), String> {
        let (_, yaw) = pose_of(course, sel).ok_or("nothing selected")?;
        rotate_to(course, sel, yaw + delta, snap)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::ops::*;
    use super::*;
    use crate::editor::json;

    pub const LIBRARY: &str = r#"{
      "format": 1,
      "units": { "length": "in", "angle": "deg" },
      "types": {
        "arch_gate": { "label": "Arch gate", "kit": "field", "params": {
          "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
          "outer_width": { "kind": "length", "default": 102, "min": 12, "max": 200 },
          "foot_span": { "kind": "length", "default": 24 } } },
        "landing_pad": { "label": "Landing pad", "kit": "field", "params": {
          "color": { "kind": "choice", "choices": ["red", "blue"], "default": "blue" },
          "outer_diameter": { "kind": "length", "default": 30 } } },
        "programming_mat": { "label": "Mat", "kit": "field", "params": {
          "length": { "kind": "length", "default": 48 },
          "width": { "kind": "length", "default": 24 } } },
        "track": { "label": "Track", "kit": "game", "params": {
          "segments": { "kind": "list", "default": [ { "piece": "straight", "color": "green" },
                                                      { "piece": "straight", "color": "yellow" } ] },
          "piece_length": { "kind": "length", "default": 12 },
          "turn_radius": { "kind": "length", "default": 18 },
          "channel_width": { "kind": "length", "default": 4 } } }
      }
    }"#;

    pub const COURSE: &str = r#"{
      "format": 1,
      "meta": { "name": "Test field", "kind": "custom", "version": "1.0.0",
                "units": { "length": "in", "angle": "deg" } },
      "field": {
        "perimeter": { "size": [240, 240] },
        "stations": [ { "id": "pilot", "kind": "pilot", "center": [-150, 0], "size": [36, 96], "eye_height": 62 } ]
      },
      "elements": [
        { "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0, "yaw": 0 }, "params": { "color": "red" } },
        { "id": "track_1", "type": "track", "pose": { "x": 60, "y": 0, "yaw": 90 } }
      ],
      "start": [ { "drone": 1, "pose": { "x": -100, "y": 0, "yaw": 0 }, "battery": 100 } ]
    }"#;

    pub fn lib() -> ElementLibrary {
        ElementLibrary::parse(LIBRARY).unwrap()
    }

    fn doc() -> EditorDoc {
        EditorDoc::open_text(COURSE, None, &lib()).unwrap()
    }

    const SNAP: Snap = Snap {
        grid: 6.0,
        angle: 15.0,
        connector: 4.0,
    };

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6
    }

    #[test]
    fn placing_gives_unique_ids_on_the_grid() {
        let mut d = doc();
        let i = d
            .edit(|c, l| place(c, l, "arch_gate", [13.0, -8.0], 50.0, &SNAP))
            .unwrap();
        let e = &d.course.elements[i];
        assert_eq!(
            (e.id.as_str(), e.kind.as_str()),
            ("arch_gate_1", "arch_gate")
        );
        assert_eq!((e.pose.x, e.pose.y, e.pose.yaw), (12.0, -6.0, 45.0));
        assert!(e.params.is_empty(), "library defaults apply");
        let j = d
            .edit(|c, l| place(c, l, "arch_gate", [0.0, 0.0], 0.0, &SNAP))
            .unwrap();
        assert_eq!(d.course.elements[j].id, "arch_gate_2");
        let n = d.course.elements.len();
        assert!(
            d.edit(|c, l| place(c, l, "dragon", [0.0, 0.0], 0.0, &SNAP))
                .is_err()
        );
        assert_eq!(d.course.elements.len(), n);
    }

    #[test]
    fn moving_snaps_to_the_grid_and_rotating_to_the_angle_step() {
        let mut d = doc();
        d.edit(|c, l| move_element(c, l, 0, [16.9, 3.2], &SNAP))
            .unwrap();
        assert_eq!(
            (d.course.elements[0].pose.x, d.course.elements[0].pose.y),
            (18.0, 6.0)
        );
        for (step, yaw, want) in [
            (15.0, 52.0, 45.0),
            (45.0, 70.0, 90.0),
            (90.0, 140.0, 180.0),
            (90.0, -100.0, -90.0),
        ] {
            let snap = Snap {
                angle: step,
                ..SNAP
            };
            d.edit(|c, _| rotate_element(c, 0, yaw, &snap)).unwrap();
            assert_eq!(d.course.elements[0].pose.yaw, want, "step {step} yaw {yaw}");
        }
        d.edit(|c, _| rotate_by(c, Sel::Element(0), 270.0, &SNAP))
            .unwrap();
        assert_eq!(d.course.elements[0].pose.yaw, 180.0);
        // free placement with snapping off
        d.edit(|c, l| move_element(c, l, 0, [16.9, 3.2], &Snap::OFF))
            .unwrap();
        assert_eq!(d.course.elements[0].pose.x, 16.9);
    }

    #[test]
    fn duplicates_get_new_ids_and_keep_params() {
        let mut d = doc();
        let i = d.edit(|c, l| duplicate(c, l, 0, 12.0, &SNAP)).unwrap();
        let e = &d.course.elements[i];
        assert_eq!(e.id, "arch_red_2");
        assert_eq!(e.params.get("color"), Some(&json::string("red")));
        assert_eq!((e.pose.x, e.pose.y), (12.0, 12.0));
        let k = d.edit(|c, l| duplicate(c, l, i, 12.0, &SNAP)).unwrap();
        assert_eq!(d.course.elements[k].id, "arch_red_3");
        // a track's copy continues the track: two straights of 12 heading +y
        let t = d.edit(|c, l| duplicate(c, l, 1, 12.0, &SNAP)).unwrap();
        let e = &d.course.elements[t];
        assert_eq!(e.id, "track_2");
        assert!(
            close(e.pose.x, 60.0) && close(e.pose.y, 24.0) && close(e.pose.yaw, 90.0),
            "{:?}",
            e.pose
        );
    }

    #[test]
    fn delete_undo_redo() {
        let mut d = doc();
        assert!(!d.dirty() && !d.can_undo());
        d.edit(|c, _| delete(c, Sel::Element(0))).unwrap();
        assert_eq!(d.course.elements.len(), 1);
        assert!(d.dirty());
        assert!(d.undo());
        assert_eq!(d.course.elements[0].id, "arch_red");
        assert!(!d.dirty(), "undo back to the saved state is clean");
        assert!(d.redo());
        assert_eq!(d.course.elements.len(), 1);
        assert!(!d.redo());
        assert!(d.edit(|c, _| delete(c, Sel::Element(9))).is_err());
        // a new edit drops the redo branch
        d.undo();
        d.edit(|c, _| delete(c, Sel::Start(0))).unwrap();
        assert!(!d.can_redo());
    }

    #[test]
    fn params_are_checked_and_failed_edits_leave_no_trace() {
        let mut d = doc();
        assert!(
            d.edit(|c, l| set_param(c, l, 0, "color", json::string("green")))
                .is_err()
        );
        assert!(
            d.edit(|c, l| set_param(c, l, 0, "outer_width", json::num(500.0)))
                .is_err()
        );
        assert!(
            d.edit(|c, l| set_param(c, l, 0, "wingspan", json::num(5.0)))
                .is_err()
        );
        assert!(!d.can_undo() && !d.dirty());
        d.edit(|c, l| set_param(c, l, 0, "outer_width", json::num(90.0)))
            .unwrap();
        assert_eq!(
            d.course.elements[0].params.get("outer_width"),
            Some(&json::num(90.0))
        );
        d.edit(|c, l| set_color(c, l, 0, "blue")).unwrap();
        assert_eq!(
            d.course.elements[0].params.get("color"),
            Some(&json::string("blue"))
        );
        d.edit(|c, _| reset_param(c, 0, "outer_width")).unwrap();
        assert!(!d.course.elements[0].params.contains_key("outer_width"));
        let e = &d.course.elements[0];
        assert_eq!(
            params::resolved_f64(&d.course, &d.library, e, "outer_width"),
            Some(102.0)
        );
        // setting the same value again is no new step
        let steps = d.undo.len();
        d.edit(|c, l| set_color(c, l, 0, "blue")).unwrap();
        assert_eq!(d.undo.len(), steps);
        assert!(
            d.edit(|c, l| set_color(c, l, 1, "blue")).is_err(),
            "tracks have no colour param"
        );
    }

    #[test]
    fn ids_rename_only_to_free_valid_names() {
        let mut d = doc();
        assert!(d.edit(|c, _| rename_element(c, 0, "track_1")).is_err());
        assert!(d.edit(|c, _| rename_element(c, 0, "arch.red")).is_err());
        assert!(d.edit(|c, _| rename_element(c, 0, "")).is_err());
        d.edit(|c, _| rename_element(c, 0, "arch_left")).unwrap();
        assert_eq!(d.course.elements[0].id, "arch_left");
        assert_eq!(id_base("track_12"), "track");
        assert_eq!(id_base("arch_red"), "arch_red");
        assert_eq!(id_base("_7"), "_7");
        assert_eq!(unique_id(|i| i == "pilot", "pilot", 0), "pilot_1");
        assert_eq!(unique_id(|_| false, "pilot", 0), "pilot");
    }

    #[test]
    fn stations_and_starts() {
        let mut d = doc();
        let s = d
            .edit(|c, _| Ok(add_station(c, StationKind::Pilot, [-151.0, 50.0], &SNAP)))
            .unwrap();
        let st = &d.course.field.stations[s];
        assert_eq!(st.id, "pilot_1");
        assert_eq!(st.center, [-150.0, 48.0]);
        assert!(close(st.size[0], 36.0) && close(st.size[1], 96.0));
        assert!(close(st.eye_height.unwrap(), 1.6 / 0.0254));
        assert_eq!(st.source, Some(Source::Assumed));
        let l = d
            .edit(|c, _| Ok(add_station(c, StationKind::Loading, [0.0, 130.0], &SNAP)))
            .unwrap();
        assert_eq!(d.course.field.stations[l].id, "loading");
        assert_eq!(d.course.field.stations[l].eye_height, None);
        d.edit(|c, l| move_to(c, l, Sel::Station(s), [-140.0, 0.0], &SNAP))
            .unwrap();
        d.edit(|c, _| rotate_to(c, Sel::Station(s), 93.0, &SNAP))
            .unwrap();
        assert_eq!(d.course.field.stations[s].center, [-138.0, 0.0]);
        assert_eq!(d.course.field.stations[s].yaw, 90.0);
        assert!(d.edit(|c, _| rename_station(c, s, "pilot")).is_err());

        let k = d
            .edit(|c, _| Ok(add_start(c, [-100.0, 40.0], &SNAP)))
            .unwrap();
        assert_eq!(d.course.start[k].drone, 2);
        d.edit(|c, l| move_to(c, l, Sel::Start(k), [-97.0, 37.0], &SNAP))
            .unwrap();
        assert_eq!(
            (d.course.start[k].pose.x, d.course.start[k].pose.y),
            (-96.0, 36.0)
        );
        d.edit(|c, _| delete(c, Sel::Start(0))).unwrap();
        assert_eq!(d.course.start.len(), 1);
        d.edit(|c, _| delete(c, Sel::Station(l))).unwrap();
        assert_eq!(d.course.field.stations.len(), 2);
    }

    #[test]
    fn a_track_start_snaps_to_a_free_end_aligned() {
        let mut d = doc();
        // track_1 runs from (60, 0) 24 in along +y: its end is (60, 24) heading 90
        let i = d
            .edit(|c, l| place(c, l, "track", [0.0, -60.0], 0.0, &SNAP))
            .unwrap();
        d.edit(|c, l| move_element(c, l, i, [61.5, 25.0], &SNAP))
            .unwrap();
        let p = d.course.elements[i].pose;
        assert!(
            close(p.x, 60.0) && close(p.y, 24.0) && close(p.yaw, 90.0),
            "{p:?}"
        );
        // that end is taken now: a third track won't snap there but onto the new end
        let k = d
            .edit(|c, l| place(c, l, "track", [0.0, -60.0], 0.0, &SNAP))
            .unwrap();
        d.edit(|c, l| move_element(c, l, k, [61.0, 27.5], &SNAP))
            .unwrap();
        let q = d.course.elements[k].pose;
        assert_eq!((q.x, q.y, q.yaw), (60.0, 30.0, 0.0), "taken end: grid only");
        d.edit(|c, l| move_element(c, l, k, [61.0, 47.0], &SNAP))
            .unwrap();
        let q = d.course.elements[k].pose;
        assert!(
            close(q.x, 60.0) && close(q.y, 48.0) && close(q.yaw, 90.0),
            "{q:?}"
        );
        // far from every connector: grid only
        d.edit(|c, l| move_element(c, l, k, [-31.0, -31.0], &SNAP))
            .unwrap();
        let q = d.course.elements[k].pose;
        assert_eq!((q.x, q.y), (-30.0, -30.0));
        // the end of a track snaps onto a free start: track_1 starts at
        // (60, 0) heading 90, so a track ending there starts at (60, -24)
        d.edit(|c, l| move_element(c, l, k, [59.0, -25.0], &SNAP))
            .unwrap();
        let q = d.course.elements[k].pose;
        assert!(
            close(q.x, 60.0) && close(q.y, -24.0) && close(q.yaw, 90.0),
            "{q:?}"
        );
        // connectors off: grid only
        let off = Snap {
            connector: 0.0,
            ..SNAP
        };
        d.edit(|c, l| move_element(c, l, k, [61.5, 25.0], &off))
            .unwrap();
        assert_eq!(d.course.elements[k].pose.x, 60.0);
        assert_eq!(d.course.elements[k].pose.y, 24.0);
        assert_eq!(d.course.elements[k].pose.yaw, 90.0);
    }

    #[test]
    fn the_revision_counts_changes_only() {
        let mut d = doc();
        assert_eq!(d.revision(), 0);
        d.edit(|c, l| move_element(c, l, 0, [12.0, 0.0], &SNAP))
            .unwrap();
        d.edit(|c, l| move_element(c, l, 0, [12.0, 0.0], &SNAP))
            .unwrap();
        assert!(d.edit(|c, l| set_color(c, l, 0, "purple")).is_err());
        assert_eq!(d.revision(), 1);
        d.undo();
        d.redo();
        assert_eq!(d.revision(), 3);
    }

    #[test]
    fn a_drag_is_one_undo_step() {
        let mut d = doc();
        d.begin_gesture();
        for k in 0..10 {
            d.edit(|c, l| move_element(c, l, 0, [f64::from(k) * 6.0, 0.0], &SNAP))
                .unwrap();
        }
        d.end_gesture();
        assert_eq!(d.undo.len(), 1);
        d.undo();
        assert_eq!(d.course.elements[0].pose.x, 0.0);
        // a click without a move leaves nothing
        d.begin_gesture();
        d.end_gesture();
        assert_eq!(d.undo.len(), 0);
    }

    #[test]
    fn edits_survive_save_and_reload() {
        let mut d = doc();
        d.edit(|c, l| place(c, l, "landing_pad", [30.0, 30.0], 0.0, &SNAP))
            .unwrap();
        d.edit(|c, l| set_color(c, l, 2, "red")).unwrap();
        d.edit(|c, l| {
            set_param(
                c,
                l,
                1,
                "segments",
                json::from_str(r#"[{"piece":"turn45","side":"right","color":"blue"}]"#).unwrap(),
            )
        })
        .unwrap();
        d.edit(|c, _| rotate_to(c, Sel::Element(0), 30.0, &SNAP))
            .unwrap();
        d.edit(|c, _| {
            Ok(add_station(
                c,
                StationKind::Observer,
                [-150.0, 100.0],
                &SNAP,
            ))
        })
        .unwrap();
        d.edit(|c, _| Ok(add_start(c, [-100.0, 30.0], &SNAP)))
            .unwrap();
        d.edit(|c, l| duplicate(c, l, 0, 12.0, &SNAP)).unwrap();
        let text = adapter::course_to_json(&d.loaded());
        let back = EditorDoc::open_text(&text, None, &d.library).unwrap();
        assert_eq!(back.course, d.course);
        assert_eq!(back.rules, d.rules);
    }

    #[test]
    fn saving_an_unedited_course_gives_the_same_bytes() {
        let dir = std::env::temp_dir().join(format!("editor-save-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // canonical text: what the editor writes
        let canonical = adapter::course_to_json(&doc().loaded());
        for (name, text) in [
            ("canonical.json", canonical.as_str()),
            ("hand.json", COURSE),
        ] {
            let path = dir.join(name);
            std::fs::write(&path, text).unwrap();
            let mut d = EditorDoc::open(&path, &lib()).unwrap();
            d.save(&path, false).unwrap();
            assert_eq!(std::fs::read_to_string(&path).unwrap(), text, "{name}");
            // an edit and its undo are no edit
            d.edit(|c, _| delete(c, Sel::Element(0))).unwrap();
            d.undo();
            d.save(&path, false).unwrap();
            assert_eq!(
                std::fs::read_to_string(&path).unwrap(),
                text,
                "{name} after undo"
            );
        }
        // the canonical text is a fixed point of open + save
        let d = EditorDoc::open_text(&canonical, None, &lib()).unwrap();
        assert_eq!(adapter::course_to_json(&d.loaded()), canonical);
        // an edited course saves canonically and reopens equal
        let path = dir.join("edited.json");
        let mut d = EditorDoc::open_text(COURSE, None, &lib()).unwrap();
        d.edit(|c, l| move_element(c, l, 0, [6.0, 6.0], &SNAP))
            .unwrap();
        assert!(d.dirty());
        d.save(&path, false).unwrap();
        assert!(!d.dirty());
        let again = EditorDoc::open(&path, &lib()).unwrap();
        assert_eq!(again.course, d.course);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn save_as_elsewhere_rebases_the_rules_path() {
        let dir = std::env::temp_dir().join(format!("editor-rules-{}", std::process::id()));
        let fields = dir.join("fields");
        std::fs::create_dir_all(dir.join("rules")).unwrap();
        std::fs::create_dir_all(&fields).unwrap();
        let Some(rules) = any_rules() else {
            return;
        };
        std::fs::write(dir.join("rules/r.json"), adapter::rules_to_json(&rules)).unwrap();
        let text = COURSE.replacen("\"start\"", "\"rules\": \"../rules/r.json\", \"start\"", 1);
        let path = fields.join("c.json");
        std::fs::write(&path, &text).unwrap();
        let mut d = EditorDoc::open(&path, &lib()).unwrap();
        assert_eq!(d.rules, Some(rules.clone()));
        assert_eq!(d.rules_file().unwrap(), fields.join("../rules/r.json"));
        let mine = dir.join("mine/deeper/c2.json");
        d.save(&mine, false).unwrap();
        assert_eq!(
            d.course.rules,
            Some(RulesRef::Path("../../rules/r.json".into()))
        );
        let back = EditorDoc::open(&mine, &lib()).unwrap();
        assert_eq!(back.rules, Some(rules.clone()));
        // embedded: self-contained
        let mut e = EditorDoc::open(&path, &lib()).unwrap();
        e.save(&dir.join("embedded.json"), true).unwrap();
        assert!(matches!(e.course.rules, Some(RulesRef::Inline(_))));
        assert_eq!(
            EditorDoc::open(&dir.join("embedded.json"), &lib())
                .unwrap()
                .rules,
            Some(rules)
        );
        std::fs::remove_dir_all(&dir).ok();
    }

    /// some valid rules, whatever shape the rules type has: an empty object,
    /// else the first rules file in assets/courses/rules
    fn any_rules() -> Option<Rules> {
        if let Ok(r) = json::from_str::<Rules>("{}") {
            return Some(r);
        }
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/rules");
        let mut files: Vec<PathBuf> = std::fs::read_dir(dir)
            .ok()?
            .flatten()
            .map(|e| e.path())
            .collect();
        files.sort();
        files
            .iter()
            .find_map(|p| json::from_str::<Rules>(&std::fs::read_to_string(p).ok()?).ok())
    }

    #[test]
    fn relative_paths() {
        assert_eq!(
            relative_path(Path::new("/a/rules/r.json"), Path::new("/a/fields")),
            "../rules/r.json"
        );
        assert_eq!(
            relative_path(Path::new("/a/fields/../rules/r.json"), Path::new("/a/x/y")),
            "../../rules/r.json"
        );
        assert_eq!(
            relative_path(Path::new("/a/r.json"), Path::new("/a")),
            "r.json"
        );
    }

    #[test]
    fn problems_point_at_what_they_are_about() {
        assert_eq!(
            problem_target("elements[3] (arch_red).params.color"),
            Some(Sel::Element(3))
        );
        assert_eq!(problem_target("field.stations[1]"), Some(Sel::Station(1)));
        assert_eq!(problem_target("start[0].pose"), Some(Sel::Start(0)));
        assert_eq!(problem_target("rules"), None);
        assert_eq!(problem_target("elements[x]"), None);
    }

    #[test]
    fn picking_prefers_the_smaller_footprint() {
        let mut d = doc();
        let mat = d
            .edit(|c, l| place(c, l, "programming_mat", [0.0, 0.0], 0.0, &SNAP))
            .unwrap();
        let pad = d
            .edit(|c, l| place(c, l, "landing_pad", [12.0, 0.0], 0.0, &SNAP))
            .unwrap();
        let (c, l) = (&d.course, &d.library);
        assert_eq!(pick(c, l, [12.0, 3.0]), Some(Sel::Element(pad)));
        assert_eq!(pick(c, l, [-20.0, 0.0]), Some(Sel::Element(mat)));
        // the arch spans y: 102 wide, 24 deep
        assert_eq!(pick(c, l, [0.0, 45.0]), Some(Sel::Element(0)));
        assert_eq!(
            pick(c, l, [61.5, 20.0]),
            Some(Sel::Element(1)),
            "on the track"
        );
        assert_eq!(pick(c, l, [-150.0, 40.0]), Some(Sel::Station(0)));
        assert_eq!(pick(c, l, [-100.0, 1.0]), Some(Sel::Start(0)));
        assert_eq!(pick(c, l, [100.0, -100.0]), None);
    }

    /// the connector snapping's track ends agree with the courses crate's
    /// track geometry (the path the balls run on)
    #[test]
    fn track_ends_match_the_course_geometry() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses/elements.json");
        let Some(library) = std::fs::read_to_string(root)
            .ok()
            .and_then(|t| ElementLibrary::parse(&t).ok())
            .filter(|l| l.types.contains_key("track"))
        else {
            return;
        };
        let mut d = EditorDoc::open_text(COURSE, None, &library).unwrap();
        let segs = json::from_str(
            r#"[{"piece":"straight","color":"green"},{"piece":"turn45","color":"blue","side":"left"},
                {"piece":"turn180","color":"blue","side":"right"},{"piece":"straight","color":"yellow"}]"#,
        )
        .unwrap();
        d.edit(|c, l| set_param(c, l, 1, "segments", segs)).unwrap();
        d.edit(|c, _| rotate_to(c, Sel::Element(1), 30.0, &Snap::OFF))
            .unwrap();
        let (_, end) = track_ends(&d.course, &library, &d.course.elements[1]).unwrap();
        let path = courses::elements::track_path(&d.loaded(), 1).unwrap();
        let last = path.segments.last().unwrap();
        let m = d.course.meta.units.length.metres();
        assert!(
            (end.x * m - last.end.x).abs() < 1e-9,
            "{} vs {}",
            end.x * m,
            last.end.x
        );
        assert!(
            (end.y * m - last.end.y).abs() < 1e-9,
            "{} vs {}",
            end.y * m,
            last.end.y
        );
        let dh = geometry::wrap_rad(end.yaw - last.end_heading);
        assert!(
            dh.abs() < 1e-9,
            "heading {} vs {}",
            end.yaw,
            last.end_heading
        );
    }

    #[test]
    fn untitled_courses_are_unsaved() {
        let c = doc().course;
        let d = EditorDoc::untitled(c, &lib());
        assert!(d.dirty());
    }

    /// every course file in the repo: unedited saves give the same bytes,
    /// the canonical text is a fixed point, and an edit survives a reload
    #[test]
    fn every_bundled_course_round_trips() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses");
        let library = std::fs::read_to_string(root.join("elements.json"))
            .ok()
            .and_then(|t| ElementLibrary::parse(&t).ok())
            .unwrap_or_else(ElementLibrary::bundled);
        let files = crate::editor::files::course_files(&[root]);
        let mut checked = 0;
        for path in &files {
            let text = std::fs::read_to_string(path).unwrap();
            let mut d = match EditorDoc::open(path, &library) {
                Ok(d) => d,
                // not a course (a drill's data, a broken file): the loader's tests own that
                Err(e) => {
                    eprintln!("skipped {}: {e}", path.display());
                    continue;
                }
            };
            // unedited: the same bytes, in place
            let plan = d.save_plan(path, false);
            assert_eq!(plan.text, text, "{}", path.display());
            // canonical text is a fixed point of open + save
            let canonical = adapter::course_to_json(&d.loaded());
            if canonical != text {
                eprintln!("note: {} isn't in canonical form", path.display());
            }
            let again = EditorDoc::open_text(&canonical, Some(path), &library).unwrap();
            assert_eq!(again.course, d.course, "{}", path.display());
            assert_eq!(
                adapter::course_to_json(&again.loaded()),
                canonical,
                "{}",
                path.display()
            );
            // an edit, saved next to the original (same folder: same rules path)
            if !d.course.elements.is_empty() {
                d.edit(|c, l| move_element(c, l, 0, [1.0, 2.0], &Snap::OFF))
                    .unwrap();
                d.edit(|c, l| duplicate(c, l, 0, 12.0, &SNAP)).unwrap();
            }
            d.edit(|c, _| Ok(add_start(c, [0.0, 0.0], &SNAP))).unwrap();
            let target = path.with_file_name(format!(".editor-test-{}.json", std::process::id()));
            let plan = d.save_plan(&target, false);
            let back = EditorDoc::open_text(&plan.text, Some(&target), &library).unwrap();
            assert_eq!(back.course, d.course, "{}", path.display());
            assert_eq!(back.rules, d.rules, "{}", path.display());
            checked += 1;
        }
        eprintln!("{checked} of {} course files round trip", files.len());
    }
}
