//! element geometry: solids (for collisions and sensors), floor patches,
//! scoring triggers and visual parts of each element type, from its
//! parameters (library defaults merged with the element's own, in SI).
//! owner C. world frame, SI: the element's pose is applied here.
//!
//! per type see the submodules: gates (arch_gate, keyhole_gate, spiral,
//! tunnel), field (cube, landing_pad, programming_mat, pillar, zone, wall,
//! color_card, blackout_curtain) and game (track, goal, low_switch,
//! high_switch, block, bean_bag, ball). docs/courses.md describes each.
//!
//! game pieces that move (balls, bean bags, blocks, switch plates) are not
//! world solids (the pieces model owns them); their visual parts carry
//! `piece: Some(PieceRef)`. the index in a PieceRef is the element's rank
//! among the course's elements of that piece kind, in element order:
//! Ball(n) = the n-th `ball`, Block(n) the n-th `block`, BeanBag(n) the n-th
//! `bean_bag`, Switch(n) the n-th `low_switch` or `high_switch` (both kinds
//! counted together). `piece_ref` gives it; courses::pieces numbers the
//! same way.

use crate::course::{Element, LoadedCourse};
use crate::library::{ParamError, Params};
use crate::triggers::{Trigger, TriggerKind};
use crate::visual::{Material, Rgba, VisualPart, VisualShape};
use sim_core::world::REFERENCE_REFLECTIVITY;
use sim_core::{
    ColorClass, FloorPatch, PatchShape, PieceRef, Quat, Solid, SolidKind, SolidShape, Vec3,
};

mod field;
mod game;
mod gates;

pub use game::{TrackPath, TrackSegment};

/// everything one element is made of, world frame, SI
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Geometry {
    pub solids: Vec<Solid>,
    pub patches: Vec<FloorPatch>,
    pub triggers: Vec<Trigger>,
    pub visuals: Vec<VisualPart>,
}

/// every element type this crate builds (the M5 contract's table 3.2)
pub const TYPES: &[&str] = &[
    "arch_gate",
    "keyhole_gate",
    "spiral",
    "cube",
    "landing_pad",
    "programming_mat",
    "tunnel",
    "pillar",
    "track",
    "goal",
    "low_switch",
    "high_switch",
    "block",
    "bean_bag",
    "ball",
    "zone",
    "wall",
    "color_card",
    "blackout_curtain",
];

/// all of one element's geometry. `id` = its index in the course's
/// elements (solids and patches carry it). Err when its params don't
/// resolve (the validator reports them); a type this crate has no
/// geometry for gives an empty geometry
pub fn geometry(
    course: &LoadedCourse,
    element: &Element,
    id: u32,
) -> Result<Geometry, Vec<ParamError>> {
    let params = course.library.resolve(element, course.units())?;
    let mut b = Builder::new(course, element, id, &params);
    match element.kind.as_str() {
        "arch_gate" => gates::arch_gate(&mut b),
        "keyhole_gate" => gates::keyhole_gate(&mut b),
        "spiral" => gates::spiral(&mut b),
        "tunnel" => gates::tunnel(&mut b),
        "cube" => field::cube(&mut b),
        "landing_pad" => field::landing_pad(&mut b),
        "programming_mat" => field::programming_mat(&mut b),
        "pillar" => field::pillar(&mut b),
        "zone" => field::zone(&mut b),
        "wall" => field::wall(&mut b),
        "color_card" => field::color_card(&mut b),
        "blackout_curtain" => field::blackout_curtain(&mut b),
        "track" => game::track(&mut b),
        "goal" => game::goal(&mut b),
        "low_switch" => game::low_switch(&mut b),
        "high_switch" => game::high_switch(&mut b),
        "block" => game::block(&mut b),
        "bean_bag" => game::bean_bag(&mut b),
        "ball" => game::ball(&mut b),
        _ => {}
    }
    Ok(b.g)
}

/// the element's index in its course: by identity, else by id
fn index_of(course: &LoadedCourse, element: &Element) -> u32 {
    let list = &course.course.elements;
    let i = list
        .iter()
        .position(|e| std::ptr::eq(e, element))
        .or_else(|| list.iter().position(|e| e.id == element.id))
        .unwrap_or(list.len());
    i as u32
}

/// the solid parts of one element (`id` = its index in the course)
pub fn solids(course: &LoadedCourse, element: &Element, id: u32) -> Vec<Solid> {
    geometry(course, element, id)
        .map(|g| g.solids)
        .unwrap_or_default()
}

/// the flat parts of one element on the floor
pub fn patches(course: &LoadedCourse, element: &Element, id: u32) -> Vec<FloorPatch> {
    geometry(course, element, id)
        .map(|g| g.patches)
        .unwrap_or_default()
}

/// the scoring triggers one element offers
pub fn triggers(course: &LoadedCourse, element: &Element) -> Vec<Trigger> {
    geometry(course, element, index_of(course, element))
        .map(|g| g.triggers)
        .unwrap_or_default()
}

/// what the app draws for one element
pub fn visuals(course: &LoadedCourse, element: &Element) -> Vec<VisualPart> {
    geometry(course, element, index_of(course, element))
        .map(|g| g.visuals)
        .unwrap_or_default()
}

/// every trigger of the course, in element order
pub fn course_triggers(course: &LoadedCourse) -> Vec<Trigger> {
    let mut out = Vec::new();
    for (i, e) in course.course.elements.iter().enumerate() {
        if let Ok(g) = geometry(course, e, i as u32) {
            out.extend(g.triggers);
        }
    }
    out
}

/// every visual part of the course, in element order
pub fn course_visuals(course: &LoadedCourse) -> Vec<VisualPart> {
    let mut out = Vec::new();
    for (i, e) in course.course.elements.iter().enumerate() {
        if let Ok(g) = geometry(course, e, i as u32) {
            out.extend(g.visuals);
        }
    }
    out
}

/// which kind of game piece an element type is
fn piece_kind(type_name: &str) -> Option<u8> {
    match type_name {
        "ball" => Some(0),
        "low_switch" | "high_switch" => Some(1),
        "block" => Some(2),
        "bean_bag" => Some(3),
        _ => None,
    }
}

/// the game piece element `index` is (see the module doc for numbering)
pub fn piece_ref(course: &LoadedCourse, index: usize) -> Option<PieceRef> {
    let list = &course.course.elements;
    let kind = piece_kind(&list.get(index)?.kind)?;
    let n = list[..index]
        .iter()
        .filter(|e| piece_kind(&e.kind) == Some(kind))
        .count() as u32;
    Some(match kind {
        0 => PieceRef::Ball(n),
        1 => PieceRef::Switch(n),
        2 => PieceRef::Block(n),
        _ => PieceRef::BeanBag(n),
    })
}

/// the centre line of track element `index`, world frame (None if it isn't
/// a track or its params don't resolve)
pub fn track_path(course: &LoadedCourse, index: usize) -> Option<TrackPath> {
    let e = course.course.elements.get(index)?;
    if e.kind != "track" {
        return None;
    }
    let p = course.library.resolve(e, course.units()).ok()?;
    Some(game::path_of(
        &p,
        origin_of(course, e),
        course.units().angle_si(e.pose.yaw),
    ))
}

fn origin_of(course: &LoadedCourse, e: &Element) -> Vec3 {
    let u = course.units();
    Vec3::new(
        u.length_si(e.pose.x),
        u.length_si(e.pose.y),
        u.length_si(e.pose.z),
    )
}

// ---------------------------------------------------------------- building

pub(crate) fn rot_x(a: f64) -> Quat {
    Quat::from_axis_angle(Vec3::X, a)
}

pub(crate) fn rot_y(a: f64) -> Quat {
    Quat::from_axis_angle(Vec3::Y, a)
}

pub(crate) fn rot_z(a: f64) -> Quat {
    Quat::from_axis_angle(Vec3::Z, a)
}

/// one element being built: its frame (pose) and what it's made of so far.
/// every `local` point is in the element's own frame (x forward, y left, z
/// up from its origin on the floor)
pub(crate) struct Builder<'a> {
    pub course: &'a LoadedCourse,
    pub element: &'a Element,
    pub p: &'a Params,
    pub index: u32,
    pub origin: Vec3,
    pub yaw: f64,
    pub q: Quat,
    pub g: Geometry,
}

impl<'a> Builder<'a> {
    fn new(
        course: &'a LoadedCourse,
        element: &'a Element,
        index: u32,
        p: &'a Params,
    ) -> Builder<'a> {
        let yaw = course.units().angle_si(element.pose.yaw);
        Builder {
            course,
            element,
            p,
            index,
            origin: origin_of(course, element),
            yaw,
            q: rot_z(yaw),
            g: Geometry::default(),
        }
    }

    /// a length param, m (0 if the library lacks it; the library check
    /// reports pinned params that are missing)
    pub fn len(&self, name: &str) -> f64 {
        self.p.length(name).unwrap_or(0.0)
    }

    pub fn ang(&self, name: &str) -> f64 {
        self.p.angle(name).unwrap_or(0.0)
    }

    pub fn choice(&self, name: &str) -> &str {
        self.p.choice(name).unwrap_or("")
    }

    pub fn world(&self, local: Vec3) -> Vec3 {
        self.origin + self.q.rotate(local)
    }

    pub fn dir(&self, local: Vec3) -> Vec3 {
        self.q.rotate(local)
    }

    fn reflectivity(&self) -> f64 {
        self.p
            .number("reflectivity")
            .unwrap_or(REFERENCE_REFLECTIVITY)
    }

    pub fn solid(
        &mut self,
        shape: SolidShape,
        local: Vec3,
        att: Quat,
        kind: SolidKind,
        color: Option<ColorClass>,
    ) {
        self.g.solids.push(Solid {
            shape,
            position: self.world(local),
            attitude: self.q * att,
            kind,
            reflectivity: self.reflectivity(),
            color,
            element: Some(self.index),
        });
    }

    pub fn cuboid(&mut self, center: Vec3, half: Vec3, att: Quat, kind: SolidKind) {
        self.solid(SolidShape::Cuboid { half }, center, att, kind, None);
    }

    /// a capsule between two local points
    pub fn capsule(&mut self, a: Vec3, b: Vec3, radius: f64, kind: SolidKind) {
        let mid = (a + b) * 0.5;
        self.solid(
            SolidShape::Capsule {
                a: a - mid,
                b: b - mid,
                radius,
            },
            mid,
            Quat::IDENTITY,
            kind,
            None,
        );
    }

    /// a patch on the floor (under the element's origin height)
    pub fn patch(&mut self, shape: PatchShape, thickness: f64, color: Option<ColorClass>) {
        self.g.patches.push(FloorPatch {
            shape,
            thickness,
            color,
            flow_texture: self.p.number("flow_texture"),
            ir_reflectivity: self.p.number("ir_reflectivity"),
            element: Some(self.index),
        });
    }

    pub fn trigger(&mut self, name: &str, kind: TriggerKind) {
        self.g.triggers.push(Trigger {
            id: format!("{}.{name}", self.element.id),
            element: self.element.id.clone(),
            kind,
        });
    }

    pub fn visual(
        &mut self,
        shape: VisualShape,
        local: Vec3,
        att: Quat,
        color: Rgba,
        material: Material,
    ) {
        self.visual_piece(shape, local, att, color, material, None);
    }

    pub fn visual_piece(
        &mut self,
        shape: VisualShape,
        local: Vec3,
        att: Quat,
        color: Rgba,
        material: Material,
        piece: Option<PieceRef>,
    ) {
        self.g.visuals.push(VisualPart {
            shape,
            position: self.world(local),
            attitude: self.q * att,
            color,
            material,
            element: self.element.id.clone(),
            piece,
        });
    }

    /// a visual part placed in the world frame directly
    pub fn visual_world(
        &mut self,
        shape: VisualShape,
        position: Vec3,
        attitude: Quat,
        color: Rgba,
        material: Material,
        piece: Option<PieceRef>,
    ) {
        self.g.visuals.push(VisualPart {
            shape,
            position,
            attitude,
            color,
            material,
            element: self.element.id.clone(),
            piece,
        });
    }

    pub fn piece(&self) -> Option<PieceRef> {
        piece_ref(self.course, self.index as usize)
    }
}

// ---------------------------------------------------------------- colours

/// the colour sensors' class for a colour name of the files
pub fn color_class(name: &str) -> Option<ColorClass> {
    Some(match name {
        "white" => ColorClass::White,
        "red" => ColorClass::Red,
        "yellow" => ColorClass::Yellow,
        "green" => ColorClass::Green,
        "light_blue" => ColorClass::LightBlue,
        "blue" => ColorClass::Blue,
        "purple" => ColorClass::Purple,
        "black" => ColorClass::Black,
        _ => return None,
    })
}

/// what a colour name looks like on screen (linear rgba; drawing only)
pub fn rgba(name: &str) -> Rgba {
    match name {
        "white" => [0.85, 0.85, 0.85, 1.0],
        "red" | "red_white" => [0.75, 0.04, 0.04, 1.0],
        "yellow" => [0.9, 0.7, 0.02, 1.0],
        "green" | "green_black" => [0.08, 0.55, 0.12, 1.0],
        "light_blue" => [0.25, 0.6, 0.9, 1.0],
        "blue" => [0.03, 0.15, 0.7, 1.0],
        "purple" => [0.35, 0.08, 0.55, 1.0],
        "black" => [0.02, 0.02, 0.02, 1.0],
        _ => [0.5, 0.5, 0.5, 1.0],
    }
}

pub(crate) const METAL: Rgba = [0.55, 0.56, 0.58, 1.0];
pub(crate) const DARK: Rgba = [0.03, 0.03, 0.035, 1.0];
pub(crate) const PVC: Rgba = [0.92, 0.92, 0.9, 1.0];
