//! element geometry: solids (for collisions and sensors), floor patches,
//! scoring triggers and visual parts of each element type, from its
//! parameters. owner C. groundwork: everything empty

use crate::course::{Element, LoadedCourse};
use crate::triggers::Trigger;
use crate::visual::VisualPart;
use sim_core::{FloorPatch, Solid};

/// the solid parts of one element (`id` = its index in the course)
pub fn solids(_course: &LoadedCourse, _element: &Element, _id: u32) -> Vec<Solid> {
    Vec::new()
}

/// the flat parts of one element on the floor
pub fn patches(_course: &LoadedCourse, _element: &Element, _id: u32) -> Vec<FloorPatch> {
    Vec::new()
}

/// the scoring triggers one element offers
pub fn triggers(_course: &LoadedCourse, _element: &Element) -> Vec<Trigger> {
    Vec::new()
}

/// what the app draws for one element
pub fn visuals(_course: &LoadedCourse, _element: &Element) -> Vec<VisualPart> {
    Vec::new()
}
