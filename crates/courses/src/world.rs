//! a course as the sim sees it: solids, nets and floor patches. owner C.
//! groundwork: an empty world

use crate::course::LoadedCourse;
use sim_core::World;

pub fn build_world(_course: &LoadedCourse) -> World {
    World::default()
}
