//! courses in the app: the field elements in the 3d scene, game modes,
//! match flow (setup, countdown, timer, live score, summary), practice drills
//! and personal bests. M5, owner U1

pub mod meshes;

use bevy::prelude::*;

pub struct CoursePlugin;

impl Plugin for CoursePlugin {
    fn build(&self, _app: &mut App) {}
}
