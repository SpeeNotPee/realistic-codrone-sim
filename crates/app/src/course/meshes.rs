//! meshes for the element library's visual parts (courses::visual). the
//! editor (U2) builds its element previews with these too. owner U1

use bevy::prelude::*;
use courses::VisualPart;

/// the mesh of one part in the part's own frame (groundwork: a small cube
/// placeholder; owner U1 builds every `VisualShape`)
// groundwork: owner U1 drops this allow once the scene uses it
#[allow(dead_code)]
pub fn part_mesh(_part: &VisualPart) -> Mesh {
    Cuboid::new(0.1, 0.1, 0.1).into()
}
