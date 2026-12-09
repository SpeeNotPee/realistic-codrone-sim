//! owns the running device-emulator (physics thread + script ports + the
//! discovery file, so `codrone-sim run` flies this app) and the controller-io
//! hub. every other plugin talks to the sim through `SimLink`. owner: core (B1)

use bevy::prelude::*;

pub struct SimLinkPlugin;

impl Plugin for SimLinkPlugin {
    fn build(&self, _app: &mut App) {}
}
