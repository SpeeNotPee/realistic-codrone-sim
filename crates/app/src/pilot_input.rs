//! keyboard flight (ramped, last resort) and routing controller-io inputs to the
//! drone. owner: core (B1)

use bevy::prelude::*;

pub struct PilotInputPlugin;

impl Plugin for PilotInputPlugin {
    fn build(&self, _app: &mut App) {}
}
