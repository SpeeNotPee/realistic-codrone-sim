//! performance overlay (fps, frame time graph, physics step time, input
//! latency). owner: core (B1)

use bevy::prelude::*;

pub struct PerfPlugin;

impl Plugin for PerfPlugin {
    fn build(&self, _app: &mut App) {}
}
