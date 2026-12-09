//! propeller sound synthesized from motor speed, buzzer and beeps.
//! owner: ui + audio (B2)

use bevy::prelude::*;

pub struct SoundPlugin;

impl Plugin for SoundPlugin {
    fn build(&self, _app: &mut App) {}
}

/// audio section of the settings file
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct AudioSettings {}
