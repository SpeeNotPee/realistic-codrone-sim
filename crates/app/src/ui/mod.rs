//! main menu, side panels (physics, controller, scripts) and the copy of the
//! controller screen. owner: ui + audio (B2)

use bevy::prelude::*;

pub struct UiPlugin;

impl Plugin for UiPlugin {
    fn build(&self, _app: &mut App) {}
}

/// ui section of the settings file
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct UiSettings {}
