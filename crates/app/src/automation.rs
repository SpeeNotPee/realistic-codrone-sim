//! headless automation: `--screenshot PATH [--frames N]` saves the window after N
//! frames and exits (used to check the views under xvfb). owner: core (B1)

use crate::args::AppArgs;
use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};

pub struct AutomationPlugin;

impl Plugin for AutomationPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Update, take_screenshot);
    }
}

fn take_screenshot(
    mut commands: Commands,
    args: Res<AppArgs>,
    mut frames: Local<u32>,
    mut exit: MessageWriter<AppExit>,
) {
    let Some(path) = &args.screenshot else {
        return;
    };
    *frames += 1;
    if *frames == args.frames {
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(path.clone()));
    }
    // saving is async, give it a few frames
    if *frames == args.frames + 30 {
        exit.write(AppExit::Success);
    }
}
