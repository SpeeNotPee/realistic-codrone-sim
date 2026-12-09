//! the bevy front end: rendering, cameras, audio, hud, menus and panels.
//! one module per plugin; see docs/app.md for who does what.
//!
//! threads: the physics thread (device-emulator) steps sim-core at 1 khz on its
//! own, controller-io reads the devices on its own threads, and this render
//! loop only reads the latest snapshot. nothing here can slow the physics.

// skeleton: shared types land before their users. B1 removes this once every plugin is real
#![allow(dead_code)]

mod args;
mod automation;
mod camera;
mod drone_view;
mod frames;
mod hud;
mod perf;
mod pilot_input;
mod scene;
mod settings;
mod shared;
mod sim_link;
mod sound;
mod ui;

use bevy::prelude::*;
use bevy::window::PresentMode;

fn main() -> AppExit {
    let args = match args::AppArgs::parse(std::env::args().skip(1)) {
        Ok(a) => a,
        Err(msg) => {
            eprintln!("{msg}");
            return AppExit::from_code(2);
        }
    };
    let settings = settings::Settings::load_or_default();
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Realistic CoDrone Sim".into(),
            // vsync off by default, lowest latency the platform offers (spec: graphics)
            present_mode: PresentMode::AutoNoVsync,
            ..default()
        }),
        ..default()
    }))
    .add_plugins(bevy_egui::EguiPlugin::default())
    .insert_resource(args)
    .insert_resource(settings)
    .add_plugins((
        shared::SharedPlugin,
        sim_link::SimLinkPlugin,
        pilot_input::PilotInputPlugin,
        scene::ScenePlugin,
        drone_view::DroneViewPlugin,
        camera::CameraPlugin,
        hud::HudPlugin,
        perf::PerfPlugin,
        automation::AutomationPlugin,
        ui::UiPlugin,
        sound::SoundPlugin,
    ));
    app.run()
}
