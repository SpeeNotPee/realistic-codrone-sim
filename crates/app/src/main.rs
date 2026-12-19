//! the bevy front end: rendering, cameras, audio, hud, menus and panels.
//! one module per plugin; see docs/app.md for who does what.
//!
//! threads: the physics thread (device-emulator) steps sim-core at 1 khz on its
//! own, controller-io reads the devices on its own threads, and this render
//! loop only reads the latest snapshot. nothing here can slow the physics.

mod args;
mod automation;
mod calib;
mod camera;
mod course;
mod drone_view;
mod editor;
mod frames;
mod hud;
mod perf;
mod pilot_input;
mod scene;
mod sensor_view;
mod settings;
mod setup;
mod shared;
mod sim_link;
mod sound;
mod ui;

use bevy::prelude::*;
use bevy::window::PresentMode;

fn main() -> AppExit {
    let launched = std::time::Instant::now();
    let args = match args::AppArgs::parse(std::env::args().skip(1)) {
        Ok(a) => a,
        Err(msg) => {
            eprintln!("{msg}");
            return AppExit::from_code(2);
        }
    };
    if args.help {
        println!("{}", args::USAGE);
        return AppExit::Success;
    }
    if args.setup_python {
        // the python setup runs without a window, before bevy starts
        return AppExit::from_code(setup::cli::run(&args.setup));
    }
    let settings = settings::Settings::load_or_default();
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Realistic CoDrone Sim".into(),
            // vsync off by default, lowest latency the platform offers (spec: graphics)
            present_mode: PresentMode::AutoNoVsync,
            resolution: match args.window {
                Some((w, h)) => {
                    bevy::window::WindowResolution::new(w, h).with_scale_factor_override(1.0)
                }
                None => bevy::window::WindowResolution::default(),
            },
            mode: if args.fullscreen {
                bevy::window::WindowMode::BorderlessFullscreen(
                    bevy::window::MonitorSelection::Current,
                )
            } else {
                bevy::window::WindowMode::Windowed
            },
            ..default()
        }),
        ..default()
    }))
    .add_plugins(bevy_egui::EguiPlugin::default())
    // the ui camera (perf.rs) carries the primary egui context, not whichever
    // camera happens to spawn first
    .insert_resource(bevy_egui::EguiGlobalSettings {
        auto_create_primary_context: false,
        ..default()
    })
    .insert_resource(automation::Launched(launched))
    .insert_resource(args)
    .insert_resource(settings)
    .add_plugins((
        shared::SharedPlugin,
        sim_link::SimLinkPlugin,
        pilot_input::PilotInputPlugin,
        scene::ScenePlugin,
        drone_view::DroneViewPlugin,
        sensor_view::SensorViewPlugin,
        camera::CameraPlugin,
        hud::HudPlugin,
        perf::PerfPlugin,
        automation::AutomationPlugin,
        ui::UiPlugin,
        sound::SoundPlugin,
        course::CoursePlugin,
        editor::EditorPlugin,
        calib::CalibPlugin,
    ))
    // the tuple above is at bevy's limit of 15
    .add_plugins(setup::SetupPlugin);
    app.run()
}
