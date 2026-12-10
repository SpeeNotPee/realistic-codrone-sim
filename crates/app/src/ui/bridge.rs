//! the ui and sound plugins' window on the running sim: thin wrappers over
//! `SimLink` and the device-emulator's app api (m3 contract), so any api
//! change lands in this one file. all of them are cheap and never block.

use crate::sim_link::SimLink;
pub use device_emulator::{LinkStats, PilotStatus, ScreenView, SoundEvent};
use sim_core::{Environment, World};

/// the environment the sim runs now
pub fn environment(link: &SimLink) -> Option<Environment> {
    link.emulator().map(|e| e.environment())
}

/// new realism and factors for every drone from the next tick; flight continues
pub fn set_environment(link: &SimLink, env: Environment) {
    if let Some(e) = link.emulator() {
        e.set_environment(env);
    }
}

/// the controller lcd of the drone the app shows
pub fn controller_screen(link: &SimLink) -> Option<ScreenView> {
    link.emulator()?.controller_screen(link.drone)
}

/// buzzer and vibrator events since the last call (the app's own queue; the
/// control port still sees every event)
pub fn drain_sounds(link: &SimLink) -> Vec<SoundEvent> {
    link.emulator()
        .map(|e| e.drain_sounds(link.drone))
        .unwrap_or_default()
}

/// the emulated controller firmware's view of the pilot
pub fn pilot_status(link: &SimLink) -> Option<PilotStatus> {
    link.emulator()?.pilot_status(link.drone)
}

/// the emulated radio link
pub fn link_stats(link: &SimLink) -> Option<LinkStats> {
    link.emulator()?.link_stats(link.drone)
}

/// the scene's solid geometry for the range sensors (gym walls, the field
/// net); kept over resets, control port walls go on top. true once sent
pub fn set_world(emulator: &device_emulator::Emulator, world: World) -> bool {
    emulator.set_world(world);
    true
}
