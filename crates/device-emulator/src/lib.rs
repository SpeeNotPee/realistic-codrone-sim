//! the virtual controller + drone that answer the real, unmodified
//! `codrone_edu` library over localhost tcp, and fly sim-core.
//!
//! ```text
//!   python script -> codrone_edu -> patched pyserial -> tcp (one port per drone)
//!     -> server (decoder, scheduler) -> device (radio link, controller, drone)
//!     -> physics thread (sim-core at 1 kHz, wall clock) -> snapshot -> replies
//! ```
//!
//! - `link`: the measured radio link (latency, close packet drops, loss)
//! - `device`: what the controller and drone do with each packet
//! - `replies` / `colors` / `inputs` / `screen`: the pieces of that
//! - `physics`: the 1 kHz thread that owns the sims (time scale, pause)
//! - `pilot`: the emulated controller firmware for a pilot's sticks and buttons
//! - `server`, `control`, `discovery`, `args`, `emulator`: the runtime
//! - `course`: courses and matches; the physics thread runs the scoring (M5)
//!
//! docs/emulator.md describes the behaviour and every assumption.

pub mod args;
pub mod colors;
pub mod control;
pub mod course;
pub mod device;
pub mod discovery;
pub mod emulator;
pub mod inputs;
pub mod install;
pub mod link;
pub mod physics;
pub mod pilot;
pub mod replies;
pub mod screen;
pub mod server;

pub use args::{Config, Edition};
pub use courses::matchflow::{MatchOptions, MatchPhase, MatchState};
pub use courses::scoring::ManualEntry;
pub use device::SoundEvent;
pub use emulator::{Emulator, LinkStats, PilotSender, ScreenView};
pub use pilot::PilotStatus;
// so the app can build PilotInputs without naming controller-io's features
pub use controller_io::{InputSource, PilotInput, RawSticks};
