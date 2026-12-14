//! the headless simulation: world state, drone dynamics, firmware emulation,
//! sensors, environment, collisions and scoring hooks. no bevy and no io in here,
//! and it has to stay deterministic (same inputs + seed = same run).
//!
//! M1 (flight core): `Sim` drives one drone at a fixed 1 kHz step. see `sim`
//! for the api, `frames` for every sign and unit convention, and
//! profiles/cde-default.toml for the parameters. M2 added what codrone_edu
//! needs on top: flips, trim, headless, control modes, counters, leds, the
//! telemetry frame and flat walls for the front range sensor (`world`).
//! M5 makes the course solid: the drone collides with its solids and nets,
//! lands on cube tops and its sensors see solids and floor patches
//! (`contact`, `world`, docs/collisions.md).

pub mod aero;
pub mod battery;
pub mod body;
pub mod clock;
pub mod command;
pub mod condition;
pub mod contact;
pub mod drafts;
pub mod effects;
pub mod environment;
pub mod estimator;
pub mod firmware;
pub mod frames;
pub mod math;
pub mod motors;
pub mod pieces;
pub mod profile;
pub mod rng;
pub mod sensors;
pub mod sim;
pub mod world;

pub use command::{Command, ControlMode, FlipDirection, Led, Notice, PositionMove, Sticks, Trim};
pub use contact::{ContactReport, Support};
pub use environment::{Environment, Realism};
pub use firmware::{Counts, FlightState, MovementState, TelemetryFrame};
pub use math::{Quat, Vec3};
pub use pieces::{
    BallPlace, BallSetup, BeanBagSetup, BlockSetup, DroneInfluence, GoalSetup, PieceCounts,
    PieceParams, PieceRef, PieceSetup, Pieces, PiecesSnapshot, Reaction, StationSetup, SwitchKind,
    SwitchSetup, TrackColor, TrackPiece, TrackSegment, TrackSetup, TurnSide,
};
pub use profile::Profile;
pub use sensors::SensorReadings;
pub use sensors::color::{ColorClass, ColorReading};
pub use sim::{BatterySnapshot, InputLog, LoggedCommand, Sim, Snapshot, replay};
pub use world::{
    ElementId, FloorPatch, Ground, GroundKind, NetPanel, PatchShape, Solid, SolidKind, SolidShape,
    Wall, World, WorldBox,
};
