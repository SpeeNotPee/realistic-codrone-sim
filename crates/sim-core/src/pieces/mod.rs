//! game pieces of the Fast Track alliance field: balls rolling in the tracks,
//! goals, scoring zones, loading zones, low and high switches, the blocks on
//! track 4 with their wires, and bean bags. the drone moves them with its
//! rotor wake and by bumping into them, and they push back.
//!
//! M5 groundwork: the types the rest of the workspace codes against, with
//! empty bodies. owner G fills them (see the M5 contract). deterministic:
//! no rng draws unless pieces exist, and only from the seed given to `new`.

use crate::math::{Quat, Vec3};

/// most goals the counts carry
pub const MAX_GOALS: usize = 8;
/// most loading stations the counts carry
pub const MAX_STATIONS: usize = 4;

/// everything the pieces need to start a match: track paths, goals, zones,
/// switches, blocks, bean bags and the balls' start spots. built from a
/// course by `courses::pieces` (owner G). empty = no pieces at all
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PieceSetup {}

impl PieceSetup {
    pub fn is_empty(&self) -> bool {
        true
    }
}

/// what the pieces need to know about the drone each tick
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DroneInfluence {
    /// centre of mass, world, m
    pub position: Vec3,
    pub attitude: Quat,
    /// world, m/s
    pub velocity: Vec3,
    /// world positions of the rotor hubs, order FR RR RL FL
    pub rotors: [Vec3; 4],
    /// thrust of each rotor, N
    pub thrust: [f64; 4],
    /// rotor radius, m
    pub rotor_radius: f64,
    /// kg/m3
    pub air_density: f64,
}

/// what the pieces push back on the drone with, world frame, about its
/// centre of mass
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reaction {
    pub force: Vec3,
    pub torque: Vec3,
}

/// the scoring counts, cheap to copy (they ride in every `Snapshot`)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PieceCounts {
    /// balls in each goal, in the order of the setup's goals
    pub goals: [u32; MAX_GOALS],
    pub goal_count: u8,
    /// balls on or beyond a yellow segment and not in a goal
    pub scoring_zone: u32,
    /// bean bags no longer touching their high switch platform
    pub bean_bags_cleared: u32,
    /// balls left in each loading station's supply
    pub supply: [u32; MAX_STATIONS],
    pub station_count: u8,
    /// balls that left the track (out of play)
    pub out_of_play: u32,
}

/// one piece, for the app to draw it where it is
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum PieceRef {
    Ball(u32),
    Switch(u32),
    Block(u32),
    BeanBag(u32),
}

/// where every piece is, for drawing (owner G fills it)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PiecesSnapshot {
    pub counts: PieceCounts,
}

impl PiecesSnapshot {
    /// world position and attitude of one piece, None if there's no such piece
    pub fn pose(&self, _piece: PieceRef) -> Option<(Vec3, Quat)> {
        None
    }
}

/// the pieces' state
#[derive(Clone, Debug, Default)]
pub struct Pieces {}

impl Pieces {
    pub fn new(_setup: &PieceSetup, _seed: u64) -> Pieces {
        Pieces {}
    }

    /// no pieces at all (every other field, the drills)
    pub fn is_empty(&self) -> bool {
        true
    }

    /// one tick: the drone moves pieces, the pieces push back
    pub fn step(&mut self, _drone: &DroneInfluence, _dt: f64) -> Reaction {
        Reaction::default()
    }

    pub fn counts(&self) -> PieceCounts {
        PieceCounts::default()
    }

    pub fn snapshot(&self) -> PiecesSnapshot {
        PiecesSnapshot {
            counts: self.counts(),
        }
    }

    /// a visual observer puts a ball from a loading station's supply on its
    /// loading zone. false if the station is empty or doesn't exist
    pub fn load_ball(&mut self, _station: usize) -> bool {
        false
    }
}
