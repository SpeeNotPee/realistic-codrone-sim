//! game pieces of the Fast Track alliance field: balls rolling in the tracks,
//! goals, scoring zones, loading zones, low and high switches, the blocks on
//! track 4 with their wires, and bean bags. the drone moves them with its
//! rotor wake and by bumping into them, and they push back.
//!
//! ```text
//!   drone ──thrust──> wake (wake.rs: rotor jets + floor wall jet)
//!     │                 │ drag on balls, pressure on plates and bean bags
//!     │ hull box        v
//!     └──contact──> balls (1-d along a track + sideways in the channel)
//!                   switch plates (1 dof hinges) ──wire──> blocks
//!                   bean bags (slide on high switch plates)
//!   reaction <──────┘ (contact forces back on the drone)
//! ```
//!
//! frames: world = course frame (x away from the pilot station, y left, z up,
//! metres). piece numbering (`PieceRef`): the order of that kind in the
//! course's element list (balls, then the loaded balls in loading order;
//! switches low and high together; blocks; bean bags).
//!
//! deterministic: the only random draws are where a visual observer drops a
//! loaded ball, from a stream seeded by the sim's run seed. no pieces = no
//! work and no draws (bit-identical runs). docs/game-pieces.md has the models,
//! the parameters (profiles/game-pieces.toml) and what's assumed.

pub mod hull;
pub mod params;
pub mod track;
pub mod wake;

mod balls;
mod plates;

use crate::math::{Quat, Vec3};
use crate::rng::Rng;
use hull::Hull;
pub use params::PieceParams;
use track::{ChannelFit, TrackPath};
pub use wake::{Wake, air_velocity};

/// most goals the counts carry
pub const MAX_GOALS: usize = 8;
/// most loading stations the counts carry
pub const MAX_STATIONS: usize = 4;

/// xor'd into the run seed for the pieces' own random stream
pub const PIECES_STREAM: u64 = 0x6A3E_B411_5EED_0005;

/// manual 1.5.3: a ball is 1.65 in across
pub const BALL_DIAMETER: f64 = 1.65 * 0.0254;
/// manual 1.5.3: a ball weighs about 0.12 oz
pub const BALL_MASS: f64 = 0.12 * 0.028_349_523_125;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackPiece {
    Straight,
    Turn45,
    Turn90,
    Turn180,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackColor {
    Green,
    Blue,
    Yellow,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TurnSide {
    #[default]
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TrackSegment {
    pub piece: TrackPiece,
    pub color: TrackColor,
    /// turns only
    pub side: TurnSide,
}

/// one track, SI, world frame
#[derive(Clone, Debug, PartialEq)]
pub struct TrackSetup {
    pub id: String,
    /// floor point where the path starts (the loading zone end)
    pub start: Vec3,
    /// heading of the first piece, rad, left positive
    pub yaw: f64,
    pub segments: Vec<TrackSegment>,
    pub piece_length: f64,
    pub turn_radius: f64,
    pub channel_width: f64,
    pub channel_depth: f64,
    /// height the unconnected piece lifts the start by (0 = flat)
    pub loading_raise: f64,
}

/// a triangle goal: one corner along its local +x
#[derive(Clone, Debug, PartialEq)]
pub struct GoalSetup {
    pub id: String,
    /// floor centroid
    pub center: Vec3,
    pub yaw: f64,
    pub side_length: f64,
    pub wall_height: f64,
    pub wall_thickness: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SwitchKind {
    /// rests on the floor with one end of its plate on a track
    Low,
    /// on a pole, holds a bean bag, wired to a block
    High,
}

/// a switch plate on its pivot. local x along the plate. low switch: the end
/// over a track rests on it (found from the tracks). high switch: the -x end
/// carries the wire, the +x end the bean bag and tips down
#[derive(Clone, Debug, PartialEq)]
pub struct SwitchSetup {
    pub id: String,
    pub kind: SwitchKind,
    /// floor point under the pivot
    pub base: Vec3,
    pub yaw: f64,
    /// the pivot axle's height above the floor (high switches: the cross
    /// pole's height plus the hanger)
    pub height: f64,
    pub plate_length: f64,
    pub plate_width: f64,
    /// plate slope at rest, rad (low: one end down on the track; high: 0, level)
    pub rest_angle: f64,
    /// how far the plate can turn from rest, rad
    pub travel: f64,
    /// high switches: index of the block in `blocks` the wire pulls
    pub wire_to: Option<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BlockSetup {
    pub id: String,
    /// floor centre
    pub center: Vec3,
    /// direction of its length, rad
    pub yaw: f64,
    pub length: f64,
    pub width: f64,
    pub height: f64,
    /// kg (manual 1.5.3: about 1.55 oz)
    pub mass: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BeanBagSetup {
    pub id: String,
    /// the high switch (index in `switches`) it starts on, at the plate's
    /// marked square; None = lying at `position`
    pub on: Option<usize>,
    pub position: Vec3,
    pub yaw: f64,
    pub size: f64,
    pub thickness: f64,
    /// kg (manual 1.5.3: about 0.25 oz)
    pub mass: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BallSetup {
    pub id: String,
    /// the track (index in `tracks`) it starts on, `at` m along it
    pub track: Option<usize>,
    pub at: f64,
    /// without a track: where it starts (on a track, in a goal or on the floor)
    pub position: Vec3,
    pub diameter: f64,
    pub mass: f64,
}

/// a loading station: its supply and the tracks whose loading zones it feeds
#[derive(Clone, Debug, PartialEq)]
pub struct StationSetup {
    pub id: String,
    pub supply: u32,
    /// indices in `tracks`
    pub serves: Vec<usize>,
}

/// size of the balls the visual observers load
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BallSpec {
    pub diameter: f64,
    pub mass: f64,
}

impl Default for BallSpec {
    fn default() -> Self {
        BallSpec {
            diameter: BALL_DIAMETER,
            mass: BALL_MASS,
        }
    }
}

/// everything the pieces need to start a match: track paths, goals, zones,
/// switches, blocks, bean bags and the balls' start spots. built from a
/// course by `courses::pieces` (owner G). SI, world frame. empty = no pieces
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PieceSetup {
    pub tracks: Vec<TrackSetup>,
    pub goals: Vec<GoalSetup>,
    pub switches: Vec<SwitchSetup>,
    pub blocks: Vec<BlockSetup>,
    pub bean_bags: Vec<BeanBagSetup>,
    pub balls: Vec<BallSetup>,
    pub stations: Vec<StationSetup>,
    /// what the loading stations hold
    pub loaded_ball: BallSpec,
    /// physics constants; None = the bundled profiles/game-pieces.toml
    pub params: Option<PieceParams>,
}

impl PieceSetup {
    pub fn is_empty(&self) -> bool {
        self.tracks.is_empty()
            && self.goals.is_empty()
            && self.switches.is_empty()
            && self.blocks.is_empty()
            && self.bean_bags.is_empty()
            && self.balls.is_empty()
            && self.stations.is_empty()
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
    /// world, rad/s
    pub angular_velocity: Vec3,
    /// world positions of the rotor hubs, order FR RR RL FL
    pub rotors: [Vec3; 4],
    /// thrust of each rotor, N
    pub thrust: [f64; 4],
    /// rotor radius, m
    pub rotor_radius: f64,
    /// kg/m3
    pub air_density: f64,
    /// the drone's outline as a box, body frame, relative to the centre of
    /// mass (feet to prop guards)
    pub hull_min: Vec3,
    pub hull_max: Vec3,
}

impl DroneInfluence {
    /// no drone: motors off, a kilometre up (pieces left to themselves)
    pub fn absent() -> DroneInfluence {
        let far = Vec3::new(0.0, 0.0, 1000.0);
        DroneInfluence {
            position: far,
            attitude: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            rotors: [far; 4],
            thrust: [0.0; 4],
            rotor_radius: 0.0,
            air_density: 0.0,
            hull_min: Vec3::ZERO,
            hull_max: Vec3::ZERO,
        }
    }
}

/// what the pieces push back on the drone with, world frame, about its
/// centre of mass
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reaction {
    pub force: Vec3,
    pub torque: Vec3,
}

impl Reaction {
    fn add(&mut self, at: Vec3, force: Vec3, centre: Vec3) {
        self.force += force;
        self.torque += (at - centre).cross(force);
    }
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

/// where a ball is, for the scoreboard and the app
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BallPlace {
    /// in a track's channel, `s` m from its loading end
    Track { track: u32, s: f64 },
    /// in a goal (fallen off a track end into it, or still on the track
    /// inside the triangle)
    Goal(u32),
    /// left the track: out of play
    Out,
}

/// a moving piece's pose: its body centre (ball centre, plate centre on the
/// pivot axis, block centre, bean bag centre) and attitude (x along its
/// length, z up when it rests flat)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PieceView {
    pub position: Vec3,
    pub attitude: Quat,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BallView {
    pub pose: PieceView,
    pub place: BallPlace,
    /// counts for the scoring zone right now
    pub scoring_zone: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwitchView {
    pub pose: PieceView,
    pub kind: SwitchKind,
    /// rad turned from rest (0 = as set up)
    pub turned: f64,
    /// low switch: its track is open (the plate's end is off it)
    pub open: bool,
    /// low switch: the track (index in `PieceSetup::tracks`) its end rests on
    pub track: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlockView {
    pub pose: PieceView,
    /// still across its track, stopping balls
    pub blocking: bool,
    /// the track (index in `PieceSetup::tracks`) it was set across
    pub track: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeanBagView {
    pub pose: PieceView,
    pub cleared: bool,
}

/// where every piece is, for drawing
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PiecesSnapshot {
    pub counts: PieceCounts,
    pub balls: Vec<BallView>,
    pub switches: Vec<SwitchView>,
    pub blocks: Vec<BlockView>,
    pub bean_bags: Vec<BeanBagView>,
}

impl PiecesSnapshot {
    /// world pose (body centre, attitude) of one piece, None if there's no
    /// such piece. see `PieceView` for which point
    pub fn pose(&self, piece: PieceRef) -> Option<(Vec3, Quat)> {
        let v = match piece {
            PieceRef::Ball(i) => self.balls.get(i as usize)?.pose,
            PieceRef::Switch(i) => self.switches.get(i as usize)?.pose,
            PieceRef::Block(i) => self.blocks.get(i as usize)?.pose,
            PieceRef::BeanBag(i) => self.bean_bags.get(i as usize)?.pose,
        };
        Some((v.position, v.attitude))
    }
}

// ------------------------------------------------------------------ state

#[derive(Clone, Debug)]
struct Track {
    path: TrackPath,
    /// start of the first yellow piece (the scoring zone from there on)
    zone: Option<f64>,
    /// the goal the far end runs into, and the arc length from which a ball
    /// on the track is (partly) inside it
    goal: Option<(usize, f64)>,
    /// low switch plates and blocks across this track
    barriers: Vec<Barrier>,
    /// ball indices on this track, by arc length
    order: Vec<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum BarrierKind {
    Gate(usize),
    Block(usize),
}

#[derive(Clone, Copy, Debug)]
struct Barrier {
    kind: BarrierKind,
    /// the stretch of track it covers
    lo: f64,
    hi: f64,
    closed: bool,
}

#[derive(Clone, Debug)]
struct Goal {
    /// inner corners (inside the walls), world, counter clockwise
    corners: [Vec3; 3],
    /// balls in it (fallen off a track end)
    balls: Vec<usize>,
}

impl Goal {
    fn new(g: &GoalSetup) -> Goal {
        let (c, s) = (g.yaw.cos(), g.yaw.sin());
        // circumradius of the inner triangle: the walls take their
        // thickness off each side's inradius
        let inr = (g.side_length / (2.0 * 3f64.sqrt()) - g.wall_thickness).max(0.0);
        let r = 2.0 * inr;
        let corners = [0.0f64, 120.0, 240.0].map(|deg| {
            let a = deg.to_radians();
            let (lx, ly) = (r * a.cos(), r * a.sin());
            Vec3::new(
                g.center.x + c * lx - s * ly,
                g.center.y + s * lx + c * ly,
                g.center.z,
            )
        });
        Goal {
            corners,
            balls: Vec::new(),
        }
    }

    /// horizontal distance from (x, y) to the triangle (0 inside)
    fn distance(&self, x: f64, y: f64) -> f64 {
        let mut inside = true;
        let mut best = f64::MAX;
        for i in 0..3 {
            let a = self.corners[i];
            let b = self.corners[(i + 1) % 3];
            let (ex, ey) = (b.x - a.x, b.y - a.y);
            let (px, py) = (x - a.x, y - a.y);
            // ccw: inside is to the left of every edge
            if ex * py - ey * px < 0.0 {
                inside = false;
            }
            let len2 = ex * ex + ey * ey;
            let t = if len2 > 0.0 {
                ((px * ex + py * ey) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (dx, dy) = (px - t * ex, py - t * ey);
            best = best.min((dx * dx + dy * dy).sqrt());
        }
        if inside { 0.0 } else { best }
    }

    /// the inward edges as (point, inward unit normal)
    fn edges(&self) -> [(Vec3, Vec3); 3] {
        let mut out = [(Vec3::ZERO, Vec3::ZERO); 3];
        for (i, o) in out.iter_mut().enumerate() {
            let a = self.corners[i];
            let b = self.corners[(i + 1) % 3];
            let e = b - a;
            let n = Vec3::new(-e.y, e.x, 0.0);
            *o = (a, n / n.norm().max(1e-12));
        }
        out
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Place {
    Track(usize),
    Goal(usize),
    Out,
}

#[derive(Clone, Debug)]
struct Ball {
    radius: f64,
    mass: f64,
    place: Place,
    /// on a track: arc length and its rate, sideways offset and its rate
    s: f64,
    ds: f64,
    y: f64,
    dy: f64,
    /// arc length before this tick's move (barriers see where it came from)
    prev: f64,
    fit: ChannelFit,
    /// world centre and velocity (kept for goals, out of play and drawing)
    pos: Vec3,
    vel: Vec3,
    /// for drawing it rolling
    spin: Quat,
}

#[derive(Clone, Debug)]
struct Switch {
    kind: SwitchKind,
    /// pivot axis point (plate centre), world
    pivot: Vec3,
    yaw: f64,
    length: f64,
    width: f64,
    /// slope of the +x end at rest
    alpha_rest: f64,
    /// +1: turning from rest raises the +x end, -1: lowers it
    dir: f64,
    travel: f64,
    /// turned from rest, rad, and its rate
    phi: f64,
    omega: f64,
    /// last tick's angular acceleration (bean bags ride on it)
    accel: f64,
    inertia: f64,
    mass: f64,
    thickness: f64,
    /// low switch: the track and the plate's horizontal offset over it
    gate: Option<Gate>,
    /// high switch: the wire to a block
    wire: Option<Wire>,
    /// bean bag loads from last tick: (u along the plate, normal force)
    loads: Vec<(f64, f64)>,
}

#[derive(Clone, Copy, Debug)]
struct Gate {
    track: usize,
    s: f64,
    /// horizontal distance of the track from the pivot along the plate, signed
    reach: f64,
    /// the plate's underside must be above this for a ball to pass, m
    clear: f64,
    /// the ball's half width: a plate end this close to the centreline
    /// still meets it, m
    half: f64,
}

#[derive(Clone, Copy, Debug)]
struct Wire {
    block: usize,
    /// attach point along the plate, m (negative: the -x end)
    u: f64,
    rest: f64,
    tension: f64,
    /// force on the block this tick
    pull: Vec3,
}

#[derive(Clone, Debug)]
struct Block {
    pos: Vec3,
    vel: Vec3,
    yaw: f64,
    length: f64,
    width: f64,
    height: f64,
    mass: f64,
    /// the track and arc length it lies across at the start
    crossing: Option<(usize, f64)>,
    blocking: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum BagState {
    /// on switch i at plate coordinates (u, v)
    OnPlate(usize),
    /// fell off its switch
    Cleared,
    /// never was on a switch
    Loose,
}

#[derive(Clone, Debug)]
struct Bag {
    state: BagState,
    u: f64,
    v: f64,
    du: f64,
    dv: f64,
    size: f64,
    thickness: f64,
    mass: f64,
    pos: Vec3,
    yaw: f64,
}

#[derive(Clone, Debug)]
struct Station {
    supply: u32,
    serves: Vec<usize>,
    /// round robin between the zones it feeds on ties
    next: usize,
}

/// the pieces' state
#[derive(Clone, Debug, Default)]
pub struct Pieces {
    p: Option<Box<PieceParams>>,
    tracks: Vec<Track>,
    goals: Vec<Goal>,
    switches: Vec<Switch>,
    blocks: Vec<Block>,
    bags: Vec<Bag>,
    balls: Vec<Ball>,
    stations: Vec<Station>,
    loaded: BallSpec,
    rng: Option<Rng>,
    counts: PieceCounts,
    empty: bool,
}

impl Pieces {
    pub fn new(setup: &PieceSetup, seed: u64) -> Pieces {
        if setup.is_empty() {
            return Pieces {
                empty: true,
                ..Pieces::default()
            };
        }
        let p = setup.params.clone().unwrap_or_else(PieceParams::bundled);
        let mut out = Pieces {
            tracks: Vec::new(),
            goals: setup.goals.iter().map(Goal::new).collect(),
            switches: Vec::new(),
            blocks: Vec::new(),
            bags: Vec::new(),
            balls: Vec::new(),
            stations: setup
                .stations
                .iter()
                .map(|s| Station {
                    supply: s.supply,
                    serves: s
                        .serves
                        .iter()
                        .copied()
                        .filter(|t| *t < setup.tracks.len())
                        .collect(),
                    next: 0,
                })
                .collect(),
            loaded: setup.loaded_ball,
            rng: Some(Rng::new(seed ^ PIECES_STREAM)),
            counts: PieceCounts::default(),
            empty: false,
            p: None,
        };
        let ball_radius = setup
            .balls
            .iter()
            .map(|b| b.diameter)
            .fold(setup.loaded_ball.diameter, f64::max)
            * 0.5;
        for t in &setup.tracks {
            let path = TrackPath::new(t);
            let zone = path.first(TrackColor::Yellow);
            let goal = goal_at_end(&path, &out.goals, ball_radius);
            out.tracks.push(Track {
                path,
                zone,
                goal,
                barriers: Vec::new(),
                order: Vec::new(),
            });
        }
        out.blocks = setup.blocks.iter().map(|b| out.new_block(b)).collect();
        for (i, b) in out.blocks.iter().enumerate() {
            if let Some((t, s)) = b.crossing {
                let half = 0.5 * b.width;
                out.tracks[t].barriers.push(Barrier {
                    kind: BarrierKind::Block(i),
                    lo: s - half,
                    hi: s + half,
                    closed: true,
                });
            }
        }
        for (i, s) in setup.switches.iter().enumerate() {
            let sw = out.new_switch(s, &p, ball_radius);
            if let Some(g) = sw.gate {
                // the plate's width covers the track
                let half = 0.5 * sw.width;
                out.tracks[g.track].barriers.push(Barrier {
                    kind: BarrierKind::Gate(i),
                    lo: g.s - half,
                    hi: g.s + half,
                    closed: true,
                });
            }
            out.switches.push(sw);
        }
        // wires, once both ends exist
        for (i, s) in setup.switches.iter().enumerate() {
            if let Some(b) = s.wire_to.filter(|b| *b < out.blocks.len()) {
                out.attach_wire(i, b, &p);
            }
        }
        for b in &setup.bean_bags {
            let bag = out.new_bag(b, &p);
            out.bags.push(bag);
        }
        for b in &setup.balls {
            out.add_ball(b, &p);
        }
        out.p = Some(Box::new(p));
        out.refresh(true);
        out.update_counts();
        out
    }

    /// no pieces at all (every other field, the drills)
    pub fn is_empty(&self) -> bool {
        self.empty || self.p.is_none()
    }

    /// the constants in use
    pub fn params(&self) -> Option<&PieceParams> {
        self.p.as_deref()
    }

    /// one tick: the drone moves pieces, the pieces push back
    pub fn step(&mut self, drone: &DroneInfluence, dt: f64) -> Reaction {
        let Some(p) = self.p.take() else {
            return Reaction::default();
        };
        let wake = Wake::new(drone, &p.wake);
        let hull = Hull::new(drone);
        let mut reaction = Reaction::default();
        self.step_switches(&p, &wake, &hull, dt, &mut reaction);
        self.step_blocks(&p, dt);
        self.step_bags(&p, &wake, &hull, dt, &mut reaction);
        self.refresh(false);
        self.step_balls(&p, &wake, &hull, dt, &mut reaction);
        self.update_counts();
        self.p = Some(p);
        reaction
    }

    pub fn counts(&self) -> PieceCounts {
        self.counts
    }

    pub fn snapshot(&self) -> PiecesSnapshot {
        let balls = self
            .balls
            .iter()
            .map(|b| BallView {
                pose: PieceView {
                    position: b.pos,
                    attitude: b.spin,
                },
                place: match b.place {
                    Place::Track(t) => match self.tracks[t].goal {
                        Some((g, enter)) if b.s >= enter => BallPlace::Goal(g as u32),
                        _ => BallPlace::Track {
                            track: t as u32,
                            s: b.s,
                        },
                    },
                    Place::Goal(g) => BallPlace::Goal(g as u32),
                    Place::Out => BallPlace::Out,
                },
                scoring_zone: self.in_zone(b),
            })
            .collect();
        let switches = self
            .switches
            .iter()
            .enumerate()
            .map(|(i, s)| SwitchView {
                pose: PieceView {
                    position: s.pivot,
                    attitude: s.attitude(),
                },
                kind: s.kind,
                turned: s.phi,
                open: s.gate.is_some() && !self.gate_closed(i),
                track: s.gate.as_ref().map(|g| g.track),
            })
            .collect();
        let blocks = self
            .blocks
            .iter()
            .map(|b| BlockView {
                pose: PieceView {
                    position: b.pos + Vec3::new(0.0, 0.0, 0.5 * b.height),
                    attitude: Quat::from_euler(0.0, 0.0, b.yaw),
                },
                blocking: b.blocking,
                track: b.crossing.map(|(t, _)| t),
            })
            .collect();
        let bean_bags = self
            .bags
            .iter()
            .map(|b| BeanBagView {
                pose: PieceView {
                    position: b.pos,
                    attitude: match b.state {
                        BagState::OnPlate(s) => {
                            self.switches[s].attitude() * Quat::from_euler(0.0, 0.0, b.yaw)
                        }
                        _ => Quat::from_euler(0.0, 0.0, b.yaw),
                    },
                },
                cleared: b.state == BagState::Cleared,
            })
            .collect();
        PiecesSnapshot {
            counts: self.counts,
            balls,
            switches,
            blocks,
            bean_bags,
        }
    }

    /// a visual observer could put a ball on one of this station's loading
    /// zones now (`pending` loads already queued for it)
    pub fn can_load(&self, station: usize, pending: u32) -> bool {
        self.stations
            .get(station)
            .is_some_and(|s| s.supply > pending && !s.serves.is_empty())
    }

    /// a visual observer puts a ball from a loading station's supply on its
    /// loading zone (the emptier one of the zones it feeds, alternating on
    /// ties). false if the station is empty, doesn't exist or its zones are
    /// full
    pub fn load_ball(&mut self, station: usize) -> bool {
        let Some(p) = self.p.take() else {
            return false;
        };
        let ok = self.load(station, &p);
        self.p = Some(p);
        if ok {
            self.update_counts();
        }
        ok
    }

    fn load(&mut self, station: usize, p: &PieceParams) -> bool {
        let Some(st) = self.stations.get(station) else {
            return false;
        };
        if st.supply == 0 || st.serves.is_empty() {
            return false;
        }
        let n = st.serves.len();
        // zones by how many balls sit in them, round robin on ties
        let mut picks: Vec<(usize, usize)> = (0..n)
            .map(|k| {
                let i = (st.next + k) % n;
                let t = st.serves[i];
                let zone = self.tracks[t].path.loading_length() + self.loaded.diameter;
                let busy = self.tracks[t]
                    .order
                    .iter()
                    .filter(|b| self.balls[**b].s <= zone)
                    .count();
                (busy, i)
            })
            .collect();
        picks.sort_by_key(|(busy, _)| *busy);
        let u = self.rng.as_mut().map(|r| r.next_f64()).unwrap_or(0.5);
        for (_, i) in picks {
            let t = self.stations[station].serves[i];
            if let Some(s) = self.free_spot(t, u, p) {
                let b = BallSetup {
                    id: String::new(),
                    track: Some(t),
                    at: s,
                    position: Vec3::ZERO,
                    diameter: self.loaded.diameter,
                    mass: self.loaded.mass,
                };
                self.add_ball(&b, p);
                let st = &mut self.stations[station];
                st.supply -= 1;
                st.next = (i + 1) % n;
                return true;
            }
        }
        false
    }

    /// somewhere in the first part of track t's loading zone with no ball
    fn free_spot(&self, t: usize, u: f64, p: &PieceParams) -> Option<f64> {
        let r = 0.5 * self.loaded.diameter;
        let zone = self.tracks[t].path.loading_length().max(2.0 * r);
        let span = (p.loading.placement_share * zone - 2.0 * r).max(0.0);
        let free = |s: f64| {
            self.tracks[t].order.iter().all(|b| {
                let o = &self.balls[*b];
                (o.s - s).abs() >= o.radius + r
            })
        };
        let first = r + u * span;
        if free(first) {
            return Some(first);
        }
        let mut s = r;
        while s <= zone - r + 1e-9 {
            if free(s) {
                return Some(s);
            }
            s += 0.25 * r;
        }
        None
    }

    fn in_zone(&self, b: &Ball) -> bool {
        match b.place {
            Place::Track(t) => {
                let tr = &self.tracks[t];
                let in_goal = tr.goal.is_some_and(|(_, enter)| b.s >= enter);
                !in_goal && tr.zone.is_some_and(|z| b.s >= z)
            }
            _ => false,
        }
    }

    fn update_counts(&mut self) {
        let mut c = PieceCounts {
            goal_count: self.goals.len().min(MAX_GOALS) as u8,
            station_count: self.stations.len().min(MAX_STATIONS) as u8,
            ..PieceCounts::default()
        };
        for b in &self.balls {
            match b.place {
                Place::Track(t) => match self.tracks[t].goal {
                    Some((g, enter)) if b.s >= enter => {
                        if g < MAX_GOALS {
                            c.goals[g] += 1;
                        }
                    }
                    _ => {
                        if self.in_zone(b) {
                            c.scoring_zone += 1;
                        }
                    }
                },
                Place::Goal(g) => {
                    if g < MAX_GOALS {
                        c.goals[g] += 1;
                    }
                }
                Place::Out => c.out_of_play += 1,
            }
        }
        c.bean_bags_cleared = self
            .bags
            .iter()
            .filter(|b| b.state == BagState::Cleared)
            .count() as u32;
        for (i, s) in self.stations.iter().take(MAX_STATIONS).enumerate() {
            c.supply[i] = s.supply;
        }
        self.counts = c;
    }

    /// recompute which barriers are closed (low switch plates down on their
    /// track, blocks still across theirs)
    fn refresh(&mut self, _first: bool) {
        for t in 0..self.tracks.len() {
            for k in 0..self.tracks[t].barriers.len() {
                let closed = match self.tracks[t].barriers[k].kind {
                    BarrierKind::Gate(i) => self.gate_closed(i),
                    BarrierKind::Block(i) => self.blocks[i].blocking,
                };
                self.tracks[t].barriers[k].closed = closed;
            }
        }
    }
}

/// the goal a track's far end runs into, and from what arc length a ball on
/// the track touches the goal's inside
fn goal_at_end(path: &TrackPath, goals: &[Goal], r: f64) -> Option<(usize, f64)> {
    let len = path.length();
    let (end, _) = path.at(len);
    let g = goals.iter().position(|g| g.distance(end.x, end.y) <= r)?;
    let step = 0.002;
    let mut s = len;
    while s > 0.0 {
        let (p, _) = path.at(s - step);
        if goals[g].distance(p.x, p.y) > r {
            break;
        }
        s -= step;
    }
    Some((g, s.max(0.0)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_goal_triangle_has_its_corner_along_x_and_walls_inside() {
        let g = Goal::new(&GoalSetup {
            id: "g".into(),
            center: Vec3::new(1.0, 0.0, 0.0),
            yaw: 0.0,
            side_length: 24.0 * 0.0254,
            wall_height: 0.05,
            wall_thickness: 0.0,
        });
        let side = 24.0 * 0.0254;
        assert!((g.corners[0].x - (1.0 + side / 3f64.sqrt())).abs() < 1e-12);
        assert_eq!(g.distance(1.0, 0.0), 0.0);
        let inr = side / (2.0 * 3f64.sqrt());
        assert!((g.distance(1.0 - inr - 0.1, 0.0) - 0.1).abs() < 1e-9);
        for (a, n) in g.edges() {
            // centroid is on the inner side of every edge
            assert!((Vec3::new(1.0, 0.0, 0.0) - a).dot(n) > 0.0);
        }
    }

    #[test]
    fn empty_setups_make_empty_pieces_that_do_nothing() {
        let mut p = Pieces::new(&PieceSetup::default(), 7);
        assert!(p.is_empty());
        assert!(Pieces::default().is_empty());
        assert!(!p.load_ball(0));
        assert_eq!(p.counts(), PieceCounts::default());
        assert_eq!(p.snapshot(), PiecesSnapshot::default());
    }
}
