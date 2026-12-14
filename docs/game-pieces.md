# Game pieces (Fast Track alliance)

This document describes how the simulator models the game pieces of the
Fast Track alliance field: balls in tracks, goals, scoring zones, loading
zones, low and high switches, the blocks on track 4 with their wires, and
bean bags. The code is `crates/sim-core/src/pieces/`; the constants are in
`profiles/game-pieces.toml`; a course becomes a piece setup in
`crates/courses/src/pieces.rs`.

Rules and dimensions are cited from the ADC manual **v1.2 (2026-11-10)**
("manual") and the Fast Track field setup document ("setup"). A v2.0
manual is due on 2026-12-22. Every number lives in a data file (the
element library, the course files, `profiles/game-pieces.toml`), so a
rule change is a data edit, not a code change.

## 1. How the game is played with these pieces

The tracks lie flat on the floor. A drone cannot pick up a ball; it moves
balls with the air its rotors push down (the wake, or prop wash), and with
its hull when it touches a piece. The documents give the following
mechanism.

* **Balls** (1.65 in, 0.12 oz; manual 1.5.3) roll in the track channels
  from the loading zones towards the goals. The ball is wider than the
  channel and rides on its rims.
* **Loading zones** are the end pieces of tracks next to a loading
  station. They are "slightly elevated by an unconnected track segment"
  (manual 1.5.3), so a ball placed there rolls down onto the flat track
  by itself. During the match the visual observers take balls from the
  station's supply (18 per station in v1.2) and place them in the
  adjacent loading zone. Balls may then roll naturally (manual 5).
* **Low switches** are corrugated plastic plates pivoting on a PVC frame.
  They stand on the blue segments of tracks 1 and 3 (setup 5.3, layout
  p40). At rest, one end of the plate lies on the track (manual 1.5.3)
  and stops balls. A drone that tips the plate over its balance point
  drops the other end on the floor. That lifts the track end and opens
  the track until the plate is tipped back.
* **High switches** are plates hung on a cross pole of a keyhole stand,
  43 in and 29 in up (setup 3). Each carries a bean bag on a marked
  square (setup 5.9). A wire ties the other end of the plate to a block
  lying across a blue segment of track 4 (setup 3.7 p33, 5.10 p49). The
  level plate stops the wire end from going down, and the block's weight
  on the wire keeps the plate level. Pushing the bean bag end down, with
  the wake or the hull, lifts the wire end. The wire then lifts the block
  off track 4, and the bean bag slides off once the slope beats its
  friction. A bean bag is cleared when it no longer touches its high
  switch platform (manual 5.1.4).
* **Goals** are triangles of folded corrugated segments at the track ends
  (setup 5.11). A ball that is partially or fully inside a goal is scored
  in it (manual 5.1.1).
* **Scoring zone:** a ball is scored in a scoring zone if it is on or
  beyond a yellow segment and not in a goal (manual 5.1.3). "Beyond"
  means further along the track towards the goal.
* **Out of play:** balls that leave the track are out of play (manual 5).

## 2. Interface

```text
Sim::set_pieces(&PieceSetup)       pieces seeded from the run seed (like set_world)
Sim::load_ball(station) -> bool    queues Command::LoadBall { station }; false if empty
Sim::step                          builds DroneInfluence, calls Pieces::step, adds Reaction
Snapshot.pieces : PieceCounts      every tick (Copy): goals[8], scoring_zone,
                                   bean_bags_cleared, supply[4], out_of_play
Sim::pieces().snapshot()           PiecesSnapshot: every piece's pose and state
PiecesSnapshot::pose(PieceRef)     (position, attitude) for drawing
```

**Frames.** World is the course frame: x points away from the pilot
station, y to the left, z up, in metres.

**Numbering.** `PieceRef::Ball(n)`, `Switch(n)`, `Block(n)` and
`BeanBag(n)` count that kind in the course's element list. Low and high
switches share one numbering. Balls loaded during the match follow the
course's balls in loading order. `courses::elements::piece_ref` (agent C)
uses the same numbering for the visual parts. The test
`switches_share_one_numbering_and_the_high_switch_turns_round` checks that
the two agree.

**Loading.** `Command::LoadBall { station }` goes through the input log, so
a replay loads the same ball on the same tick. `station` is the index
among the field's loading stations, in file order. The observer puts the
ball in the emptier of the zones the station serves (round robin on ties),
at a random spot in the first `loading.placement_share` of the raised
piece. That spot is drawn from a stream seeded by the run seed.
`Sim::load_ball` refuses when the station's supply, less the loads still
queued, is empty.

**Empty pieces.** With no pieces, `Sim::step` does no piece work and draws
no random numbers. Runs stay bit-identical to M4 (test
`empty_pieces_leave_a_run_bit_identical`).

**Reaction.** The force is in the world frame and is added to the drone's
force. The torque about the centre of mass is world frame and is rotated
into the body frame before it is added.

## 3. Models

### 3.1 Rotor wake (`wake.rs`)

Each rotor is an actuator disc. With thrust T, disc area A = πR² and air
density ρ, momentum theory gives the induced speed at the disc:

```text
v_i = sqrt(T / (2 ρ A))
```

Along the slipstream axis the speed follows the vortex-cylinder result
U(x) = v_i (1 + x/√(x²+R²)). It reaches 2 v_i while the stream contracts
to R/√2. Turbulent mixing then makes it a round jet that conserves its
momentum flux T/ρ. The profile is gaussian, the half width grows at the
spreading rate S, and the centre speed falls like 1/x (Pope 2000):

```text
b_core = √(2 ln2) R √(v_i / U)     b = max(S x, b_core)
U_c    = U b_core / b              u(x, r) = U_c exp(−ln2 (r/b)²)
```

The four jets add as momentum: the result is the root-sum-square speed
along the vector sum. Where the jets merge, they act as one jet carrying
the total thrust. The thrust passed in includes ground effect.

**The floor.** An impinging jet stays free down to about 0.14 H above the
floor, where H is the rotor height. Below that, its downward speed falls
linearly to zero at the floor, and a radial wall jet runs out along the
floor (Poreh, Tsuei and Cermak 1967):

```text
U_m(r)   = 1.32 √K / H (r/H)^−1.1     K = T cos(tilt) / ρ
δ(r)     = 0.098 H (r/H)^0.9          height of half speed
u(r, z)  = U_m f(z/δ)                 f = Verhoff's profile
```

Inside the stagnation region (r below the rotor footprint or 0.22 H), the
radial speed grows linearly from zero, capped by what the jets bring down.
Floor flow below `wake.cutoff_speed` counts as still air. A ball at rest
is not even evaluated where the floor flow cannot start it: the bound is
the slowest air whose drag beats rolling resistance, about 1.3 m/s for
the ADC ball. This keeps far pieces cheap.

For a hovering CoDrone EDU (54.8 g, 45 mm props), each rotor gives
T = 0.134 N and v_i = 5.9 m/s. The far-wake speed is about 12 m/s before
mixing.

### 3.2 Tracks (`track.rs`)

A track is the centreline of its pieces (straights; 45°, 90° and 180°
turns, left or right). It is walked by arc length s, from the loading
zone end (s = 0) to the goal end. Curvature is signed, left positive.

The first piece is lifted at its start by `loading_raise` and slopes to
the floor over its length. The channel cross-section is fitted as a
parabola: it lifts the ball's centre from its rest height on the two rims
to the rim top at the escape offset (`ChannelFit`).

A track whose end lies inside a goal triangle is linked to that goal. The
goal-entry arc length is where a ball first overlaps the triangle's inner
edge. The scoring-zone start is the start of the first yellow segment.

### 3.3 Balls (`balls.rs`)

On a track a ball has two states: the arc length s and a small sideways
offset y. Its effective mass is m_eff = m(1 + k), with k = I/(m r²) = 2/3
for a thin hollow sphere.

```text
m_eff s'' = F_air·t − m g sin(slope)
m_eff y'' = F_air·n − N dh/dy − m κ s'²
N         = m g − F_air,z
```

* **Air force.** F_air is sphere drag, ½ ρ C_d A |u_rel| u_rel with
  C_d = 0.47. It is sampled at three heights through the ball. The
  cross-track part below the rims is reduced by `ball.channel_shield`.
* **Rolling resistance.** c_rr N is applied as a velocity projection, so
  a ball whose drive is below c_rr N is exactly at rest.
* **Leaving the track.** A ball pushed sideways past the escape offset
  has rolled over a rim and is out of play.
* **Track ends.** A ball rolling off the loading end, or off a goal end
  that is not inside a goal, is out of play. A ball rolling off a goal
  end inside a goal moves to the goal.
* **In a goal.** The ball rolls on the floor (`floor_rolling_resistance`)
  and bounces off the walls (`wall_restitution`). It counts as in the
  goal from the goal-entry arc length on, so partially inside counts
  (manual 5.1.1).
* **Ball-ball collisions.** Neighbours on a track cannot pass each other;
  they collide one-dimensionally with `ball.restitution`. Balls in a goal
  collide as equal flat spheres.
* **Blocking.** A closed low-switch gate, or a block lying across the
  channel, is a wall the ball stops against (`wall_restitution`, dead
  stop below a small speed).
* **Hull contact.** The drone's hull box touching a ball pushes it
  (penalty contact), and the drone gets the reverse.

### 3.4 Switch plates (`plates.rs`)

A plate is a one-degree-of-freedom hinge about its pivot pipe, which runs
across the plate's middle. The torques about the axis are:

* the plate's weight, with its centre of mass `plate.com_above_pivot`
  over the axis, so a tilted plate wants to fall further;
* bean bags resting on it;
* wake pressure ρ(u·n)|u·n| per area, over a 6 × 2 grid;
* the drone's hull, through penalty contact (with a reaction on the
  drone);
* the wire.

Pivot friction is Coulomb. The end stops bounce slightly.

**Low switch.** The end lying over a track is found from the track
geometry. At rest it lies on the track and closes it: the gate is closed
while the plate's lowest point over the ball's path is below the top of a
ball sitting in the channel. Tipped past its balance point, the plate
falls onto its other end and the track is open until it is tipped back.

**High switch.** At rest the plate is level on its level plate. The wire
is a stiff spring with damping, tied `wire_inset` from the plate's wire
end to the block's eye hook. It is set just taut at the start
(`wire_pretension`). Pushing the bean bag end down lifts the wire end. The
wire's upward pull unloads the block and its horizontal pull drags it
towards the switch, with Coulomb friction on the reduced normal force. The
block stays on the plane it was set on. It stops blocking once it no
longer lies across the channel.

**Bean bags.** A bean bag sits on its plate's marked square
(`high_switch.bag_offset` out on the bean bag end). It slides along the
plate when the slope beats static friction (`bean_bag.static_friction`
= 0.5, so about 27°), with kinetic friction after that. It feels the
wake as a bluff body (`bean_bag.drag_coefficient`). It falls when it
passes the plate's end, and is cleared from then on.

### 3.5 Drone contact (`hull.rs`)

The drone is an oriented box, from its feet to its prop guards. The pieces
see it through a penalty spring-damper with Coulomb friction
(`contact.*`). Each contact force goes to the piece and, reversed, to the
drone. The box is a proxy: it does not model the prop guards' shape or
the props striking a piece.

## 4. Parameters

All constants are in `profiles/game-pieces.toml`, with value, unit,
source and note. Field dimensions are element-library params
(`assets/courses/elements.json`, agent F) and course values.

| group | value | source |
|---|---|---|
| wake: jet spreading S = 0.094 | Pope 2000 | published |
| wake: free down to 0.14 H; wall jet U_m 1.32, exponent 1.1; δ 0.098, exponent 0.9 | Poreh, Tsuei and Cermak 1967 | published |
| wake: stagnation radius 0.22 H; cutoff 0.2 m/s | impinging-jet surveys; numerical | assumed |
| ball: C_d 0.47 | Hoerner 1965 | published |
| ball: c_rr 0.02 in track, 0.015 on floor; k = 2/3; restitution 0.5 / 0.3; channel shield 0.3; track base 2 mm | | assumed |
| plate: 0.65 kg/m², 4 mm, pipe 30 g, centre of mass 13 mm over the axis, pivot friction 0.002 N m, stop restitution 0.2 | | assumed |
| high switch: bag offset 0.152 m, wire inset 0.025 m | setup p25, p48 drawings | figure |
| wire: 2000 N/m, 10 N s/m, pretension 0.08 N | | assumed (numerical stand-ins for a stiff wire) |
| block / bean bag friction 0.4/0.3, 0.5/0.4; bag C_d 1.1 | | assumed |
| contact: 400 N/m, 1 N s/m, μ 0.4, margin 0.02 m | | assumed |
| loading: placement in the first half of the raised piece | | assumed |

Dimensions from the element library include:

* ball 1.65 in, 3.4 g (manual 1.5.3)
* block 3.25 × 1.25 × 0.75 in, 43.9 g
* bean bag 2.5 in, 7.09 g
* plate 20.079 × 9.055 in (setup p23, p36)
* low-switch pivot 5.126 in
* high-switch poles 43 and 29 in, with the pivot 5.906 in above the pole
  (setup p34)
* goal side 24 in, walls 1.674 in

The library marks as assumed or figure-derived: the track piece length,
the turn radius, the channel width and depth, the loading raise, the
low-switch rest angle and travel, the high-switch travel, and the bean
bag thickness.

## 5. Behaviour, as tested

The numbers below are printed by `cargo test -p sim-core --test pieces --
--nocapture` and `cargo test -p courses --test pieces -- --nocapture`.

* **Loading zone roll.** A ball released on a 2 cm raise with c_rr 0.02
  rolls 0.911 m in 4.6 s (top speed 0.39 m/s) and stops. The energy
  estimate without air drag is 0.952 m.
* **Wake push.** Drone hovering (CoDrone EDU, 54.8 g); ball in a straight
  track, 10 cm away horizontally; 3 s:

  | drone bottom above floor | ball 10 cm behind, along the track | ball 10 cm beside the track |
  |---|---|---|
  | 5 cm | 0.45 m, top speed 0.20 m/s | 0 |
  | 10 cm | 0.56 m, top speed 0.24 m/s | 0 |
  | 20 cm | 0.69 m, top speed 0.29 m/s | 0 |

  Air from beside the track presses the ball against the channel wall and
  does not move it along the track. Air from behind moves it. A drone
  taking off with a ball 16 cm ahead in a track blows it 0.69 m along.
* **Switch push.** The vertical push that starts a plate turning, measured
  with a 2 cm probe sinking at 0.5 mm/s (like a spring scale):
  * low switch: 0.026 N at 0.17 m from the pivot. That is the plate's
    weight acting 13 mm over the axis at 32°, plus pivot friction, about
    0.006 N m.
  * high switch: 0.097 N at 0.22 m out on the bean bag end, with the bean
    bag and the block on the wire. In the test geometry the wire pulls at
    about 38° from vertical, and the block starts to slide before it
    lifts.

  For comparison, the drone weighs 0.537 N, so a drone resting on either
  plate tips it.
* **High switch by wake.** A drone hovering 15 cm over the bean bag end
  tips the plate to its travel limit. The bean bag slides off (cleared)
  and the block is dragged off track 4. This holds both on a test field and on
  the bundled alliance field (block 1 freed, block 2 untouched).
* **Alliance field at the start.** Four balls are counted in the scoring
  zone: the two balls on each of tracks 2 and 3 (setup 5.13) lie beyond
  the yellow segments. Supplies are 18 and 18, and nothing moves without
  a drone.
* **Determinism.** The same seed loads balls at the same spots. A run with
  `LoadBall` commands replays bit for bit from its input log.

**Performance** (`cargo run --release -p sim-core --example bench`;
budget 200 µs per step):

| case | µs/step |
|---|---|
| hover, Realistic (no pieces) | 0.66 |
| hover, Realistic, 40 balls, 6 switches, 2 blocks, 2 bean bags | 4.1 |
| flying low over the 40 balls | 2.6 |

These come from one run. Another run on a loaded machine gave 7.3 and
5.8 µs, which is still below 4 % of the budget. The resting-ball bound
(section 3.1) and a tabulated wall-jet profile cut the 40-ball case from
about 30 µs.

## 6. Field checks

These measurements would replace assumed values; each one names the
parameter it sets.

1. **Ball push by a hovering CoDrone EDU.** Hover at 5, 10 and 20 cm, with
   the ball 10 cm behind along a straight track and then 10 cm beside it.
   Record the distance and the time to stop (video against a tape
   measure). This sets `ball.rolling_resistance`, `ball.channel_shield`
   and the wall-jet constants.
2. **Rolling resistance alone.** Release a ball at rest on a loading zone
   and measure where it stops (`ball.rolling_resistance`; also the true
   `loading_raise`).
3. **Switch push force.** Measure with a gram scale or a small spring
   scale at the plate end: the force to tip a low switch over, and the
   force to tip a high switch with its block and bean bag (`plate.*`,
   `wire_pretension`).
4. **Bean bag friction.** Tilt a plate with the bean bag on its square
   until the bag slides; tan of that angle is `bean_bag.static_friction`.
5. **High switch by wake.** Hover over the bean bag end at 10, 15 and
   20 cm and note whether the plate tips and the bag falls. Note the
   wire's slack: the element library gives wire lengths of 62 and 44 in,
   while the straight distance from plate end to block is about 56 and
   39 in, and the sim takes the wire as just taut.
6. **Track channel.** Measure the channel width and rim height and a
   straight piece's length (library values marked assumed).

## 7. Limits

* The wake is a mean flow. It has no swirl, turbulence or inflow above
  the props. It does not bend around pieces, and a tilted drone's wall
  jet is not lopsided.
* Balls in a goal stay in it; balls bouncing over goal walls are not
  modelled. Balls that leave a track stay out of play; they are not
  simulated on the floor.
* A ball cannot jump from one track to another, and loaded balls cannot
  be placed on a full zone.
* The drone's hull is a box. Props striking pieces, and the drone landing
  on a ball, are proxy contact only.
* The wire is a stiff spring and is set taut at the start (see the field
  checks for its documented length).
* The block is a sliding box on its support plane. A real block is lifted
  and swings on the wire towards the switch; the sim only drags it
  sideways, unloaded by the wire. It does not tumble or come back onto
  the track.
