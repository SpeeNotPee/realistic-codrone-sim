# Collisions, landing on elements and the course seen by the sensors

This document describes how the simulator makes a course's solid parts real for the drone (M5): the contact model, the shapes and kinds of solids, the parameters and their sources, landing on elevated surfaces, `Sim::place`, what the sensors see of solids and floor patches, the limits of the model, and the hardware checks it adds. The code lives in `crates/sim-core/src/contact.rs` (contacts), `crates/sim-core/src/world.rs` (shapes, ground queries), `crates/sim-core/src/sensors/` (range, flow and colour against the course), `crates/sim-core/src/estimator.rs` (height over the surface) and `crates/sim-core/src/sim.rs` (wiring, `place`). The tests are `crates/sim-core/tests/collisions.rs` and the unit tests in `contact.rs` and `world.rs`.

## Scope and the two paths

A `World` holds, besides the M2 to M4 sensor geometry (walls, boxes, net panels, the colour card), the course built by the courses crate: `Solid`s (an element's solid parts) and `FloorPatch`es (pads, mats, track pieces lying on the floor).

- **No solids and no patches** (`World::has_course()` is false): the drone meets the floor exactly as in M1, through `contact::step_body` (four feet on the plane z = 0). Free flight, the device emulator without a course, every existing test and the conformance suite take this path, bit for bit as before. Walls, boxes and net panels stay sensor-only.
- **With a course**: `contact::step_body_world` runs the full model below every tick, wherever the drone is. Far from every solid it behaves on the floor like the M1 path (`contact.rs` test `on_the_floor_the_course_model_matches_the_m1_floor`), and it adds the hull against the floor, so a drone that tumbles onto the floor rests on its side or upside down instead of sinking through.

## The drone's collision shape (hull)

| Part | Where (body frame, from the centre of mass) | Source |
| --- | --- | --- |
| Four feet | under the motor hubs, `(±arm_offset, ±arm_offset, −cg_height)` | as M1 (`motors.arm_offset`, `airframe.cg_height`, both assumed) |
| Frame box | `airframe.size` (138.8 × 138.5 mm, published) in x and y, from `contact.hull_clearance` (5 mm, assumed) above the bottom of the feet up to the top of the body (34.8 mm, published) | profile |
| 17 points on the box | its 8 corners, the middles of its 8 top and bottom edges, the top centre | derived |

The feet are the lowest points, so a level drone stands on its feet. With the assumed clearance, a frame tilted by more than atan(5 / (69.4 − 45)) ≈ 12° touches with its edge before its feet. The real outline has round prop guards; the box corners stick out by about 10 mm beyond them.

## Solids: shapes and kinds

`SolidShape` (in the solid's own frame, centred on `Solid::position`, turned by `Solid::attitude`):

| Shape | Used for (courses crate) |
| --- | --- |
| `Cuboid { half }` | cube walls and tops, banners, track walls, goals, net panels |
| `Cylinder { radius, half_height }` (own z axis) | pillars, tunnel sections |
| `Capsule { a, b, radius }` | poles, pipe frames, ring segments of keyholes and the spiral, wires |

`SolidKind` decides the contact law:

| Kind | Law | Parameters (`profiles/cde-default.toml`) |
| --- | --- | --- |
| `Rigid` | hard surface: restitution and Coulomb friction | `contact.rigid_restitution` 0.3, `contact.rigid_friction` 0.4 |
| `Soft` (fabric, foam) | hard surface with almost no bounce and more friction | `contact.soft_restitution` 0.05, `contact.soft_friction` 0.8 |
| `Net { hit_probability }`, cuboid | spring and damper on the centre of mass along the panel's normal (below) | `contact.net_stiffness` 4 N/m, `contact.net_damping` 0.6 N s/m, `contact.net_friction` 0.8 |
| `Net`, other shapes | a dead stop (restitution 0) with the net's friction | as above |

The floor and the floor patches keep the M1 floor values (`contact.restitution` 0.2, `contact.friction` 0.6). All of these values are assumed; each table entry carries a note with the reasoning.

## The contact model

Each 1 ms tick, after the forces have changed the velocities (semi-implicit Euler, `body.rs`):

1. **Broad phase.** Solids whose bounds come within the hull's sphere (radius about 0.1 m) plus the distance a hull point can travel this tick (`|v| dt + |ω| r dt`) plus 1 cm are near. The bounds are axis-aligned boxes kept with each solid (`World::add_solid`), so about 100 solids cost about 100 box-to-point distances per tick.
2. **Narrow phase.**
   - Floor: every hull point and foot against the floor, or the top of the thickest patch under it (normal +z).
   - Points against each near solid: a closed-form signed distance and outward normal (`SolidShape::distance_local`) for points inside the solid's bounds.
   - The frame box against each near solid: separating axes (parry3d) for cuboids; for capsules and cylinders a closed-form search along the pole's axis (the box's signed distance along a segment is convex, so a ternary search finds the closest or deepest point). This catches poles, ring segments and edges that pass between the points, and it still holds when a pole's axis is deep inside the box.
   - A contact is kept when the point would reach the surface within this tick (`gap + v_n dt < 0`): a speculative contact, so a fast drone is stopped at the surface instead of tunnelling through thin solids.
3. **Hard contacts** (floor, rigid, soft): sequential impulses, 8 rounds. The wanted normal speed is `−e v_n` when the approach is faster than `contact.bounce_speed` (0.05 m/s), otherwise just enough to reach the surface by the end of the tick. Friction is Coulomb in the tangent plane, capped at μ times the normal impulse.
4. **Nets** (cuboid panels): the thinnest axis of the cuboid is the panel's normal. When the drone comes within reach of the panel's plane inside its rectangle, the net remembers which side the drone came from. While it holds the drone, the penetration is how far the hull reaches past the plane toward the far side, and the push is an implicit spring and damper on the centre of mass, along the normal toward the remembered side:

   ```text
   impulse = h (k (d − h v_n') − c v_n'),  solved for the velocity v_n' at the end of the step
   ```

   This is unconditionally stable at the 1 ms step. Friction along the panel is capped at `net_friction` times the push. With the profile values a drone hitting a net at 2.5 m/s is stopped within about 14 cm and barely springs back (test `a_net_catches_a_drone_at_full_speed_within_a_short_distance`: 14.2 cm Ideal, 15.0 cm Realistic). The net lets go when the drone is back on its side, clear of the plane, or outside the rectangle. The net does not turn the drone (no torque).
5. **Motion**, then **push-out** of any leftover penetration: out of each touched solid along its deepest point's normal (capped at 2 mm per tick), then up out of the floor.

## The contact report

`Snapshot.contact` (`ContactReport`, plain `Copy` data):

| Field | Meaning |
| --- | --- |
| `floor` | a foot or a hull point is on the floor or on a floor patch |
| `elements` | element ids touched this tick (solids, nets, floor patches the feet are on): the smallest `MAX_TOUCHED` (8), sorted, no repeats |
| `net` | a net holds the drone and pushes on it |
| `support` | the surface with the largest upward contact impulse this tick: `Floor` (bare floor, or a patch without an element), `Element(id)` (a solid's or a patch's element). `None` in the air, and on solids that belong to no element |
| `impact_speed` | the fastest approach speed of any contact this tick, m/s (a resting drone reads about g × 1 ms) |
| `feet`, `feet_down` | world positions of the four feet (FR RR RL FL) and which of them touch anything |
| `surface_height` | height of the surface straight under the bottom range sensor (a cube top, a patch, 0 on the bare floor), m |

`Snapshot.on_ground` is true when the floor is touched or the drone rests on something (`support` is set). Without a course it is the M1 value. `Sim::last_contact()` (the floor part) keeps its M1 meaning.

## Landing on elements, height over a surface

The real CoDrone EDU measures its height with the bottom time-of-flight sensor (fused with the barometer). Its height hold therefore holds the height over whatever is under it: flying over a cube makes it climb by the cube's height, and leaving the cube makes it sink back (assumed from how the sensor works; a hardware check below). The simulator does the same:

- The **surface under the bottom range sensor** is found every tick with a vertical ray against the solids (net solids excluded) and the floor patches (`World::ground_below`). `Estimator::set_surface` receives its height.
- **Ideal** estimate: the true height of the feet over that surface (it was the height over z = 0 before M5; it is unchanged without a course).
- **Realistic** estimate: unchanged. Its height follows the bottom range sensor, which sees the cube top (M4). It starts from the true height over the surface when it is reset.
- The **firmware** is unchanged: touchdown and resting are `estimated height <= firmware.ground_detect_height`. So `Land` over a cube descends to the cube top, cuts the motors at touchdown and ends in Ready `land_time` after the command; a cut drone that comes to rest on a cube goes back to Ready; `TakeOff` from a cube climbs to `takeoff_height` over the cube top.
- The **ground effect** uses the height over the surface under the drone (`Sim::forces`).
- A drone landing across an edge, with its bottom sensor over the floor and its feet on the cube, keeps descending, like the real one, and usually slides or tips off.

Realistic hover wander (3 to 10 cm/s measured, `docs/sensors.md`) over the seconds of a flight is comparable to the large cube's half width (21.6 cm), so landing on a cube by a scripted move succeeds only when the drift allows it, as on the real field. The tests use the large cube in Ideal mode and a 1 m box in Realistic mode for the approach-from-the-floor cases, and the large cube in both modes for take off and land again from its top.

## Setting a drone down: `Sim::place(x, y, yaw)`

A fresh drone set down level at the floor point (x, y) facing `yaw` (rad, left positive, world frame), on top of the highest solid or floor patch there (`World::rest_height`): at rest, motors off (speeds and duties 0), flight state Ready, the estimator reset as at power-on (the next Realistic fuse starts again from the truth), and the telemetry frame zeroed where it stands (position and yaw read 0 there, as at power-on). The battery, the world, the firmware settings (trim, speed level, control and headless modes, LED), the lifetime counters, queued commands and the tick stay. Like `set_world` and `set_environment`, `place` is not part of the input log; a replay that needs it must call it at the same tick. The firmware side is `Firmware::set_down`.

## Sensors and the course

| Sensor | What it sees of the course |
| --- | --- |
| Front and bottom range | rays meet every solid (reflectivity `Solid::reflectivity`) and the tops of floor patches (thickness; `ir_reflectivity` or the floor's). Net solids are netting like net panels: a ray returns with `hit_probability` (Realistic: drawn per ray; Ideal: solid when ≥ 0.5). Net indices run over the panels first, then the net solids (`World::net_count`, `net_hit_probability`) |
| Optical flow (Realistic) | the height over the surface under the drone (cube top, patch) for the flow's scale and minimum height; a patch's `flow_texture` replaces the floor's. Solid tops use the floor's texture (assumed) |
| Colour sensors (landed) | the surface under each sensor: a solid's `color` (cube tops), else a patch's `color` (`None` reads as a plain surface, not a colour target), else the colour card of `set_floor_color` on the bare floor. `sensors::class_under(world, x, y)` gives the floor's class at a point, `sensors::class_below(world, point)` the first surface below a point |
| Barometer | unchanged: the absolute height above the floor |

The M4 models (`docs/sensors.md`) are unchanged: reach from reflectivity, incidence and ambient light, noise growing with distance, the 1.5 m limit, the colour models.

## Determinism and Ideal mode

The contact model draws nothing from the random stream, keeps no unordered state, and iterates solids, patches and contacts in their insertion order, so runs replay bit for bit with a course (test `ideal_stays_clean_and_runs_replay_exactly_in_a_world_full_of_solids`: Ideal with every M4 group at an extreme value flies bit for bit like plain Ideal in a world of about 100 solids, and a Realistic run replays exactly). Collisions are physics, not an environment effect, so they act in both modes.

## Performance

`cargo run --release -p sim-core --example bench` has an alliance-like world case (97 solids: poles, cubes, a ring of capsules, 60 track walls, four perimeter nets, a pillar, and two patches). The budget is 20 µs per step with a full field and 40 balls. Measured on funnymachine while seven other builds were running (load average about 5; the numbers vary by a factor of two to three with the load):

| Case | Before M5 (µs/step) | With M5 (µs/step) |
| --- | --- | --- |
| hover, Ideal, no course | 0.38 | 0.36 |
| position move, Ideal, no course | 0.44 | 0.42 |
| hover, Realistic, no course | 0.67 | 0.64 |
| hover, Realistic, 97 solids | – | 1.80 |
| hover over a cube, Realistic | – | 1.72 |
| landed on a cube, Realistic | – | 4.94 |

A landed drone costs about as much as on the M1 floor path (both solve contacts every tick: about 4 µs for the M1 feet, about 5 µs for the feet and hull points). The broad phase keeps the cost of distant solids low.

## Limits

- The hull is a box, not the round guards; props, guards and the frame do not break or bend, and a crash is not detected by the firmware (`Accident` is not emulated).
- Fabric gives nothing: soft solids are hard surfaces with little bounce. The net acts on the centre of mass and does not turn or tangle the drone.
- Walls, boxes and net panels (the room of the app's free flight scene) are seen by the sensors but do not collide. Course nets that should catch the drone must be `Solid`s of kind `Net`.
- Moving game pieces (balls, switches, blocks, bean bags) are agent G's (`pieces`); they push the drone through their own reaction, not through this model.
- A drone lying on its side or upside down has motors that, in Flight, keep pushing; the firmware does not know it crashed.
- The ground under the drone is one vertical ray from the bottom sensor; a cone-shaped footprint (the range sensor's view) is only in the range sensor itself.
- `place` is not logged for replays.

## Hardware checks

1. Height hold over an obstacle: hover at 75 cm, fly slowly over a 50 cm cube, log the bottom range, the height estimate and the true height (tape or video). Expected: the drone climbs to about 75 cm over the cube top, and sinks back beyond it.
2. Landing on a cube top: `land()` over the large cube, time Landing to Ready and check that the motors stop at touchdown, as on the floor.
3. Take off from a cube top: the hover height above the cube top after `takeoff()`.
4. Side hit on a 1 in PVC pipe at about 1 m/s and at full speed: the rebound speed from video (restitution), whether the drone stays up.
5. Full speed into the field net: how far the net stretches, the rebound, whether the drone falls.
6. A drop onto a cube top from about 0.75 m with the motors cut: the bounce height and whether it tumbles.
7. Tilt at which the frame touches before the feet (the frame's clearance above the bottom of the feet), and the guards' outline.
8. Friction of the frame on a PVC pipe, painted wood and fabric (tilt-table angle at which it slides).
9. Colour sensor readings on the cube top and on the landing pad's colours.
10. Bottom range and optical flow over a landing pad or mat (thickness, texture, infrared return).
