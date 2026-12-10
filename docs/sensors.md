# Sensors, estimator and world

This document describes how the simulator models the CoDrone EDU's sensors (M4), the estimator the emulated firmware flies on, and the world shapes the range sensors see. The code lives in `crates/sim-core/src/sensors/` (models), `crates/sim-core/src/estimator.rs` (fusion), `crates/sim-core/src/world.rs` (shapes) and `crates/sim-core/src/effects/sensors.rs` (effect sizes for the panel). Every number comes from a data file: the `[sensors]` and `[targets]` tables of `profiles/cde-default.toml`, `profiles/floors.toml` and `profiles/surface-colors.toml`. Each entry there carries its unit, source and a note. Measured values cite `docs/hardware-notes.md`; everything marked `source = "assumed"` is a placeholder until a hardware check measures it.

## Modes

**Ideal.** Sensors read the truth. There is no noise, bias, drift or environment effect, and the sensor code never draws from the run's random generator, so two Ideal runs with different seeds are identical (test `ideal_sensors_are_exact_and_draw_nothing`). The estimator returns the truth. The hard limits of the real drone stay, so code cannot learn to rely on readings the real drone can't produce:

- a range sensor times out beyond `range_max` (1.5 m) and reports `range_timeout_reading` (9999 mm on the wire, `None` in `SensorReadings`);
- it never reads below `range_min_reading` (9 mm);
- the bottom range reads exactly 0 while landed (flight state Ready);
- the colour sensors read only while landed;
- on the ground, the front range cone meets the floor 10 to 25 cm ahead (measured, `docs/hardware-notes.md`, "Front range on the ground").

**Realistic.** Every model below is active. All randomness comes from the run's one seeded generator (`sim_core::rng`), so a replay is bit-identical (test `realistic_sensor_runs_replay_bit_for_bit`, and the M1 replay test). The base noise and drift of each sensor belong to Realistic mode itself, not to an environment group. The environment groups (Lighting, Floor, Condition) change the models; a disabled group means the reference conditions under which the drift was measured: the `reference` floor of `floors.toml` and `sensors.reference_lux`.

## Where the readings go

`Snapshot::sensors` (`SensorReadings`) holds the latest sample of every sensor:

| Field | Meaning |
| --- | --- |
| `front_range_m`, `bottom_range_m` | m; `None` = timed out. Bottom is `Some(0.0)` while landed |
| `flow_velocity` | body frame m/s (x forward, y left), scaled by the firmware's height estimate |
| `flow_quality` | 0..1 (Ideal: 1) |
| `pressure_pa` | barometer, Pa |
| `drone_temperature_c` | the drone's internal temperature (not the room's) |
| `accel` | specific force, body frame, m/s² (about +9.8 on z at rest) |
| `gyro` | body rates, rad/s |
| `colors` | `ColorReading { hsvl: [[i16; 4]; 2], class: [ColorClass; 2] }`, front then rear; `None` in the air |

The device emulator builds its telemetry replies from these readings (`crates/device-emulator/src/replies.rs`): Range, Altitude (barometer and drone temperature), Motion and RawMotion (accelerometer and gyro), RawFlow, CardColor. The control port's `snapshot` adds them under `sensors` (`docs/emulator.md`). `Snapshot::front_range` is unchanged: the true distance along the nose, with no limit.

## Update rates

The IMU samples every 1 ms tick. The other sensors sample at their own rates and hold the last value in between: range `range_rate` (30 Hz), optical flow `flow_rate` (100 Hz), barometer and temperature `baro_rate` (50 Hz), colour `color_rate` (20 Hz, landed only). All four rates are assumed; the spec lists the real update rates as a hardware check. The estimator uses a slow sensor only on the tick it produced a new sample (`Fresh`).

## Range sensors (front and bottom)

Each time-of-flight sensor looks along a cone: the axis plus a ring of rays at `range_cone_half_angle` (6.5°, estimated). The closest valid return wins. The front sensor sits `front_range_offset` ahead of the centre of mass; the bottom sensor at the feet. With the front sensor 15 mm above the floor, the cone's lower edge meets the floor about 13 cm ahead, which reproduces the measured 10 to 25 cm reading on the ground.

A return is valid when it lies within the sensor's reach for that surface:

```text
reach = range_max * sqrt(reflectivity * cos(incidence) * (1 + E_ref/E0) / (1 + E/E0))      (capped at range_max)
```

The return signal falls with the distance squared, so the reach scales with the square root of the signal. `reflectivity` is the surface's infrared return relative to the reference target (walls and boxes `REFERENCE_REFLECTIVITY` = 1 unless set, floors from `floors.toml`). `E` is the light on the target (room light plus sun patches), `E0` = `range_ambient_lux` (20 klux, assumed), and `E_ref` the reference room light. With room light the reach is the full 1.5 m; a 60 klux sun patch roughly halves it. In Ideal mode the reach is `range_max` for everything.

Measured distances get white noise that grows from `range_noise[0]` close up to `range_noise[1]` at the edge of reach (with (distance/reach)²), plus the Condition group's `sensor_bias.range_m`. Readings are clamped to `range_min_reading`.

Net panels return a ray only with their `hit_probability`. Realistic mode draws per ray, so a net is seen part of the time (a 10 % net 0.8 m ahead was seen in 64 % of samples). Ideal mode treats a net as solid when the probability is at least 0.5, otherwise as absent.

## Optical flow

The flow sensor reports body-frame horizontal velocity. Like the real drone, the firmware turns image motion into velocity with its own height estimate, so a height error becomes a velocity scale error. The quality model:

```text
quality = flow_texture(floor) * lux / (lux + flow_light_half) * (1 - vibration_flow_loss * vibration)
```

It is 0 below `flow_min_height` (8 cm, out of focus). Below `flow_min_quality` (0.15) the reading is zero and the estimator ignores it.

The flow error has two parts: white noise (`flow_noise`) and a slowly wandering error, an Ornstein-Uhlenbeck process with spread `flow_bias_spread` and correlation time `flow_bias_time`. Both scale with `reference quality / quality` and with `height / flow_reference_height`. The wandering error is the main source of hover drift (see "Drift statistics"). The Condition group's `sensor_bias.flow_scale` scales the reported velocity.

## IMU

Gyro: truth plus white noise (`gyro_noise`), a residual bias after the at-rest calibration that wanders slowly (`gyro_bias`, `gyro_bias_time`), a bias that follows the board's warming since power-on (`gyro_temp_coeff`), vibration noise (`vibration_gyro` × vibration) and the Condition group's `sensor_bias.gyro_dps`. There is no compass, so the gyro bias integrates into heading drift (about 2°/min; the test `heading_drifts_slowly_without_a_compass` saw 1.9° after a minute).

Accelerometer: specific force plus white noise (`accel_noise`), a per-axis bias drawn once per run (`accel_bias`), vibration noise (`vibration_accel`) and `sensor_bias.accel_ms2`.

Vibration comes from the Condition group: its `vibration` value plus `imbalance_vibration` times the worst motor's thrust loss.

## Barometer and temperature

The barometer reads the room pressure at the drone's height (isothermal, `environment::pressure_at_height`). Realistic mode adds white noise (`baro_noise`, 2 Pa ≈ 17 cm), a slow drift (`baro_drift`, `baro_drift_time`) and `sensor_bias.pressure_pa`.

The drone's temperature follows a first-order lag (`temperature_time`) toward room air + `temperature_idle_rise` + `temperature_rise_per_watt` × motor power. Ideal mode reports the room air temperature.

## Colour sensors

The two downward colour sensors read only while landed. The simulator never ships the library's sample data. At start-up it looks for the codrone_edu sample files (`red.txt` etc., 700 rows each with columns `t, front H S V L, rear H S V L`): `--color-data DIR`, then `$CODRONE_SIM_COLOR_DATA`, then an installed codrone_edu `data` folder (device emulator `colors.rs`). Without them it falls back to the bundled `profiles/surface-colors.toml` (one HSVL per colour, spread by `color_spread`).

- **Ideal:** each sensor reads the centre of its colour's distribution and reports the true class.
- **Realistic:** each sample draws one real row of the colour's distribution for that sensor. Ambient light adds brightness on top of the sensor's own LED (`color_ambient_leak`, `color_led_lux`), so a sun patch washes the colour out. A plain floor uses the floor's `hsvl` with `color_spread`. The class comes from a k-nearest-neighbour vote (k = `color_neighbours` = 9, as the library's own `ColorClassifier(n_neighbors=9)`). It is Unknown when the mean distance to the k nearest samples exceeds `color_unknown_distance`. The real firmware's classifier is unknown.

With the installed samples, Ideal names every pad correctly. Realistic names 90 to 100 % of readings correctly; green and light blue are the closest pair (72 and 74 of 80 in the test run).

## Floors

`profiles/floors.toml` has one table per `FloorSurface` plus `reference`: `flow_texture`, `ir_reflectivity`, `hsvl`. All values are assumed until hardware check 9 (floors and light). A disabled Floor group uses `reference`, taken as the floor the drift was measured on.

## The estimator

The firmware model flies on `Estimate`. In Ideal mode that is the truth. In Realistic mode `Estimator::fuse` builds it from the sensor readings, so the drone holds where it thinks it is and estimator error becomes real drift:

- **Attitude.** A complementary filter. The gyro error integrates; the accelerometer's gravity direction pulls the tilt back with time constant `fusion_tilt_time`. Heading comes from the gyro alone. The attitude is kept in error form relative to the truth (estimate = heading error × truth × tilt error); this is the same state, written so that small errors stay accurate at any attitude.
- **Rates.** The gyro through the firmware's low pass (`gyro_filter`).
- **Height.** IMU prediction, corrected by a second-order observer toward the bottom range (`fusion_range_time`). Above the range limit it uses the barometer instead (`fusion_baro_time`). The barometer's offset is learned while the bottom range reads (`fusion_baro_offset_time`), and a slow integrator learns the accelerometer's vertical bias (`fusion_accel_bias_time`). The real behaviour above 1.5 m is hardware check 8.
- **Horizontal velocity and position.** IMU prediction, pulled toward the flow velocity (`fusion_flow_time`) when the flow quality is usable. Without flow the velocity decays to zero (`fusion_velocity_decay`), which is dead reckoning.
- **Ground.** In flight state Ready the estimate is on the ground (height 0, velocity 0). With the motors cut (Stop), an accelerometer within `fusion_still_accel` of 1 g and a gyro under `fusion_still_gyro` mean the drone rests on something, so velocity and height go to 0. This is what lets the firmware reach Ready after an emergency stop. The real rule is unknown.

## Drift statistics

`docs/hardware-notes.md` measured a hover wander of 3 to 10 cm/s, fitted as a per-axis spread of 4.6 cm/s for a wander that decays over about 1 s (`targets.hover_drift_speed`, `targets.hover_drift_spread`). The test `realistic_hover_drift_matches_the_measured_wander` hovers for 60 s on six seeds and measures the wander speed over 2 s windows from the true position. Each seed must lie in 3 to 10 cm/s, and the spread fitted the same way must be within 25 % of 4.6 cm/s. Test run: wander 3.9 to 4.6 cm/s per seed, fitted spread 4.54 cm/s over six seeds. `flow_bias_spread` (0.04 m/s) was tuned to that target; it is the one parameter fitted to a measurement.

The optical-flow distance check (137 cm reported against about 1.4 m on a tape, 2 %) is the test `optical_flow_distance_matches_the_tape_check`. During a 1.4 m move, the mean ratio of flow velocity to true velocity must be within 3 % of 1. End to end, the leg error includes the hover wander of a 5 s leg; it must average under 12 %, with no seed over 25 %. Test run: 2 to 12 % per seed.

The drift is the estimate being wrong, not the drone being pushed: over a 30 s hover the truth moved 0.36 m while the estimate moved 1 cm (test `realistic_drift_is_the_estimate_being_wrong`).

## World shapes

`sim_core::World` holds what the range sensors can see:

- `Wall` (flat planes, `add_wall_ahead`);
- `WorldBox` (boxes turned about z: `WorldBox::on_floor(x, y, size)`, `.with_yaw`, `.with_reflectivity`);
- `NetPanel` (vertical panels with a hit probability: `NetPanel::between(a, b, bottom, top, p)`);
- the floor colour (`set_floor_color`).

Ray casts use parry3d-f64 (default features off, so the dependency tree stays small). `Sim::set_world` / `Sim::world` and `Emulator::set_world` / `Emulator::world` replace or read the whole world, and the world stays through `reset`. The bottom range sees boxes: hovering over a 30 cm box reads 30 cm less, and the estimator follows. The real drone's height hold over obstacles is hardware check 8.

## Effect sizes

`effects::sensors::effects` returns one or more lines per enabled group in Realistic mode. Each is computed with the model functions the sensors run:

- **Lighting:** flow quality and the hover drift it means, the range reach, and in a sun patch the reach and the colour sensors' extra brightness.
- **Floor:** flow quality and drift, the infrared return and range reach (with a warning when the bottom range loses the floor at hover height), and the colour background and what it reads as.
- **Condition (sensor side):** the heading drift from a gyro bias, the level error from an accelerometer bias, the range bias, the barometer bias as a height error, the flow scale error, and vibration's gyro noise and flow quality loss.

## Validation

`crates/sim-core/tests/sensors.rs` covers:

- range limits and timeouts in both modes;
- the floor seen on the ground;
- boxes under the bottom range;
- nets;
- colour classes with the bundled table and with the installed samples;
- sun patches;
- drift statistics;
- the flow distance check;
- heading drift;
- replay;
- the Ideal-clean sensors.

The models' unit tests are in `sensors/*.rs`, `world.rs`, `estimator.rs` and `effects/sensors.rs`.

## Hardware checks this adds

1. Range sensor field of view (cone half angle) and update rate; what the front sensor sees on the ground (floor or body).
2. Range reach on dark, glossy and bright surfaces and in sunlight; how netting reads.
3. Optical flow update rate, minimum height and quality over the floors of check 9, in dim light.
4. Gyro and accelerometer noise and bias at rest (a 60 s log of RawMotion), heading drift over 5 minutes.
5. Barometer noise and drift (a 10 minute log of Altitude at rest), and the drone temperature curve after power-on and in hover.
6. Colour sensor readings in room light and in sunlight; whether the firmware classifies as the library's kNN does.
7. What the estimate does after an emergency stop (Ready timing, and the position reported after a tumble).
