# Fitting engine

This document describes how `crates/calibration` fits a drone profile to recorded sessions (M6). It covers the replay, the compared signals, the parameter groups with their keys and bounds, the costs, the realism choices, the holdout, the optimizer, the uncertainty estimate, the fidelity metrics and the speed. Recording is described in `docs/recording.md`, the session format in `docs/log-format.md`, and the profile writer and reports in `docs/calibration.md`.

Every setting the engine uses lives in `crates/calibration/src/engine.toml`, with a value, a unit, a source (`spec`, `measured` or `assumed`) and a note. These settings describe how the engine fits, not the drone, so none of them is ever written into a profile.

## 1. Entry points

| Function | What it does |
|---|---|
| `fit::run(job, progress, cancel)` | Fits the job's groups in `GroupId` order, then scores the fitted profile on the holdout. |
| `fit::evaluate(job, progress, cancel)` | Scores `job.base` as it is. Every usable segment counts as held out. Used by the fidelity CI and the report command. |
| `fit::profile_with(base_text, values)` | Swaps parameter values into a profile text with `toml_edit` (comments and order kept) and loads the result. |
| `replay::PhasePlan::new`, `replay::replay` | Replays one flight phase of a session with a given profile. |
| `env::environment(venue, realism)` | Maps a session's venue to a sim-core `Environment`. `synth` uses the same function. |

`progress` is called from the calling thread, after every cost evaluation. `cancel` is checked by every replay every 500 simulated ticks, so a cancel takes effect within a fraction of a second; `run` then returns `FitError::Cancelled`.

## 2. Replay

A replay flies one flight phase in a fresh `Sim`, landed at the origin. The flight phases of a routine are separate flights (the drone is carried back to the mark between them), so a phase is the natural unit.

- **Environment.** `env::environment` maps the venue:
  - The floor key selects a `profiles/floors.toml` preset. An empty floor (or `reference`) means the reference floor the profile's measured drift belongs to.
  - The light comes from `Venue.lux` if measured. Otherwise the lighting name is used: `bright` is 1000 lux and `dim` is 50 lux (both assumed), and `normal` is the profile's reference light.
  - Elevation sets the pressure, temperature the air, and humidity the vapour. The battery is assumed to sit at room temperature before the flight.
  - Unknown floor or lighting names are errors.
- **Battery.** The battery starts at the phase's first `State.battery` reading. The reading is a whole percent, so the start is up to half a percent off the real charge.
- **Commands.** Every `commands.csv` row to the drone inside the phase goes through the device emulator's `flight_command` mapping. It reaches the firmware model at `t + link.drone_round_trip × link.command_delay_share`, on the first 1 ms tick at or after that time, as in the emulator.
  - Packets sent closer than `link.min_packet_gap` after the previous one are dropped, as the radio drops them.
  - Settings sent in earlier phases (speed level, control mode, headless, trim) are applied before the first tick, since the real drone kept them.
- **Telemetry.** For every real telemetry row, the replay takes the snapshot at the moment the drone built the reply, `t_ask + (t − t_ask) / 2`. It maps the snapshot through `device_emulator::replies` and writes the row in the session's own column layout. When `t_ask` is missing, the moment is half a round trip before `t`.

So a replayed phase has exactly one row per real row, with the same times. An Ideal replay of an Ideal sim-made session (L's `synth`) reproduces it row for row, also after a save and load. A later phase differs only by the start charge rounding, by at most about 1 µm in position (`tests/replay.rs`).

## 3. Compared signals

`signals.rs` turns a phase's tables into series. Real and sim traces go through the same filters at the same time stamps.

| Signal | Source | Unit |
|---|---|---|
| `vx`, `vy` | Position x, y, local least squares slope over ±0.15 s; needs neighbours within 0.25 s on both sides | m/s |
| `height` | Position z (the drone's own height estimate) | m |
| `yaw` | Attitude yaw, unwrapped; compared as the turn since the window start | deg |
| `battery_v` | State.battery read back through the profile's OCV curve (implied voltage) | V |
| `landing_error` | distance between the drone's reported landing point and the tape measure (moves with a `TruthRecord`) | m |
| `flow_noise` | per sample noise of RawFlow x, y from consecutive differences | m/s |
| `baro_noise` | per sample noise of Altitude.pressure from consecutive differences | Pa |

There is no voltage telemetry, so the battery metric and the battery group compare implied voltages. Both sides go through the same curve, so a curve error cancels to first order.

## 4. Parameter groups

Groups are fitted one after another in `GroupId` order. Each group starts from the values the earlier groups found. Bounds are in file units.

| Group | Segments (window) | Signals | Realism | Keys and bounds |
|---|---|---|---|---|
| `motor_thrust` | takeoff, land, step:throttle (all) | height | Ideal | `motors.time_constant` 0.01–0.10 s; `firmware.takeoff_climb_speed` 0.3–1.2 m/s; `firmware.top_climb_speed` 0.3–2.5 m/s |
| `velocity` | step:pitch, step:roll (pulse) | vx, vy | Ideal | `firmware.top_speed` 1.0–4.0 m/s; `firmware.speed_levels[0]` 0.1–0.6; `firmware.speed_levels[1]` 0.3–0.95; `firmware.stick_accel` 0.5–10 m/s²; `firmware.velocity_gain` 1–15 1/s |
| `yaw` | step:yaw, turn (all) | yaw | Ideal | `firmware.top_yaw_rate` 60–400 deg/s; `firmware.heading_gain` 0.5–10 1/s |
| `drag` | step:pitch, step:roll (rest) | vx, vy | Ideal | `firmware.brake_decel` 0.2–5 m/s²; `aero.rotor_drag_coeff` 0.005–0.15 |
| `drift` | move with a measured landing (all) | landing_error | Realistic | `sensors.flow_bias_spread` 0.005–0.15 m/s |
| `battery` | every flight segment (all) | battery_v | Realistic | `battery.capacity` 250–700 mAh; `battery.internal_resistance` 0.005–0.2 Ω; `battery.polarization_resistance` 0.005–0.2 Ω |
| `sensor_noise` | hover (all) | flow_noise, baro_noise | Realistic | `sensors.flow_noise` 0.002–0.1 m/s; `sensors.baro_noise` 0.2–10 Pa |

The notes in `engine.toml` give the reason for each key and bound. In short:

- The sim's flight model is a velocity-commanding firmware on top of rotor physics. What the student sees after a stick input is set by the firmware limits and loops, and by how fast the motors follow.
- `speed_levels[2]` stays 1.0 (full speed), so the level 3 steps pin down `top_speed`, and the level 1 and 2 steps pin down the other two levels.
- Battery capacity and motor efficiency both scale the drain rate, so only capacity is fitted.

A group without fit segments is skipped, and `GroupResult.skipped` names the segments it needs.

## 5. Costs

A group's cost is the mean squared residual over all of its residuals.

- **Trace signals** give one residual per real sample inside the segment window: `(sim − real) / scale`. The scale is the signal's spec target (0.10 m/s, 3 cm, 5°, 0.05 V), so a residual of 1 means "at the target", and signals in different units can share a cost.
- **Statistics** give one residual per segment, or per measured landing: the mean over seeds of `ln(sim statistic) − ln(real statistic)`. Landing errors are taken as `sqrt(e² + 0.01²)` m, so a perfect landing keeps the log finite.
- A replay is only run as far as the group's last window end, except for landing errors, which need the whole phase.

## 6. Realism

- **Trace groups use Ideal replays.** An Ideal replay is deterministic, so the cost is a smooth function of the parameters, and it predicts the mean response. A Realistic replay of the same commands would be a second, independent draw of the noise and drift. Its distance to the real flight would be about √2 times the noise, and it would wobble from one parameter set to the next.
- **The battery group uses Realistic replays,** since Ideal mode has no sag. The noise barely touches the battery %.
- **The drift and sensor noise groups use Realistic replays** with `replay.stat_seeds` (3) fixed seeds per phase, averaged. The seeds come from the job seed, the phase and the seed number, and are the same at every evaluation. So the cost is a deterministic function of the parameters, and a parameter step never changes the draw.
- **The metrics** use Ideal replays for velocity, height and yaw, and Realistic replays for the battery. The landing points come from Ideal replays, which have no drift, so the metric checks the median landing point.

## 7. Holdout

20 % of the usable segments (takeoff, land, hover, step, move and turn segments that finished normally) are held out.

- The split is stratified by what a segment tests: `step:<axis>`, `move:100:<direction>` for the 100 cm moves of the landing metric, `turn:360`, and otherwise the kind.
- Each stratum of n ≥ 2 gives `round(0.2 n)` segments to the holdout, at least 1 and at most n − 1. A one-segment stratum stays in the fit.
- Which segments go is decided by a seeded shuffle of each stratum, so the same `FitJob.seed` always gives the same split.
- Held out segments never enter a cost. The metrics are computed on them only.

## 8. Optimizer

Each group is fitted by argmin 0.11's Nelder–Mead.

- **Bounds.** Argmin's Nelder–Mead has no bounds, so it works on each parameter's share of its bound range, `u = (x − min) / (max − min)`. The cost is evaluated at the clamped point, plus `100 × (distance outside)²`, so the simplex walks back inside, and the profile never sees an out-of-bounds value.
- **Start.** The start simplex is the current value plus one step of 0.1 of the range along each axis, stepping inward at an upper bound.
- **Stop.** The search stops when the standard deviation of the simplex costs drops below 1e-5, or at `30 + 30 × parameters` iterations. `FitJob.max_iterations` overrides the cap.
- **Result.** If the search ends no better than the start, the start values are kept.

Argmin is built without default features (no `rand`, no `ctrlc`), with argmin-math's `vec` backend.

## 9. Uncertainty

Each fitted parameter gets a σ from the Gauss–Newton covariance at the optimum:

- `cov = s² (JᵀJ)⁻¹` with `s² = |r|² / (n − p)`.
- `J` is the residual Jacobian, taken by central differences with a step of 0.02 of the bound range, or one-sided at a bound. The large step steps over the integer quantization of the telemetry.
- The analysis runs in range units, so parameters in different units compare.

Two corrections follow:

- **Unidentifiable directions.** An eigen-direction of `JᵀJ` below `1e-10 ×` the largest is one the data doesn't pin down. Every parameter with a share above 0.1 in it gets σ = NaN and a warning naming the parameters, for example "only a combination of them". With n ≤ p, every σ is NaN.
- **Correlated residuals.** Neighbouring samples of a trace are not independent. `s²` is multiplied by `(1 + ρ) / (1 − ρ)` for a lag-1 residual correlation ρ > 0, capped at ρ = 0.99. This is the effective sample size of an AR(1) process.

Even so, σ does not cover a bias shared by all segments, such as a model error. Read it as a lower bound.

## 10. Metrics and overlays

The five SPEC targets (`docs/SPEC.md`, testing layer 4) are computed on the held out segments.

| Id | What | Target |
|---|---|---|
| `step_velocity_rmse` | vx and vy over held out pitch and roll steps | ≤ 0.10 m/s |
| `hover_height_rmse` | height over held out hover segments | ≤ 3 cm |
| `turn_yaw_error` | RMSE of the turn since the start, over held out 360° turns | ≤ 5° |
| `battery_voltage_rmse` | implied voltage over every held out segment | ≤ 0.05 V |
| `move_landing_median` | per direction, the distance between the median simulated and the median measured landing point of held out 100 cm moves; the worst direction counts | ≤ 5 cm |

A metric without data has no value and no pass/fail. The fidelity CI decides whether that is allowed (`require` in `fidelity.toml`).

The landing metric needs many moves. One landing scatters by tens of cm when the optical flow drifts, both in the sim's Realistic mode and on the real drone. So the median of a handful of held out moves is mostly noise, and the 5 cm target can only be judged on many moves per direction (section 12.1).

Overlays exist for every usable segment, with the fit and holdout segments marked. Each has the real trace, the base profile's replay and the fitted profile's replay, against time from the segment start, thinned to at most 200 points. The signals follow the segment: vx and vy for steps and moves, yaw for yaw steps and turns, height and battery voltage for hovers, and height otherwise.

The fit also warns when the replays reach Flight after a takeoff, or Ready after a landing, more than 0.5 s earlier or later than the log on average. The state machine timing is measured, not fitted, so a large gap points at a different firmware.

## 11. Speed

Measured on the development machine (16 cores) with `cargo run --release -p calibration --example fit_bench -- tests/fidelity/synthetic-cde-default`:

| Run | Ideal | Realistic |
|---|---|---|
| sim-core alone, 120 s hover (release) | 2470× real time | 1460× real time |
| replay of the fidelity session, 34 s of phases (release) | 1200× | 910× |
| sim-core alone (debug, sim-core at opt-level 2) | 230× | 200× |

The SPEC asks for at least 100× real time. Replays of one evaluation run in parallel on all but one core, one replay per phase and seed.

`fit::evaluate` on the fidelity session takes 0.04 s in release. A full fit of the bundled routine (all seven groups, about 800 s of flight) takes about 60 s in release on 16 cores.

## 12. Recovery test

`crates/calibration/tests/recovery.rs` is the part 1 acceptance proxy. A session is flown in the simulator by L's `synth` in Realistic mode with seed A, using a "secret" profile. It is then fitted back from cde-default with seed B, and the fitted profile must meet the targets on the holdout.

- **`small_recovery` (always on).** The phases are hover, the pitch steps at speed levels 1–3, the level 2 yaw steps and the turns. The secrets are `top_speed` 2.5 → 2.0 m/s and `top_yaw_rate` 180 → 225 deg/s, and the velocity and yaw groups are fitted. Results:
  - `top_speed` 2.068 (3.4 % off) and `top_yaw_rate` 223.2 (0.8 % off), both within the 5 % tolerance.
  - On the holdout: velocity RMSE 0.019 m/s, height 0.52 cm, yaw 0.91° and battery 0.005 V.
  - About 9 s in a debug build.
- **`full_recovery` (`#[ignore]`).** The whole bundled routine is flown, one parameter per group is perturbed by 15–30 %, and every group is fitted. Run it with `cargo test --release -p calibration --test recovery -- --ignored --nocapture`. It takes about 60 s in release on 16 cores (synth 1.8 s, fit 59 s).

The tolerances follow from what each group can see:

- **Trace groups.** These compare an Ideal replay with a Realistic flight, so the residual floor is the flight's noise and drift: about 0.05 m/s and a few cm. That floor is unbiased but large next to the effect of a 1 % parameter change, which makes 5 % the tolerance for the main loop parameters. Loop shape parameters that act only on part of each trace (the velocity loop gain, which shares the first 0.3 s of a pulse with `stick_accel`, and the brake deceleration) get 10 %.
- **Statistics groups.** These estimate a noise level or a spread from a finite sample. The sensor noise uses thousands of samples (10 %). The drift spread uses about 20 landing points of a random walk, so its relative error is about 1 / √(2 × 20) ≈ 16 % at 1σ (35 %).
- **Battery capacity.** This shows only through 1 % steps of the reported % over the 8 minute hover (10 %).

The motor group's secret is `top_climb_speed`, not the motor time constant. In a trial run with the time constant perturbed from 30 ms to 38 ms, the fit returned 21.5 ms with σ = 14 ms. A 30 ms lag is not visible in 20 Hz height telemetry under Realistic noise. The σ said so correctly, but the value can't be checked against a tolerance.

### 12.1 Full recovery results

From the last run (synth seed 11, fit seed 7):

| Group | Key | Default | Secret | Fitted | σ | Error | Tolerance |
|---|---|---|---|---|---|---|---|
| motor_thrust | `firmware.top_climb_speed` | 1.0 | 0.8 | 0.804 | 0.006 | 0.5 % | 5 % |
| velocity | `firmware.velocity_gain` | 5.0 | 4.0 | 3.698 | 0.21 | 7.5 % | 10 % |
| yaw | `firmware.top_yaw_rate` | 180 | 225 | 227.2 | 0.39 | 1.0 % | 5 % |
| drag | `firmware.brake_decel` | 1.0 | 1.25 | 1.345 | 0.014 | 7.6 % | 10 % |
| drift | `sensors.flow_bias_spread` | 0.04 | 0.05 | 0.0497 | 0.013 | 0.5 % | 35 % |
| battery | `battery.capacity` | 530 | 430 | 433.5 | 0.40 | 0.8 % | 10 % |
| sensor_noise | `sensors.flow_noise` | 0.02 | 0.025 | 0.0249 | 0.0013 | 0.5 % | 10 % |

Holdout metrics of the fitted profile:

| Metric | Value | Target | Segments |
|---|---|---|---|
| step velocity RMSE | 0.027 m/s | 0.10 m/s | 12 |
| hover height RMSE | 0.60 cm | 3 cm | 8 |
| yaw error over 360° | 1.8° | 5° | 1 |
| battery voltage RMSE | 0.0066 V | 0.05 V | 58 |
| 100 cm move landing (median) | 33.6 cm | 5 cm | 3 |

Two results need reading with care.

- **σ.** σ is several times smaller than the actual error for the trace groups (for example, the yaw rate is 2.2 deg/s off with σ = 0.39). The remaining error is a bias: an Ideal replay has no battery sag and no physics effects, while the flight had both. σ only measures scatter. Section 9 calls it a lower bound for this reason.
- **The landing metric.** This metric fails, and it is expected to. The routine flies three 100 cm moves per direction, so the holdout gets one per direction. One Realistic landing scatters by about 20 cm under the drift model. A median within 5 cm needs on the order of 25 moves per direction. The recovery test only requires the metric to be computed. The proposed decisions in the M6 summary cover the routine or metric change this needs.

## 13. Limits

- The replay assumes each flight phase starts landed at the takeoff mark, with the battery at the first reported %. A phase that starts in the air can't be replayed.
- Trace costs see the mean response only. Noise and drift parameters come from the statistics groups, which need enough hover time and measured landings.
- The firmware's state machine timing (takeoff and landing durations) is measured, not fitted. Only a warning shows a mismatch.
- σ is a lower bound (section 9).
