# Captures without flying

This document describes how the calibration crate reads the no-fly captures of a calibration session (SPEC, "Calibration against the real drone", item 3): the colour sensors on each official surface, the range sensors at measured distances, and the raw controller. The code is `crates/calibration/src/captures.rs`; the tests are `crates/calibration/tests/captures.rs`. The session format is described in `docs/log-format.md`, and the routine that records the windows is `assets/calibration/routine.json` (phases `capture-color`, `capture-range-front`, `capture-range-bottom` and `capture-controller`).

`captures::analyze(&[Session], &Profile) -> CaptureResult` returns:

- `checks`: one `Metric` per comparison against the profile or the hardware notes. A check passes when its value is at most its target; a check with no value (`pass = None`) had no data to judge.
- `params`: profile parameters the captures measure, as `FittedParam`s in the group `SensorNoise`, ready for `profile_out::write_profile`.
- `colors_toml`: a `surface-colors.toml` for this drone and lighting.
- `warnings`: anything odd about the windows.

`captures::collect` returns the statistics behind these (`Captures`: `ColorSurface`, `RangeWindow`, `ControllerCapture`), for the report and the app.

## Capture windows

A capture window is one `CaptureRecord` in `session.json` (`captures`): its kind, label, start and end time on the session clock, and the routine segment's params. The rows of the telemetry tables whose arrival time `t` lies inside the window belong to it.

| Kind | Table | Params read | Fallback when a param is missing |
| --- | --- | --- | --- |
| `color` | CardColor | `surface`, `class` (the class the firmware should report) | `surface` = the label. No `class`: the surface name if it is a class name or ends in one (`pad_red`, `track_light_blue`), `unknown` if it contains the word `floor`, else no class check |
| `range` | Range | `sensor` (`front` or `bottom`), `target` (`wall`, `gate_post`, `net`, `floor`), `distance_cm` | from the label words (`front_wall_50cm`) |
| `controller` | Joystick, Button | `step` (`centre`, `travel`, `buttons`), `button` (a button name, on button windows) | `step` from the label (`centre`/`center`, `travel`, `button`) |

Windows with the same label (colour), or the same sensor, target and distance (range), are pooled across sessions. Rows with an empty value cell are skipped (an empty `t_ask` is normal). Pushed Joystick packets are recognised by their empty `t_ask`.

## Colour

**Statistics.** For each surface and each sensor (front, rear): the number of readings, the mean and standard deviation of H, S, V and L, and the centre (circular mean hue, median S, V and L, the same centre sim-core's colour model reads in Ideal mode). The hue is averaged on the circle, so readings of 356° and 4° average to 0°, not 180°. Rows where every value is 0 count as blank (no reading) and are left out. The firmware's class (`color_0`, `color_1`) is counted per sensor as a histogram over the CardColor indices 0 (unknown) to 8 (black).

**Class check.** `color.<label>.front_class` and `color.<label>.rear_class`: the share of readings, in %, whose firmware class differs from the surface's expected class. The target is `MAX_WRONG_CLASS_PCT` (10 %, assumed: sim-core's classifier names 90 to 100 % of readings correctly in Realistic mode, `docs/sensors.md`, so a real surface named worse than that is worth a look). Surfaces without an expected class (the routine's bullseyes and the programming mat) get a check with no value, whose note gives the histogram and the HSVL statistics.

**Surface table.** `colors_toml` has the format of `profiles/surface-colors.toml` and loads in both of its loaders (sim-core `ColorModel::from_surface_table` and device-emulator `SurfaceTable::parse`; the tests load it in both). It always has the nine entries of the bundled file, keyed by class name, because the control port's `set_floor_color` and the sim's floor colours use the class names.

- An entry whose class was captured pools every surface with that expected class. Its `hsvl` is the centre of both sensors' readings, because the format holds one reading per surface and the sim gives it to both sensors. Its `source` is `measured`. Its note lists the surfaces, the number of windows and readings, the per-sensor centres and spreads, how often the firmware named the class, and the lighting and floor.
- The `unknown` entry is the plain floor. When a window on the venue floor exists (a surface or label containing `floor`), only floor windows make it; other surfaces with the class `unknown` are left out with a warning.
- An entry no capture measured keeps the bundled values and source, with a note saying so.
- Surfaces without an expected class are not written.
- Without colour windows, or when no colour window has an expected class, `colors_toml` is `None`.

Sessions recorded under different lighting are pooled with a warning.

**Colour spread.** `sensors.color_spread` (H S V L, 1 sigma) is the spread sim-core adds to the plain floor's reading in Realistic mode. It is measured from the floor windows: the within-window variances of both sensors, pooled. It is written when the floor windows hold at least `MIN_SPREAD_SAMPLES` (20, assumed: the standard deviation of a standard deviation is about sd/√(2n), 16 % at 20 readings) readings. Its sigma is that sd/√(2n). This sigma assumes independent readings. The recorder polls faster than the sensor updates (20 Hz, assumed), so consecutive rows can repeat one reading, and the sigma is then optimistic.

## Range

**Statistics.** For each sensor, target and distance:

- *no reading*: values at or above `NO_READING_MIN_MM` (4000 mm, assumed: more than twice both the routine's farthest target and the published 1.5 m reach; the measured code is 9999);
- *blank*: values of exactly 0 (the bottom sensor while the drone is landed);
- *readings*: the rest, in m;
- *outliers*: readings more than `OUTLIER_SIGMAS` (5, assumed) robust standard deviations (1.4826 × the median absolute deviation, at least the 1 mm resolution) from the median, such as a finger or the floor in the cone;
- the mean, standard deviation and median of the readings without outliers, and the dropout rate (no reading over readings plus no reading; blanks don't count).

**Range check.** `range.<sensor>.<target>.<distance>cm`: |mean − taped distance| in cm. The target is `RANGE_PLACEMENT_CM` (2 cm, assumed: a drone placed by hand against a tape measure is good to about 1 to 2 cm). The note gives the statistics and what the profile predicts there: a reading with its noise for walls and the floor, a timeout past the reach, no prediction for gate posts and netting. A window whose median lies more than `OFF_TARGET_CM` (10 cm, assumed: five times the placement tolerance) from the taped distance is marked off target: the sensor saw something else. A window with no reading has a check with no value.

**Fitted parameters.** Only walls and the floor are used, because sim-core's reach model knows them: a wall is its reference target (reflectivity 1), and the floor reflects the venue floor's `ir_reflectivity` in `profiles/floors.toml`. The reach is `range_max` for a wall and `range_max × √ir_reflectivity` for the floor, at the reference room light (`sim-core/src/sensors/range.rs`).

- `sensors.range_noise` [near, far] (m). sim-core's noise law is σ = near + (far − near)(d/reach)². Each usable window gives one point: d = its median reading, and σ = its standard deviation with the 1 mm rounding taken out (√(sd² − q²/12)). Usable means at least 20 readings and a dropout rate of at most `MAX_NOISE_DROPOUT` (0.1, assumed: past it the readings are cut at the limit and their spread shrinks). A weighted least-squares line (weights n − 1) gives near and far, both kept at or above 0. With only one distance, the profile's curve is scaled instead. Sigmas come from the fit's covariance and are NaN without spare points.
- `sensors.range_max` (m), from the wall windows. A reading counts in the sim while the noisy distance stays within `range_max` (`sim-core/src/sensors/mod.rs`). So where the noise straddles the limit (a dropout share between `PARTIAL_DROPOUT` 5 % and 95 %, assumed), the share p places it: range_max = d + σ(d) Φ⁻¹(1 − p), with a sigma from the binomial uncertainty of p. Otherwise the distances that read (fewer than half the samples dropped) and those that time out bracket it. If the profile's value lies inside the bracket it is kept, with sigma = width/√12. If it lies outside, the middle of the bracket is taken. When every wall distance read and the farthest is past the profile's value, the farthest is a lower bound (sigma NaN). When it is not past the profile's value, nothing is fitted. Windows off target don't count as reading, and a partial dropout nearer than a distance that read fully is ignored with a warning.
- `sensors.range_timeout_reading` (mm): the most common no-reading value. Its sigma is 0 when only one value was seen, else NaN with a warning.

The fit runs noise, then the maximum, then the noise again with the new maximum. Values are rounded to 0.1 mm (noise) and 1 mm (maximum), well below their uncertainty.

**Not fitted.** A constant bias of the reading has no profile key (the sim's range bias is the Condition group's `sensor_bias.range_m`, an environment setting), so the range checks show it instead. `range_min_reading`, the cone half angle and `front_range_offset` are not identified by these windows.

**Sim sessions.** Ideal-mode sim sessions have no sensor noise, so `range_noise` and `color_spread` are not fitted from them (with a warning). The limits and the timeout reading still are.

## Controller

The checks compare the controller with `docs/hardware-notes.md` (measured 2026-12-08: centre exactly 0 with no jitter, −100 to +100 in steps of 1, the button codes) and with the profile's `[controller]` section.

| Check | Value | Target |
| --- | --- | --- |
| `controller.centre.<axis>` | largest \|value\| in the centre windows | 0 (`STICK_CENTRE`, measured) |
| `controller.travel.<axis>` | how far the extremes of the travel windows miss −100 and +100 | 0 |
| `controller.resolution.<axis>` | smallest gap between distinct values seen in any controller window | 1 (`STICK_STEP`, measured); no value with fewer than `MIN_DISTINCT_FOR_STEP` (40) distinct values, since 40 values spread at random over the 201 positions include two neighbours unless the step is larger (chance 6 × 10⁻⁵) |
| `controller.direction_limits` | % of stick samples whose direction byte differs from device-emulator `inputs::direction` with the profile's `stick_middle_limit` and `stick_edge_limit`; the note gives the limits seen | 0 |
| `controller.joystick_push_interval` | \|median / `joystick_push_interval` − 1\| in % over the pushed Joystick packets | `TIMING_TOLERANCE_PCT` (25 %, assumed: arrival times on the PC carry a few ms of USB and scheduler jitter) |
| `controller.buttons.unknown` | button bits seen that are neither measured nor in the library (the power button, 0x0020, is in the library but was never seen) | 0 |
| `controller.buttons.missing` | measured buttons never seen | 0 |
| `controller.button.<name>` | on a window naming its button: codes other than the measured one, plus 1 if the measured one never came | 0 |
| `controller.button_first_press` | \|median / `button_first_press` − 1\| in %, Down to the first Press | 25 % |
| `controller.button_repeat` | \|median / `button_repeat` − 1\| in %, between Press repeats while held | 25 % |

Timing checks need at least `MIN_TIMING_SAMPLES` (5, assumed) samples. The routine's button windows are taps (Down, one Press, Up), so they time the first press but give no repeats; `controller.button_repeat` stays without a value unless a button is held. The controller windows produce checks only, no profile parameters.

## Validation

`crates/calibration/tests/captures.rs` has 26 tests. Most run on hand-built sessions: tables written row by row with known statistics, including a deterministic normal generator for the noise law. Three run on sim-made capture sessions from `calibration::synth` (the routine's four capture phases, Realistic and Ideal mode), so the whole path is exercised: emulator replies, session tables, analysis. A session made with a profile must give that profile's sensor values back:

| Parameter | Made with | Read back |
| --- | --- | --- |
| `sensors.range_noise` (cde-default) | [0.003, 0.03] m | [0.0026, 0.0309] m |
| `sensors.range_max` (cde-default) | 1.5 m | 1.5 m (reads at 100 cm, times out at 150 cm: kept) |
| `sensors.color_spread` (cde-default) | [4, 3, 3, 3] | [4.02, 2.89, 3.02, 2.9] |
| `sensors.range_noise` (secret profile) | [0.005, 0.045] m | [0.0044, 0.0462] m |
| `sensors.range_max` (secret profile) | 1.52 m | 1.518 ± 0.003 m (150 cm drops out 34 %) |
| `sensors.color_spread` (secret profile) | [6, 4.5, 4.5, 4.5] | [6.05, 4.34, 4.55, 4.3] |

The tests allow 30 % on the noise, 3 cm on the maximum and 20 % on the spread. The near noise is the least certain value: it is extrapolated from the 20 cm window, and the sensor's 30 Hz updates are read about three times each, so a window holds fewer independent readings than rows. In the sim, a wall exactly at `range_max` never reads, because the ray cast stops at the limit. With cde-default the 150 cm window therefore times out completely, and the maximum is only bracketed.

## Recording tips

These follow from the rules above:

- **Colour:** set the drone flat with both sensors on the surface. Keep hands and shadows away, and capture the bare venue floor (it becomes the plain floor entry). Give every surface with a known colour a `class`.
- **Front range:** a box or stand is steadier than a hand. Placement wobble adds to the measured noise. Keep the drone at least 30 cm above the floor: on the ground the front cone meets the floor 10 to 25 cm ahead (`docs/hardware-notes.md`). Measure from the sensor face.
- **Bottom range:** sim-core reports 0 while the drone is landed (flight state Ready). If the real firmware does the same with the drone held up by hand, every bottom window is blank. `analyze` then warns and fits nothing from them. This is a hardware check (below).
- **Controller:** move each stick slowly, so the sweep shows its single steps. Holding a button other than L1 for about a second gives the repeat timing. Never hold L1 for 3 s: that is takeoff on a paired drone.

## Assumed values

| Name | Value | Why |
| --- | --- | --- |
| `MAX_WRONG_CLASS_PCT` | 10 % | sim-core names 90 to 100 % of readings right in Realistic mode |
| `MIN_SPREAD_SAMPLES` | 20 | spread uncertainty about 16 % |
| `NO_READING_MIN_MM` | 4000 mm | over twice the farthest target and the published reach |
| `OUTLIER_SIGMAS` | 5 | keeps every honest reading of a normal sample |
| `MAX_NOISE_DROPOUT` | 0.1 | past it the readings are cut at the limit |
| `PARTIAL_DROPOUT` | 5 % to 95 % | enough readings on both sides of the limit |
| `RANGE_PLACEMENT_CM` | 2 cm | hand placement against a tape |
| `OFF_TARGET_CM` | 10 cm | five times the placement tolerance |
| `TIMING_TOLERANCE_PCT` | 25 % | PC arrival-time jitter |
| `MIN_TIMING_SAMPLES` | 5 | a single late packet can't move the median |

The measured values (`STICK_CENTRE` 0, `STICK_STEP` 1, the ±100 travel and the button codes) cite `docs/hardware-notes.md`.

## Hardware checks this adds

1. Bottom range with the drone held up in flight state Ready: a distance or 0?
2. Whether the firmware's colour class matches the expected class on every official surface under the team's lighting, and what it reports on the bullseyes and the programming mat (no expected class yet).
3. The range reach on a wall, a gate post and the netting at the routine's distances, and the real no-reading code.
4. Joystick and Button timing with a held button (repeats).
