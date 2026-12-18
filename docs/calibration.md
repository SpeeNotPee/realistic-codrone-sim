# Calibration: from a recorded session to a drone profile

This guide takes the team from a recorded session with the real drone to a calibrated drone profile that pilots can pick in the simulator. It covers recording (briefly; `docs/recording.md` has the details), fitting in the app or on the command line, reading the report, the profile file that comes out, re-calibrating after firmware updates, the team average, and the fidelity check that keeps the simulator honest in CI.

No recorded session? Section 9 covers the quick way: measure a few values on your drone with a tape and a stopwatch and type them into the app's "Set by hand" page.

The background is in `docs/SPEC.md`, "Calibration against the real drone" and "Testing and validation", layer 4. The other M6 documents go deeper into each step:

| Document | What it covers |
| --- | --- |
| `docs/recording.md` | `codrone-sim record`: the recorder, its safety layer, pilot mode |
| `docs/hw-check-6.md` | the owner's calibration session with the real drone, step by step |
| `docs/log-format.md` | the session folder: `session.json` and the CSV files, column by column |
| `docs/captures.md` | the no-fly captures (colour, range, controller) and what they measure |
| `docs/fitting.md` | the fitting engine: parameter groups, bounds, costs, holdout, uncertainty |

## The pipeline

```text
  codrone-sim record (python, real drone)        codrone-sim-calibrate synth (sim)
              │                                               │
              └──────────► session folder ◄───────────────────┘
                     <data>/sessions/<date>_<time>_<drone>/
                                  │
          fit (Calibration screen in the app, or codrone-sim-calibrate fit)
                                  │
              ┌───────────────────┴────────────────────┐
     <data>/profiles/<drone>.toml          <data>/reports/<session>/<profile>/
     (pick it in the app; commit it         report.html, report.json
      to profiles/ to share it)
```

`<data>` is the user data folder: `~/.local/share/codrone-sim` on Linux (or `$XDG_DATA_HOME/codrone-sim`), `%APPDATA%\CoDroneSim` on Windows.

## 1. Record

A full session is about 15 minutes of flying (two or three batteries) plus the no-fly captures. Follow `docs/hw-check-6.md` for the session itself and `docs/recording.md` for the recorder. In short:

1. `codrone-sim record check`: read-only. It pairs, prints the firmware versions and battery, and checks that every telemetry kind answers. Nothing moves.
2. `codrone-sim record capture --phase <capture phase>`: colour, range and controller captures, with the drone on the ground or held by hand.
3. `codrone-sim record fly --phase <phase>`: one flight per phase, each with its own explicit go. The routine (`assets/calibration/routine.json`) lists the phases: hover, takeoffs and landings, step inputs at each speed level, position moves with a measured landing point, turns, and the battery run.

After each position move, measure the landing point from the takeoff mark with a tape (x along the takeoff heading, y to the left, in cm) and type it in. These measurements are the ground truth the drift group and the landing-point target are fitted against, so measure carefully.

Each session is one folder. Several sessions of the same drone can be fitted together, for example one per battery.

## 2. Fit

### In the app

Open **Calibration** from the main menu. Pick the sessions, the base profile (usually the bundled `cde-default`, or the drone's previous calibrated profile) and the groups to fit, then press **Fit**. The fit runs in the background and can be cancelled. When it finishes, the screen shows the targets, the parameter table and the overlays, and **Save** writes the profile and the report. `docs/app.md` describes the screen.

### On the command line

`codrone-sim-calibrate` does the same without the app. From a checkout:

```text
cargo run --release -p calibration --bin codrone-sim-calibrate -- <command> [options]
```

Use a release build for `fit`: a debug build fits many times slower.

| Command | What it does |
| --- | --- |
| `fit <session dir>... [options]` | fits a profile to the sessions and writes the profile and the report |
| `report <session dir>... [--profile PATH] [--out DIR] [--seed N]` | checks a profile against sessions without fitting it, and writes the report |
| `average <profile>... --name NAME --out PATH` | writes the team average of several drones' profiles |
| `check <profile> <session dir>` | compares the profile's firmware version with the session's |
| `synth --out DIR [options]` | flies the routine in the simulator and writes a session folder |

Options of `fit`:

| Option | Default | Meaning |
| --- | --- | --- |
| `--base PATH` | the bundled `cde-default` | the profile the fit starts from |
| `--name NAME` | the sessions' drone name | the new profile's name |
| `--out PATH` | `<data>/profiles/<name>.toml` | where the profile is written |
| `--report DIR` | `<data>/reports/<first session folder>/<name>/` | where `report.html` and `report.json` go |
| `--groups a,b` | all groups | `motor_thrust`, `velocity`, `yaw`, `drag`, `drift`, `battery`, `sensor_noise`; always fitted in this order |
| `--seed N` | 1 | the holdout split and the replay noise |
| `--iterations N` | 0 (the engine's default) | iteration cap per group |
| `--date RFC3339` | now, in UTC | the date written into the profile |

When the sessions include colour captures, `fit` also writes `<name>-surface-colors.toml` next to the profile: the colour table for this drone under the team's lighting, in the format of `profiles/surface-colors.toml`.

Options of `synth`: `--profile PATH` (the drone profile to fly, default `cde-default`), `--phases a,b` (routine phase ids, default every flight phase), `--seed N`, `--realism ideal|realistic` (default `realistic`, so the session looks like a real one), `--drone-name NAME` (default `sim-drone`), `--floor KEY` (a `profiles/floors.toml` key, default `reference`), `--routine PATH` (another routine file, default the bundled one) and `--date RFC3339` (the session's start time, default now). Sim sessions carry `source = "sim"` and a `truth.csv` with the true pose.

`report` replays the profile on every usable segment of the sessions (all of them count as held out, since nothing is fitted) and writes the same report as `fit`, with an empty parameter table.

Exit codes, for scripts:

| Code | Meaning |
| --- | --- |
| 0 | done. `fit` and `report`: every target that had data was met. `check`: the same firmware, or the session recorded none |
| 1 | done, but `fit` or `report` missed a target (the profile and the report are still written), or `check` found a different firmware |
| 2 | bad command line (the usage is printed) |
| 3 | failed: a session or profile doesn't load, the fit failed, or a file can't be written |

Example: fit two sessions of team drone A, then check the result against a third session it hasn't seen.

```text
codrone-sim-calibrate fit ~/.local/share/codrone-sim/sessions/2026-12-20_140000_team-drone-a \
                          ~/.local/share/codrone-sim/sessions/2026-12-21_101500_team-drone-a
codrone-sim-calibrate report ~/.local/share/codrone-sim/sessions/2026-12-22_093000_team-drone-a \
                          --profile ~/.local/share/codrone-sim/profiles/team-drone-a.toml
```

## 3. Read the report

`report.html` is one self-contained file: no scripts, no internet, plots drawn inline. It opens in any browser and prints cleanly. `report.json` has the same content for tools (format 1; values that don't exist, such as an uncertainty that couldn't be estimated, are `null`).

**Summary.** The verdict and one row per target, measured on the **holdout segments** only: 20 % of the segments that the fit never saw (chosen from the seed, spread over every kind of segment). A target can be:

- **PASS**: measured and within the target.
- **FAIL**: measured and outside it.
- **NO DATA**: the holdout had no segment for it, for example no 360° turn. Record more of that segment kind, or fit with another seed.

The verdict is PASS only when every target was measured and met. The targets are the spec's starting values (`docs/SPEC.md`, layer 4):

| Target | Id in report.json | Limit | Measured on |
| --- | --- | --- | --- |
| Velocity RMSE on step responses | `step_velocity_rmse` | 0.10 m/s | pitch and roll steps, from the drone's own Position, differentiated |
| Hover height RMSE | `hover_height_rmse` | 3 cm | hover segments |
| Yaw error over a 360° turn | `turn_yaw_error` | 5° | 360° turns |
| Battery voltage RMSE | `battery_voltage_rmse` | 0.05 V | reported battery % over the flights (see below) |
| Landing point of 100 cm moves | `move_landing_median` | median within 5 cm | moves with a measured landing point, on the matching floor preset |

`docs/fitting.md` explains how each one is computed.

The drone doesn't report its battery voltage, only a percentage in State. The firmware's percentage is the battery's open-circuit-voltage curve read backwards at the loaded terminal voltage (`crates/sim-core/src/battery.rs`). The voltage target is therefore checked on the implied voltage: each reported percentage mapped back through the profile's `battery.ocv_curve`, real against simulated.

**Sessions.** Each session's drone, battery, firmware, venue (floor, lighting, temperature, elevation) and phases, with how each phase ended (`done`, `estop`, `limit`, `low_battery`, ...). Segments cut short by a safety stop are not fitted.

**Parameter groups.** The groups in fitting order, with the cost before and after, the iterations, and whether the group converged. A group without usable segments says why it was skipped.

**Parameters.** Every fitted value as before → after ± one standard deviation, in the profile file's units. **Source** is where the value before the fit came from (`published`, `measured`, `estimated`, `assumed`, or `calibrated` for a re-calibration). Look twice at a large change to a `published` or `measured` value: the data may be poor, or the model may be missing something. **± ?** means the data didn't pin the value down (for example, no segment excites it); the report lists a warning for each.

**Overlays.** Real (black), simulated before the fit (orange, dashed) and simulated after the fit (blue) for each segment and signal, with the RMSE before and after. Holdout segments come first and carry a **holdout** mark and a bar on the left: they are the honest test. A good fit puts the blue line on the black one on the holdout plots, not just on the fit plots.

**Captures.** Parameters measured from the no-fly captures (range sensor noise and limits), the checks (colour classes, controller centre and travel) and the colour table, when the sessions have captures.

**Warnings.** Unidentifiable parameters, sessions on a different firmware than the profile, capture problems and anything else the fit noticed.

## 4. The profile

A fit writes the base profile's TOML text with the fitted values swapped in. Everything else stays byte for byte, comments and order included, so `git diff` against the base shows only what the calibration changed. For each fitted parameter:

- `value` is the fitted value. Lists keep their layout, and numbers keep their style (integers stay integers, `7.3e-5` stays in exponent form). Values are written exactly, so the file loads to the very numbers the fit found.
- `source = "calibrated"`.
- `note` is one line: `calibrated <date> from <n> sessions (<group>): <what the fit saw>; was <old value> <unit> (<old source>)`.

`[meta]` records the calibration: `name`, `drone` (edition, team name and batteries), `firmware` (the drone firmware of the sessions; `unknown` when the recorder couldn't read it), `description`, and the optional fields `calibrated` (the date), `base` (the profile the fit started from), `sessions` (the session folders) and `fit_quality` (for example `5 of 5 targets met on 23 holdout segments`). Two comment lines at the top name the profile and its base. Fitting over a calibrated profile replaces these instead of stacking new ones.

Before the writer returns, it loads the text again with the simulator's own profile loader. A fitted value the loader rejects (a negative time constant, a falling voltage curve) is an error, not a broken file.

**Where to keep it.** The app and the CLI save to `<data>/profiles/<name>.toml`, which the profile picker lists. To share a drone's profile with the team, copy it into the repository's `profiles/` folder and commit it, or use **Export** and **Import** on the app's Drone profile page (a USB stick or a chat attachment works). Profiles are small text files and diff cleanly.

**Picking it.** In the app, the profile picker lists the bundled profiles and those in `<data>/profiles/`. Pilots pick, for example, "team-drone-a" or the team average, and the simulator flies with it.

## 5. Re-calibrate after firmware updates

Robolink's firmware updates can change how the drone flies. Every session records the drone's firmware (from its Information reply) and every calibrated profile records the firmware it was fitted on. The app warns when a session's firmware differs from the picked profile's, the report lists it under Warnings, and the CLI checks it directly:

```text
codrone-sim-calibrate check ~/.local/share/codrone-sim/profiles/team-drone-a.toml <session dir>
```

| Profile firmware | Session firmware | Result |
| --- | --- | --- |
| 25.2.1 | 25.2.1 | same firmware, exit 0 |
| 25.2.1 | 25.3.0 | warning: re-calibrate; exit 1 |
| any | none recorded | nothing to compare, exit 0 |
| `unknown` or `mixed` | 25.2.1 | warning: the profile doesn't record one version; exit 1 |

After an update, record a new session (at least the hover, steps and moves phases), fit it with the old calibrated profile as `--base`, and compare the two reports. The old profile's values become the new notes' "was" values, so the history stays in the file and in git.

## 6. The team average

The team average is a profile for "a typical team drone", for pilots who share drones or practise before they know which drone they'll fly.

```text
codrone-sim-calibrate average profiles/team-drone-a.toml profiles/team-drone-b.toml \
                      --name team-average --out profiles/team-average.toml
```

The app has the same as **Team average** in the profile picker. The rules:

- A parameter calibrated in some of the profiles becomes the mean over **those** profiles only. A drone that wasn't calibrated for it doesn't pull the mean toward the default value. The note lists each drone's value, for example `team average of 2 drones (team-drone-a: 0.031, team-drone-b: 0.037)`.
- Everything not calibrated anywhere comes from the first profile.
- `[meta]` lists the members in `average_of`, the union of their sessions, and the newest calibration date. When the drones were calibrated on different firmware, `firmware` is `mixed` and the description lists each drone's version.
- Lists of different lengths (for example two voltage curves sampled differently) can't be averaged; the command says which key.

## 7. The fidelity check in CI

`crates/calibration/tests/fidelity.rs` keeps the simulator close to the real drone over time (spec layer 4: keep real logs in the repo so a fidelity regression fails the build). Every folder under `tests/fidelity/` is one case: a session folder plus a `fidelity.toml` that names the profile that has to meet the targets on it.

```toml
# tests/fidelity/<session>/fidelity.toml
profile = "profiles/team-drone-a.toml"   # relative to the repository root
synthetic = false                          # true for sim-made sessions
note = "team drone A, gym, 2026-12-20, battery B2: hover, steps-s1 and the 100 cm moves"
require = ["hover_height_rmse"]            # optional: target ids that must have data
seed = 1                                   # optional: replay seed
```

The test replays the session with the named profile, without fitting, and fails if any target with data is missed, or a required one has none. It writes each case's report to `target/<dir>/tmp/fidelity/<case>/report.html` for the CI log. A second test checks that every case loads, that synthetic cases say so, and that each case folder stays under 400 KB.

**Adding real logs.** After a calibration, copy a session the profile was **not** fitted on, or only some of its phases, into `tests/fidelity/<session folder>/` and add the `fidelity.toml`. Keep it small: a hover phase and a step phase are usually enough to stay under 400 KB. Phases with captures, the battery run and long hovers are large; leave them out. The case must run in debug in well under a minute.

A third test proves the check has teeth: the synthetic case replayed with a profile whose speed level 2 is a third too slow must fail the velocity target.

**Sizes.** A session's `commands.csv` holds every telemetry request, so one second of flight costs about 8 KB. A 20 s hover phase is about 250 KB, one step phase of the routine about 450 KB. Pick short phases, or split a long one over several cases.

**The synthetic placeholder.** Until the team's first real session exists, `tests/fidelity/synthetic-cde-default/` holds one small sim-made session (about 300 KB) and a `fidelity.toml` with `synthetic = true` that points at `profiles/cde-default.toml`. It was flown with `cde-default` itself in Realistic mode by `codrone-sim-calibrate synth`, with the cut-down routine in the same folder (`routine.json`: a 4 s hover, pitch and roll steps and a 360° turn); the exact command is in the case's `note`. `truth.csv` was deleted, as real sessions have none. It has no position move: in Realistic mode a single 100 cm move lands anywhere within about 40 cm of the target (the drift model), so the landing target needs many moves and is not checked by this case. The case proves the check works end to end; it says nothing about the real drone. Replace it with real logs after the owner's calibration session.

## 8. Sim sessions

`codrone-sim-calibrate synth` flies the routine in the simulator and writes a session folder exactly like the recorder's, with `source = "sim"` and the true pose in `truth.csv`. It is meant for demos, tests and trying the pipeline without a drone. A sim session flown with a deliberately different "secret" profile and fitted back from `cde-default` is how the fitting engine is tested (`docs/fitting.md`). Never use a sim session to calibrate a profile for the real drone.

## 9. Calibrating by hand

A recorded session and a fit give the closest match, but they take an open room, a spotter and an hour or two. A team can get most of the way with a tape measure, a stopwatch and the controller, and type the numbers into the app: Calibration screen, **Set by hand** page (`docs/app-ui.md`).

**What to measure.** Fly with the controller as usual. Hover a value's name in the app for the same hints.

| Value | How to measure it | Profile key |
| --- | --- | --- |
| Hover height after takeoff (cm) | take off, wait a few seconds for the drone to settle, measure floor to the bottom of the drone (it overshoots first; use where it settles) | `firmware.takeoff_height` |
| Top speed at speed level 3 (m/s) | full stick forward at level 3 over a measured stretch of 3 m or more, timed after it has sped up: distance / time | `firmware.top_speed` |
| Speed level 1 and 2 (% of level 3) | time the same stretch at each level: level-3 time / level-n time x 100. The firmware scales speed, tilt, climb rate and turn rate by this share | `firmware.speed_levels` |
| Turn rate at full stick, level 3 (deg/s) | hover, full left stick to one side, time several full turns: 360 x turns / seconds | `firmware.top_yaw_rate` |
| Climb rate at full throttle, level 3 (m/s) | from a low hover, full throttle up, time the climb past a 1 m mark on a wall | `firmware.top_climb_speed` |
| Auto-land height (cm) | pull the left stick down slowly from a hover; the height where the drone stops following the stick and lands by itself | `firmware.auto_land_height` |
| Battery capacity (mAh) | printed on the battery (530 mAh stock); lower it for an old battery that ends flights early | `battery.capacity` |

Time each value two or three times and type in the average. The page refuses values outside a wide sane range (for example a hover height outside 30 to 150 cm, usually a typo in units), speed levels that don't rise from 1 to 3, and an auto-land height at or above the hover height.

**Every other value.** The page's advanced list has every profile value by its key, in the profile's own units (the list of numbers for a key like `firmware.speed_levels` separated by commas). Change these only when you know what they do; `docs/fitting.md` and the notes in `profiles/cde-default.toml` explain them. The profile loader checks them when you save.

**What gets written.** Saving starts from the profile you picked (the default, or a team profile to edit it) and writes `<data>/profiles/<name>.toml` the same way a fit does (section 4): comments and order kept, only the changed values touched. Each changed value gets `source = "calibrated"` and a note like `set by hand 2026-12-18: tape and stopwatch, gym floor; was 0.75 m (measured)`. `[meta]` gets the name, the drone, the firmware (the start profile's unless you type your drone's), `calibrated` (the date), `base` and `fit_quality` = `3 values set by hand, not fitted to flight logs`. Editing a hand-set profile again adds to it; the old values become the notes' "was" values.

Hand-set profiles work everywhere fitted ones do: the picker lists and flies them, the team average averages their calibrated values, and a later fit can start from one as its base.
