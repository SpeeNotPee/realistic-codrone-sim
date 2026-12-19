# App UI and audio

This document describes the desktop app's main menu, panels, settings page, the copy of the controller screen, the physics presets and the synthesized audio. The code lives in `crates/app/src/ui/` and `crates/app/src/sound.rs` (with `sound/`); the data files are under `assets/ui/` and `assets/presets/`. The rendering, cameras, HUD and key handling are described in `docs/app.md`.

## Overview

| Part | Module | Shown when |
| --- | --- | --- |
| Main menu | `ui/menu.rs` | `AppState::Menu` |
| Drills, competition and match setup pages | `course/ui.rs` | opened from the menu |
| Match timer, score, countdown, course panel, end of match summary | `course/ui.rs` | in flight on a course |
| Settings page | `ui/settings_page.rs` | opened from the menu |
| Calibration screen and drone profile picker | `calib/` | opened from the menu |
| Python setup wizard | `setup/` | first launch, or opened from the menu |
| Physics panel | `ui/physics.rs` | in flight, `OpenPanels.physics` (F1) |
| Controller panel | `ui/controller.rs` | in flight, `OpenPanels.controller` (F2) |
| Scripts panel | `ui/scripts.rs` | in flight, `OpenPanels.scripts` (F3) |
| Controller screen copy | `ui/screen.rs` | whenever a script has drawn on the controller screen |
| Audio | `sound.rs`, `sound/` | always |

Everything the UI and the audio take from the running simulator goes through `ui/bridge.rs`, a thin layer over `SimLink` and the device-emulator's app API (`environment`, `set_environment`, `set_world`, `controller_screen`, `drain_sounds`, `pilot_status`, `link_stats`). The panels are egui windows drawn in bevy_egui's `EguiPrimaryContextPass`. They can be moved, resized and closed. Panel keys (F1 to F3), Esc and the other flight keys belong to the core plugins.

The logic behind the panels is kept out of the drawing code and unit tested: presets and their validation (`ui/presets.rs`), the physics form and its round trips (`ui/form.rs`), Randomize (`ui/randomize.rs`), the M4 control ranges (`ui/limits.rs`), effect sizes (`ui/effects.rs`, and `ui/factors.rs` for sim-core's lines), the centre-and-extent check (`ui/extent.rs`), the stick history (`ui/history.rs`), the script runner (`ui/runner.rs`), the screen pixel conversion (`ui/screen.rs`), the synthesizer (`sound/synth.rs`), panning (`sound/spatial.rs`) and the sound event scheduling (`sound/events.rs`).

### Colours and text size

The interface uses the Okabe-Ito palette by default, which stays distinguishable with the common forms of colour blindness: sky blue for good or connected, orange for warnings, vermillion for failures and danger, bluish green for information. Good and bad also differ in brightness, and every status carries a word or a symbol (PASS, "not yet: min", "unplugged"), so no information depends on colour alone. Settings > Interface can switch to conventional traffic-light colours. Field elements always keep their real colours; the palette only affects the panels.

The UI scale (Settings > Interface) sets egui's zoom factor, which scales all text and widgets, the HUD included. Its range comes from `assets/ui/ui.toml`.

## Main menu

The menu lists the spec's entries in order: Free flight, Practice drills, Competition, Scripts, Calibration, Course editor, Settings, Python setup and Quit.

- **Free flight** loads `assets/courses/free-flight.json` (the competition field enclosure and pilot station in the gym) and switches to `AppState::Flying`. Without that file the scene file's field is flown.
- **Practice drills** and **Competition** open the course lists and the match setup (below).
- **Scripts** switches to flight with the Scripts panel open, so the field is visible while a script flies.
- **Calibration** opens the calibration screen (below): fitting a drone profile to recorded sessions, and choosing the profile the simulator flies.
- **Course editor** switches to `AppState::Editor` (`docs/editor.md`).
- **Settings** opens the settings page.
- **Python setup** opens the Python setup wizard (below).
- **Quit** exits the app.

Below the buttons, a status line says whether the simulator runs and whether a script is connected, the next line names the drone profile the simulator flies, and a warning shows if the element library or the chosen drone profile didn't load. The simulator keeps running while the menu is shown.

## Calibration

The calibration screen (`crates/app/src/calib/`) is a page of the main menu, like the drills and competition pages: the simulator keeps running behind it, and a fit keeps running when the screen is closed. It has four pages. **Back to the menu** or Esc closes it. The fitting itself is the `calibration` crate's (`docs/fitting.md`, `docs/calibration.md`); the screen only runs it and shows what it returns.

### Sessions and fit

**Session list.** Session folders (a `session.json` plus CSV files, `docs/log-format.md`) are looked for in `<data>/sessions/` (where `codrone-sim record` writes), in the repository's `tests/fidelity/` and in folders added with the path box (a session folder or a folder of sessions, up to two levels down; added folders are kept in the settings). Only `session.json` is read for the list, so it stays quick. Each row shows the drone, the date, the source (real or sim), the drone firmware, the number of phases, the segments that were flown completely, the capture windows, the measured landing points and where the folder was found. Newest sessions come first; a folder whose `session.json` doesn't read is listed last with the reason and can't be ticked. A firmware that differs from the profile the simulator flies is marked "(differs)" with the warning from `profile_out::firmware_mismatch` on hover. Clicking a drone name shows the session's details: folder, drone and battery, how a sim session was made, firmware, venue, routine, phases and how each ended, captures by kind, measured truth and notes.

**Fit.** The base profile (the bundled `cde-default` or any listed drone profile), the parameter groups (checkboxes, all seven by default, fitted in the crate's order) and the seed of the holdout split. 20 % of the segments are held out for validation, as the spec asks. **Fit** starts a worker thread that loads the ticked sessions completely (`Session::load`), runs `calibration::fit::run` with a progress callback and a cancel flag, then `captures::analyze` on the same sessions. The page polls the worker once a frame and never waits for it. The progress bar shows the loading, the group being fitted (index, iteration, current cost) and the captures; **Cancel** sets the flag and the fit stops within about a second, keeping the previous results. A session that doesn't load, a fit error or a crash in the engine ends the run with a message; when there is nothing to fit (capture-only sessions) the captures are still read. The choices are kept in the settings file's `[calibration]` section.

### Results

- **Summary**: the sessions, the base profile, the run time and the fit quality, for example "4 of 4 targets met on 13 holdout segments (1 without data)".
- **Fidelity on the holdout segments**: each metric of the spec's layer 4 with its value, the target, PASS, FAIL or "no data", and the number of segments.
- **Groups**: segments used, cost before and after, iterations, and whether the group converged, stopped at the iteration cap or was skipped (with the reason).
- **Parameters**: key, group, value before, value after ± one standard deviation, unit and the relative change. A "?" in place of the standard deviation (orange) means the data doesn't pin the value down.
- **Captures**: the checks against the profile (colour classes, controller centre and travel), the measured parameters (range sensor) and whether a colour table for this drone and lighting was made.
- **Warnings**: the fit's, the captures' and a note when the sessions were flown on different firmware.
- **Overlays**: measured, simulated with the base profile (dashed) and simulated with the fitted profile, plotted with `egui_plot` over the time from the segment start. A filter shows all overlays, only the fit segments or only the holdout segments, and the picker lists segment and signal; holdout segments are marked HOLDOUT and say that the fit never saw them. With several sessions the segment ids carry the session as "drone date/segment".
- **Save**: a profile name (lowercase letters, digits, `-` and `_`) and a drone description, both prefilled from the sessions. **Save profile** writes the base profile's text with the fitted and the captured parameters through `profile_out::write_profile` to `<data>/profiles/<name>.toml`, after checking that the text loads; an existing file is only replaced with **Overwrite** ticked. The profile's `[meta]` records the date, the base profile, the sessions, the fit quality and the sessions' firmware (the newest session's when they differ). **Save report** writes `report.html` and `report.json` (`report::to_html`, `report::to_json`), plus the captures' `surface-colors.toml` when there is one, to `<data>/reports/<session folder>/<profile name>/`, the same place the `codrone-sim-calibrate` command line uses. The written paths are shown.

### Set by hand

Calibrating without a recorded session: the team types in what it measured on its own drone (`docs/calibration.md`, section 9). The logic is `calib/hand_form.rs` (pure, tested) over `calibration::hand` and `profile_out::write_by_hand`.

- **Start from**: any listed profile that loads. The page opens on the profile the simulator flies; picking another starts over from its values, and **Reset to its values** throws away the changes.
- **Measured values**: the eight values of `calibration::hand::HAND_PARAMS` in the units people measure in (cm, m/s, % of level 3, deg/s, mAh), as drag values limited to their ranges, next to the start profile's value and its source. Hovering a name shows how to measure it. A changed value is marked with `*`.
- **Every other value (advanced)**, collapsed at first: every key of the start profile with a search box, a text box for the value in the profile's units (a list separated by commas), the unit and the source; the hover text is the profile's note. Text that doesn't read as numbers turns red, with the reason on hover. Text equal to the start profile's value is no change.
- **Save**: profile name (prefilled `my-drone`, or the start profile's name when it is a team's own calibrated profile), drone, drone firmware (the start profile's), how the values were measured (goes into each note), **Overwrite**, **Save profile** and **Save and fly it** (saves, flies it and shows the Drone profile page with the result). The count of changed values shows next to the buttons. Saving refuses a value out of range, speed levels that don't rise, an auto-land height at or above the hover height, the same key set in both lists, a bad name or firmware, and a profile with nothing changed. The file goes to `<data>/profiles/<name>.toml` and is selected in the picker.

### Drone profile

The pilot chooses the drone profile the simulator flies, for example a team drone's fitted profile or the team average.

- **List**: the bundled drone profiles (the TOML files in `profiles/` that load as a drone profile, so not `floors.toml`, `surface-colors.toml` or `game-pieces.toml`) and the user's profiles in `<data>/profiles/` (a user profile that doesn't load is listed with the reason). Each row shows the name, bundled or user, the drone, the firmware, the calibration date (the fit quality on hover) and the file. The profile the simulator flies is marked "(flying)".
- **Edit by hand** opens the selected profile on the "Set by hand" page.
- **Import or export a profile file**: **Import** copies a drone profile file from a typed path into `<data>/profiles/` under its `[meta] name` (made file-safe: lowercase, other characters become `-`), after checking that it loads as a drone profile, and selects it. **Export** writes the selected profile to a typed folder (keeping its file name) or file path (`.toml` added when missing). Neither replaces an existing file unless **Overwrite** is ticked.
- **Fly the selected profile** stores the choice in the settings file (`sim.profile`, empty for the bundled default) and restarts the emulator with it (`SimLink::rebuild`). The environment, the course (or the world) and the time scale carry over; the drone starts landed on its start spot with a full battery, and a connected script loses its connection and has to start again (the new discovery file lets it find the simulator). A profile that doesn't load leaves the running simulator alone. If the stored profile is missing or broken at the next start, the simulator flies the default profile and a warning banner says so.
- **Team average**: tick two or more profiles, give a name and write the average through `profile_out::team_average` to `<data>/profiles/<name>.toml` (calibrated values averaged, the rest from the first profile). The result is checked to load and selected in the list.
- **Firmware check**: the selected profile's firmware against every listed session (`profile_out::firmware_mismatch`), to show when a drone needs a new calibration after a firmware update.

## Python setup

The Python setup wizard (`crates/app/src/setup/`) gets the `codrone-sim` package into a Python on this computer, so a codrone_edu script started with `codrone-sim run` flies the simulator (`docs/scripts.md`). It opens by itself on the first launch (settings `[setup] done = false`), never with `--screenshot` or `--benchmark`, and the main menu's **Python setup** button opens it again. It is a window over the main menu, like the calibration screen; the simulator keeps running behind it. It runs exactly the same setup as the `--setup-python` command (`docs/app.md`, "Python setup command"): the steps, the checks and the messages are shared, and all the work (finding interpreters, pip) runs on a worker thread, so the window never stops responding.

It has four pages:

- **Python.** The interpreters found on this computer, each with its version, its path, where it was found (PATH, the py launcher, an install folder) and whether it can be used. A Python that can't is marked with the reason in a word ("too old", "no venv module", "managed by the system", "no pip", "doesn't run") and the whole reason on hover and under the list when it is selected; on Debian and Ubuntu, a Python without the `venv` module names the apt package that adds it (`sudo apt install python3.12-venv`). The Microsoft Store's `python.exe` stubs, which only open the Store, are never run. **Look again** searches again, and **Another Python** probes a path typed in and adds it to the list. Below, where to install: on Linux the simulator's own virtual environment `<data>/venv` (recommended, made or reused), a virtual environment folder typed in, or the chosen Python itself (only for one that is a virtual environment already); on Windows the chosen Python for this user (recommended) or a virtual environment folder. The Python used last time is selected when it is found, else the first one that can be used.
- **Options.** Install `codrone-edu` from PyPI (on by default; it needs internet and is never bundled, since the library has no license) and run `codrone-sim enable` (off by default; then plain runs of that Python fly the simulator while it runs). The page lists the exact commands the setup will run.
- **Install.** The current step ("Step 2 of 4: Installing codrone-sim") with a progress bar, and the live output of each command. **Cancel** stops the running command.
- **Done.** The Python codrone-sim went into and the command that runs the example script `assets/examples/hello.py`, in a box with **Copy**; any step that failed without stopping the setup (codrone-edu without internet, enable) in orange with what to do; the log, folded. When the setup failed: the reason, the log, **Back** and **Try again**.

**Skip for now** (on the first pages), **Close** (Done) and Esc (except while installing) close the wizard and set `setup.done`, so it only opens again from the menu. A successful setup also saves the Python in `setup.python`.

## Game modes and matches

The match flow runs in the emulator (`courses::matchflow` and the scorer, on the physics thread), so a match scores the same in the app and headless. The app starts and stops matches and shows what the emulator reports (`SimLink::match_state`, converted in `course/emu.rs`).

**Course lists.** Practice drills lists `assets/courses/drills/*.json`, Competition lists `assets/courses/fast-track/*.json` (solo piloting, solo autonomous, alliance first). Each entry shows the course name, the mission, a short description and the personal best at the realism the sim runs now. A file that doesn't load is listed with the reason and can't be chosen. The lists are read again whenever a page opens, so new files show up without a restart.

**Match setup.** The course, its mission and file, the start battery (from the course's start entry, 100 % if it gives none; adjustable), the realism (Ideal, or Realistic with the physics panel's factors) and the personal best for that combination. **Start match** loads the course, places the drone on its start spot, sets the battery and the realism and starts the countdown. **Fly without a match** loads the course only; Enter starts a match later.

**In flight.**

- *Countdown*: a large 3, 2, 1 in the middle of the screen, then GO for a second (both views). The countdown length is 3 s (assumed: the manual starts a match on a referee's signal).
- *Timer and live score*: top centre, both views. The timer counts down from the match length by started seconds (1:30 at the start, 0:00 only when time is up); FINAL shows after the end.
- *Course panel* (training view only, top right): the course, mode and personal best; a progress checklist of the rules' tasks (done marks, counts against their limits); the newest events with their match time and points; the referee buttons of the rules' manual entries while the match runs (judgments the sim can't measure, such as a red card); and, on fields with loading stations, one button per station for the visual observers to load a ball, with the balls left in its supply.
- *Keys*: Enter starts a match when none runs; R puts the drone back on its start spot, landed (during a match the match is told and goes on, as for a reset in solo autonomous); B and N load a ball at loading station 1 and 2 (fixed keys, not in the remappable list). **Stop match** in the course panel ends a running match at once (its landing is judged and the summary shows).
- *Highlights*: in the training view an element glows for a moment when an event happens at it, for example a gate as it's passed.

**End of match summary.** When the match ends (time up, a drill done, or stopped) a window shows the course, mission, realism and match time used, the score breakdown line by line with the total, a drill's main result (score or time), the score timeline as a step plot over match time (`egui_plot`), and the personal best: the first run, a new best (with the old one), or the standing best. **Run again** starts a new match on the same course, **Keep flying** closes the window, **Main menu** goes back to the menu.

**Personal bests** are kept per course file, mission and realism in `bests.toml` in the data folder (next to `settings.toml`). A higher score wins, and on the same score less match time; drills whose rules rank by time compare the time every task was done in, and a finished run beats an unfinished one. Free flight records nothing. A broken file is reported in the log and a new list started.

```toml
[[best]]
course = "drills/gate-run.json"
mission = "drill_gate_run"
realism = "ideal"
score = 40
elapsed_s = 21.4
at = 1797269814
time_s = 21.4
by_time = true
```

## Physics panel

The panel edits every factor of `sim_core::Environment` and applies it through `Emulator::set_environment` and `Emulator::set_battery`. The form is `ui/form.rs` (`PhysicsForm`, in the spec's units), the editors of the M4 groups are `ui/factors.rs`.

- **Realism switch.** Ideal or Realistic. The switch applies at once; the other changes wait for **Apply**.
- **Presets.** A drop-down of the presets in `assets/presets/` plus the user's own presets. Choosing one fills the form; nothing changes in the sim until Apply.
- **Randomize every run.** Enabled for presets that give ranges (see below). While it is on, Apply and every reset (R) start a new run: each factor with a range is drawn from it, the form is filled with the draw and applied, and the draw is logged (`[physics] randomize "Worst-case venue" run 3 seed 1: air_temperature 31.204 C, ...`) and listed under "Run N drawn from ...".
- **Air factors.** Each factor has its own on/off switch. A factor that is off uses standard conditions (15 °C, dry air, 101.325 kPa, the profile's reference battery temperature), so pilots can isolate one effect.

| Factor | Range (SPEC factor table) | Effect shown |
| --- | --- | --- |
| Air temperature | −10 to 45 °C | thrust change at the same rotor speed |
| Relative humidity | 0 to 100 % | thrust change at the same rotor speed |
| Venue elevation or air pressure | −100 to 2,500 m, or 80 to 105 kPa | thrust change; the other unit is shown beside it (ISA pressure, or pressure altitude) |
| Battery temperature | −10 to 45 °C (the spec gives no range; the air temperature's is used) | capacity and resistance multipliers |
| Starting battery | 0 to 100 % | maximum thrust at full throttle against a full battery, and the open-circuit voltage |

- **Totals.** The computed air density and the total thrust change against standard air (1.225 kg/m³). A note explains that the firmware compensates: in a hover a density change shows as throttle headroom, climb rate and battery drain, not as the drone dropping.
- **M4 factor groups.** One collapsible section per group. The header carries the group's on/off switch, its name and its effect size; the controls are greyed out while the group is off. A group that is off is sim-core's neutral default for it (the form keeps its values, so switching it back on restores them).

| Group | Controls (units, range) | Range source |
| --- | --- | --- |
| Drafts | steady wind 0–2 m/s and the direction it blows toward (0° = away from the pilot, 90° = to the pilot's left); gust strength 0–2 m/s; turbulence 0–1 m/s rms; up to 4 vents, fans or doorways, each with kind, position (x, y, z in the sim frame, m), direction (heading 0–360°, tilt −90–90°), outlet speed 0–8 m/s, radius (half width for a doorway) 0.05–1.5 m and reach 0.5–15 m | wind: spec; the rest assumed |
| Lighting | illuminance 10–2,000 lux (log slider); up to 4 sun patches with centre (x, y, m), radius 0.1–3 m and illuminance 1,000–100,000 lux | assumed |
| Floor surface | gym hardwood, competition mat, dark carpet, glossy tile, plain concrete | spec |
| Radio link | extra latency 0–500 ms, jitter 0–200 ms, packet loss 0–100 %, interference bursts 0–60 per minute, burst length 0–5,000 ms (on top of the measured link) | loss: spec; the rest assumed |
| Battery health | capacity 30–100 % of new, internal resistance 1–4 × new | assumed |
| Drone condition | thrust per motor (FR, RR, RL, FL) 50–100 %; vibration 0–1; payload 0–5 g; centre of mass offset ±20 mm per axis; trim offset ±5° roll and pitch; sensor biases: gyro ±5 °/s, accelerometer ±1 m/s², range ±50 mm, barometer ±200 Pa, optical flow scale ±20 % | payload: published (tech specs v1.1, the profile's `airframe.max_payload`); the rest assumed |

The ranges live in `assets/ui/factors.toml` (`{ min, max, start, unit, source, note }`, validated on load, bundled copy as the fallback, a test keeps it equal to the file and the payload limit equal to the profile's). `start` is where a new vent or sun patch starts; new vents are placed half a metre outside the net on the right at 1 m height, blowing across the field, new sun patches in the middle of the field. Hovering a slider shows the range's note and source.

- **Apply / Revert.** Apply sends the environment (it takes effect from the next physics step and the flight continues) and sets the battery charge; with Randomize on it applies a fresh draw instead. Revert refills the form from the running sim. A label says whether the form matches the sim (compared up to rounding, `form::same_environment`).
- **Save as preset.** Writes the form to the user's data folder (`~/.local/share/codrone-sim/presets/`, `%APPDATA%\CoDroneSim\presets\`) with `source = "user"`, every group that is on included. Saved presets carry no ranges.
- **Time.** The time scale (real time, 0.5x, 0.25x, paused) is shown read-only; the keys that change it belong to the core plugins.
- **Coming later.** The second drone (M7).

### How the effect sizes are computed

All numbers come from sim-core, so the panel shows exactly what the flight model does and nothing is exaggerated:

- The M4 groups show `sim_core::effects::all(profile, environment)`: every `FactorEffect` of the group's factor, joined with "; ". sim-core computes them with the model the sim runs; the list is recomputed whenever the form's environment changes (cached otherwise). A group that is on but has no entry shows "-"; a group that is off shows "off"; Ideal mode shows "no effect (Ideal)". If sim-core reports an air or battery factor, its line replaces the app's own.
- Air density: `sim_core::environment::air_density` (the spec formula with the Buck equation). The motor model is T = k_T (ρ/ρ₀) ω², so at the same rotor speed thrust changes by ρ/ρ₀ − 1, with ρ₀ = `standard_air_density()`.
- A factor's own effect is the change when only that factor goes back to its standard value, with the others as set. Warm air holds more water vapour, so the temperature and humidity effects overlap slightly; their product differs from the total by up to about one percentage point in the worst-case preset.
- In Ideal mode the flight model uses standard air (`effective_air_density`), so every air factor shows "no effect".
- Starting battery: maximum rotor speed is `speed_per_volt` × battery voltage, so maximum thrust goes with V². The panel shows (ocv(charge) / ocv(1))² − 1 using `sim_core::battery::ocv_at` and the running profile's curve, before any load sag.
- Battery temperature: `sim_core::battery::capacity_factor` and `resistance_factor` (the profile's coefficients are assumed).

Example values: 30 °C dry air at sea level is −4.9 % thrust; 0 °C is +5.5 %; 100 % humidity at 25 °C is about −1.2 %; 1,600 m elevation is about −17.6 % at constant temperature.

### Presets

Preset files use the same `{ value, unit, source, note }` shape as the drone profile, plus an optional `range` that Randomize draws from: `[low, high]` for numbers (per component for the arrays) or a list of choices for the floor surface. Every value in the bundled presets is `assumed`: they describe plausible practice conditions, not measured venues, and none of them is an official setting. A factor or group missing from a file is switched off.

M4 groups are tables: `[drafts.wind_speed]`, `[drafts.wind_direction]`, `[drafts.gust_strength]`, `[drafts.turbulence]`, `[[drafts.vents]]` (`kind`, `position` = [x, y, z] m, `heading` and `tilt` in degrees, `speed` m/s with an optional `speed_range`, `radius`, `reach` m, `source`, `note`), `[lighting.illuminance]`, `[[lighting.sun_patches]]` (`center` = [x, y] m, `radius` m, `illuminance` lux, `source`, `note`), `[floor.surface]` (`gym_hardwood`, `competition_mat`, `dark_carpet`, `glossy_tile`, `plain_concrete`), `[radio.extra_latency | jitter | loss | bursts_per_minute | burst_length]`, `[battery_health.capacity | resistance]`, `[condition.motor_thrust | vibration | payload | com_offset | trim_offset | gyro_bias | accel_bias | range_bias | pressure_bias | flow_scale]`. A group's table that is present switches the group on; a missing number in it is neutral.

| Preset | Realism | Air | Drafts | Lighting | Floor | Radio | Battery | Condition |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Ideal | ideal | off | off | off | off | off | 100 %, as new | off |
| Home practice | realistic | 21 °C (18–24), 40 % (30–50), 0 m | calm: no wind (0–0.1), turbulence 0.02 m/s (0–0.05) | 300 lux (150–500) | competition mat (or hardwood) | off | 100 % (90–100), as new | off |
| Typical tournament gym | realistic | 24 °C (20–28), 50 % (35–65), 0 m | 0.2 m/s (0–0.5) toward 90° (any), gusts 0.3 (0–0.6), turbulence 0.1 (0.05–0.2); an hvac outlet high on the right wall, 3 m/s (2–4) | 500 lux (300–750), one sun patch 20,000 lux | gym hardwood (or mat) | +5 ms (0–15), jitter 3 ms (0–8), 2 % loss (0–5), 1 burst/min (0–3) of 200 ms (100–500) | 100 % (90–100); capacity 90 % (80–100), resistance 1.2× (1–1.5) | motors 97–100 %, vibration 0.05 (0–0.15), CoM ±3 mm, trim ±1° |
| Worst-case venue | realistic | 32 °C (28–38), 80 % (60–90), 1,600 m (1,200–2,000) | 0.8 m/s (0.4–1.5) toward 135° (any), gusts 1.0 (0.5–1.5), turbulence 0.3 (0.15–0.5); a pedestal fan beside the net, 4 m/s (3–6); an open double door in the far wall, 1 m/s (0.5–1.5) | 150 lux (80–300), two sun patches 60,000 and 45,000 lux | glossy tile (or dark carpet, concrete) | +20 ms (10–40), jitter 10 ms (5–20), 8 % loss (3–15), 4 bursts/min (2–8) of 500 ms (300–1,000) | 100 % (85–100); health off | off |
| Worn drone | realistic | standard air | off | off | off | off | 100 %; capacity 70 % (60–85), resistance 1.8× (1.4–2.5) | rear left motor 94 % (90–100), vibration 0.4 (0.2–0.6), payload 2 g (0–4), CoM [5, −3, 0] mm (±8), trim [1, −0.5]° (±2), small sensor biases |

Notes from the files: the home values are a heated room with the doors shut and a practice mat; the gym runs a few degrees warmer and more humid with spectators, with ventilation, a sunny window, a busy 2.4 GHz band and batteries after a season (none of it measured at any event); the worst case is an unconditioned gym on a hot, humid day at a high venue such as Denver (the same elevation as the spec's physics sanity test), half its lights off, doors open, a fan on, a shiny floor, a crowded radio band, a worn battery and a battered drone. Teams should set their own venue's values. Battery temperature is off in every preset.

Validation on load (`Preset::validate`): known source (`published`, `measured`, `estimated`, `assumed`, `calibrated`, `user`; never `official`), a note on every assumed value, the expected unit, values inside the spec's or `factors.toml`'s ranges, a `range` inside the control range and around the value (and a list of known surfaces including the value for the floor), at most 4 vents and 4 sun patches, known vent kinds, pressure or elevation but not both, and no unknown fields. A broken file is reported in the panel and skipped. The bundled presets are also compiled into the binary, so a missing `assets` folder doesn't break the app; a test keeps the copies identical.

### Randomize

`ui/randomize.rs`. Each ranged value is drawn uniformly from its range with its own generator (`sim_core::rng::Rng`, xoshiro256**) seeded from the run seed (`--seed` or `sim.seed`), the run number (1, 2, ... in this session) and the value's name (e.g. `drafts.vents[0].speed`). So a run is reproducible from (seed, run number, preset), and giving one more factor a range doesn't change what the others draw. Values without a range keep the preset's value; positions of vents and sun patches are never drawn.

## Controller panel

- **Danger line.** If any device reports `drone_detected`, a large banner at the top says a real CoDrone answered and must be switched off.
- **Pilot device.** Auto, controller, gamepad or keyboard (`settings.input.pilot_device`), and which device flies the drone now.
- **Devices.** One row per device from `SimLink::devices()`: source, connected or unplugged, LINK mode, firmware, samples per second, round trip and the last error. Clicking a device makes the plot and the check follow it; otherwise they follow the device that flies the drone.
- **Live sticks.** A plot of the last 2 s of all four axes (window from `ui.toml`), the two stick positions, and lights for all 11 buttons with codes from `docs/hardware-notes.md` (L1 L2 R1 R2, the D-pad, H S P), plus the raw button mask. With no device sample (keyboard flight) the panel shows the sticks and buttons the emulated controller firmware received last.
- **Latency.** Sample age (device read to this frame), the controller's USB round trip, the controller firmware's input-to-radio time and the emulated radio's command delay. Samples reach the physics on the device thread, without waiting for a frame.
- **Centre-and-extent check.** Hands off, then Start: the check records each axis at rest (mean and jitter), then the pilot moves both sticks to every edge. An axis passes when it rests exactly at the expected centre and reaches both ends. The expectations are the measured ones in `assets/ui/ui.toml`: centre 0 with no jitter and travel from −100 to +100 (`docs/hardware-notes.md`, 2026-12-08, check 4).
- **Controller firmware.** From `Emulator::pilot_status`: speed level, trim, gesture in progress, last action, the device feeding it, inputs per second, whether Control packets are being sent, lost signal, and whether the emulated controller is in LINK mode (a script flies).

## Scripts panel

- **Hook status.** Whether the simulator runs, the discovery file path (and whether it exists), the drone TCP port(s), the control port, and whether a script is connected.
- **From a terminal.** `codrone-sim run my_script.py`, in the Python environment where `codrone-sim` is installed.
- **Run and Stop.** A path field, the target drone, Run and Stop. Run starts `codrone-sim run --drone N [--discovery-file PATH] <script>` as a child process in the script's folder. The executable is, in order: the Python the Python setup installed into (settings `setup.python`; the `codrone-sim` beside it, as in a venv, or else `<python> -m codrone_sim`), `codrone-sim` on `PATH`, then a `.venv` next to the app or in one of its parent folders (`.venv/bin/codrone-sim`, or `.venv\Scripts\codrone-sim.exe` on Windows); it is looked up again when the setup's Python changes. The line under Run shows the command; if nothing is found the panel points to the Python setup. Inside an AppImage the child gets the user's environment, not AppRun's (`install::clean_child_env`). Stop sends an emergency stop if the drone is in the air (the spec's Run script button) and kills the process.
- **Console.** Standard output and standard error, line by line, captured by two reader threads so the UI never blocks; `PYTHONUNBUFFERED=1` makes lines appear as they are printed. The exit code is shown after the last line. The console keeps the newest lines (`ui.toml`).

`codrone-sim run` never falls back to the real controller (see `docs/DECISIONS.md`), so nothing started from this panel can fly a real drone.

## Settings page

Tabs:

- **Video:** quality preset, resolution scale, VSync, frame-rate cap (the core plugins apply them).
- **Audio:** master volume, mute, propeller level, effects level, low-battery beeps.
- **Interface:** UI scale, colourblind-safe palette, whether to show the controller screen copy, whether to draw the front range sensor's cone in the training view.
- **Controls:** the key bindings, read-only for now (the settings file can change them).
- **Input:** the pilot device.

Changes apply at once; **Save** writes the settings file through `Settings::save()`.

## Controller screen copy

Whenever `Emulator::controller_screen` reports that a script drew on the screen, a small window shows the 128 × 64 monochrome screen as an egui texture with nearest-neighbour filtering. Each LCD pixel is a whole number of screen pixels (`screen.scale` in `ui.toml`, times the UI scale), so the pixels stay crisp. The texture is only re-uploaded when the screen's revision changes. Strings that the library draws through its canvas helpers arrive as pixels and look right; text sent as DisplayDrawString packets is drawn as boxes (the controller's font isn't available) and listed under the copy. The LCD colours are assumed.

## Audio

One custom bevy_audio source (`SynthAudio`, a `Decodable`) plays for the whole run. Its decoder runs on the audio thread and produces stereo samples at 44.1 kHz. Once per frame the main thread writes the decoder's inputs into atomics: the four rotor speeds from the latest snapshot, the drone's left and right gains, the volumes, and tone and impact commands. Tone commands go through small seqlocked slots. Every 64 frames (about 1.5 ms) the decoder copies the atomics into plain values. Nothing on the audio side allocates, locks or waits. On a machine without an audio device, bevy logs a warning and never pulls the decoder; nothing else changes.

**Propellers.** Each motor has a rotor phase advanced by its speed (smoothed over 15 ms to hide frame steps). The blade-pass frequency is rev/s × blades, with four harmonics (levels 1, 0.5, 0.3, 0.15), a small once-per-revolution tone and low-passed noise. A motor's level is ((ω − 30 rad/s) / 2,600 rad/s)², so throttle changes and battery sag are audible in pitch and loudness, and a stopped motor is silent. At the default profile's hover speed (about 2,600 rad/s) the blade-pass frequency is about 830 Hz. Sound stops while the sim is paused.

**Position.** The props, the drone buzzer and impacts sit at the drone. The listener is the active 3D camera (the pilot station by default). The level falls as 1/distance beyond 1 m and equal-power panning follows the angle to the listener's right ear (pan width 0.8). Controller sounds (its buzzer, vibration, low-battery beeps) play centred, at the pilot.

**Buzzer and vibration.** Events from `Emulator::drain_sounds` become square-wave tones. Hz mode plays the given frequency; Scale mode maps note indices to equal temperament (note 0 = C1, A4 = 440 Hz); Mute is a rest; the Reserve modes queue after the current sound and keep time; Stop clears the queue; a time of 65,535 ms plays until stopped. Vibration (on, off and total ms) plays as a quiet 170 Hz buzz with the same pattern, because there's no rumble device to drive.

**Low battery (assumed).** Two short 2 kHz beeps every 10 s while the reported battery is below 20 %. The real drone's and controller's low-battery behaviour hasn't been measured (hardware check 10), so this is a placeholder that Settings > Audio can switch off.

**Impacts.** When the snapshot goes from airborne to `on_ground` faster than 0.6 m/s (a normal landing is slower), a short knock plays at the drone, at full level for 4.4 m/s (an emergency stop from 1 m).

Every synthesis parameter is in `assets/ui/audio.toml`, marked `assumed` with a note. A recording of a real CoDrone EDU hovering, climbing and landing would let the propeller values be fitted.

## Test hooks

`CODRONE_SIM_OPEN_PANELS` opens panels at startup, for screenshots and tests: a comma-separated list of `physics`, `controller`, `scripts`, `perf` (these also switch to flight), `settings` or `settings:<tab>` (`video`, `audio`, `interface`, `controls`, `input`), `preset:<file name>` (fills the physics form from `assets/presets/<file name>.toml`, or a user preset of that file name, without applying it), `group:<name>` (opens the physics panel with that M4 group expanded and scrolled into view: `drafts`, `lighting`, `floor`, `radio`, `battery`, `condition`, or `all` to expand every group) and `apply` (applies the physics form to the sim at startup, after `preset:`). For example:

```bash
CODRONE_SIM_OPEN_PANELS=physics,preset:worst-case-venue,group:drafts target/debug/realistic-codrone-sim --screenshot /tmp/physics.png --frames 60
CODRONE_SIM_OPEN_PANELS=preset:worst-case-venue,apply target/debug/realistic-codrone-sim --fly-demo --camera orbit --screenshot /tmp/vents.png --frames 60
```

`CODRONE_SIM_ASSETS` points the UI (and the course catalog) at another `assets` folder.

The course hooks load a course and drive the match flow for screenshots and tests:

- `CODRONE_SIM_COURSE=<file or id>`: fly a course file (absolute, relative to the working directory or to `assets/courses`) or the catalog course of a mission or drill id; goes straight to flight.
- `CODRONE_SIM_MATCH=start`: start a match on it at once; `stop:<s>` also stops it after that much match time, so the end of match summary shows.
- `CODRONE_SIM_MENU=drills`, `competition` or `setup:<course file or mission>`: open that menu page.

`CODRONE_SIM_CALIBRATION` opens the calibration screen and drives it, a comma-separated list: `open` (any entry opens the screen), `open:<path>` (adds a session folder or a folder of sessions for this run and ticks what is in it), `tab:sessions|results|hand|profiles`, `base:<profile name or path>`, `groups:<id>+<id>` (group ids such as `velocity+yaw`), `seed:<n>`, `fit` (starts the fit at once), `results` (shows the results when the fit ends), `overlay:<text>` (picks the first overlay whose label contains the text, e.g. `HOLDOUT`), `save:<name>` (saves the profile under that name and the report when the fit ends), `pick:<profile name>`, `fly` (flies the picked profile), `tick:<profile name>` (repeatable), `average:<name>` (writes the team average of the ticked profiles), `start:<profile name or path>` (starts the "Set by hand" page from that profile), `set:<id>=<value>` (repeatable: a measured value by its `calibration::hand` id in the page's units, e.g. `set:hover_height=80`, or any profile value by key in profile units with `+` between list items, e.g. `set:firmware.speed_levels=0.4+0.7+1`), `handsave:<name>` (saves the hand-set profile under that name, overwriting), `advanced` or `advanced:<search>` (opens the list of every other value, with that search text), `import:<file>` and `export:<path>` (both overwriting). With `results`, `overlay:` or `save:`, `--screenshot` waits for the fit to end (at most 20 minutes) before it saves the window.

```bash
XDG_DATA_HOME=/tmp/xdg CODRONE_SIM_CALIBRATION=open:/tmp/xdg/codrone-sim/sessions/2026-12-15_101500_team-drone-a,fit,results,overlay:HOLDOUT \
  target/debug/realistic-codrone-sim --no-devices --screenshot /tmp/results.png --frames 30
CODRONE_SIM_CALIBRATION=tab:profiles,pick:team-drone-a target/debug/realistic-codrone-sim --screenshot /tmp/profiles.png --frames 40
```

`CODRONE_SIM_SETUP` controls the Python setup wizard: `skip` never opens it by itself (a first launch included); `open` opens it, also with `--screenshot` (any other entry opens it too). For screenshots and tests it also takes, in a comma-separated list: `select:<n>` (the n-th Python found, from 1), `python:<path>` (probes that Python, adds it to the list and selects it), `venv:<dir>` (a virtual environment folder), `no-venv` (Linux: into the chosen Python itself), `no-codrone-edu`, `enable`, `page:python|options`, and `install` (starts the setup as soon as the search ends). `--screenshot` doesn't wait for the setup, so give it enough frames for the search and pip to finish (how many depends on the frame rate: on a GPU the menu runs at well over 60 frames a second, under llvmpipe at about 13).

```bash
XDG_DATA_HOME=/tmp/xdg CODRONE_SIM_SETUP=open target/debug/realistic-codrone-sim --no-devices --screenshot /tmp/setup.png --frames 60
XDG_DATA_HOME=/tmp/xdg CODRONE_SIM_SETUP=open,select:1,no-codrone-edu,install target/debug/realistic-codrone-sim --no-devices --screenshot /tmp/setup-done.png --frames 900
```

```bash
CODRONE_SIM_COURSE=solo_piloting CODRONE_SIM_MATCH=start target/debug/realistic-codrone-sim --view match --screenshot /tmp/match.png --frames 90
CODRONE_SIM_COURSE=drills/hover-box.json CODRONE_SIM_MATCH=stop:5 target/debug/realistic-codrone-sim --fly-demo --screenshot /tmp/summary.png --frames 200
```
