# Decisions

Newest at the bottom. Each entry has a date and a reason. Anything that changes scope or the stack goes here first.

## 2026-12-08: Rust toolchain pinned to 1.100.1, edition 2024

`rust-toolchain.toml` pins the stable release that was current at project start, with clippy and rustfmt. Determinism and bit-exact replays are tied to the build, so everyone (CI included) should compile with the same compiler. Raise the pin on purpose, in its own commit, and re-run the replay tests when you do.

## 2026-12-08: Bevy 0.20.1 is the pinned engine version

0.20.1 was the latest stable Bevy on crates.io at project start. It gets added as a dependency when the app crate starts in M3. Keeping it out of the M0 build means no Vulkan, ALSA or udev packages are needed until then.

Other crate versions noted at the same time, to check for Bevy 0.20 compatibility in M3:
- `bevy_egui` 0.43.1
- `egui_plot` 0.39.0
- `parry3d` 0.31.1
- `serialport` 4.10.1
- `gilrs` 0.11.2
- `argmin` 0.11.0

## 2026-12-08: Desktop binary is named `realistic-codrone-sim`

The spec gives the Python package the `codrone-sim` command. If the app binary used the same name, the two would clash on `PATH`, so the app crate's binary is `realistic-codrone-sim` instead.

## 2026-12-08: CI runs one Python version (3.12) in M0

The 3.9 to 3.13 matrix with the current and previous `codrone_edu` releases belongs to the conformance suite, which arrives in M2. Until then a single version keeps CI fast.

## 2026-12-08: No license for now

The spec says to ask before picking the project's license. The owner chose to leave it for now, so there's no `LICENSE` file and the crates stay `publish = false`. With no license, the default copyright applies: others can view the public code but have no rights to reuse it.

## 2026-12-08: Repository is public on GitHub

`SpeeNotPee/realistic-codrone-sim` was created private, then made public the same day at the owner's request. Public repos get unlimited GitHub Actions minutes. That matters because Windows runners count double on private repos, and Bevy builds on Windows are slow. Nothing from `reference/` is ever committed.

## 2026-12-08: Python dev environment uses uv on the agent machine

funnymachine's system Python lacks `venv` and `ensurepip`, which needs `python3-venv` (sudo). `uv venv` creates the same kind of virtual environment without it. The team instructions still say `python3 -m venv`, which works on stock Ubuntu.

## 2026-12-08: Spec correction: the desktop library never uses LINK mode

The spec says the simulator should switch the physical controller to LINK mode "with the same command the library sends". Reading `codrone_edu` 2.11 shows the desktop `pair()` never sends `ModeController` LINK; only the browser path does (`sendControlleLinkMode`). See `docs/protocol.md`.

Consequences:
- **Scripts:** the emulated controller doesn't need to emulate LINK mode. Scripts talk to the "drone" through the controller in normal mode.
- **Our controller input:** `controller-io` still switches the physical controller to LINK, because on real hardware Button packets only reached the PC in LINK mode. Stick requests are answered in either mode. See `docs/hardware-notes.md`; the buttons result is still being confirmed.
- **Address quirk:** the library addresses Joystick requests to the drone (0x10), not the controller. With the drone on, who answers them is still a hardware check.

## 2026-12-08: Our frame decoder is more forgiving than `receiver.py`

`cde-protocol`'s decoder keeps frames with unknown data types or device IDs instead of dropping them. It takes a second look at bytes after a broken start sequence, keeps empty payloads empty, and reports payloads that fit no layout as errors. The emulator logs every one of those loudly. That's the spec's "never drop silently" rule. Byte-exact behaviour toward the library is unaffected: the emulator only ever *sends* frames the library accepts.

## 2026-12-08: The emulator won't answer Ping until hardware shows what the drone does

The library defines Ping but doesn't rely on it. Answering it wrongly could teach scripts something the real drone doesn't do, so it stays unanswered (and logged) until a hardware check says otherwise.

## 2026-12-08: Emulator rules learned from the library source

The library's receive thread dies on enum values it doesn't know, a reply with an empty payload reuses the previous payload, and replies of the wrong size are ignored silently. So the emulator must only send known enum values, never send empty payloads, and use the exact sizes in `docs/protocol.md`. `cde-protocol`'s tests pin these against library-built fixtures.

## 2026-12-08: M1 flight core decisions

- **Profile sources:** `measured` is added as a fifth source (alongside published, estimated, assumed, calibrated). It's for numbers from the team's own logged flights, and it overrides published values. The profile also gets a `[targets]` section: behaviour the tests check against but the model never reads (for example the measured full-stick speed).
- **Takeoff height** is the measured 0.75 m, not the published "about 1 m". The M1 acceptance line "takeoff settles near 1 m" is read as "near the profile's takeoff height".
- **Top speed** stays at the published 2.5 m/s at S3 (S1/S2/S3 = 0.75 / 1.75 / 2.5 m/s), as the spec says, until calibrated. The real drone did about 1.3 m/s at full stick on S2, which is stored in `targets.full_stick_speed_s2`. This is the first thing M6 should fit.
- **Landing timing:** Flight → Ready is 1.5 s (measured 1.2 to 1.8 s). The earlier "4.1 s" was the duration of the library's `land()` call; see the correction in `docs/hardware-notes.md`.
- **Integrator:** semi-implicit Euler at 1 kHz, with the attitude rotated at the midpoint body rate so world angular momentum is conserved. A plain explicit step drifted a tumbling body's energy by 6% in 10 s; this keeps it to about 1e-6. One step costs about 0.3 µs in release (budget 200 µs).
- **Ideal mode:** standard air and no voltage sag. The battery still drains.
- **Firmware model (assumed, to be checked against logs):**
  - Motor duty is scaled by the measured battery voltage.
  - The firmware doesn't know the air density or ground effect; the climb-rate integral absorbs them.
  - TakeOff climbs at a fixed rate to the takeoff height, then holds, which gives the measured overshoot (about 0.85 m peak).
- **Command behaviour (assumed):**
  - Stop and EmergencyStop both cut the motors. The state goes to Stop, then Ready once the drone rests.
  - A new position move replaces the running one, starting from the current position.
  - Non-zero sticks cancel a move.
  - Movement state reads Hovering during stick flight.
- **Elevation check:** "1600 m is about 15% thinner" is tested with the standard atmosphere (14.5%, which also cools with height). A room held at 15 °C at the same elevation is 17.6% thinner, and the environment model supports both.
- **Dependencies:** `serde` (derive) and `toml` (default features off) were added for loading the profile. Math, the PRNG and everything else are std-only.

## 2026-12-08: M2 bridge decisions

- **Close-packet limit is 2.5 ms (assumed), not the first guess of 3.5 ms.** The real library's `land()` sends the Landing command 3 ms after a zero Control, every time it resends. At 3.5 ms the emulator dropped every Landing and the drone never landed, but the real drone does land, so the real limit is under 3 ms. Measured: 0 to 2 ms lost, 5 ms fine. It's `link.min_packet_gap` in the profile, and `tests/flight.rs::the_library_land_sequence_lands_the_drone` pins it. Hardware check: requests 3.0 and 4.0 ms after a Control.
- **Emulator threads:** one physics thread at 1 kHz locked to the wall clock, plus one reader, scheduler and accept thread per drone. Packet handling is pure functions; all timing lives in the scheduler. `serde_json` is added for the control port and the ready line.
- **Buttons are pushed in any controller mode.** The real controller only pushed them to the PC in LINK mode, but the desktop library never switches to LINK. Gating them would make `*_pressed()` useless in the simulator, and on hardware those helpers only work if something else put the controller in LINK. Only the ModeController command to the controller is acked.
- **Sticks aren't cleared when a script disconnects;** the drone keeps flying, as with a real USB unplug. What the real drone does on link loss isn't emulated yet (check 10).
- **Motor and MotorSingle packets drive the motors (assumed):** value / 1000 becomes the duty, only while the drone sits landed and isn't arming. Stop, e-stop and takeoff end it, and in the air the packet is ignored with a notice. Check on hardware with the props off.
- **`codrone-sim run` runs the script in-process** and never falls back to the real controller (exit 3: no simulator; 4: a simulator port never opened). Child Pythons get the same simulator through `CODRONE_SIM_CHILD` plus a `sitecustomize.py` on `PYTHONPATH`, and they block the real controller if that fails.
- **Simulator mode lists only `SIM-DRONE-n` (VID 1155)** and refuses every other port name. `enable --strict` also blocks the real controller when no simulator is running.
- **`enable` uses a lazy `.pth` hook:** `zz_codrone_sim_hook.pth` only arms a finder that fires on `import codrone_edu`, before `codrone_edu.drone` binds `comports`. Other programs in the environment see nothing; any error changes nothing and prints one stderr line.
- **The conformance suite runs real scripts in subprocesses,** with a fresh headless simulator per test, so `pytest -n` is safe. A coverage gate introspects `Drone` and fails if a public method has no test and no listed reason.
- **Expected call durations come from the library source** plus `docs/hardware-notes.md`, each cited in the test. Reads a test depends on wait for the reply timestamp to move, because the library returns cached values when a reply is lost, which is faithful to the hardware.
- **Known limitation: packet timing under CPU overload.** The emulator timestamps packets when its reader thread gets them. If the machine is so overloaded that the reader is delayed, packets the script sent tens of ms apart can arrive in one read, look 0 ms apart, and the second is dropped as "too close". It was seen once in CI with 4 simulators plus 4 test processes on 4 CPUs. A normal PC running one simulator isn't affected. CI runs the conformance suite with `-n 2`. A real fix needs the sender's timing, which the raw serial byte stream doesn't carry; revisit if users ever see it.
- **Timing on Windows:** timed condvar and channel waits round up to the ~15.6 ms OS timer tick, so the emulator only uses them for the coarse part of a wait. It finishes with short `thread::sleep`s (high resolution on Windows), and the physics loop sleeps per tick. Before this, every drone reply on Windows came back after 10+ ms, and the library's getters, which wait 10 ms, would have read stale values.
- **Old Windows Pythons:** before Python 3.11, `time.sleep(0.001)` on Windows takes about 15 ms, so library calls built from short sleeps (`controller_draw_image`, `circle_turn`) are genuinely slower there, with real hardware too. The tests measure the sleep cost in the script and allow for it, plus 2 ms for sleeps that end early.
- **CI runs the conformance suite** on Ubuntu and Windows, Python 3.9 to 3.13, `codrone-edu` 2.10 and 2.11, with `CODRONE_SIM_REQUIRE=1` so a missing binary fails instead of skipping. `pytest-xdist` is in the `test` extras.

## 2026-12-18: M8 packaging and handoff decisions

- **Packaging uses cargo-packager 0.11.8**, configured in `packaging/packager.toml` and driven by `packaging/build.sh`; output goes to `target/packaging`. `build.sh` stops if the versions in `Cargo.toml`, `python/pyproject.toml` and `packager.toml` differ. Linux binaries are stripped in `build.sh`; `[profile.release]` is unchanged (the main binary is 129 MB stripped; LTO could shrink it later).
- **One resource folder `R` per install**, found by `device_emulator::install::resource_roots()`: `$CODRONE_SIM_RESOURCES`, then each folder above the exe and its `lib/realistic-codrone-sim`, then the working directory and its parents, then the source tree. `R` is the install folder on Windows, `/usr/lib/realistic-codrone-sim` in the `.deb`, `$APPDIR/usr/lib/realistic-codrone-sim` in the AppImage and the repo root in a checkout. Every lookup (profile, element library, assets, scene, editor folders, calibration files) goes through it. User data stays in `data_dir()`.
- **Linux release packages are built on ubuntu-22.04** (glibc 2.35 baseline). The `.deb` depends on `libasound2t64 | libasound2` (the 24.04 rename) and on the libraries the app loads at run time (Vulkan, X11, Wayland, xkbcommon), and recommends `mesa-vulkan-drivers` and `python3-venv`; Recommends and the postinst/postrm that reload the udev rules are added by repacking the `.deb`. Packages built elsewhere (Debian 13 here) carry newer libraries and are for local tests only.
- **The Windows installer is NSIS, per-user and unsigned:** `%LOCALAPPDATA%\Realistic CoDrone Sim`, no administrator rights, Start menu shortcut, an uninstaller that offers (unticked) to delete `%APPDATA%\CoDroneSim`. Signing is left for later; the guide explains SmartScreen.
- **The Python setup has one implementation** (`app::setup`, processes behind a `Runner` trait) used by `realistic-codrone-sim --setup-python` and the first-run wizard. Linux defaults to a venv at `<data>/venv` (recent Ubuntu blocks pip into the system Python, PEP 668); Windows defaults to `pip install --user` into the chosen interpreter; `--venv DIR` works on both. Without a venv the run command is `<python> -m codrone_sim`, because a per-user Scripts folder is often not on PATH.
- **What the setup installs:** the bundled codrone-sim wheel and pyserial (bundled too, BSD licence, so it installs offline), then `codrone-edu` from PyPI unless the user unticks it. `codrone-edu` is never bundled (no licence). A failed codrone-edu install or `enable` is a reported problem (exit 1) but doesn't stop the setup; the wheel, the venv and `doctor` must succeed.
- **The Scripts panel uses the setup's Python first** (settings `setup.python`: the `codrone-sim` beside it, or `python -m codrone_sim`), then PATH, then a repo `.venv`.
- **Child processes leave the AppImage's environment behind:** AppRun exports `PYTHONHOME`, `PYTHONPATH` and an `LD_LIBRARY_PATH` into the AppImage, which break any Python we start. Inside an AppImage (`$APPDIR` set) the setup and the Scripts panel remove the Python variables and the AppImage's library folders from their children (`install::clean_child_env`).
- **Releases:** a `v*` tag push builds everything, runs the smoke tests and makes a draft GitHub release (with `SHA256SUMS.txt`) only if they pass and the tag matches the workspace version; a manual run only uploads artifacts. Only the release job can write to the repo.
- **Smoke tests** run the Linux smoke twice: on GitHub's full ubuntu-22.04/24.04 runners and in bare `ubuntu:22.04`/`ubuntu:24.04` containers, because only a bare system catches a missing Depends. In containers the app, setup and scripts run as a new non-root user. With no GPU and Mesa older than 24 (Ubuntu 22.04) the smoke runs the app with `WGPU_SETTINGS_PRIO=webgl2`, because 22.04's lavapipe takes about a minute per frame on Bevy's default limits. The Windows smoke uses WARP (`WGPU_BACKEND=dx12`); its GUI check is optional until a CI run shows it works.
- **The `.deb` Maintainer field** is `SpeeNotPee <SpeeNotPee@users.noreply.github.com>`.

## 2026-12-18: plan change: calibration stops at part 1, M7 skipped, calibration by hand

- **The owner's call:** the real calibration session (M6 part 2) stops after the hover, takeoff and landing and step phases. Moves, turns, the battery hover and the pilot pass-through weren't flown, and nothing is fitted. M7 (alliance, replays, batch testing) is skipped. M8 starts when the owner says so.
- **The calibration stays as it is:** `profiles/cde-default.toml` is unchanged. The partial session (2026-12-18, a carpeted room at home, firmware 25.2.1) is kept as raw data on bebian in `~/.local/share/codrone-sim/sessions/2026-12-18_105327_team-drone-a`. What it showed is in `docs/hardware-notes.md`, so a later calibration can start from it.
- **Calibration by hand instead:** teams type in what they measured on their own drone. Eight values are listed in the units people measure in (`calibration::hand::HAND_PARAMS`), each with a range and a how-to-measure hint; every other profile value can be set by its key. Ranges are wide on purpose (they catch typos, not unusual drones); the profile loader checks the rest.
- **Hand values are marked `calibrated`, not `measured`.** In this project `calibrated` means "tuned to one team's drone", which is what a hand value is, while `measured` values describe the reference drone the default profile was built from. It also keeps the team average and the profile picker working the same way for fitted and hand-set profiles. The note says `set by hand <date>: <how>; was <old value> (<old source>)`, and `[meta] fit_quality` says `N values set by hand, not fitted to flight logs`, so a reader can always tell them from fitted values.
- **Import and export** of profile files go through path boxes on the Drone profile page, like the course editor (no native file dialog). An import must load as a drone profile and is copied into `<data>/profiles` under its name made file-safe; nothing is overwritten without the Overwrite tick.

## 2026-12-15: M6 calibration decisions (part 1)

- **Split:** M6 is built and proven on sim-made sessions first (part 1); the owner's real session (`docs/hw-check-6.md`) follows. The acceptance needs the real logs.
- **Replays reuse the radio path:** recorded packets go through `device_emulator::device::flight_command` and the drone's replies are built with `device_emulator::replies`, so a replay sees exactly what the live emulator would. Commands apply on the first 1 ms tick at or after their logged time.
- **Session format:** a folder with `session.json` and one CSV per telemetry kind (raw wire values, f32 written as the shortest round-trip decimal), plus `commands.csv` and `events.csv`. Rust and Python write identical text, and load then save gives the same bytes (`docs/log-format.md`).
- **Routine limits:** every flight phase stays within 1 m of its mark by a conservative prediction, between 0.4 and 2.0 m high. This drops or shortens the strongest pulses at speed levels 2 and 3, and 200 cm moves first fly 100 cm the other way. Revisit after real step data. Steps are split per speed level and axis (12 phases under a minute each), and every flight sets its speed level after takeoff so phases replay on their own.
- **Turns use `turn_left` / `turn_right`,** not `turn_degree`, which turns to an absolute heading and can't do 360°.
- **Fitting:** the trace groups (motor and thrust, velocity, yaw, drag) fit Ideal replays, so the cost is deterministic. Drift, battery and sensor noise fit Realistic replays with fixed seeds, compared as statistics. Engine settings live in `crates/calibration/src/engine.toml`, never in profiles. The battery target compares the voltage implied by State % through the profile's curve, because the protocol has no voltage telemetry. Uncertainty is a lower bound (it doesn't include model bias).
- **Holdout:** 20 % of segments per stratum (step axis, move direction at 100 cm, 360° turns, otherwise the kind), deterministic from the seed.
- **Profiles:** fitted values are written into the base profile's text with `toml_edit` (comments and order kept), marked `calibrated` with a one-line note naming the sessions, group and old value. `[meta]` gains `calibrated`, `base`, `sessions`, `fit_quality` and `average_of` (optional in sim-core). A team average averages each calibrated value over the drones that calibrated it.
- **Recorder safety:** real mode needs the USB controller, a terminal with the Space watcher and a typed go per flight, and refuses when any simulator hook could redirect `codrone_edu`; sim mode refuses without a running simulator. There is never a fallback between them. The recorder rebuilds takeoff, land, move and turn from the library's own packets, so Ctrl+C, Space and the limits act within about 0.1 s instead of after the library's sleeps. Pilot pass-through puts the controller in LINK so the drone doesn't hear the sticks twice.
- **App:** the calibration screen is a page of the main menu, so a fit keeps running when the screen is closed. The flown profile is the setting `sim.profile`; picking one rebuilds the emulator in place, and a profile that doesn't load falls back to the default with a warning.
- **Build:** the dev profile compiles sim-core, device-emulator and cde-protocol at opt-level 2 (debug assertions stay on), so fit and replay tests run in seconds in debug.

## 2026-12-14: M5 courses and scoring decisions

- **Documents:** the fields follow manual **v1.2 (2026-11-10)** and the v1.2 Game Element Assembly Instructions. v1.2 replaced v1.1 mid-season: new track layout without 90° pieces, the loop-around-keyhole rule (through, back over the top between 10 and 2 o'clock, through again), cube entry from any side, 18 balls per loading station, 2 balls starting on tracks 2 and 3. Pages that carry the "does not reflect changes made in the November 10, 2026 update" note are used only for relations the current pages don't give. Manual v2.0 is due 2026-12-22; `docs/fast-track-fields.md` section 9 lists what to recheck.
- **Course format:** JSON, `format: 1`, with lengths and angles in the units the documents use (inches, degrees), converted to SI on load. Every element, station, start and library default carries `source` (official, figure, measured, assumed) and page citations; competition courses fail validation without them. JSON Schemas are generated from the Rust types (`schemars`) and a test keeps the committed schemas current.
- **Lossless save:** a canonical writer (2-space indent, short objects on one line, sorted map keys, whole numbers without `.0`) and `serde_json` `float_roundtrip`, so `load(save(x)) == x` and saving twice gives the same bytes. `preserve_order` stays off. The editor writes an unedited file back byte for byte.
- **Element library:** `assets/courses/elements.json` holds every element type with cited defaults; the geometry (solids, floor patches, scoring triggers, visual parts) is generated from parameters in `crates/courses`. Arch outlines are half ellipses (assumed).
- **Scoring is data:** `assets/courses/rules/*.json` per mission and drill. `Rules::score` reproduces the official online calculator on 69 captured cases (23 per mission, captured 2026-12-14 from https://games.recf.org/adc/calculator by driving the real page in headless Chromium; `docs/calculator-cases.md`). Where the calculator and the manual disagree, the rules follow the manual and the case documents the difference.
- **The scorer runs on the emulator's physics thread** with a sim-time match clock (one step per 1 ms tick), so pause and slow motion follow the sim, replays are exact, and the app and headless runs score the same. The final landing is judged when the timer reaches 0; points after 0 are logged with 0 points.
- **Rule readings** (field checks for a head referee): an early step of the current phase spoils that phase (3.3.3); any other scoring pass between the mini keyholes ends the spiral bonus attempt (4.2.2); a gate pass needs the whole drone on the near side first and past the plane afterwards; without a perimeter the solo flight zone is the elements' extent plus 0.5 m. Calls a referee judges (red card, grounding, a pushed ball, overrides) are manual-entry buttons, not guesses.
- **Collisions:** only course solids collide (rigid, soft for fabric and foam, nets as soft spring-dampers); the M1 floor path stays bit-identical when a world has no course. The drone holds height over the surface under its bottom range sensor, so `land()` ends in Ready on a cube top. `Sim::place` starts matches and resets; it is not in the input log, like `set_world`.
- **Game pieces:** balls are moved by the rotor wake (momentum theory, contracting slipstream, round jet, radial wall jet on the floor) and by hull contact, along a 1-D track centreline with a sideways offset in the channel. Low switches open and close tracks, high switches tip bean bags and drag the blocks off track 4 through the wire. Every constant is in `profiles/game-pieces.toml`, nearly all assumed until measured. Pieces live in drone 1's sim until M7. A visual observer's ball is a `Command::LoadBall`, so it is in the input log.
- **Alliance arch feet:** the documents put one foot of each arch on or just outside the outer track; the files move it about 10 in to the inner side of the track because the arch leg is modelled full width down to the floor. A field check decides whether the leg model or the position changes.
- **App:** the room follows the course (field, perimeter, pilot station eye height); a course that parses but fails validation still loads and lists its problems; personal bests live in the app data folder keyed by course, mission and realism. The editor has no native file dialog (a path box and a file list).

## 2026-12-10: M4 sensor and environment decisions

- **Environment groups:** drafts, lighting, floor, radio, battery health and drone condition live in `sim_core::Environment` as `Copy` groups, each with its own `enabled` switch (spec: isolate one effect). A disabled group is neutral, and Ideal mode ignores all of them. A test (`tests/ideal_clean.rs`) proves Ideal with every factor at an extreme is bit-identical to plain Ideal.
- **Effect sizes come from sim-core only** (`sim_core::effects::all`), computed with the same model code the sim runs. The panel shows them next to each group.
- **Sensors** (`sim_core::sensors`) run at their own (assumed) rates and report through the real packets. Base noise and drift belong to Realistic mode itself; a disabled Lighting/Floor group means the reference conditions the measured drift belongs to (300 lux, the reference floor).
- **Ray casts use `parry3d-f64` 0.31.1** (default features off). The world holds walls, boxes and net panels (a net is a partial target with an infrared hit probability); the app loads the gym and the field net into it.
- **Colour samples are read at run time** from the user's installed codrone_edu `data/` folder (`--color-data`, `$CODRONE_SIM_COLOR_DATA`, then a venv). They are never copied into the repo; `profiles/surface-colors.toml` is the fallback. Realistic mode classifies with kNN, k = 9, like the library.
- **On the ground the front range reads the floor 10-25 cm ahead** through the cone geometry, as measured, not the timeout value.
- **The firmware flies on a fused estimate in Realistic mode** (estimator error becomes real drift; Ideal stays exact). `flow_bias_spread` is the one parameter fitted to a measurement (hover drift 4.6 cm/s); it reproduces 4.5 cm/s over 6 seeds.
- **Estimator fixes found during M4 integration** (all assumed, all in `profiles/cde-default.toml`):
  - Optical flow is trusted in proportion to its quality (full trust at the reference quality), like a Kalman gain, instead of all-or-nothing at 0.15. The cliff made a little extra vibration switch the position hold off, and the drone then ran away at 3.6 m/s.
  - The accelerometer tilt correction is 5 s instead of 1 s, in line with open-source flight controllers (accel gains of about 0.2-0.25). A quad's accelerometer reads "level" while it accelerates, so a fast correction lets the tilt estimate follow a real tilt.
  - The tilt filter learns the roll and pitch gyro bias (an integral term, 20 s), like Mahony/DCM filters. Yaw bias still drifts the heading (no compass).
- **Drafts act only through airspeed** (drone velocity minus air velocity) in the body and rotor drag; the firmware never sees the air. Vents and fans are turbulent round jets (Pope 2000), doorways plane jets; turbulence is Gauss-Markov (Dryden shape), gusts are 1-cos pulses. Each group has its own random stream and draws nothing when off.
- **Drone condition:** a worn prop scales thrust and drag torque together; a centre-of-mass offset is a steady moment; a trim offset tilts the thrust axis; payload is capped at the published 5 g. Vibration only adds IMU noise and lowers flow quality (it shakes the body by microns).
- **Radio conditions** sit on top of the measured link in Realistic mode: jitter, independent up and down loss, Poisson interference bursts. Lost signal follows the LostConnection stages (centre, land, stop) with the library's times, assumed until hardware check 10.
- **Presets describe venues; drone wear is separate.** The worst-case venue keeps the drone and battery healthy. A fifth preset, "Worn drone", holds the battery health and drone condition. Stacked together, the two leave about 40 s of hover before a motor saturates, which is realistic but useless for training.
- **Randomize** draws every value that has a range from its own generator seeded by (run seed, run number, value name) at Apply and each reset, and logs the draw.

## 2026-12-09: M3 app and controller decisions

- **App structure:** one Bevy plugin per module in `crates/app` (scene, drone view, cameras, HUD, perf, pilot input, UI panels, sound). The app runs the device emulator in-process, so `codrone-sim run` flies the app through the same discovery file as the headless binary.
- **Rendering reads the latest 1 kHz snapshot directly** instead of the spec's triple buffer with interpolation. A snapshot is at most about 1 ms old, and interpolating would only add latency.
- **bevy_gilrs is off;** controller-io owns gilrs on its own thread, so gamepad samples are timestamped at the device rate instead of once per frame.
- **Pilot input reaches the physics on the device thread.** The controller-io hub calls a sink on its serial or gilrs thread, and the sink goes straight into the emulated controller firmware (`PilotSender::send`), with no frame in between (spec: controller packet to physics at most 2 ms).
- **The pilot path is the emulated controller firmware inside device-emulator.** It turns raw sticks and buttons into what the real controller sends, and its packets share the drone's radio link with script packets (the gap rule and delay apply between them). It stays quiet while the sticks are centred, so a script runs undisturbed. A pilot touching the sticks competes with the script, and the drone obeys the latest packet. In LINK mode the pilot flies nothing (manual p.22-23).
- **Where the user manual v3.0 and the spec's mapping table disagree, the manual wins:** flip = R1 hold, then the right stick; return home = H hold; R1 press = LED colour; S = previous screen / settings; P = next screen / pair. The spec table had "R1: next screen" and "P: previous screen". L1 press and hold, the e-stop combo, quick takeoff and d-pad trim match the table. Every hold time and step size not printed in the manual is `assumed` in `profiles/cde-default.toml` and listed in `docs/hw-check-5.md`.
- **Controller safety:** one allowlisted encoder (`controller_io::safe::encode`) plus a second check on every frame, and `SafeWriter` is the only writer to the port. Only mode switches, data requests, display, buzzer, vibration and LED packets can leave; tests prove Control, flight events, position, motor and trim packets can't. The only packet sent to the drone address is an Information request, used to detect a powered-on drone, which raises a danger banner.
- **The control port's `button` command still pushes in either controller mode** (an M2 choice for tests), while the pilot's real buttons reach scripts only in LINK, as measured on 2026-12-08.
- **Pilot device choice:** Auto picks the controller, then a gamepad, then the keyboard. While airborne the choice sticks, so an unplug is a lost signal with a banner, not a silent switch to the keyboard. Lost signal centres the sticks and hovers (assumed until hardware check 10).
- **Gamepad deadzone of 8 % is a labelled simulator addition** for stick drift; the real controller reports no deadzone.
- **Time scale slows only the physics;** scripts and the radio link keep wall time. Pause and slow motion are pilot tools.
- **Free-flight scene:** the 20 ft x 20 ft field perimeter and the pilot station come from the official documents (cited in `assets/scenes/free-flight.toml`); netting, gym and lights are assumed. The sim origin is the drone's start point, with +x pointing into the field away from the pilot.
- **Physics presets are data files whose values are all `assumed`.** A factor missing from a preset is off (standard air). Effect sizes are each factor's own effect against standard air, computed only with sim-core's density and battery functions.
- **Audio is a custom lock-free synth** (one bevy_audio `Decodable`, parameters through atomics) with its own 1/r attenuation and equal-power panning, instead of Bevy's spatial audio. The low-battery beep (below 20 %, two beeps every 10 s) is assumed until hardware check 10.
- **Quality presets:** Low = blob shadow only, no MSAA; Medium = 2048 shadow map, 4x MSAA; High = 4096, 4x. The blob shadow is on in every preset (spec: depth cues).
- **User data folder:** `$XDG_DATA_HOME/codrone-sim` (default `~/.local/share/codrone-sim`) on Linux, `%APPDATA%\CoDroneSim` on Windows, `~/Library/Application Support/codrone-sim` on macOS, with `$CODRONE_SIM_DISCOVERY` overriding the discovery file. Rust and the Python hook now resolve it the same way (before this, Rust ignored `XDG_DATA_HOME`).
- **CI:** the Bevy app has its own job (clippy, tests, release build, artifact) so the conformance matrix doesn't wait on a Bevy build.

## System packages for later milestones (Linux)

From M3 on, the machine that builds the app needs (Debian/Ubuntu names):

```bash
sudo apt install pkg-config libudev-dev libasound2-dev libwayland-dev libxkbcommon-dev \
    libvulkan-dev mesa-vulkan-drivers vulkan-tools python3-venv
```

Installed on funnymachine on 2026-12-09 (plus `xvfb` for headless screenshots). Running the app under Xvfb also needs `libxkbcommon-x11-0` (and `libxcb-xkb1`), which a desktop install already has.
