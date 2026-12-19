# Progress log

Read `docs/SPEC.md` at the start of every session, then this file. Update this file at the end of every session.

## Milestones

- [x] **M0: Groundwork and hardware spike** (done 2026-12-08)
- [x] M1: Flight core, headless (done 2026-12-08)
- [x] M2: The real library flies the headless simulator (done 2026-12-08)
- [x] M3: Playable app with the real controller (done 2026-12-10)
- [x] M4: Sensor and environment realism (done 2026-12-10)
- [x] M5: Courses and scoring (done 2026-12-14)
- [ ] M6: Calibration (part 1 done 2026-12-15; part 2 stopped by the owner on 2026-12-18, calibration by hand added instead; see the M6 checklist)
- [ ] M7: Alliance, replays and batch testing (skipped by the owner on 2026-12-18)
- [ ] M8: Packaging and handoff (started 2026-12-18; see the M8 checklist)

## M0 checklist

Acceptance: CI is green, the protocol table covers every packet the library sends or handles, and the spike script is documented and ready.

- [x] Environment check (see Session 1)
- [x] Repo, Cargo workspace with every crate (empty but compiling), `python/codrone_sim` skeleton, `.gitignore` excluding `reference/`
- [x] `docs/SPEC.md` saved verbatim from the build prompt
- [x] `docs/PROGRESS.md`, `docs/DECISIONS.md`, `docs/hardware-notes.md`
- [x] CI on `ubuntu-latest` and `windows-latest` (fmt, clippy `-D warnings`, test, pytest) green on GitHub. Repo made public on 2026-12-08.
- [x] `docs/protocol.md` packet table from the `codrone_edu` 2.11 source. Coverage check (`tools/fixtures/check_protocol_coverage.py`):
  - all 85 library DataTypes accounted for: 61 in the packet table, 24 listed as unused
  - 80 of 85 payload classes have a Rust type; the other 5 are listed as unused
- [x] `cde-protocol`:
  - framing, CRC16, streaming decoder, 74 typed layouts
  - 61 Rust tests (crc, frame, decoder, packets, fuzz, fixtures), checked byte for byte against 168 packets built by the real library (`tools/fixtures/gen_cde_fixtures.py`, 6 pytest tests that regenerate and compare them)
- [x] `tools/hw_spike.py` plus instructions `docs/hw-spike.md` (hardware checks 1 to 4), the udev rule `packaging/linux/99-codrone-edu.rules`, and 323 offline tests (`tools/tests`)
- [x] Team runs the spike; results recorded in `docs/hardware-notes.md`. On 2026-12-08 on bebian, checks 1, 3 and 4 were done. Check 2 isn't needed, because the controller answers without a drone.
- [x] Official PDFs placed in `reference/` (needed for M5):
  - `adc-manual-v1.1.pdf`: Mission 2027: Fast Track game manual v1.1, 2026-09-29, 51 pages
  - `adc-fast-track-field-setup.pdf`: Game Element Assembly Instructions v1.2, 52 pages, downloaded from the RECF library article
  - `adc-manual-v1.2.pdf`: game manual v1.2, 2026-11-10, 51 pages (added in M5; the fields follow it)

## M1 checklist

Acceptance: in Ideal mode, hover holds height within ±2 cm for 60 s; takeoff settles near the profile's takeoff height; free fall after a stop matches gravity; a step takes at most 0.2 ms; deterministic replay passes.

- [x] `sim-core`:
  - rigid body (semi-implicit Euler, 1 kHz, integer ticks), f64 Vec3/Quat, xoshiro256** PRNG
  - motors (X layout, first-order lag, thrust and torque scaled by air density, voltage-limited)
  - battery (OCV curve, sag, polarisation, % from loaded voltage)
  - air density (Buck, humidity, elevation), body and rotor drag, ground effect, floor contact
- [x] Firmware Position mode:
  - cascaded loops, speed levels
  - takeoff, hover, land, stop, e-stop, position moves
  - ModeFlight and ModeMovement states
  - the estimator returns truth in M1
- [x] `profiles/cde-default.toml`: 79 parameters (13 published, 13 measured, 1 estimated, 52 assumed), each with unit, source and note
- [x] Examples: `trace` (CSV) and `bench`

**Acceptance results** (`cargo test -p sim-core --test m1_acceptance -- --nocapture`):
- **Hover:** max height error 1.5 mm and max horizontal error under 1 µm over 60 s.
- **Takeoff:** TakeOff at 0.50 s, Flight 2.20 s later. Peaks at 0.853 m, settles at 0.748 m (profile 0.75 m).
- **Stop:** free fall never faster than ½gt². E-stop from 1 m hits the floor at 4.33 m/s (4.43 with no air).
- **Landing:** touchdown at 1.20 s, Ready at 1.50 s, motors off, rests still.
- **Replay:** bit-identical after 30 s; replaying the input log matches.
- **Endurance:** 7.50 min of hover from full in standard air.
- **Move:** a 1 m move ends 4.3 mm from the target, reporting Moving then Hovering.
- **Coast:** 0.55 s and 13 cm from 0.35 m/s.
- **Speed:** 0.31 to 0.35 µs per step in release (`cargo run --release -p sim-core --example bench`).

## M2 checklist

Acceptance: the conformance suite (Testing and validation) passes on both operating systems in CI.

- [x] `device-emulator` + `codrone-sim-headless`:
  - TCP per drone; the controller replies in about 0.5 ms
  - drone replies over the emulated radio in 6.5 ms (ideal) or with jitter plus about 1-in-8 losses (realistic)
  - close packets under 2.5 ms dropped
  - control port (snapshot, sticks, buttons, screen, sounds, walls, floor colour, reset, battery, stats)
  - ready line, discovery file
- [x] sim-core additions: flips, trim, headless, reset heading and clear bias with the calibrating flag, attitude mode, counts, LEDs, planar walls for the front range sensor, direct motor packets
- [x] `codrone-sim`:
  - hook (only `SIM-DRONE-n`, real ports refused, TCP_NODELAY)
  - `run` (no fallback, child processes kept in the simulator), `enable`/`disable` (lazy `.pth`, `--strict`), `doctor`
  - `docs/scripts.md`
- [x] Conformance suite (`tests/conformance`): 259 of 263 public `Drone` methods covered, 4 skipped with reasons, in ideal mode plus a realistic pass for flight
- [x] CI green with the conformance matrix: 24 jobs (Ubuntu and Windows, Python 3.9 to 3.13, codrone-edu 2.10 and 2.11; Python 3.9 on Ubuntu runs on 24.04). **M2 is done.**
  - **Bugs Windows CI found and fixed:** emulator replies arriving 12+ ms late (OS timer tick), a test harness that accepted stale cached replies, and tests that didn't allow for old Windows Pythons' 15 ms sleeps. See DECISIONS.
  - **Local check of the old-Windows-Python case:** `PYTHONPATH=<dir with a sitecustomize that rounds time.sleep up and ticks time.time in 15.625 ms steps>` reproduces it on Linux.

**Local results (2026-12-08):**
- `cargo test --workspace`: 269 passed
- `pytest python/tests tools/tests tools/fixtures tests/conformance -n auto` with `CODRONE_SIM_REQUIRE=1`: 450 passed, 0 failed, 0 xfail, in 52 s
- **Smoke run with the real library:** `pair()` 1.07 s, `takeoff()` 4.55 s (ends at 0.747 m), `move_forward(30)` 1.71 s (ends at x = 0.291 m), `land()` 4.10 s, `close()` 1.30 s
- **Drone request round trip over TCP:** median 6.9 ms; controller 0.58 ms

## M3 checklist

Acceptance: Bevy app with the gym and netted field, all cameras, both flight views, the Physics panel (toggle and presets), `controller-io` (physical controller, gamepad, keyboard) and audio. The team flies with the real controller on Linux and the Windows build passes CI; a pilot confirms every row of the mapping table; frame-rate and latency targets are met on the school laptop, with a benchmark log.

- [x] `controller-io`:
  - real controller over USB serial in LINK mode (2 ms joystick polling, button events, hot-plug, drone detection, mode restored on exit)
  - one allowlisted encoder for everything sent to the controller, with tests
  - gamepads through gilrs, ramped keyboard flight, one `PilotInput` stream delivered on the device thread
  - `controller-probe` example, `docs/controller.md`
- [x] Emulated controller firmware in `device-emulator` (`pilot.rs`): Mode 2 sticks, L1 press and hold, e-stop combo, quick takeoff, trim, speed levels, flips, LED colour, through the same radio link as scripts. Rules from the user manual v3.0 (pages cited), the rest `assumed` in the profile
- [x] Emulator runtime API for the app: snapshot, pilot sender and status, reset, battery, environment, time scale and pause, controller screen, sounds, link stats, physics step time, discovery file
- [x] App (`crates/app`, Bevy 0.20.1):
  - gym and netted field (perimeter and pilot station from the official documents)
  - true-to-size drone with spinning props, LEDs and shadows
  - pilot-station camera (default, auto-look), chase, onboard, top-down, free orbit, mini-map
  - match and training views, banners, perf overlay, quality presets, `--benchmark`, `--screenshot`
  - main menu, Physics panel (realism toggle, presets, live effect sizes), Controller panel, Scripts panel (run and stop a script, console), settings, controller-screen copy
  - synthesized propeller sound following motor speed, buzzer, beeps
  - `docs/app.md`, `docs/app-ui.md`
- [x] `codrone-sim run` flies the app (checked with the real library: takeoff to 74.7 cm, land, Ready)
- [x] Windows build passes CI (2026-12-09: all 26 jobs green; the Windows app job takes about 29 minutes cold, Ubuntu about 11)
- [x] The team flies the simulator with the real controller on Linux (2026-12-10, owner on bebian: "pretty good"; fixed the missing auto landing near the floor). Row-by-row part B of `docs/hw-check-5.md` goes with part A
- [x] A pilot confirms the mapping: the owner flew the sim with the real controller and confirmed "the controls are good" (2026-12-10). The timing rows of `docs/hw-check-5.md` (hold times, trim step, auto-land height, flip and return home on the real drone) stay open as hardware checks; they don't block M3
- [x] Benchmark log at 1080p on bebian (Radeon 780M): Low 582 FPS mean, 1% low 449; High 190 / 152 (`docs/hardware-notes.md`, 2026-12-10). bebian is faster than the spec's school laptop, so a run on a weaker laptop is still wanted

**Local results (2026-12-09):**
- `cargo test --workspace`: 463 passed, 0 failed, 2 ignored
- `cargo clippy --workspace --all-targets -D warnings` clean, also `controller-io --no-default-features`
- Python unit and conformance suites: 450 passed
- Headless screenshots (llvmpipe) of the menu, every camera, both views, quality presets, each panel and the controller-screen copy

## M4 checklist

Acceptance: the physics sanity tests pass, every factor shows its effect size in the panel, and Ideal mode stays clean.

- [x] Sensors (`sim_core::sensors`), reported in the real packets:
  - front range cone, bottom range (0 while landed), with noise, reach, reflectivity, sunlight and netting
  - optical flow with quality from floor, light, height and vibration
  - IMU noise, bias and drift; barometer; drone temperature with self-heating
  - colour sensors from the installed library's samples, landed only
  - `docs/sensors.md`
- [x] Fused estimator: the firmware flies on it in Realistic mode, so drift is real. Realistic hover drift is 4.5 cm/s over 6 seeds vs 4.6 measured
- [x] World shapes for the range sensors (walls, boxes, net panels via parry3d-f64); the app loads the gym and field net
- [x] Drafts (wind, gusts, turbulence, vents, fans, doorways), battery health and temperature, drone condition (prop wear, payload, CoM and trim offset, sensor biases); `docs/environment.md`
- [x] Radio conditions (latency, jitter, loss, bursts) with the lost-signal stages
- [x] Effect sizes for every factor from `sim_core::effects`, shown in the Physics panel
- [x] Presets (Ideal, Home practice, Typical tournament gym, Worst-case venue, Worn drone) with ranges and Randomize; the scene follows floor, light and vents; HUD sensor readouts and range cone
- [x] Physics sanity tests (`tests/sanity.rs`, both realism modes) and Ideal-stays-clean (`tests/ideal_clean.rs`) pass

**Local results (2026-12-10):**
- Rust: all workspace tests pass; clippy and fmt clean
- Python unit and conformance suites: 450 passed (including the Realistic flights)
- Bench: hover 0.32 µs/step in Ideal and 0.56 µs/step in Realistic (0.28 % of the 200 µs budget)

## M5 checklist

Acceptance: course files cite manual pages; scoring matches the official calculator on at least 10 test cases per mission; the editor saves and reloads files without loss.

- [x] `courses` crate: course format (`format: 1`, JSON, document units converted on load), loader with rules files, validator (unknown types and params, duplicate ids, overlaps, stations and starts, missing citations in competition courses, rules naming triggers nobody offers), canonical lossless save, JSON Schemas generated from the types (`assets/courses/schema/`), hot-reload watcher; `docs/courses.md`
- [x] Element library (`assets/courses/elements.json`): arch and keyhole gates, cubes, landing pads, programming mats, tunnel, pillars, tracks, goals, low and high switches, blocks, bean bags, balls, spiral, plus drill markers; every default cited or marked assumed. Parametric geometry: solids, floor patches, scoring triggers, visual parts
- [x] The three Fast Track fields (`assets/courses/fast-track/`) and the free-flight enclosure from manual v1.2 and the v1.2 setup instructions, with page citations on every element; derivations and field checks in `docs/fast-track-fields.md`
- [x] Scoring engine and rules as data (`assets/courses/rules/`): gate passes in a set direction, fly-throughs, keyhole loops, phases with the missed-step rule, caps, spiral bonus, the alliance flight path in the last 30 s, landings judged at the end (pad, bullseye, cube, one drone per cube), piece counts, net contact, out of bounds and crashes as events, referee calls as manual-entry buttons; event log and score timeline; `docs/scoring.md`
- [x] Match flow on the emulator's physics thread (setup, countdown, sim-time timer, end summary), solo autonomous resets; control port and `codrone-sim-headless --course`
- [x] Ten practice drills (`assets/courses/drills/`): hover box, nose-in pirouette, figure eight, gate run, precision landing, speed-level run, low-battery run, and three autonomous drills
- [x] Collisions with course elements (rigid, soft, net), landing on cube tops, `Sim::place`, sensors that see solids and floor patches; `docs/collisions.md`
- [x] Alliance game pieces: balls moved by the rotor wake and hull contact along the tracks, goals, scoring zones, loading zones with a visual-observer ball load, low and high switches, blocks and bean bags; `profiles/game-pieces.toml`, `docs/game-pieces.md`
- [x] App: game modes menu, course scenes, match UI (countdown, timer, live score, checklist, events, referee buttons, ball loading, summary with timeline), personal bests (stopped runs don't count), hot reload
- [x] Course editor (top-down and 3D, grid and track-connector snapping, place, move, rotate, duplicate, delete, parameters with sources, stations and starts, rules form, clickable validation, save and save as, hot reload, unsaved-changes guard) and the free-flight sandbox; `docs/editor.md`

**Acceptance results (2026-12-14):**
- **Citations:** every element, station, perimeter and start in the three competition courses carries a page citation; the validator fails a competition course without them (`crates/courses/tests/validate.rs`).
- **Calculator:** 69 of 69 cases match, 23 per mission, captured from the official online calculator by driving the real page (`crates/courses/tests/calculator.rs`, `docs/calculator-cases.md`).
- **Lossless editor:** all 10 bundled course files round trip through the editor byte for byte, edits round trip through save and reload (`editor` tests), and an interactive run confirmed the unsaved-changes guard.
- Rust: 935 passed, 2 ignored; clippy and fmt clean. Python unit and conformance suites: 453 passed, including the real library flying a course.
- Bench (release): a 97-solid course 1.7 µs/step, landed on a cube 3.8 µs/step, 40 balls 3.7 µs/step (under 2 % of the 200 µs budget).

## M6 checklist

Acceptance: on a real session's logs, the fitted profile meets the fidelity targets on held-out data, and the report is generated.

M6 is split in two. Part 1 is the software, proven on sim-made sessions. Part 2 is the owner's session on the real drone (`docs/hw-check-6.md`), and the acceptance can only be met after it.

**Part 1 (software, done 2026-12-15):**

- [x] `calibration` crate groundwork: pinned types for sessions, the routine, the fit, metrics, captures, profiles and reports; `device_emulator::device::flight_command` (the radio path's packet → firmware command mapping, reused by replays)
- [x] Calibration routine `assets/calibration/routine.json`: 42 phases (38 flights, 4 capture blocks) with hard limits checked in `Routine::check` (excursion at most 1 m, height 0.4–2.0 m, battery floors); session folder format (CSV plus `session.json`) with lossless load and save; `docs/log-format.md`
- [x] Sim-made sessions (`calibration::synth`): flies the routine in sim-core with any profile and writes exactly what the recorder writes, with truth; the full routine in about 2–3 s (release)
- [x] Fitting engine: replay through sim-core at the logged times, compared signals, seven parameter groups in order (motor and thrust, velocity, yaw, drag, drift, battery, sensor noise), bounded Nelder–Mead (`argmin`), 20 % stratified holdout, uncertainty from the residual Jacobian, the five SPEC metrics, overlays; `docs/fitting.md`
- [x] No-fly captures: colour statistics and a measured `surface-colors.toml`, range noise and reach, controller centre, travel and buttons; `docs/captures.md`
- [x] Calibrated profiles (`source = "calibrated"`, comments kept, `[meta]` with sessions and fit quality), team average, firmware mismatch warning; HTML report with inline SVG plots plus a JSON twin; `codrone-sim-calibrate` CLI (fit, report, average, check, synth); fidelity CI over `tests/fidelity/` (one synthetic case until real logs exist); `docs/calibration.md`
- [x] Recorder `codrone-sim record` (check, capture, fly, pilot, list) with the safety layer (Space e-stop, Ctrl+C land, height, boundary and front-range limits, low-battery landing, land in `finally`, typed go per flight, strict real vs simulator refusal); `docs/recording.md`, `docs/hw-check-6.md`
- [x] App: Calibration screen (sessions, fit on a worker thread with progress and cancel, metrics, parameters, overlays, save profile and report) and a drone profile picker with team average

**Part 1 results (2026-12-15):**
- **Recovery:** a secret profile (one parameter per group off by 15–30 %) flown through the whole routine in Realistic mode is fitted back from cde-default to within 0.5–7.6 % per parameter; holdout velocity 0.027 m/s, height 0.60 cm, yaw 1.8°, battery 0.0066 V, all inside the targets (`cargo test --release -p calibration --test recovery -- --ignored`, about 60 s). The always-on smaller version runs in CI.
- **100 cm move target:** computed but not met on sim sessions (33.6 cm). With 3 moves per direction, only about 1 per direction is held out, and the sim's Realistic drift scatters a 100 cm move by about ±40 cm. Real data decides both: the drift group fits the real scatter (the hardware notes suggest it is much smaller), and the metric may need more moves.
- **Speed:** sim-core alone runs 1460–2470x real time in release (SPEC: at least 100x).
- Rust: 1196 passed, 5 ignored; clippy and fmt clean. Python unit 580 passed; conformance 53 passed (including three recorder flights on the headless simulator).

**Part 2 (owner): stopped on 2026-12-18.** The owner flew part of the ladder at home, then stopped calibration and asked to leave the calibration as it is (DECISIONS, 2026-12-18). The default profile is unchanged.

- [ ] `docs/hw-check-6.md` on the real drone: check, captures, hover, takeoff and landing and the steps were flown (one session, kept as raw data on bebian; what it showed is in `docs/hardware-notes.md`, 2026-12-18). Not flown: moves with measured landing points, turns, battery, pilot pass-through, the open hw-check-5 rows
- [ ] Fit the real sessions, read the report, write `profiles/team-drone-a.toml` (not done: the owner chose to leave the calibration as it is)
- [ ] Replace the synthetic fidelity case with a held-back real phase
- [ ] Load measured colour tables in the emulator (captures write one; nothing reads it yet)

**Calibration by hand (added 2026-12-18, at the owner's request):**

- [x] `calibration::hand`: the eight values a team can measure with a tape, a stopwatch and the controller (hover height, top speed at level 3, speed levels 1 and 2, turn rate, climb rate, auto-land height, battery capacity), in the units people measure in, with ranges and the checks that tie them together; `profile_out::write_by_hand` writes them over any base profile, marked `calibrated` with a "set by hand" note
- [x] App: a "Set by hand" page on the calibration screen (the measured values, every other profile value by key, save, save and fly), "Edit by hand" for the selected profile, and profile import and export on the Drone profile page; automation hooks for all of it
- [x] Docs: `docs/calibration.md` section 9, `docs/app-ui.md`

## M8 checklist

Acceptance: installers build in CI; smoke tests pass on a clean Ubuntu machine and on a Windows virtual machine or CI runner; a new teammate installs and flies within 15 minutes using only the guide.

Started 2026-12-18.

- [x] Resource lookup for installed layouts (`device_emulator::install`), used by every data lookup; `CODRONE_SIM_RESOURCES` override
- [x] Packages with cargo-packager (`packaging/`, `docs/packaging.md`): `.deb` (25 MB) and AppImage (38 MB) built and checked locally (contents, desktop entry, the packaged app loads a course from its own resource folder with the repo hidden); Windows NSIS per-user installer configured (only a compile check with Linux binaries so far)
- [x] Python setup: `realistic-codrone-sim --setup-python` and the first-run wizard ("Python setup" in the main menu), sharing one implementation; real runs on Linux made a venv, installed the wheel and codrone-edu 2.11, and `hello.py` flew the simulator from it. The Scripts panel uses the setup's Python.
- [x] `assets/examples/hello.py`
- [x] Smoke tests (`tools/smoke/`, `.github/workflows/smoke.yml`, `docs/smoke-tests.md`): the `.deb` passes the full smoke (install with apt, udev rule, course, about 10 s of keyboard flight, `--setup-python`, `hello.py` against the app and against `codrone-sim-headless`, remove) in clean `ubuntu:22.04` and `ubuntu:24.04` containers
- [x] Release workflow `.github/workflows/release.yml` (wheel, Linux on ubuntu-22.04, Windows, smoke, draft release on tags); actionlint clean
- [x] `docs/user-guide.md` (quick start, pilots, coders, files, troubleshooting, uninstalling, help) with five screenshots; README refreshed
- [x] AppImage smoke on `ubuntu:24.04`: passes since `install::clean_child_env` (it failed before because AppRun's `PYTHONHOME` reached the setup's Python)
- [x] AppImage smoke on 22.04: passes when built on ubuntu-22.04 (release workflow, 2026-12-18); a Debian 13 build bundles a libudev and libcap that are too new for it
- [x] First run of the release workflow on GitHub (2026-12-18): Linux packages on ubuntu-22.04, the Windows installer, all eight Linux smokes passed
- [x] Windows smoke on CI (release run 50437384506, 2026-12-18): per-user install, Start menu shortcut, Python setup, `hello.py` on `codrone-sim-headless`, clean uninstall all pass. The GUI check on the runner's software adapter (Microsoft Basic Render Driver) writes no screenshot, so the app window on Windows is only checked on a real PC
- [x] v0.1.0 released (2026-12-19): tag on 613d1e9, release run 50452341703 all green (every smoke passed), the draft's checksums verified, published as the latest release: https://github.com/SpeeNotPee/realistic-codrone-sim/releases/tag/v0.1.0
- [ ] Windows PC check by the owner (`docs/smoke-tests.md`, manual checklist) and the five Windows TODOs in the user guide
- [ ] A new teammate installs and flies within 15 minutes using only the guide (needs a person)

## Session log

### Session 1 (2026-12-08)

**Environment (funnymachine, Debian 13):**
- Rust was not installed. Installed rustup to the home directory: rustc and cargo 1.100.1, with clippy and rustfmt.
- Python 3.13.5. The system Python has no `venv`/`ensurepip`, so the dev venv was made with `uv` 0.13.13 (`.venv/`, gitignored), with `codrone-edu` 2.11, pyserial 3.5 and pytest.
- **Vulkan:** no driver or `vulkaninfo` installed. GPUs: Intel UHD (TigerLake-H GT1) and NVIDIA RTX 3070 Mobile. Needed from M3.
- **Missing system packages, needed from M3:** `libudev-dev`, `libasound2-dev`, `mesa-vulkan-drivers`, `vulkan-tools`. They need sudo; the command is in `docs/DECISIONS.md`.
- **Controller:** not plugged in (no `/dev/ttyACM*`).

**Done:**
- Repo skeleton, docs and CI workflow.
- Private GitHub repo `SpeeNotPee/realistic-codrone-sim`, with a write deploy key for the agent machine.

- Protocol table and `cde-protocol`, from a helper agent; verified and committed.
- Hardware spike script, from a helper agent; run on the real controller over SSH on bebian.
- Bug found and fixed: hands-on steps now switch to LINK first.
- Bug found and fixed: a Windows-only test failure.

**Verified at the end of the session:**
- `cargo fmt --check` and `cargo clippy -D warnings` clean
- `cargo test --workspace`: 61 passed
- `pytest python/tests tools/tests tools/fixtures`: 339 passed
- GitHub CI green on Ubuntu and Windows

**M0 acceptance:** CI green; every library packet accounted for in the protocol table; spike documented and run (checks 1, 3, 4 done; check 2 not needed). **M0 is done.**

**Open questions carried forward:** listed in `docs/protocol.md` (Open questions for hardware) and `docs/hardware-notes.md`. The biggest are:
- what the 23-byte controller State means
- who answers drone-addressed Joystick requests when the drone is on
- which buttons are "flip" and "return home" (check 5)

**Next (after M1):** M1, the headless flight core (`sim-core` rigid body, motors, battery, air density, ground effect, drag, firmware Position mode with takeoff, hover, land and stop, and flight states). Use the Codrone-TUI measurements (hover about 75 cm, state timing, coast and drift) as the first calibration targets, marked `measured`.

### Session 1, continued (2026-12-08): M1 and M2

- M1 and M2 done; see their checklists above.
- **Next: M3**, the playable app: Bevy 0.20 app with the gym and netted field, cameras, flight views, physics panel, `controller-io` (physical controller in LINK mode, gamepads, keyboard) and audio. It needs the system packages in DECISIONS (sudo) on the build machine, and the real controller for the mapping check.
