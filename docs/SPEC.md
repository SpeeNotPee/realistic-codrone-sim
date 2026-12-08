# CoDrone EDU Simulator — Build Prompt

Dec 7, 2026 · @SPNP

## Mission and why

You are building a desktop flight simulator for the Robolink CoDrone EDU that flies like the real competition drone. Our team competes in the REC Foundation Aerial Drone Competition and doesn't always have the drones, so this simulator is how pilots and coders keep training.

**Fidelity to the real drone is the top requirement.** Every stick and button, every flight response and every sensor reading should match the real CoDrone EDU as closely as we can measure. When fidelity conflicts with convenience or visual polish, fidelity wins.

**Who uses it**

- **Pilots** fly manually with the real CoDrone EDU controller plugged in over USB, from the same viewpoint they have at a match.
- **Coders** run their competition Python scripts, written with Robolink's `codrone_edu` library, without changing a line.

**Must-haves**

1. Fly with the physical CoDrone EDU controller over USB, with every control behaving exactly as it does on the real drone.
2. Free flight, practice drills, and the current competition fields: Mission 2027: Fast Track (solo piloting, solo autonomous, alliance/teamwork).
3. Unmodified `codrone_edu` scripts fly the simulated drone.
4. A realistic-physics toggle plus environment controls: temperature, humidity, air pressure or venue elevation, drafts, lighting, floor surface, radio link quality, battery and drone condition.
5. Ultra-fast and responsive: high frame rate, low input latency, fast startup.
6. Runs on Linux and Windows, with macOS later, so keep everything portable. All development and testing happen on Linux; Windows is built and tested in CI.

**Reference project.** Use [10botics/codrone-simulator](https://github.com/10botics/codrone-simulator) loosely. It pairs a 3D app with a `codrone_simulator` Python package and makes you change imports. This project goes further: real controller input, unchanged scripts, physics calibrated against the real drone, and environment controls.

## How to work

Work in small, verified milestones. Keep this spec and a progress log in the repo, and never present a guess about the real drone as a fact.

1. **Save this prompt** as `docs/SPEC.md` before writing any code. Re-read it at the start of every session.
2. **Keep a progress log** in `docs/PROGRESS.md`: the milestone checklist, what's done, what's verified and what's next. Update it at the end of every session.
3. **Log decisions** in `docs/DECISIONS.md` with the date and the reason, especially anything that changes scope or the stack.
4. **One milestone at a time** (see Milestones). Don't start the next one until the current one's acceptance checks pass, unless I say so.
5. **Tests first for the core**: physics, firmware emulation, sensors and protocol. Every "done" comes with the command you ran and its output.
6. **You can't touch the hardware.** When a step needs the real controller or drone, write a small script and exact steps, ask me to run it, and wait for my results. Record them in `docs/hardware-notes.md`.
7. **Never invent official data.** Field and element dimensions and scoring come from the official REC documents I put in `reference/`. Cite the document and page in each course file. Drone behavior comes from the `codrone_edu` source, Robolink's docs, or our own measured logs.
8. **No magic numbers.** Every assumed value lives in a data file (drone profile, environment preset, course file), marked `source = "assumed"` with a note. Replace assumptions with measured values as calibration data arrives.
9. **Respect licenses.** Read Robolink's library to learn the protocol, but don't copy or redistribute it. Users install `codrone-edu` from PyPI themselves. Check the license before reusing any third-party code.
10. **Keep it readable.** The team will maintain this. Prefer simple code, small functions and a short header comment on every module.
11. **Use git**: small commits with clear messages. Never commit anything from `reference/`, since the official PDFs are copyrighted.
12. **Ask first** before adding a large dependency, changing the stack, cutting a must-have, or picking the project's license. When you're unsure how the real drone behaves, add it to the hardware checks instead of guessing.

**Development environment.** You're working on a Linux machine, and every test, including hardware checks with the controller, runs on Linux. Write commands and scripts for bash. Install the system packages Bevy, `serialport` and `gilrs` need by following Bevy's Linux setup guide for the pinned version (on Ubuntu this includes `pkg-config`, `libudev-dev`, `libasound2-dev`, `libwayland-dev`, `libxkbcommon-dev` and Vulkan drivers). Put `codrone-edu` and `codrone-sim` in a Python virtual environment, because recent Ubuntu releases block pip installs into the system Python. Windows coverage comes from CI.

## Tech stack

Use Rust for everything performance-critical and Bevy for 3D. A small pure-Python package handles script compatibility. This stack is decided; propose changes in `docs/DECISIONS.md` before making them.

| Layer | Choice | Why |
| --- | --- | --- |
| Core and app language | Rust (stable) | Native speed, no garbage-collector pauses, memory safety, one language for physics, device I/O and rendering |
| 3D engine | Bevy, latest stable release pinned at project start | Rust-native, wgpu renderer (Vulkan and DirectX 12 now, Metal later for Mac), glTF, PBR, shadows, audio, windowing |
| UI panels | `bevy_egui` plus `egui_plot` | Fast to build settings panels and live plots for calibration |
| Drone dynamics | Custom 6-DOF integrator in a standalone crate | Full control of aerodynamics, timing and determinism; general physics engines aren't tuned for 55 g quadcopters |
| Geometry and collisions | `parry3d` (f64) | Engine-independent raycasts for range sensors and contact queries for gates, net, floor and the other drone |
| Physical controller | `serialport` crate on a dedicated thread | Windows COM ports and Linux `/dev/ttyACM*` |
| Gamepads | `gilrs` | Xbox, PlayStation and generic pads on Windows and Linux |
| Python bridge | Pure-Python package `codrone-sim` plus localhost TCP carrying the CoDrone packet protocol | Scripts keep using the real `codrone_edu` library; Python never runs inside the simulator, so a slow script can't slow the physics |
| Data files | TOML for settings and drone profiles; JSON with a JSON Schema for courses | Human-editable; Python tools can read and write courses too |
| Flight logs | CSV plus a JSON metadata file | Same format for simulated and real flights; opens in Excel, Sheets or pandas |
| Parameter fitting | Rust (`argmin`) inside the app | Calibration needs no Python science stack |
| Packaging | `cargo-packager` (or equivalent): Windows installer, Linux AppImage and .deb | One tool now, macOS later |
| CI | GitHub Actions on Windows and Ubuntu | Runs unit tests and the real-library conformance suite headless. Windows is covered here, since development happens on Linux |

**Rejected alternatives**

- **Godot, Unity or Unreal:** heavier, harder to keep the physics deterministic and testable headless, and Python would still need a bridge.
- **Embedding Python (PyO3) in the simulator:** ties script crashes and speed to the simulator and forces a bundled interpreter.
- **Re-implementing the `codrone_edu` API:** any difference from the real library would make simulated results lie. Emulating the controller keeps the real library in charge.

**Version discipline.** Commit `Cargo.lock`. Bevy's API changes between releases, so work from the pinned version's docs, examples and migration guides, not from memory of older APIs. Use f64 for physics state and f32 only for rendering.

## Architecture

Build a Rust workspace around a headless simulation core that knows nothing about graphics. Device, bridge and app layers wrap it. Pilot input and Python commands both enter through the same emulated radio link and firmware, just as they do on the real drone.

&#91;embedded content: architecture · data flow between crates\]

Pilot input and Python commands meet at the emulated radio link before the firmware model, as on the real drone. Telemetry returns to Python through the same emulator, and flight logs feed calibration, which updates the drone profile.

**Workspace layout**

| Crate or package | Responsibility |
| --- | --- |
| `sim-core` | World state, drone dynamics, firmware emulation, sensors, environment, collisions, scoring hooks. No Bevy, no I/O. Deterministic: same inputs and seed give the same result. |
| `cde-protocol` | CoDrone packet types, encoder and decoder, CRC16. Byte-exact with `codrone_edu`; round-trip and fuzz tested. |
| `device-emulator` | The virtual controller and drone that answer the Python library over TCP. Maps packets to `sim-core` commands and telemetry, with realistic response timing. |
| `controller-io` | The physical controller over USB serial, plus gamepads and keyboard. Turns everything into one timestamped `PilotInput` stream. |
| `courses` | Course file schema, loader and validator, element library, scoring rules and match timers. |
| `calibration` | Log format, log replay through `sim-core`, parameter fitting, fit reports. |
| `app` | Bevy front end: rendering, cameras, audio, HUD, menus, panels, course editor. |
| `python/codrone_sim` | The Python package: pyserial hook, CLI, flight recorder for the real drone. |

**Threads and timing**

- **Physics thread:** fixed 1 kHz step (dt = 1 ms) that owns `sim-core`. It never waits on rendering or I/O.
- **Controller I/O thread:** reads serial as packets arrive, timestamps each input, and hands it to physics through a lock-free queue.
- **Bridge:** one localhost TCP server per simulated drone, with `TCP_NODELAY`. Commands go into the physics queue; telemetry comes from the latest physics snapshot.
- **Render loop (Bevy):** reads physics snapshots through a triple buffer and interpolates between the last two states. It never blocks physics.

**Data flow**

1. Physical controller, gamepad or keyboard → `PilotInput` → emulated radio link (latency, loss) → firmware emulation.
2. Python script → `codrone_edu` → patched pyserial → TCP → `cde-protocol` → `device-emulator` → the same emulated radio link → firmware emulation.
3. Firmware emulation → motor commands → dynamics → world state → sensors.
4. Sensors → firmware estimators (height and position hold) and → telemetry back to Python.
5. World snapshot → app (render, HUD, audio), flight logger and scoring.

**Time.** Simulation time is locked to the wall clock by default. Pause and slow motion (0.25×, 0.5×) are training tools. Headless batch runs go faster than real time, sharing virtual time with the Python process (see Alliance practice, replays and batch testing).

**Determinism.** Every random effect (sensor noise, gusts, drift) draws from a per-run seeded generator. Record inputs plus the seed so any run can be replayed exactly.

**Units and frames.** SI units internally (m, s, kg, rad), converted only at the edges. Use a right-handed world frame matching `codrone_edu`: X forward, Y left, Z up, heading positive to the left. Keep the conversion to Bevy's Y-up frame in one module.

## Flight model and firmware emulation

Model two layers: the airframe's physics, and the firmware behavior that pilots and scripts actually feel. Every parameter lives in a drone profile (`profiles/cde-default.toml`) with a value, unit, source (`published`, `estimated`, `assumed` or `calibrated`) and note.

### Airframe physics

- **Rigid body:** 6-DOF, fixed 1 kHz step. State is position, velocity, attitude quaternion, body rates, four motor speeds and battery state.
- **Mass and size:** 54.8 g with battery; 138.8 × 138.5 × 34.8 mm. Estimate inertia from the geometry (motors and props at the arm radius, body, guards), mark it `estimated`, then calibrate.
- **Motors and props:** four coreless DC motors in an X layout, with the real drone's spin directions. First-order motor lag. Thrust T = k\_T · (ρ/ρ₀) · ω² and reaction torque Q = k\_Q · (ρ/ρ₀) · ω², with maximum thrust limited by battery voltage under load.
- **Battery:** Single-cell lithium battery, 3.7 V nominal, 530 mAh, 20C. Model voltage against state of charge, internal resistance (sag under load), temperature effects on capacity and resistance, and the percentage the drone reports. Until calibrated, a hover-only flight should last about the published 7–8 minutes.
- **Aerodynamics:** quadratic body drag plus rotor drag that is linear in airspeed and scales with thrust (dominant on small quads). Add ground effect near the floor, ceiling effect near overhead surfaces, and downwash from another drone flying above.
- **Air density** comes from the environment model and scales thrust and drag.
- **Collisions:** the guards form a simple collision shape. Contacts with the floor, gates, cubes, net, curtain and the other drone produce impulses with restitution and friction. A prop strike or hard impact triggers the firmware's crash response.
- **Payload and balance:** optional payload up to the published 5 g maximum. A center-of-mass offset produces steady drift that pilots trim out, as on a real drone.

### Firmware emulation

The real drone is never flown on raw motor power. Its firmware holds height and position and turns inputs into motion. Emulate that behavior, not a generic racing quad.

- **Estimators:** height from the bottom range sensor, horizontal velocity and position from optical flow scaled by height and fused with the IMU, heading from the gyro (it drifts; there is no compass). The drone holds where it *thinks* it is, so estimator error becomes real drift. Robolink's sensor guide says the Z position combines bottom range and pressure, so model that fusion. How the drone behaves above the range sensor's limit is a hardware check.
- **Control modes** (the library's `ModeControlFlight`):
  - **Position** (default; the library selects it on connect): roll, pitch, throttle and yaw inputs command velocities. Centered sticks hold position and height.
  - **Attitude:** roll and pitch command angles; throttle and yaw command rates.
  - **Rate** and **Manual:** implement them if the controller or library can select them; otherwise log a clear "not emulated" message.
- **Control loops:** cascaded position → velocity → attitude → body rate → motor mix, with limits per speed level. Tune gains until step responses match calibration logs. Matching the measured response matters more than the internal structure.
- **Speed levels:** 1, 2 and 3 = 30%, 70% and 100%, shown as S1, S2 and S3 on the controller. The library selects level 2 on connect. Scale maximum velocity, tilt and yaw rate per level. Published top speed is 2.5 m/s.
- **Flight states** (`ModeFlight`): Ready, Start, TakeOff, Flight, Landing, Flip, Reverse, Stop, Accident, Error. **Movement states** (`ModeMovement`): Ready, Hovering, Moving, ReturnHome. Reproduce the transitions and their timing, because library functions wait on them. For example, `move_distance` resends its command every 0.1 s until the state reads Moving, then sleeps for distance ÷ velocity + 1.25 s.
- **Events:** takeoff (climbs to about 1 m and hovers), landing (descends, detects the floor, stops motors), stop and emergency stop (motors off at once, so the drone falls), flips front, rear, left and right, return home, reset heading, headless on or off.
- **Position moves** (`sendControlPosition`): a move in X, Y and Z (m, ±10), at 0.5–2.0 m/s, with a heading change (degrees, left positive) at 10–360 °/s. The firmware flies it closed-loop on its *estimated* position.
- **Trim:** each D-pad press adds a fixed bias (measure the step). Trim is stored on the drone and must match `set_trim`, `reset_trim` and `get_trim_data`.
- **Protective behaviors** to verify on hardware, then emulate: low-battery warnings (beeping, flashing red LED, controller vibration) and any forced landing, motor cut-off after a crash or flip-over, response to lost signal (`LostConnection` settings), and any height limit.

## Sensors

Simulate each sensor at its real update rate, range, noise and failure modes, and report readings in the same packets the real drone uses. Autonomous code must see exactly what it would see on the field.

| Sensor | What to simulate | Packets and library calls |
| --- | --- | --- |
| Front range (time of flight) | Nearest surface inside a narrow cone ahead. Good to about 1.5 m; beyond that it times out and reads 10 m (1000 cm). Lowest reading is about 0.9 cm when covered, never exactly 0. Noise grows with distance; reflectivity, angle and strong infrared light shorten range. | `Range.front`; `get_front_range()`, `detect_wall()`, `avoid_wall()`, `keep_distance()` |
| Bottom range (time of flight) | Distance to whatever is below: floor, cube or pad. Flying over an obstacle changes the reading; whether the firmware then climbs to hold it is a hardware check. Same limit and timeout. Reads exactly 0 while landed, because it switches off so the color sensors can work. | `Range.bottom`, `Altitude.rangeHeight`; `get_bottom_range()`, `get_height()` |
| Optical flow (downward) | Velocity from image motion times height. Quality drops over dark, shiny or plain floors and in dim light; low quality adds noise and bias, which becomes drift. Position X and Y (cm; X forward, Y left) sit in a frame fixed at takeoff that doesn't turn with the drone, reset at takeoff or battery insertion but not at landing. Z combines bottom range and pressure. | `RawFlow`, `Position`; `get_flow_*()`, `get_pos_x()`, `get_pos_y()`, `get_pos_z()` |
| IMU (3-axis accelerometer and gyro) | Noise, bias, slow bias drift, vibration from damaged props, temperature sensitivity. Acceleration is reported in m/s² × 10 (Z about 98 at rest), angles from −180° to 180°, rates up to ±2000 °/s. Positive yaw turns left, positive pitch tilts forward, positive roll tilts right. Gyro and heading reset at takeoff or battery insertion. | `Motion`, `RawMotion`, `Attitude`; `get_accel_*()`, `get_*_gyro()`, `get_angle_*()` |
| Barometer | Pressure from venue elevation, weather offset and height, with noise and slow drift | `Altitude.pressure`, `Altitude.altitude`; `get_pressure()`, `get_elevation()`, `height_from_pressure()` |
| Temperature | The drone's internal temperature, not the room's: ambient plus self-heating during flight (calibrate the curve) | `Altitude.temperature`; `get_temperature()`, `get_drone_temperature()` |
| Color sensors (two, underneath, front and rear) | Read only while landed; inactive in flight. HSVL per sensor (H 0–360, S, V and L 0–100) for the surface under each sensor, plus the firmware's color class. Each sensor lights the surface and measures reflected red, green and blue. The JROTC edition needs color calibration out of the box. | `CardColor`; `get_color_data()`, `get_colors()`, `get_front_color()`, `get_back_color()`, `predict_colors()` |
| Battery | Percentage derived from voltage the way the drone reports it, plus low-battery flags | `State.battery`; `get_battery()` |
| State and records | Flight, movement, control mode, headless, speed level; counters (flight time, takeoffs, landings, accidents); trim; device information | `State`, `Count`, `Trim`, `Information`, `Address`, `CpuID` |

**Implementation notes**

- Model range-sensor cones with several `parry3d` raycasts and take the closest valid return. Netting is thin and partly see-through to infrared, so treat it as a partial, probabilistic target until hardware checks say otherwise.
- Report a CoDrone EDU model number in `Information`, with the JROTC edition selectable, because the library prints which one it found.
- **Color realism:** the installed `codrone_edu` package ships real HSVL samples for eight colors (black, blue, green, light blue, purple, red, white, yellow) in its `data/` folder. Read those files from the user's installed library at runtime to build per-color distributions; don't copy them into our repo. Layer lighting effects and the team's own captured samples on top (see Calibration).
- Update rates and request-to-response latency are hardware checks. Mark them `assumed` until measured.
- **With realism off**, remove noise, drift and environment effects but keep the hard limits: the 1.5 m range, the 10 m timeout reading, color sensors only while landed. Code must never learn to rely on readings the real drone can't produce.

## Environment and realism controls

One master toggle switches between Ideal and Realistic physics. An Environment panel exposes every factor that affects the real drone, each scaled by real physics and never exaggerated for drama.

**Realism modes**

- **Ideal (toggle off):** no noise, drift, wind, battery sag or environment effects. Controls, speed limits, flight states and sensor hard limits stay exactly as on the real drone.
- **Realistic (toggle on):** every factor below is active, each with its own on/off switch so pilots can isolate one effect.
- **Presets:** Ideal, Home practice (calm air, good floor), Typical tournament gym, Worst-case venue, plus user-saved presets.
- **Randomize:** an option to draw each factor from the preset's range at the start of every run, for robustness training and batch tests.

**Factors**

| Factor | Control and units | What it changes |
| --- | --- | --- |
| Air temperature | −10 to 45 °C | Air density, battery capacity and internal resistance, barometer, board temperature |
| Relative humidity | 0–100 % | Air density; moist air is slightly lighter (about 1–1.5% at typical indoor temperatures) |
| Air pressure or venue elevation | 80–105 kPa, or −100 to 2,500 m | Air density (roughly 10% lower per 1,000 m), barometer readings |
| Drafts | Steady wind 0–2 m/s plus gust strength and turbulence; placeable vents, fans and doorways with direction and falloff | Drift, attitude disturbance, extra battery drain |
| Lighting | Illuminance in lux; sunlight patches | Optical-flow quality, range-sensor noise and reach, color readings |
| Floor surface | Gym hardwood, competition mat, dark carpet, glossy tile, plain concrete | Optical-flow quality, range return strength, color background |
| Radio link | Latency (ms), jitter, packet loss (%), interference bursts | Delayed or dropped commands and telemetry; lost-signal behavior |
| Battery | Starting charge (%), health (capacity %, resistance multiplier), battery temperature | Climb power late in a match, flight time, warnings |
| Drone condition | Per-motor thrust loss (chipped prop), vibration, payload up to 5 g, center-of-mass offset, trim offset, sensor biases | Drift, wobble, sensor noise |
| Second drone | On in alliance practice | Downwash and collisions |

**Air density.** Compute it from temperature, pressure and humidity:

```latex
\rho = \frac{p - e}{R_d\,T} + \frac{e}{R_v\,T}, \qquad e = \mathrm{RH} \cdot e_s(T)
```

Use R\_d = 287.05 J/(kg·K), R\_v = 461.5 J/(kg·K), T in kelvin, and the Buck equation for saturation vapor pressure e\_s. Show the computed density and the thrust change against standard air (1.225 kg/m³) live in the panel.

**Rules**

- Every effect comes from physics or measured data, never a multiplier for drama. Show its size next to each control, such as "+0.6% thrust".
- The firmware compensates the way the real one does. A density change in hover shows up as different throttle headroom, climb rate and battery drain, not as the drone suddenly dropping.

## Physical controller and other inputs

The real CoDrone EDU controller, plugged in by USB, is the primary input, and it must behave exactly as it does with the real drone. Gamepads and the keyboard are fallbacks for teammates without a controller.

**Connecting**

- **Find it** the way `codrone_edu` does: the serial port whose USB vendor ID is 1155 (0x0483). Open it at 57600 baud. On Linux, where all testing happens, ship a udev rule that grants access and sets ID\_MM\_DEVICE\_IGNORE so ModemManager doesn't probe the port and garble the first packets, and document the `dialout` group step. On Windows it should appear as a COM port with no extra driver; confirm on a Windows PC before the first Windows release.
- **Switch it to LINK mode** with the same command the library sends: a Command packet with `CommandType.ModeController` and option `0x80`. Restore remote-control mode (`0x10`) on exit. The controller's Mode button toggles the same two states by hand, so detect a manual toggle and show it.
- **Read sticks and buttons.** The library requests `Joystick` packets and receives `Button` events pushed by the controller. Poll the sticks as fast as the link allows and timestamp every sample. Whether the controller answers with no drone powered on is the first hardware check.
- **Hot-plug:** detect unplug and replug. A disconnect in flight behaves like a real lost signal, as configured, with an on-screen banner.
- **Mirror to the controller:** optionally show speed level, battery and match timer on the controller screen with Display packets. Use its buzzer and vibration for low battery and crashes, as the real system does.

**Safety.** The simulator never sends flight commands to the physical controller: no Control, flight-event, position, motor or trim packets. It may send only mode switches, data requests, display, buzzer, vibration and LED packets. Tell users to keep the real drone switched off, and show a warning if the controller reports a paired drone.

**Stock mapping (Mode 2).** Match the real controller exactly, and confirm each row in hardware checks.

| Input | Action on the real drone |
| --- | --- |
| Left stick up and down | Throttle: climb and descend |
| Left stick left and right | Yaw: rotate |
| Right stick up and down | Pitch: forward and back |
| Right stick left and right | Roll: left and right |
| L1 press | Cycle speed 30% → 70% → 100% (S1–S3 on screen) |
| L1 hold 3 s | Take off to about 1 m, or land |
| L1 hold, then left stick down | Emergency stop |
| Both sticks down and inward, then left stick up | Quick takeoff |
| D-pad | Trim: press opposite the drift |
| Flip button hold, then right stick in a direction | Flip that way (confirm which button) |
| Return-home button hold | Fly back to the takeoff point (confirm which button) |
| R1 | Change LED color; next screen |
| H | Screen backlight |
| P | Previous screen; hold for settings; hold 3 s to pair |

**Rules**

- If the controller's settings offer other stick modes, mirror them.
- Put simulator-only actions (reset, pause, camera, restart run) on the keyboard and mouse, never on a controller input that does something on the real drone.
- Copy the real controller's stick range (−100 to 100), deadzone and response curve from its raw data. Add no smoothing or expo the real drone doesn't have.
- **Latency:** total input-to-motion delay should equal the real system's measured delay. Measure the simulator's own pipeline (serial read → physics → displayed frame) and add only the difference as emulated radio latency. Show the measured figure in the controller panel.

**Fallback inputs**

- **Gamepads** (`gilrs`): default layout mirrors Mode 2, with shoulder buttons for L1 and R1 actions and the D-pad for trim. Fully remappable, with the same stick processing as the real controller.
- **Keyboard:** menus and emergencies. Keyboard flight is a last resort, with ramped inputs.
- **Two devices at once** for alliance practice: two controllers, or a controller and a gamepad, each assigned to a drone on a lobby screen.
- **Controller panel:** live stick plot, button lights, raw values, latency readout and a center-and-extent check.

## Python compatibility bridge

Competition scripts run unchanged against the simulator, using the real `codrone_edu` library. The simulator poses as a CoDrone EDU controller on a serial port, so every library function, including its timing and waits, behaves as it does with the real drone.

**How the library connects** (checked in `codrone_edu` 2.11, the current PyPI release)

- It calls `serial.tools.list_ports.comports()` and takes the first port with `vid == 1155`, then opens `serial.Serial(port=..., baudrate=57600)`.
- It uses only `read()` (one byte at a time, blocking, on a background thread), `write()`, `isOpen()`, `close()` and the `port` attribute.
- On `pair()` it polls `State` up to 10 times, 0.1 s apart, until the flight state is Ready. Then it requests `Information`, selects speed level 2, Position control mode and headless Normal, and sends an all-zero Control packet.
- **Packet format:** `0x0A 0x55`, a 4-byte header (data type, length, from, to), the payload, then a CRC16 over header and payload (the CCITT variant in the library's `crc.py`), little-endian. Device IDs: Drone `0x10`, Controller `0x20`, Base (the PC) `0x70`.
- It also has a browser path (`sys.platform == 'emscripten'`) for Robolink's web editor. We don't support that path (see Non-goals).

**The hook** (`codrone-sim` package)

- In sim mode, patch pyserial before `codrone_edu` is imported:
  - `comports()` lists one virtual port per simulated drone (`SIM-DRONE-1`, `SIM-DRONE-2`) with `vid = 1155`, and hides real controllers so a script can't reach real hardware by accident.
  - `serial.Serial(port='SIM-DRONE-n', ...)` returns a socket-backed object (127.0.0.1, one TCP port per drone) that implements everything the library uses, plus pyserial's common API for safety.
- **Three ways to turn sim mode on:**
  1. `codrone-sim run my_script.py`, or `python -m codrone_sim run my_script.py`.
  2. The simulator's **Run script** button: pick a `.py` file and a Python interpreter (detect virtual environments). Output appears in an in-app console. **Stop** sends an emergency stop and ends the process.
  3. `codrone-sim enable` installs a `.pth` hook in the chosen Python environment, so the normal Run button in VS Code, Thonny, PyCharm or IDLE works with no changes. `codrone-sim disable` removes it. With the hook installed, scripts go to the simulator only while it's running with **Capture scripts** switched on; otherwise they reach the real drone as usual.
- Every run prints a banner saying where it's flying: `[codrone-sim] Flying the SIMULATOR (drone 1)` or `[codrone-sim] Simulator not running: using the real controller`.
- **Versions:** support the latest `codrone_edu` release and the one before it, both pinned in CI on Python 3.9–3.13. A nightly job tests the newest PyPI release and flags failures.
- `codrone-sim doctor` checks the Python version, `codrone_edu` and pyserial versions, simulator reachability and hook state. For alliance practice, codrone-sim run --drone 2 exposes only drone 2's port, so pair() with no arguments picks that drone.

**Emulator behavior** (`device-emulator`)

- Answer every request the library makes with values from `sim-core`: State, Attitude, Position, Altitude, Motion, RawMotion, RawFlow, Range, CardColor, Trim, Count, Information, Address, CpuID, LostConnection, Joystick and any others the source shows. Push Button events.
- Execute Control (roll, pitch, yaw, throttle, each −100 to 100), Command (flight events, control mode, speed, headless, trim, clear bias), position moves, LEDs, buzzer, vibration, single-motor commands and display drawing.
- **Model real timing:** radio round trip and telemetry rates as measured on hardware. Never answer faster than the real drone, so tight loops behave the same.
- Build the exact packet table from the installed library's `protocol.py`, `system.py` and `drone.py` into `docs/protocol.md`: data type, byte layout, sender, emulator response. Log unknown or unsupported packets loudly; never drop them silently.
- **Virtual controller:** joystick requests return the physical controller's live sticks (zero if none). Physical button presses become Button events. Display packets draw on an on-screen copy of the controller's 128 × 64 monochrome screen (the library draws on a 127 × 63 canvas) and, optionally, on the real screen. Buzzer notes play through the simulator's audio.

## Courses, missions and scoring

Every course is a data file. Free flight, practice drills and the official Mission 2027: Fast Track fields all load from the same format, so the team can update them when the manual changes.

**Modes**

1. **Free flight:** the competition field enclosure and pilot station inside a gym. A sandbox option lets pilots drop elements anywhere.
2. **Practice drills,** each with a timer, a score and personal bests:
   - Hover box: hold inside a marked square at a set height for 30 s.
   - Nose-in hover and pirouette: hold position facing the pilot, then rotate 360° in place.
   - Figure eight around two arches, both directions.
   - Gate run: arches and keyholes in sequence.
   - Precision landing on color pads, scored by distance from center.
   - Speed-level run: the same course at S1, S2 and S3.
   - Low-battery run: start at 30% charge.
   - Autonomous drills: move and land on a pad, approach a wall with the front range sensor, route between color pads.
3. **Competition:** Mission 2027: Fast Track Solo Piloting, Solo Autonomous and Alliance/Teamwork. Run the full match flow: setup, start countdown, match timer, live score and end-of-match summary. Build each field from the official competition manual and the Game Element Assembly & Field Setup PDF in `reference/`. Cross-check scoring against the official online score calculator.
4. **Past seasons** (later): Mission 2026: Time Warp and Mission 2025: Gravity as extra course packs, if the team wants them.

**Element library.** Elements are parametric, with dimensions taken from the official documents.

- **Field Element Kit** (reused every season): red and blue arch gates, keyhole gates, color landing pads, cubes, blackout curtain, programming mats. Include the tunnel teams kept from past seasons.
- **Fast Track game elements:** green, blue and yellow track pieces with connectors and 45°, 90° and 180° turns.
- **Field:** netted perimeter, floor and pilot stations.
- Each element defines its visual mesh, collision shape, surface properties (color response, reflectivity, optical-flow texture) and scoring triggers.

**Course file format** (JSON, validated against a JSON Schema)

- `meta`: name, season, version, units (converted on load), and source documents with page numbers.
- `field`: perimeter size, net height, floor surface, default lighting, pilot stations (position and eye height).
- `elements`: id, type, pose (x, y, z, yaw) and parameters such as color or size.
- `start`: takeoff position and starting battery per drone.
- `scoring`: rules as data, such as passing through a gate in a set direction, landing on a pad, holding a zone, order constraints and penalties, with point values and match length.
- Validate on load, including overlapping elements, with clear error messages.

**Scoring engine**

- Detects gate passes through oriented trigger volumes, landings on pads (landed state plus contact), zone holds, sequences, net contact, out-of-bounds and crashes. It produces an event log and a score timeline.
- When a rule needs a referee's judgment the simulator can't measure cleanly, add a manual-entry button instead of guessing.
- Scores must match the official calculator on a set of test cases.

**Course editor**

- Top-down and 3D views, grid and snapping (including track connectors), place, rotate, duplicate and delete elements, set colors.
- Place start positions and pilot stations, edit scoring rules in a form, validate and save.
- Hot-reload course files edited outside the app.

## Cameras, graphics, audio and UI

The default camera is the pilot's own view from the pilot station at eye height, because that's what pilots see at a match. Every other view is a training aid.

**Cameras**

- **Pilot station (default):** fixed position from the course file, eye height 1.6 m by default and set per pilot. Field of view adjustable from 50° to 90°. The view turns to follow the drone like a pilot's head (auto-look, on by default) or with the mouse; its position never moves.
- **Chase**, **onboard** (drone's eye), **top-down** and **free orbit** (mouse orbit, pan and zoom; F focuses on the drone; G toggles a position grid).
- **Mini-map:** optional top-down picture-in-picture.

**Graphics**

- Clarity over beauty. Elements keep their real colors under adjustable lighting. Netting is visible but see-through.
- The drone model is true to size, with red propellers at the front, a programmable LED, four green and red navigation LEDs, and spinning props.
- **Depth cues** matter for line-of-sight flying: always render the drone's shadow (at least a blob shadow on the lowest preset), a textured floor and a correctly sized model.
- Quality presets Low (school laptop integrated graphics), Medium and High, plus resolution scaling. VSync off by default with a low-latency present mode; frame rate uncapped as an option.
- A simple gym around the field: walls, ceiling lights (tied to the lighting control), optional bleachers. Build every model and sound for this project (procedural or simple glTF; synthesize prop noise from motor speed). Don't copy Robolink's or 10botics' assets.

**Audio**

- Propeller sound whose pitch and volume follow motor speed, so pilots hear throttle changes and battery sag. Position it at the drone relative to the pilot station.
- Drone and controller buzzer sounds from buzzer packets, low-battery beeps and collision sounds. Volume and mute controls.

**UI**

- **Main menu:** Free flight, Practice, Competition, Scripts, Calibration, Course editor, Settings.
- **Two flight views:**
  - **Match view:** only the timer and score, like a real match.
  - **Training view:** battery, speed level, flight state, height, speed, stick overlay, range readings, link quality, and the drone's *estimated* position beside its true position to show drift.
- **Panels:** Physics (realism toggle, presets, factors with live effect sizes), Controller (status, live sticks, latency), Scripts (run, stop, console, target drone, hook status), Session (pilot profile and history).
- An on-screen copy of the controller screen appears whenever a script draws on it.
- **Keyboard:** R resets to the start, Space pauses, C cycles cameras, Esc opens the menu. All remappable.
- **Accessibility:** colorblind-safe interface colors (field elements keep their real colors), scalable text, remappable keys.

## Calibration against the real drone

Calibration is how the simulator earns "as close as possible". Whenever the team has a drone, a recorded session of about 15 minutes (two batteries) lets the simulator tune itself to that drone.

1. **Flight recorder** (`codrone-sim record`, Python, using the real `codrone_edu` library and the real drone):
   - **Scripted routine** in an open area of at least 3 × 3 m on the team's usual floor: hover 20 s; at each speed level, step inputs on pitch, roll, yaw and throttle (0.5 s and 1.5 s pulses at 25%, 50% and 100%); position moves of 50, 100 and 200 cm in four directions; turns of 90°, 180° and 360°; takeoffs and landings; hover segments from full to low battery, spread across sessions.
   - **Pilot mode:** a pass-through script reads the physical sticks with `get_joystick_data()` and sends them as Control commands, so free flying is recorded with inputs and telemetry in sync. Measure the extra delay this adds.
   - Log every telemetry type at the highest rate the link sustains, plus every command, timestamped. Write CSV plus JSON metadata: drone name, battery ID, floor, lighting, temperature, venue elevation, library and firmware versions.
   - **Safety:** a pre-flight checklist, Space as an emergency-stop key that calls `emergency_stop()`, height and boundary limits, and automatic landing at low battery.
2. **Ground truth.** Optical-flow position is only an estimate. After each position move, the user measures the real displacement on a taped floor grid and types it in. The recorder stores commanded, estimated and measured values side by side.
3. **Captures without flying:**
   - **Color:** set the drone on each official pad, mat and track color under the team's lighting and record `CardColor` for 10 s per color.
   - **Range:** hold the drone at measured distances (20, 50, 100, 150, 200 cm) from a wall, a gate post, the netting and the floor, and record readings.
   - **Controller:** raw stick values at center and full travel, plus button events.
4. **Fitting** (Calibration screen in the app):
   - Replay each log's commands through `sim-core` and fit parameter groups in order, each against the data that best explains it: motor lag and thrust (takeoffs, throttle steps); velocity response and limits per speed level (pitch and roll steps); yaw response (yaw steps); drag (coasting); hover drift and flow error (hover and moves against measured truth); battery model (voltage over time); sensor noise (stationary segments).
   - Use bounded least squares or Nelder–Mead through `argmin`. Hold out 20% of segments for validation.
   - **Report:** real and simulated traces overlaid per axis, error metrics, parameter values with uncertainty, and pass or fail against the targets in Testing and validation.
5. **Drone profiles.** Each fit saves `profiles/<drone-name>.toml` with every fitted parameter marked `calibrated`, the logs it came from and the fit quality. Pilots pick a profile, such as "Team drone A", or the team average. Profiles diff cleanly in git.
6. **Re-calibrate after firmware updates.** The drone and controller receive firmware updates that can change flight behavior, so store firmware versions in every log and profile and flag a profile when the versions differ.

## Alliance practice, replays and batch testing

Three features turn practice into competition prep: two drones flying together, recorded runs to race and review, and batch runs that measure how reliably an autonomous routine succeeds.

**Alliance practice (two drones, one PC)**

- Two simulated drones on the Alliance/Teamwork field, each with its own input device (two controllers, or a controller and a gamepad) and its own virtual serial port for scripts.
- A shared pilot-station view by default, since both pilots stand side by side at a match. Split screen as an option.
- Drone-to-drone collisions and downwash.
- **Practice partner:** replay a recorded run, yours or a teammate's, as the second drone so one pilot can practice coordination alone.
- Networked play across two PCs comes later. Design the state snapshot and input messages so it can be added without rework.

**Replays and ghosts**

- Every run records inputs, seed, environment, drone profile and course. Replays are deterministic: bit-exact on the same build and platform.
- **Ghosts:** race a translucent copy of a personal best or a teammate's run.
- **Review:** scrub the timeline, switch cameras, show stick inputs and telemetry graphs, and export the run in the same CSV format as real flights.
- Pilot profiles keep history: drill scores, lap times, crashes and trends.

**Batch testing for autonomous code**

- `codrone-sim batch my_auto.py --course fast-track-solo-auto --runs 50 --randomize typical-gym` runs a script many times headless. Each run draws conditions from the preset: battery, lighting, floor, drafts, start-position error and drone-to-drone variation.
- **Faster than real time:** the simulator steps as fast as it can and the Python process runs on virtual time. The hook replaces `time.sleep`, `time.time`, `time.monotonic` and `time.perf_counter` *before* `codrone_edu` is imported, because the library binds `sleep` at import. Serial reads and writes run in lockstep with the simulation clock.
- **Output:** success rate, score distribution, failure clusters (for example "fails below 35% battery" or "fails on dark carpet"), and replays of every failed run.
- Interactive runs stay in real time. For the same seed, a batch run must give the same result as a real-time run; test this.

## Performance targets

"Ultra-fast" means a school laptop runs it smoothly and input never feels laggy. Reference machines: a **school laptop** (4-core CPU, Intel Iris Xe or AMD Radeon integrated graphics, 8 GB RAM, 1080p) and a **mid-range gaming PC** (discrete GPU, 16 GB RAM).

| Measure | Target |
| --- | --- |
| Physics step | Fixed 1,000 Hz; at most 0.2 ms per step for one drone on the school laptop (0.4 ms for two) |
| Frame rate, school laptop, Low preset, 1080p | At least 60 FPS, 1% lows at least 50 |
| Frame rate, gaming PC, Medium preset | At least 144 FPS; uncapped option |
| Frame stability in flight | No frame longer than twice the median; no asset loading or allocation spikes on the hot path |
| Controller packet to physics | At most 2 ms |
| Controller packet to displayed frame | At most one frame time plus 2 ms, excluding the monitor |
| Python bridge round trip | At most 1 ms on localhost before emulated radio delay, which then matches measured hardware |
| Launch to main menu | At most 3 s from an SSD; course load at most 1 s |
| Batch speed | At least 10× real time with a Python script in lockstep; at least 100× for `sim-core` alone during fitting |
| Memory and install size | At most 1 GB RAM; installer at most 500 MB |

**Measuring.** Build a performance overlay (FPS, frame-time graph, physics step time, input latency), a benchmark scene and a `--benchmark` flag that writes results to CSV. CI runs headless physics benchmarks and fails on a regression of more than 20%.

## Packaging and platforms

Ship a Windows installer and a Linux AppImage and .deb, each bundling the `codrone-sim` Python wheel. Keep platform-specific code behind small interfaces so macOS becomes a packaging job later, not a rewrite.

**Windows 10 and 11 (x64)**

- Built in CI on a Windows runner, since development is Linux-only: an installer (NSIS or MSI) with a Start menu shortcut and an uninstaller. Before each release, run the smoke test on a Windows PC if one is available.
- **First-run wizard:** find installed Python interpreters, offer to install the bundled `codrone-sim` wheel into the chosen one, and optionally run `codrone-sim enable`.
- Serial access through COM ports, with no extra driver expected; confirm on a Windows PC before the first Windows release.
- Unsigned builds trigger a SmartScreen warning; document it. Code signing is optional.

**Linux, the primary platform (Ubuntu 22.04 and 24.04 LTS as reference, any distro with Vulkan)**

- AppImage and .deb packages.
- A udev rule that grants access to the controller (vendor 0483) and tells ModemManager to ignore it, or instructions for joining the `dialout` group.
- Notes on Vulkan drivers (Mesa for Intel and AMD). Support both Wayland and X11. A setup command creates or picks a Python virtual environment for codrone-sim, because recent Ubuntu releases block pip installs into the system Python.

**macOS (later)**

- Keep serial port naming (`/dev/cu.usbmodem*`) inside `controller-io` and packaging in scripts. Bevy and wgpu already support Metal. Plan for signing and notarization.

**Both platforms**

- Settings, profiles, logs and courses live in the user's data folder (`%APPDATA%\CoDroneSim` on Windows, `~/.local/share/codrone-sim` on Linux). Courses and profiles are plain files the team can share.
- Works fully offline.
- **Releases:** tagged CI builds produce both packages plus the wheel. Smoke-test each on a clean virtual machine: launch, load a course, fly 10 s on the keyboard, run a hello-world script.

## Milestones and acceptance criteria

Build in nine milestones, in order. Each ends with checks that prove it's done; record their results in `docs/PROGRESS.md`.

1. **M0 — Groundwork and hardware spike**
   - Workspace skeleton, CI on Windows and Ubuntu, and the docs files (`SPEC`, `PROGRESS`, `DECISIONS`, `hardware-notes`, `protocol`).
   - Read the `codrone_edu` source and write the packet table in `docs/protocol.md`.
   - Write `tools/hw_spike.py` for the team: connect to the controller with the drone off, switch to LINK mode, request joystick data (addressed to the controller and to the drone), listen for button events, and measure rates and latency. It prints a report to paste back.
   - *Accept:* CI is green, the protocol table covers every packet the library sends or handles, and the spike script is documented and ready.
2. **M1 — Flight core, headless**
   - `sim-core` rigid body, motors, battery, air density, ground effect and drag. Firmware Position mode with takeoff, hover, landing and stop, plus flight and movement states. Default profile from published specs.
   - *Accept:* in Ideal mode, hover holds height within ±2 cm for 60 s; takeoff settles near 1 m; free fall after a stop matches gravity; a step takes at most 0.2 ms; deterministic replay passes.
3. **M2 — The real library flies the headless simulator**
   - `cde-protocol`, `device-emulator` and the `codrone-sim` hook with its `run` command.
   - *Accept:* the conformance suite (Testing and validation) passes on both operating systems in CI.
4. **M3 — Playable app with the real controller**
   - Bevy app with the gym and netted field, all cameras, both flight views, the Physics panel (toggle and presets), `controller-io` (physical controller, gamepad, keyboard) and audio.
   - *Accept:* the team flies with the real controller on Linux and the Windows build passes CI; a pilot confirms every row of the mapping table; frame-rate and latency targets are met on the school laptop, with a benchmark log.
5. **M4 — Sensor and environment realism**
   - Range cones, optical-flow quality and drift, IMU, barometer and temperature noise, color sensors, floor and lighting presets, drafts, radio link model, battery temperature, drone condition.
   - *Accept:* the physics sanity tests pass, every factor shows its effect size in the panel, and Ideal mode stays clean.
6. **M5 — Courses and scoring**
   - Course schema, loader and validator, element library, the three Fast Track fields from the official documents, match flow, scoring engine, practice drills, course editor.
   - *Accept:* course files cite manual pages; scoring matches the official calculator on at least 10 test cases per mission; the editor saves and reloads files without loss.
7. **M6 — Calibration**
   - Recorder, captures, log format, fitting screen, profiles and reports.
   - *Accept:* on a real session's logs, the fitted profile meets the fidelity targets on held-out data, and the report is generated.
8. **M7 — Alliance, replays and batch testing**
   - Two drones with two inputs, partner replay, ghosts, review, and the batch runner with virtual time.
   - *Accept:* two controllers fly together; replays are bit-exact; 50 batch runs go at least 10× real time; batch and real-time results match for the same seed.
9. **M8 — Packaging and handoff**
   - Installers, first-run wizard, and `docs/user-guide.md` for pilots and coders, with troubleshooting.
   - *Accept:* smoke tests pass on a clean Ubuntu machine and on a Windows virtual machine or CI runner, and a new teammate installs and flies within 15 minutes using only the guide.

## Testing and validation

Use five layers of tests, from fast unit tests to pilots flying both the real drone and the simulator. Layers 1–3 run in CI on every push (Linux as the reference platform, plus Windows). Layers 4 and 5 run whenever new real-drone data arrives.

1. **Unit tests** (`sim-core`, `cde-protocol`, `courses`): integrator accuracy (energy and momentum in drag-free flight), quaternion normalization, motor step response, battery discharge curve, air density against reference values (1.225 kg/m³ for dry air at 15 °C and 101.325 kPa), ground-effect formula, CRC16 against packets built by the real library, encode and decode round trips with fuzzing, course schema validation.
2. **Protocol conformance** (pytest, the real `codrone_edu` from PyPI, the headless simulator). Cover every public library function, in groups:
   - **Connection:** `pair()`, `close()`, `isConnected()`.
   - **Flight:** `takeoff()`, `land()`, `hover()`, `emergency_stop()`, `stop_motors()`, `set_roll()`/`set_pitch()`/`set_yaw()`/`set_throttle()` with `move()`, `go()`, `move_forward()` and the other directions, `move_distance()`, `send_absolute_position()`, `turn()`, `turn_degree()`, `turn_left()`, `turn_right()`, `avoid_wall()`, `keep_distance()`, `detect_wall()`, `flip()`, the shape functions, waypoints, `speed_change()`, `headless_change()`, `control_change()`, trim functions.
   - **Sensors:** every `get_*()` function.
   - **Controller:** joystick getters, button helpers with injected button events, every `controller_draw_*()` function (compare the virtual screen's pixels with the library's own canvas), buzzer and vibration.
   - **Lights and color:** LED functions, `get_color_data()`, and `predict_colors()` after `load_color_data()`.
   - *Pass:* no exceptions, timeouts or connection errors; values inside physical ranges; flight states change as on the real drone; call durations match hardware timing (for example `move_forward(100)` takes distance ÷ speed plus the library's waits). Run the suite in both realism modes.
3. **Physics sanity** (headless, both realism modes):
   - In Ideal mode, hover holds position within ±1 cm and height within ±2 cm for 60 s. In Realistic mode, drift statistics match the profile.
   - Top speed at S3 is about 2.5 m/s until calibrated; S1 and S2 scale as configured.
   - Hover endurance from a full battery is about 7–8 minutes in standard conditions until calibrated.
   - At 1,600 m elevation (about 15% thinner air), hover throttle rises and maximum climb falls consistently with thrust proportional to density. Humidity from 0% to 100% at 25 °C changes density by about 1.2%.
   - Hover throttle is lower just above the floor than at 1 m, by the modeled ground effect.
   - An emergency stop at 1 m hits the floor at about 4.4 m/s.
   - Range sensors read 10 m beyond about 1.5 m. Color sensors are inactive in flight and classify each pad correctly when landed.
4. **Fidelity against real logs** (after each calibration). Starting targets, to be revisited in `docs/DECISIONS.md` once real data is in:
   - On held-out segments: velocity RMSE at most 0.10 m/s on step responses; hover height RMSE at most 3 cm; yaw error at most 5° over a 360° turn; battery voltage RMSE at most 0.05 V.
   - For 100 cm position moves on the matching floor preset, the median simulated landing point lies within 5 cm of the measured real one.
   - Keep real logs (small CSVs) in the repo so a fidelity regression fails the build.
5. **Pilot acceptance** (people):
   - The same pilots fly the same drill on the real drone and in the simulator; lap times agree within 10% and crash counts are similar.
   - At least three pilots rate the feel 4/5 or better in a blind comparison. Log their notes in `docs/hardware-notes.md` and turn each into an issue.
   - At least one real competition autonomous routine follows the same path within tolerance, and succeeds or fails the same way, in the simulator and on the field.

## Non-goals and anti-goals

Stay out of the non-goals unless I ask. Treat every anti-goal as a failure, even if everything else works.

**Non-goals (out of scope for now)**

- macOS builds. They come later, so keep the code portable.
- A browser or Chromebook version, and Robolink's web editors (Blockly and browser Python reach the controller through Web Serial, which can't see the simulator).
- Other drones: CoDrone EDU Plus, CoDrone Mini, CoDrone Pro and Lite, Parrot Mambo. Keep the profile and protocol layers open so one could be added.
- Internet play. LAN play for alliance practice comes later.
- VR, photorealism and outdoor flight (the real drone is indoor-only).
- Interpreting the official rules. The simulator follows the manual; calls that need a referee get a manual-entry button.
- Firmware flashing, or sending the real controller anything beyond the safe packets listed under Physical controller.

**Anti-goals (failures even if the simulator runs)**

- Any control behaving differently from the real controller: button roles, hold times, speed levels, trim. That trains the wrong muscle memory.
- Realistic mode that's easier than the real drone (perfect hover, no drift, no battery fade). That makes pilots overconfident.
- Effects exaggerated beyond physics, such as humidity making a visible difference. That teaches wrong intuitions.
- Scripts that need edits to run, or that behave differently because the emulator answers faster or more perfectly than the drone.
- Field dimensions or scoring hard-coded where they can't be updated when the manual changes.
- Input lag or stutter on the school laptop.
- Silent guesses: an unknown behavior built without being marked `assumed` and listed as a hardware check.
- Anything that could make the real drone fly while someone believes they're in the simulator.

## Reference facts

These facts come from Robolink's published documents, the `codrone_edu` 2.11 source and REC Foundation pages, checked on December 7, 2026. They are starting values: measurements from our own drones override them.

| Item | Value | Source |
| --- | --- | --- |
| Weight | 54.8 g with battery | [Tech specs](https://docs.robolink.com/files/cde_technical_specifications_v_1_1.pdf) |
| Size | 138.8 × 138.5 × 34.8 mm | Tech specs |
| Battery | Single-cell lithium, 3.7 V, 530 mAh, 20C; 60 min charge | Tech specs |
| Flight time | 7–8 min continuous | Tech specs |
| Top speed | 2.5 m/s (9 km/h) | Tech specs |
| Payload | Under 5 g | Tech specs |
| Motors | 4 coreless DC motors | Tech specs |
| Sensors | Time-of-flight front and bottom range (to 1.5 m), 2 RGB color (underneath), optical flow, barometer, 3-axis accelerometer and gyro, temperature | Tech specs |
| Radio | 2.4 GHz, 50 m line of sight; Essemi HW2000B transceiver in the standard edition (Robolink lists a Nordic nRF24L01+ for the JROTC edition) | Tech specs |
| Controller | 14.5 × 6 × 5.5 cm, 112 g, micro-USB (can power it), 2 × AA, 128 × 64 LCD, 4 RGB LEDs | Tech specs |
| Takeoff height | About 1 m | [User manual v3.0](https://docs.robolink.com/files/co-drone-edu-manual-v-3-0.pdf) |
| Flying limits | Indoor only; keep below 3 m (10 ft) | User manual |
| Range data | Listed as 0–200 cm, but reliable only to about 1.5 m before the 10 m timeout value; trust our measurements | [Sensor Guide](https://docs.robolink.com/docs/CoDroneEDU/Resources/Sensor-Guide/) |

Controller mapping, protocol framing, control modes and flight states are in the sections above, taken from the user manual and the library source.

**Sources and resources**

- [CoDrone EDU technical specifications (PDF)](https://docs.robolink.com/files/cde_technical_specifications_v_1_1.pdf)
- [CoDrone EDU user manual v3.0 (PDF)](https://docs.robolink.com/files/co-drone-edu-manual-v-3-0.pdf)
- [CoDrone EDU Sensor Guide](https://docs.robolink.com/docs/CoDroneEDU/Resources/Sensor-Guide/)
- [CoDrone EDU Python function documentation](https://docs.robolink.com/docs/CoDroneEDU/Python/Function-Documentation/)
- [codrone-edu on PyPI](https://pypi.org/project/codrone-edu/) (version 2.11 checked; no license declared, so don't redistribute it)
- [ADC Game Manual, Q&A and resources](https://kb.roboticseducation.org/hc/en-us/articles/42612008532759-Aerial-Drone-Competition-ADC-Game-Manual-Q-A-and-Resources): the Mission 2027: Fast Track manual and the online score calculator
- [ADC Game Element Assembly and Field Setup Instructions](https://kb.roboticseducation.org/hc/en-us/articles/41354616870935-Aerial-Drone-Competition-Game-Element-Assembly-and-Field-Setup-Instructions): field measurements for the solo and teamwork fields
- [10botics/codrone-simulator](https://github.com/10botics/codrone-simulator): the loose reference project
- [byrobot-rust/e\_drone\_sp](https://github.com/byrobot-rust/e_drone_sp): optional protocol reference with the same packet framing. Check its license and compare it with `codrone_edu` before relying on it.

## Hardware checks for the team

Some answers only the real controller and drone can give. The team runs these on Linux, in order, and pastes the results back. The agent writes each script and records results in `docs/hardware-notes.md`, with the date, edition (standard or JROTC) and firmware versions.

**One-time Linux setup**

1. Plug in the controller (USB powers it). Run `lsusb` and `ls -l /dev/serial/by-id/`; expect vendor 0483 on `/dev/ttyACM0` or similar.
2. Join the `dialout` group (`sudo usermod -aG dialout $USER`, then log out and back in) or install the project's udev rule.
3. If ModemManager is installed, confirm the udev rule keeps it off the port (`journalctl -u ModemManager` shows nothing for the controller).
4. Create a Python virtual environment and `pip install codrone-edu`, later `codrone-sim`.

**Checks**

| # | Check | How | Report back | Unblocks |
| --- | --- | --- | --- | --- |
| 1 | Controller answers without a drone | `tools/hw_spike.py` with the drone off: switch to LINK mode, request joystick data addressed to the controller and to the drone, listen for button events | Which requests get answers, update rate (Hz), round trip (ms) | M0, M3 |
| 2 | Fallback if check 1 fails | Repeat with the drone powered on, **propellers removed**, sitting on the desk | Same as check 1 | M3 |
| 3 | Mode button | Press Mode with USB connected; try forcing LINK and restoring remote-control mode from the PC | Whether the PC sees the change and can switch it | M3 |
| 4 | Raw sticks and buttons | Spike script logs center and full-travel values and every button's code and events | Values, deadzone, resolution, hold timing | M3 |
| 5 | Mapping on the real drone | Fly in a safe area: flip and return-home buttons, quick-takeoff gesture, L1 hold time, emergency-stop combo, trim step | Confirmed or corrected mapping rows | M3 |
| 6 | Telemetry rates | Spike part 2 with the drone: request each telemetry type in a loop | Achievable rate and response latency per type | M2 |
| 7 | Takeoff, landing and moves | Measure takeoff height with a tape, time to steady hover, landing speed, state timing during `move_forward(100)` | Numbers and logs | M1, M2 |
| 8 | Height hold above 1.5 m and over obstacles | Climb slowly to 2 m (under the 3 m limit) while logging height, bottom range and pressure; then fly slowly over a cube at about 50 cm | Whether it holds height or drifts, and whether it climbs over the cube | M1, M4 |
| 9 | Floors and light | Hover 30 s on each practice and competition floor, in dim and bright light; tape-measure the real drift | Logs plus measured drift | M4 |
| 10 | Lost signal and low battery | Switch the controller off while hovering low over a soft surface; note what happens at low battery | Hover, land or motor cut; thresholds | M1, M4 |
| 11 | Calibration sessions | Recorder routine, color captures on official pads, mats and tracks, range captures | Log files | M6 |

**Safety.** Follow Robolink's safety guide. Bench tests happen with propellers off. Fly in an open area, below 3 m, never over people. Don't force crashes; note crash behavior when it happens naturally in practice.

## First session

Start with groundwork and the hardware spike, not graphics. In your first session:

1. **Check the environment** and report anything missing: `rustc --version`, `python3 --version`, `vulkaninfo --summary`, and the controller's port if it's plugged in.
2. **Create the repo:** `git init`, a Cargo workspace with every crate from Architecture (empty but compiling), the `python/codrone_sim` package skeleton, the `docs/` files, and a `.gitignore` that excludes `reference/`.
3. **Set up CI** on `ubuntu-latest` and `windows-latest`: `cargo fmt --check`, `cargo clippy -- -D warnings`, `cargo test` and pytest.
4. **Save this prompt** as `docs/SPEC.md` and create `docs/PROGRESS.md` with the milestone checklist.
5. **Ask me** to download the Fast Track competition manual and the field setup PDF into `reference/`. You'll need them in M5.
6. **Read the library:** in a scratch virtual environment, `pip download codrone-edu` and read `drone.py`, `protocol.py`, `system.py`, `crc.py` and `receiver.py`. Don't modify or vendor them. Write `docs/protocol.md`.
7. **Implement `cde-protocol`:** framing, CRC16 and the packet types the library uses, with round-trip tests. Generate byte-for-byte fixtures by running the real library's encoder in a test environment.
8. **Write `tools/hw_spike.py`** and its instructions (hardware checks 1–4). Then stop and ask me to run it.
9. **Wrap up:** update `docs/PROGRESS.md` and tell me what's done, the test output, open questions and what you need from me.

A bare-bones debug viewer is fine during M1 for eyeballing physics; the real app starts in M3.
