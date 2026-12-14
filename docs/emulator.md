# Device emulator

`crates/device-emulator` lets the real, unmodified `codrone_edu` library (2.11) fly the simulator. The library's serial port is replaced by a localhost TCP stream that carries exactly the bytes a CoDrone EDU controller's USB port would. Behind that stream, the emulator plays the controller (`0x20`) and, across an emulated radio link, the drone (`0x10`), which is flown by `sim-core`.

This document covers the following. Values come from `profiles/cde-default.toml`, where every parameter records its source.

- how the emulator answers each packet;
- the link model;
- the control port;
- every assumption it makes.

Contents:

- [Running it](#running-it)
- [Architecture](#architecture)
- [Radio link model](#radio-link-model)
- [How each packet is handled](#how-each-packet-is-handled)
- [The virtual controller](#the-virtual-controller)
- [Pilot path and the app's runtime API (M3)](#pilot-path-and-the-apps-runtime-api-m3)
- [Firmware behaviour added to sim-core in M2](#firmware-behaviour-added-to-sim-core-in-m2)
- [Control port](#control-port)
- [Assumptions](#assumptions)
- [Not emulated, and library limits](#not-emulated-and-library-limits)
- [Verification](#verification)

## Running it

```text
codrone-sim-headless [--drones N] [--port-base P] [--control-port P]
                     [--realism ideal|realistic] [--seed S] [--profile PATH]
                     [--discovery-file PATH] [--no-discovery]
                     [--edition standard|jrotc] [--color-data DIR]
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--drones` | 1 | 1 or 2 simulated drones, each on its own TCP port |
| `--port-base` | 0 | first drone port; drone *n* gets `P + n - 1`. 0 lets the OS pick a free port for each drone |
| `--control-port` | 0 | JSON control port. 0 lets the OS pick |
| `--realism` | ideal | `ideal` gives a fixed latency and no random loss. `realistic` adds jitter and the measured reply loss |
| `--seed` | 1 | seeds every random stream of the run (physics, link, addresses) |
| `--profile` | `profiles/cde-default.toml` | searched above the executable (a repo checkout), then in the working directory, then the copy built into the binary |
| `--discovery-file` | see below | where the ready JSON is written |
| `--no-discovery` | off | don't write a discovery file |
| `--edition` | standard | `jrotc` reports the JROTC model numbers and 5-byte addresses |
| `--color-data` | see below | folder of codrone_edu style colour sample files (`red.txt` ...); default `$CODRONE_SIM_COLOR_DATA`, else an installed codrone_edu's `data` folder, else the bundled table |
| `--course` | none | a course file (`assets/courses/...`) loaded at start with the bundled element library: its world, game pieces and start spots, and a match in setup. The match is started from the control port (`match_start`). See "Courses and matches" below |

**Sockets.** Everything binds to `127.0.0.1` only.

**Startup.** The emulator prints exactly one JSON line to stdout and flushes it:

```json
{"event":"ready","version":"0.1.0","pid":1234,"drones":[{"id":1,"port":40123}],"control_port":40124,"realism":"ideal","capture":true}
```

**Discovery file.** The same JSON goes to the discovery file, written atomically (write, then rename):

- Linux: `$XDG_DATA_HOME/codrone-sim/running.json`, by default `~/.local/share/codrone-sim/running.json`
- macOS: `~/Library/Application Support/codrone-sim/running.json`
- `$CODRONE_SIM_DISCOVERY` overrides the path on every platform, as in the Python hook
- Windows: `%APPDATA%\CoDroneSim\running.json`

On exit the file is removed, but only if it still holds this process's pid, so a second instance's file survives. Logs go to stderr only.

**Stopping.** The emulator exits cleanly when stdin reaches EOF or on the control port's `shutdown` command. Note that it also stops at once if it is started with stdin closed or set to `/dev/null`.

Ctrl+C and SIGTERM end the process the default way, because std has no signal handling and the workspace denies `unsafe`. In that case the discovery file is left behind. It names the dead pid, so a reader can tell it is stale.

## Architecture

```text
python script -> codrone_edu -> patched pyserial --tcp--> drone port (one per drone)
                                                            |
  accept thread -> reader thread (one client) -> Device::on_frame (pure decisions)
                                                            |  timed actions
                                                            v
                                     scheduler thread (per drone, min-heap of jobs)
                                       |-- replies, Joystick and Button pushes --> client
                                       '-- firmware commands --> physics channel
  physics thread: every Sim stepped at 1 kHz on the wall clock -> Mutex<Snapshot>
  control thread: newline-delimited JSON, any number of clients
```

**Physics thread.** It owns every `Sim` and steps all of them once per 1 ms tick against `Instant`.

- Between ticks it waits on the command channel with a timeout, so commands are taken as they arrive and it never blocks on I/O.
- When it falls behind it catches up tick by tick.
- If it falls more than 250 ms behind (a stalled machine), it drops the backlog, logs it, and counts it in `stats.physics.lag_resets`.
- After each tick it copies the snapshot into a per-drone mutex.

**Drone ports.** Each port serves one client at a time with `TCP_NODELAY`.

- A second client is accepted and closed at once, with a log line.
- When the client leaves, the drone and controller keep their state, and replies still queued for that client are dropped.
- The decoder is `cde_protocol::Decoder`. Byte-stream errors are logged and counted, never dropped silently.

**Decisions and timing are separate.** `Device::on_frame` takes the frame, its arrival time and the latest snapshot, and returns timed actions. It never sleeps or touches a socket, so the link and packet rules are unit-tested with plain durations.

**Timestamps.** A frame's time is the moment its bytes were read. If the reader thread is delayed (for example on a heavily loaded machine), frames sent apart can arrive in one read and look back-to-back to the gap rule below. The integration tests let a fresh connection settle and run their timing tests one at a time for this reason.

## Radio link model

```text
  pc --usb--> controller ----radio----> drone
       0.3 ms reply          6.5 ms round trip, close packets lost
```

| Parameter | Value | Source | Use |
| --- | --- | --- | --- |
| `link.controller_reply_time` | 0.3 ms | measured | controller replies (and its LINK Ack) after this. Never dropped for being close together |
| `link.drone_round_trip` | 6.5 ms | measured | drone replies arrive this long after the request |
| `link.drone_round_trip_jitter` | ±0.5 ms | measured | realistic mode: uniform jitter on the round trip |
| `link.request_loss` | 0.125 | measured | realistic mode: share of drone requests never answered |
| `link.min_packet_gap` | 2.5 ms | assumed | a drone packet arriving sooner than this after the last **accepted** drone packet is lost, in both modes |
| `link.command_delay_share` | 0.5 | assumed | commands reach the firmware after half the round trip |

**The emulator is never faster or more reliable than the real link:**

- The drone samples its state half-way through the round trip; the reply leaves at the full round trip.
- The gap rule is link behaviour, not noise, so it applies in ideal mode too. Lost packets are counted in `stats.drops.radio_gap`.
- Random loss applies only to requests, and only in realistic mode (`stats.drops.radio_lost_replies`). Commands are never lost at random on the measured link (assumed); the radio conditions below can lose them.
- Every random draw comes from a per-drone stream derived from `--seed`.

### Radio conditions (M4)

The environment's `radio` group (`extra_latency_ms`, `jitter_ms`, `loss`, `bursts_per_minute`, `burst_length_ms`) worsens the link on top of the measured values above. It applies only in realistic mode with the group enabled; otherwise `link.rs` neither runs nor draws anything for it, so the measured link is unchanged bit for bit (`link.rs` test `conditions_do_nothing_in_ideal_mode_or_disabled_and_leave_the_measured_draws_alone`). The conditions draw from their own stream, separate from the measured link's.

| Condition | Model (`crates/device-emulator/src/link.rs`) |
| --- | --- |
| Extra latency, jitter | each hop takes `extra_latency_ms` plus a uniform ±`jitter_ms` (never below zero). Commands pay one hop and stay in order (a radio does not reorder packets); a request's reply pays two, so its round trip is the measured 6.5 ± 0.5 ms plus 2 × (extra ± jitter) |
| Loss | every packet on the air is lost with probability `loss`: the uplink (script and pilot packets, commands and requests alike) and the downlink (telemetry replies) independently. A request is answered with probability (1 − 0.125)(1 − loss)² |
| Interference bursts | bursts start as a Poisson process at `bursts_per_minute` and each lasts `burst_length_ms`. Everything on the air during a burst is lost, in both directions |
| Lost signal | see below |

A packet lost on the air still counts as accepted for the close-packet rule, because it was transmitted. Losses to the conditions are counted in `LinkStats.air_lost` (uplink) and `LinkStats.lost_replies` (downlink); `stats.drops.radio_gap` still counts only the close-packet rule.

**Lost-signal behaviour (assumed, hardware check 10).** The real controller keeps talking to the drone even when no script sends anything, so the drone only loses the link when the radio itself fails. The emulator models that keep-alive on the controller firmware's clock (`pilot.control_interval`, 20 ms; the real radio rate is unknown): on each tick the drone hears the controller unless a burst is on or the tick's packet is lost. When it has heard nothing for the drone's LostConnection times (`firmware.lost_connection_times`, 1000 / 3000 / 6000 ms by default, or whatever a script set with a LostConnection packet; 0 switches a stage off), the drone

1. centres its sticks after `timeNeutral` (`Command::Control(Sticks::CENTRE)`: it hovers in place),
2. lands after `timeLanding` (`Command::Land`),
3. stops its motors after `timeStop` (`Command::Stop`).

Each stage fires once per silence; the first packet that gets through again ends it, and the pilot's or script's next command takes over. These commands go through the sim's input log like any other, so a replay repeats them. `LinkStats` reports `lost_signal` (silences that reached `timeNeutral`), `lost_signal_landings` and `link_lost` (the drone is in its lost-signal behaviour now). With light loss the keep-alive almost never starves: at 30 % loss a one-second silence needs 50 lost ticks in a row (0.3⁵⁰). In practice only bursts longer than `timeNeutral`, or a loss of 1, trigger it. `sim_core::effects` shows which stage a burst reaches.

**Why 2.5 ms and not 3.5 ms.** Hardware measurements lost 0 and 2 ms gaps and passed 5 ms gaps. `land()` sends every Landing `time.sleep(0.003)` after a zero Control, and its 4 s retry loop resends the same pair, yet the real drone lands. So the real limit must be under 3 ms. With 3.5 ms the real library's `land()` never lands: in the M2 smoke check it returned after 8.1 s with the drone still hovering, after 171 radio-gap drops. `tests/flight.rs::the_library_land_sequence_lands_the_drone` pins this.

## How each packet is handled

Frames from Base (`0x70`) or Tester (`0xA0`) are accepted. The library sends drone buzzer notes and ClearTrim from Tester. Anything else is logged as unsupported. "Logged" below always means:

- printed to stderr once per kind;
- counted under `stats.drones[].unknown`;
- kept in the last-64 list `unknown_packets` of `snapshot`.

### Requests answered by the drone

These cross the radio: the gap rule applies, they take the drone round trip, and realistic mode can lose them. Sensor values come from sim-core's sensor models (`Snapshot.sensors`, see `docs/sensors.md`): exact in ideal mode except for the hard limits, with noise, bias and drift in realistic mode. Each sensor holds its last sample between updates at its own rate.

| Request | Size | Content |
| --- | --- | --- |
| State | 8 | modeSystem Running; modeFlight, modeControlFlight and modeMovement from the firmware; headless Headless/Normal; controlSpeed 1..3; sensorOrientation Normal, or Reversed while upside down; battery % (rounded, 0..100) |
| Attitude | 6 | roll and pitch from the estimate, and yaw in the telemetry frame (deg) |
| Position | 12 | estimated x, y in the telemetry frame (zeroed and aligned at takeoff) and estimated height as z (m, f32) |
| Altitude | 16 | temperature = the drone's own temperature (room air plus self heating, `sensors.temperature_*`); pressure = the barometer (room pressure at the drone's height, plus noise and drift in realistic mode); altitude = the ISA pressure altitude of that pressure; rangeHeight = bottom range in m |
| Motion | 18 | accelerometer ×10 (m/s² ×10, so about 98 on z at rest), gyro deg/s, angles as Attitude |
| RawMotion | 12 | accelerometer in counts (`imu_accel_counts_per_g`) and gyro in counts (`imu_gyro_counts_per_dps`) |
| RawFlow | 8 | the optical flow sensor's body-frame horizontal velocity, m/s (assumed meaning) |
| Range | 12 | front and bottom in mm, the rest 0. Each sensor looks along a cone (`sensors.range_cone_half_angle`); the closest valid return wins. Bottom is exactly 0 while landed (flight state Ready). On the ground the front cone meets the floor 10–25 cm ahead, as measured. Beyond `range_max` (1.5 m), or beyond the reach for that surface in realistic mode, a sensor reads `range_timeout_reading` (9999), and it never reads below `range_min_reading` (9) |
| CardColor | 19 | while landed: the HSVL and colour class each colour sensor reads on the floor, with card = front×16 + rear. Realistic mode draws HSVL from the codrone_edu sample distributions and classifies by a 9-nearest-neighbour vote (`docs/sensors.md`). In the air: all zero, class Unknown (assumed) |
| Trim | 8 | the stored trim |
| Count | 14 | timeSystem = seconds since the emulator started; flight time, takeoffs, landings and accidents from the firmware |
| Error | 16 | `Motion_Calibrating` (0x8) while the gyro calibrates after ClearBias, otherwise 0. State error flags stay 0 |
| Bias | 12 | zeros (ideal sensors) |
| Information | 13 | ModeUpdate RunApplication; model `0x00081003`, or `0x000C1003` for JROTC; firmware 25.2.1, dated 2025-02-21 |
| Address | 16 / 5 | deterministic bytes from the seed (5 bytes for JROTC) |
| CpuId | 12 | deterministic bytes from the seed |
| LostConnection | 8 | the stored times |
| Joystick | 8 | the virtual sticks, see below |
| Ack | 11 | the last Command the drone took: its data type and crc16 |

### Requests answered by the controller

These are answered after 0.3 ms and never lost.

| Request | Size | Content |
| --- | --- | --- |
| State | 23 | the captured 23-byte controller State, with byte 1 = controller mode (0x10 or 0x80). The library has no layout for it and ignores it, as it does on hardware |
| Information | 13 | model `0x00042003` (JROTC: `0x000C2001`), firmware 25.2.1. Byte-identical to the captured reply |
| Address, CpuId | 16 / 5, 12 | seeded, separate from the drone's |
| LostConnection | 8 | the drone's stored times |
| Joystick | 8 | the virtual sticks |
| Ack | 11 | the last ModeController Ack |

### Packets executed by the drone

These cross the radio, then reach the firmware after `command_delay_share` × round trip.

| Packet | Effect |
| --- | --- |
| Control (Quad8) | sticks roll, pitch, yaw, throttle (-100..100) |
| Control (Quad8 + request) | the sticks, plus the request answered as above |
| ControlPosition (f32) | relative position move (m, m/s, deg, deg/s), clamped to the profile's limits. Reports Moving at once and Hovering when done |
| Command FlightEvent | TakeOff, Landing, Stop, FlipFront/Rear/Left/Right, ResetHeading. Reverse and Return are accepted but not emulated (notice). Shot and UnderAttack are logged |
| Command Stop | emergency stop: motors off at once |
| Command ModeControlFlight | Attitude and Position are flown. Rate, Manual, Function, BirdWing and FixedWing are stored and reported but fly like Position (notice). Values outside the enum are logged |
| Command Headless | 1 = headless, 2 = normal. Other values are logged |
| Command ControlSpeed | speed level, clamped 1..3 |
| Command ClearBias | `reset_gyro()`: sets `Motion_Calibrating` for `gyro_calibration_time`, re-zeroes the telemetry heading |
| Command ClearTrim | trim back to zero |
| CommandLightEvent* | the command, plus the light event recorded |
| Trim | stored (clamped to ±`trim_range`); tilts the attitude setpoint by `trim_angle_per_step` per step |
| LightDefault, LightMode*, LightManual | the drone LED state (mode, colour, interval), shown in `snapshot.leds.drone` |
| LightEvent* | recorded in `snapshot.leds.drone_events` (temporary effects) |
| Buzzer | recorded (`sounds`) |
| LostConnection | stored, returned by LostConnection requests. The drone uses the stored times when the radio conditions starve the link (see [Radio conditions](#radio-conditions-m4)) |
| Motor, MotorSingle | recorded (`snapshot.motors.last_motor_packet` / `last_motor_single`) and executed: raw value / `firmware.direct_motor_max` (1000) becomes the motor duty, **only while the drone sits landed** and isn't arming. Stop, e-stop and takeoff end it; in the air the packet is ignored with a notice. All assumed until checked on hardware with the props off. |
| Weight | stored and logged (payload weight not emulated) |

Repeated TakeOff and Landing commands, which the library sends for up to 4 s, never restart a takeoff or landing.

A Command addressed to the drone with a type outside the list (SetDefault, Link, navigation, …) is logged. So is ModeController, which `sendCommand` can address to the drone.

### Packets executed by the controller

| Packet | Effect |
| --- | --- |
| Command ModeController 0x80 / 0x10 | LINK / remote-control mode. Acked like the measured controller: an `Ack` for data type Command, with the frame's crc16, after 0.3 ms. LINK starts the Joystick push stream |
| Command Backlight | stored |
| DisplayClear, DisplayInvert, DisplayDrawPoint/Line/Rect/Circle/String/StringAlign | drawn on the 128×64 canvas, see below |
| Buzzer, Vibrator | recorded (`sounds`) |
| LightDefault, LightMode*, LightManual | the controller LED state (`snapshot.leds.controller`) |

Everything else for the controller is logged, including DisplayDrawImage, which the library never sends.

### Acks

The library never waits for an Ack (protocol.md, "How the library sends"). So only the measured case is pushed: ModeController to the controller gets an Ack.

Drone commands push nothing, which is assumed (open question 4). Each one does update the Ack that `get_ack_data()` reads back.

## The virtual controller

**Sticks.** These are set by `set_sticks` on the control port: lx = yaw, ly = throttle, rx = roll, ry = pitch, each -100..100. Joystick replies carry them with the direction byte and event the real controller adds:

- An axis within ±`stick_middle_limit` (29) is middle; from ±`stick_edge_limit` (51) it is an edge.
- If either axis is in between, the direction is None (0). This is measured.
- The event is In on a direction change, Stay while it holds, Out on leaving for None, and None while in None.

A Joystick request addressed to the drone (which is what `get_joystick_data()` sends) is answered by the drone with drone timing. Who really answers it is open question 2.

**LINK mode.** After `ModeController 0x80` the controller pushes a Joystick packet every `joystick_push_interval` (40 ms, about 25 Hz). `0x10` stops the stream. The controller starts in remote-control mode and is silent until then. The library itself never sends ModeController.

**Buttons.** Only the control port produces Button packets. They are pushed in either controller mode (assumed: the library never enters LINK, and its `*_pressed()` helpers read pushed Buttons). The sequences are measured:

- **Tap (`press`):** Down, Press after 40 ms, Up at 100 ms.
- **`down`:** Down, the first Press at 40 ms, then Press every 80 ms until `up` sends Up.
- **`hold` for `hold_s`:** the same, with Up at `hold_s`.

**Screen.** The screen is 128×64 at one bit per pixel. It starts light (0) and dark pixels read as 1.

- **Points.** The library's `controller_draw_*` helpers draw on a PIL canvas on the PC and send one DisplayDrawPoint per dark pixel, so their output is reproduced exactly. That includes the library's own indexing bug in `controller_draw_image` (`127*k + i`, stopping at index 8001), which skews and truncates the picture as on hardware.
- **Pixel kinds.** Black paints, White clears, Inverse flips, and Outline is treated as Black (assumed).
- **Shapes.**
  - Lines use Bresenham with both ends included. Dotted means every other pixel; dashed means 4 on, 2 off (assumed).
  - Rectangles cover x..x+w-1 by y..y+h-1, as an outline or filled.
  - Circles use the midpoint algorithm, as an outline or filled.
- **Strings.** The controller's LiberationMono glyphs aren't available, so each non-space character is drawn as a filled box in its font cell (5×8 or 10×16). The text itself is kept and returned by `screen` under `texts`. DisplayClear on the whole screen also clears the kept texts.
- **Clipping.** Everything outside the screen is clipped.

**Sounds.** Buzzer (drone or controller) and Vibrator packets are recorded with their time, device, mode name and values (the last 64).

## Pilot path and the app's runtime API (M3)

**Pilot path.** `Emulator::pilot_sender(drone)` returns a `PilotSender`. Its `send(PilotInput)` runs the emulated controller firmware (`pilot.rs`) on the calling thread. The firmware's packets (Control, flight events, ControlSpeed, Trim, LightModeColor, Stop) then go through the same `RadioLink` as a script's packets: the gap rule applies between pilot and script packets, and commands reach the firmware after the command delay. Control packets go out on the drone's scheduler every `pilot.control_interval`. The mapping table, its sources, and the rules for a script and a pilot together are in `docs/controller.md`; the assumed rows are in `docs/hw-check-5.md`.

- The virtual controller's sticks follow the pilot, so Joystick replies and LINK pushes carry the pilot's real sticks.
- In LINK mode, the pilot's button presses are pushed to the script as Button events (Down, Press repeats, Up), and nothing is flown for the pilot.
- `pilot_status(drone)` returns the speed level, trim, the gesture in progress, the last action, the input source and rate, `lost_signal` and the latency from `PilotInput.at` to the radio.

**Runtime API for the desktop app.** All of these are cheap and non-blocking:

- `snapshot`, `reset` (it also clears the controller firmware's gestures), `set_battery`.
- `set_environment` / `environment`: all drones, from the next tick. The flight, the charge and the slow sag carry on (`Sim::set_environment`), and the link's realism follows.
- `set_time_scale` / `time_scale`: 1.0 is the wall clock, 0.5 and 0.25 are slow motion, 0 pauses (clamped to 0.01..4). The physics thread still steps 1 ms ticks, re-bases its wall-clock lock on every change so nothing is caught up afterwards, and handles messages while paused. Scripts and the radio link keep wall time, so slow motion is a pilot tool.
- `controller_screen`: 128×64 pixels plus a revision counter and `drawn_by_script`.
- `drain_sounds`: the buzzer and vibrator events since the last call.
- `script_connected`.
- `link_stats`: packets, gap drops, answered and lost replies, pilot packets, recent round trip, command delay.
- `physics_step_time`: a smoothed mean of one tick's cost.
- `discovery()`: writes the discovery file the way the headless binary does, and removes it when the returned value is dropped.

## Courses and matches (M5)

A course (`courses::LoadedCourse`) gives the emulator its world, its game pieces, the drones' start spots and its rules. The physics thread runs the course's match (`courses::matchflow::Match`) on every tick, right after the drones step, so the app and the headless binary score in the same way. The scoring rules, the engine and the match flow are described in `docs/scoring.md`.

- `set_course(course, room)`: the course's solids, patches and nets (`courses::world::build_world`) plus the `room` world (for example the app's gym walls) become every drone's world. The game pieces (`courses::pieces::piece_setup`) go to the first drone's sim (`Sim::set_pieces`; one shared field is M7 work). Each drone is placed on its start spot with `Sim::place`, at the start entry's battery when one is given, and a new match waits in setup. The course stays through `reset`, which also puts the drone back on its start and restores the pieces. `clear_course` removes the match and the pieces; the world stays until `set_world`.
- `course()` returns the loaded course.
- `match_start(MatchOptions)` places the drones on their starts (unless `place` is false; `battery` overrides the starting charge) and starts the countdown (`countdown_s`, default the rules' 3 s, assumed) and then the match timer. `match_stop()` ends a running match at once, with the landing judged, and returns a countdown to setup.
- `match_state()` returns the phase, the clock (`time`, `time_left`, `countdown_left`), the score breakdown, the tally, the event log, the score timeline, per-task progress for the HUD, a drill's main result, the end reason and the trigger ids the rules name that the course lacks. The clock is published every tick; everything else is published when it changes (the state's `revision`). Without a course it returns an empty state in setup, and `try_match_state()` returns `None`.
- `manual_entry(ManualEntry)`: a referee's call, one of the rules' `manual` buttons, stamped with the match clock. Unknown ids and missing arguments are refused with the reason.
- `load_ball(station)`: a visual observer places a ball from a loading station (0-based) in its loading zone (`Command::LoadBall`). Returns false when the station has none left or there are no pieces.
- `pieces()`: the game pieces' poses and counts, published at about 60 Hz.
- `reset_to_start(drone)` (0-based): the drone goes back to its start spot, landed; the match timer keeps running and the points stay (solo autonomous 4.1.3). It is refused without a course and in a running match whose rules do not allow resets.

The match clock is sim time: one match tick per physics tick, so pausing and slow motion stop and slow the match as well.

While `ElementLibrary::bundled()` is still the empty placeholder, the emulator reads `assets/courses/elements.json` from the course's folder or its parents instead (`course::element_library`).

## Firmware behaviour added to sim-core in M2

The details are in `crates/sim-core/src/firmware`. Parameters are in the profile's `[firmware]` section.

- **Flips.** A Flip lasts `flip_time` (1.5 s) and runs in three steps:
  1. a full-collective boost (`flip_boost_time` 0.12 s);
  2. a body-rate roll over at 360° per `flip_rotate_time` (0.3 s) until `flip_handover_angle` (300°);
  3. a recovery that levels out and holds the spot, height and heading it flipped at.

  The flip is refused below `flip_min_height` (0.5 m) and outside Flight. With the defaults it dips at most about 6 cm below the start height and peaks about 28 cm above. Note that the library itself refuses flips below 50 % battery.
- **Trim.** Trim is stored on the drone and clamped to ±100. Each step tilts the attitude setpoint by 0.05° (trim 100 = 5°). Position hold soaks up a steady offset after a short drift; Attitude mode drifts for good.
- **Headless.** The sticks are flown in the telemetry frame (aligned at takeoff) instead of the body heading.
- **ResetHeading and ClearBias.** These re-zero the telemetry heading (assumed). ClearBias also raises `Motion_Calibrating` for `gyro_calibration_time` (1 s, assumed), so `reset_gyro()` returns after about 1.2 s.
- **Control modes.** In Attitude mode, roll and pitch sticks command tilt angles while throttle and yaw command rates. The other modes are described in the packet table above.
- **Counts.** Takeoffs, landings, accidents and flight time are kept for the lifetime of the drone; `reset` starts a fresh drone.
- **LEDs.** The last LED state is held by the firmware and reported in the snapshot.
- **Walls and the world.** Walls are flat planes; boxes and net panels come from `Emulator::set_world` (sim-core `World`). Both range sensors look along cones from their mounting points (`front_range_offset` ahead of the centre of mass; the bottom sensor at the feet). `add_wall` places one square to the current heading, `distance_m` ahead of the sensor, so a level drone reads that distance (a wall closer than the floor seen on the ground, 10–25 cm, shows while landed). The whole world stays through `reset`. `Emulator::world` returns the current one.
- **Colour data.** The colour sensors use the codrone_edu sample files found at start-up: `--color-data DIR`, else `$CODRONE_SIM_COLOR_DATA`, else the `codrone_edu/data` folder of an active or nearby Python environment. The files are read at run time and never copied into the repository. Without them, the bundled `profiles/surface-colors.toml` (one HSVL per colour, with `sensors.color_spread`) is used and the emulator says so on stderr.
- **Battery.** `set_battery` puts the battery at that state of charge, at rest, so the reported % matches.
- **Telemetry frame.** Position and yaw are zeroed and aligned at each takeoff (hardware notes).

## Control port

The control port takes one JSON object per line and answers each with one JSON object per line: `{"ok":true,...}` or `{"ok":false,"error":"..."}`.

- `drone` is 1-based and defaults to 1.
- Bad JSON, unknown commands and bad arguments get an error line, and the connection stays open.

| Command | Arguments | Reply fields |
| --- | --- | --- |
| `snapshot` | `drone` | see below |
| `set_sticks` | `lx`, `ly`, `rx`, `ry`: whole numbers -100..100; a missing axis is 0 | none |
| `button` | `code` (1..65535, the controller's bitmask), `event` `press`, `down`, `up` or `hold` (default `press`), `hold_s` for hold | none |
| `screen` | `drone` | `width` 128, `height` 64, `rows` (64 strings of 128 `0`/`1`), `texts` |
| `sounds` | `drone` | `events`: `t`, `device`, `kind` (buzzer/vibrator), `mode`, then `value` and `time_ms`, or `on_ms`, `off_ms` and `total_ms` |
| `add_wall` | `distance_m` > 0 | `wall`: `point`, `normal` (world frame, m) |
| `clear_walls` | `drone` optional; without it, every drone | none |
| `set_floor_color` | `color`: unknown, white, red, yellow, green, light_blue (also "light blue"), blue, purple, black | `color` |
| `reset` | `drone` | none. A fresh landed drone at the origin (on its start spot when a course is loaded), full battery, counts zeroed |
| `set_battery` | `pct` 0..100 | none |
| `stats` | none | `drones[]`: `id`, `rx` (data type → target device → count), `tx` (data type → source device → count), `drops` (`radio_gap`, `radio_lost_replies`, `stream_errors`), `unknown`; `physics`: `ticks`, `lag_resets`, `notices` |
| `course_load` | `path` (a course file), `library` (optional element library file) | `course`: `name`, `kind`, `mission`, `path`, `elements`, `triggers`, `rules`, `length_s`, `manual` (`id` and `label` of each manual-entry button), `missing_triggers` |
| `course` | none | `course` as above, or null |
| `course_clear` | none | none |
| `match_start` | `countdown_s` ≥ 0, `battery` 0..100, `place` true/false; all optional | none. An error without a course |
| `match_stop` | none | none |
| `match_state` | none | `has_course`; with a course also `phase` (setup, countdown, running, ended), `mission`, `name`, `length`, `time`, `time_left`, `countdown_left`, `score` (`total`, `lines[]`), `tally`, `events[]` (`t`, `drone`, `kind`, `task`, `element`, `label`, `points`, `note`), `timeline[]` (`t`, `total`), `progress[]`, `result`, `ended`, `missing_triggers`, `revision` |
| `manual_entry` | `id` (a manual-entry button of the rules), then `drone` (1-based), `task`, `value`, `outcome`, `note` as the entry needs | none |
| `load_ball` | `station` (0-based loading station) | `loaded` |
| `reset_to_start` | `drone` | none. An error without a course, or when the running match does not allow resets |
| `shutdown` | none | none; the process then exits |

`snapshot` returns the following fields. Units: m, m/s, deg and deg/s; positions are in the sim's world frame (x forward at start, y left, z up).

- `tick`, `sim_time_s`.
- `truth` and `estimate`: each with `pos`, `vel`, `attitude` [roll, pitch, yaw] and `rates`.
- `telemetry`: `pos` and `yaw`, in the frame the drone reports.
- `height`, `on_ground`.
- `flight_state`, `movement_state` and `control_mode`, named like the library's enums.
- `speed_level`, `headless`, `battery_pct`, `battery_v`.
- `motors`: `speed_rad_s`, `duty`, `last_motor_packet`, `last_motor_single`.
- `trim`.
- `counts`: `takeoffs`, `landings`, `accidents`, `flight_time_s`.
- `gyro_calibrating`, `front_range_m` (the true distance along the nose, no limit; kept for old users).
- `sensors`: what the drone's sensors read: `front_range_m` and `bottom_range_m` (null when timed out), `flow_velocity`, `flow_quality`, `pressure_pa`, `drone_temperature_c`, `accel` (m/s²), `gyro` (deg/s), `colors` (`hsvl` and `class` for both sensors; null in the air).
- `leds`: `drone`, `controller`, `drone_events`.
- `floor_color`.
- `controller`: `mode`, `sticks`, `backlight`.
- `lost_connection`.
- `unknown_packets`: the last 64, each with `t`, `key`, `data_type`, `from`, `to`, `len`, `reason`.
- `drone`, `port`.

## Assumptions

Each item is listed with where it lives. "Measured" items are excluded here; they are in the tables above.

| Assumption | Where |
| --- | --- |
| Close-packet limit 2.5 ms (between the measured 2 ms lost and the 3 ms `land()` needs) | `link.min_packet_gap` |
| Commands reach the firmware after half the round trip | `link.command_delay_share` |
| Commands are never lost at random on the measured link; only requests are (the radio conditions lose both) | link model |
| Radio conditions: uniform jitter per hop, independent uplink and downlink loss, Poisson bursts of fixed length | `link.rs` |
| The controller keeps the link alive at least every pilot clock tick (20 ms); the drone's lost-signal stages are centred sticks, land, motors off | `link.rs`, `device.rs` (hardware check 10) |
| Flip shape and timing: boost 0.12 s, roll over 360° per 0.3 s to 300° at 0.5 hover thrust, Flip for 1.5 s, refused below 0.5 m | `firmware.flip_*` |
| Trim: 0.05° per step | `firmware.trim_angle_per_step` |
| Gyro calibration lasts 1 s | `firmware.gyro_calibration_time` |
| LostConnection defaults 1000 / 3000 / 6000 ms (placeholders) | `firmware.lost_connection_times` |
| Front range sensor 7 cm ahead of the centre of mass | `sensors.front_range_offset` |
| RawMotion scales: 4096 counts/g, 16.4 counts per deg/s | `sensors.imu_*` |
| The drone reports the controller's firmware date | `identity.firmware_date` |
| ResetHeading and ClearBias re-zero the telemetry heading | sim-core `records.rs` |
| Movement state is Hovering while flown on sticks and during a flip | sim-core firmware |
| Colour sensors read zero and Unknown in the air | `replies.rs` |
| Sensor rates, noise, drift and reach (every `source = "assumed"` entry of `[sensors]`) | profile `[sensors]`, `profiles/floors.toml`, `docs/sensors.md` |
| RawFlow is the body-frame velocity in m/s | `replies.rs` |
| Buttons from the control port are pushed in either controller mode (the pilot path pushes them only in LINK, as measured) | `server.rs` |
| The emulated controller firmware: Control every 20 ms while off centre, 3 neutral packets, events sent 3 times, hold times, quick-takeoff window, trim step, yaw sign, LED colours | profile `[pilot]`, `docs/controller.md` |
| In LINK the emulated controller flies nothing for the pilot | `pilot.rs` (manual p.22–23) |
| A lost pilot device centres the sticks | `pilot.rs` (hardware check 10) |
| Drone commands push no Ack | `device.rs` |
| Joystick requests addressed to the drone are answered by the drone | `device.rs` |
| Display: Outline = Black, dashed = 4 on / 2 off, strings as boxes | `screen.rs` |
| Addresses and CPU ids are seeded random bytes | `device.rs` |

## Not emulated, and library limits

**Not emulated in M2:**

- Reverse and Return home (notice).
- Rate, Manual and the other control modes beyond reporting them.
- The lost-connection behaviour.
- Payload weight.
- Accident and Error states.
- Real glyphs for display strings.
- Ping.
- Swarm.

**Library limits seen during emulation:**

- `get_lostconnection_data()` always returns `[0, 0]`. `storage.Parser` has no LostConnection parser, so the library drops the (correct, 8-byte) reply. This happens on hardware too.
- `send_absolute_position(..., heading, rotationalVelocity)` with a heading change and rotationalVelocity 0 turns at the profile's minimum of 10°/s, so a 90° change outlasts the library's sleep, and the drone still reports Moving when the call returns.
- `controller_draw_image` skews and truncates the canvas (see [The virtual controller](#the-virtual-controller)).

## Verification

- **Unit tests** (`cargo test -p device-emulator --lib`) cover:
  - the link rules on a virtual clock;
  - the joystick direction table against the hardware capture;
  - button sequences;
  - the canvas;
  - reply layouts, units and sizes;
  - the CLI and the discovery file;
  - the physics thread's wall-clock lock.
- **Integration tests** (`crates/device-emulator/tests`) drive the TCP server as a fake PC with `cde-protocol` frames:
  - latency and the gap rule;
  - every library request and its size;
  - enum validity;
  - takeoff and landing with the library's resends, and `land()`'s exact sequence;
  - moves, flips, calibration and trim;
  - reconnecting, and a second client being refused;
  - LINK mode, buttons, screen, sounds and LEDs;
  - unknown packet counting;
  - every control-port command;
  - the binary's ready line, discovery file and both exit paths.
- **Smoke check** against the real `codrone_edu` 2.11 by hand: a throwaway script patches `serial.tools.list_ports.comports` and `serial.Serial` onto the TCP port. The M2 summary has the transcript.
