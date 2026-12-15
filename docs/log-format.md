# Session log format

This document describes the folder that the recorder (`codrone-sim record`, Python) and the synthesizer (`calibration::synth`, Rust) write for every calibration session, and the routine both of them fly. It is written for a team member who opens the files in a spreadsheet or in pandas. The Rust reader and writer are `calibration::session::Session::load` and `Session::save`; the Python writer is in `python/codrone_sim/record/`.

## Where sessions live

A session is a folder. By default it is `<data>/sessions/<name>/`.

- `<data>` is the user data folder, the same one the simulator uses: `$XDG_DATA_HOME/codrone-sim` (usually `~/.local/share/codrone-sim`) on Linux, `%APPDATA%\CoDroneSim` on Windows and `~/Library/Application Support/codrone-sim` on macOS (`device_emulator::args::data_dir`, `codrone_sim/discovery.py`).
- `<name>` is `YYYY-MM-DD_HHMMSS_<drone-name>` in local time, for example `2026-12-15_140312_team-drone-a`.

## Files

| File | Always there | What it holds |
| --- | --- | --- |
| `session.json` | yes | Who, where, what was flown: drone, venue, versions, phases, segments, ground truth, capture windows |
| `commands.csv` | yes | Every packet the PC sent, requests included |
| `events.csv` | yes | Phase and segment boundaries, the person's go, stops and notes |
| `<kind>.csv` | when that kind was received | One table per telemetry type: `state.csv`, `position.csv`, `raw_flow.csv`, ... |
| `truth.csv` | sim sessions only | The true pose and battery at 100 Hz |

Other files in the folder (photos, notes) are ignored by the reader and left alone by the writer.

## Clocks

All times are seconds on one monotonic clock that starts at 0 when the session starts. Every file uses it, so a row in `position.csv` and a row in `commands.csv` with the same `t` happened at the same moment.

- `t` in `commands.csv` is when the PC wrote the packet.
- `t` in a telemetry table is when the reply arrived at the PC. `t_ask` is when the request for it was sent. It is empty for packets that came without a request: the controller pushes Joystick and Button in link mode.
- Times are written with up to 6 decimals, so they are kept to the microsecond.

`created` in `session.json` is the wall-clock start in RFC 3339 local time (the recorder adds microseconds), for people. Nothing computes with it.

## commands.csv

Header: `t,data_type,to,payload,summary`

| Column | Meaning |
| --- | --- |
| `t` | s, when the PC sent it |
| `data_type` | the cde-protocol `DataType` name: `Control`, `Command`, `Request`, ... |
| `to` | `Drone` or `Controller` |
| `payload` | the payload bytes as lowercase hex without spaces (no header, no CRC) |
| `summary` | human-readable text, for example `Control roll 0, pitch 50, yaw 0, throttle 0`. Ignored by the reader |

A request has `data_type = Request` and its payload is the requested type byte (`40` = State, `42` = Position). `CommandRow::packet()` decodes a row with the cde-protocol layouts; the replay maps the result to a firmware command with `device_emulator::device::flight_command`.

## Telemetry tables

Header: `t,t_ask,<fields>`. The fields are the cde-protocol wire struct fields in wire order. Nested structs are joined with `_` (`left_x`) and arrays are indexed (`hsvl_0_0` to `hsvl_1_3`). The values are the raw wire values. Enums are their numbers, so `mode_flight` 16 is Ready, 17 Start, 18 TakeOff, 19 Flight, 20 Landing (see `docs/protocol.md`).

| Kind (file) | Columns after `t,t_ask` | Units |
| --- | --- | --- |
| State (`state.csv`) | `mode_system,mode_flight,mode_control_flight,mode_movement,headless,control_speed,sensor_orientation,battery` | enum numbers; `control_speed` 1..3; `battery` % |
| Attitude (`attitude.csv`) | `roll,pitch,yaw` | deg, yaw positive left |
| Position (`position.csv`) | `x,y,z` | m, frame zeroed at takeoff: x forward, y left, z up |
| Altitude (`altitude.csv`) | `temperature,pressure,altitude,range_height` | deg C, Pa, m above sea level, m |
| Motion (`motion.csv`) | `accel_x,accel_y,accel_z,gyro_roll,gyro_pitch,gyro_yaw,angle_roll,angle_pitch,angle_yaw` | m/s² × 10, deg/s, deg |
| RawMotion (`raw_motion.csv`) | `accel_x,accel_y,accel_z,gyro_roll,gyro_pitch,gyro_yaw` | sensor counts |
| RawFlow (`raw_flow.csv`) | `x,y` | m per docs/protocol.md (optical-flow displacement); the emulator sends the body-frame flow velocity there, an assumed meaning (`replies::raw_flow`) |
| Range (`range.csv`) | `left,front,right,rear,top,bottom` | mm; the EDU only has front and bottom. 9999 = no reading |
| Trim (`trim.csv`) | `roll,pitch,yaw,throttle` | trim steps |
| Count (`count.csv`) | `time_system,time_flight,count_take_off,count_landing,count_accident` | s, s, counts |
| CardColor (`card_color.csv`) | `hsvl_0_0 ... hsvl_1_3,color_0,color_1,card` | H 0..360, S/V/L 0..100 for the front (`_0_`) and rear (`_1_`) sensor; class numbers |
| Joystick (`joystick.csv`) | `left_x,left_y,left_direction,left_event,right_x,right_y,right_direction,right_event` | -100..100, direction byte, event number |
| Button (`button.csv`) | `button,event` | button bit mask, event (1 Down, 2 Press, 3 Up) |

The lists are generated from cde-protocol (`session::columns`) and committed as `crates/calibration/tests/fixtures/columns.json`, which the Python recorder's tests read. `session::row(&Packet)` gives the values of one reply in this order.

In flight the recorder polls State, Position, Attitude, Motion, Range, Altitude and RawFlow in turn. It sends one request at a time and waits up to 30 ms for each reply. About 1 request in 8 is never answered on the real link, so the tables have gaps and the kinds are not sampled on a common grid. Interpolate on `t` when lining them up.

## events.csv

Header: `t,kind,detail`

| Kind | Detail | When |
| --- | --- | --- |
| `go` | phase id | the person gave the go for a flight (typed the phase id, or `--yes` in sim mode) |
| `phase_start`, `phase_end` | phase id | around every phase |
| `segment_start`, `segment_end` | segment id | around every segment |
| `truth` | segment id of the move | a landing point was measured |
| `estop`, `limit`, `low_battery`, `abort` | what happened | a safety stop; the segment it cut short has `ok = false` |
| `note`, `warning` | free text | anything else worth keeping |

## truth.csv (sim sessions only)

Header: `t,x,y,z,vx,vy,vz,roll,pitch,yaw,battery_v,soc`, sampled every 10 ms while a flight phase runs.

- `x`, `y`: m, the true centre of mass in the world frame. The origin is the takeoff spot and x points along the takeoff heading, y to the left. Every flight phase starts on the takeoff mark, so the origin is the same spot each phase.
- `z`: m, the true height of the drone's underside above the floor, the quantity the bottom range sensor and Position `z` estimate.
- `vx`, `vy`, `vz`: m/s, world frame.
- `roll`, `pitch`, `yaw`: deg; yaw positive left, wrapped to ±180.
- `battery_v`: V, the true terminal voltage under load. `soc`: true state of charge, 0..1.

The drone reports only a battery percentage. The firmware reads its open-circuit-voltage curve backwards at the loaded voltage (`sim-core/src/battery.rs`). A voltage compared against a real session therefore has to come from the percentage mapped back through the profile's curve; see `docs/fitting.md`.

## session.json

`SessionMeta` in `crates/calibration/src/session.rs`, pretty-printed, `"format": 1`. The main parts:

- `source`: `"real"` or `"sim"`. A sim session also has `sim` (profile, realism, seed).
- `drone`: the team's name for it (`profiles/<name>.toml`), the battery label, the edition, and the firmware from the Information reply (`[major, minor, build]`), when the recorder could read it. A profile whose firmware differs is flagged (`profile_out::firmware_mismatch`).
- `venue`: the floor (a `profiles/floors.toml` key), lighting (`bright`, `normal`, `dim` or a lux reading), temperature, elevation and humidity. The fit flies the replay in this environment (`calibration::env::environment`).
- `software`: versions by name (codrone_edu, codrone_sim, python, os).
- `routine`: name, format and the sha256 of the routine file flown.
- `phases`: one `PhaseRecord` per phase: times, battery % at its start and end, and how it `ended` (`done`, `estop`, `limit`, `low_battery`, `aborted`, `error`).
- `segments`: one `SegmentRecord` per routine segment that ran. `id` is `<phase>.<segment>` (`routine::segment_id`), `kind` the routine kind (`takeoff`, `land`, `hover`, `speed`, `step`, `move`, `turn`, `truth`, `capture`), `params` the routine's values as flown, and `ok = false` when it was cut short. Fit only `ok` segments.
- `truth`: one `TruthRecord` per measured landing. `segment` is the move segment. `commanded_cm` is where the phase's moves should have put the drone, measured from the takeoff mark (x forward, y left, z up, cm). For the 200 cm phases, which move 100 cm the other way first, this is the net 100 cm. `estimated_cm` is the drone's own Position at the landing. `measured_cm` is the tape measurement from the takeoff mark (x, y, cm).
- `captures`: one `CaptureRecord` per no-fly window: `kind` (`color`, `range`, `controller`), `label`, the window's `t_start`/`t_end`, and the routine segment's `params` unchanged. The telemetry rows inside the window are that capture's data.

## Text rules

These are what make a saved folder byte-stable. The Rust writer follows them and so does the Python recorder.

- UTF-8, LF line ends, no byte order mark. The reader also accepts CRLF.
- CSV quoting as in RFC 4180: a cell is quoted only when it holds a comma, a double quote or a line break, and quotes inside are doubled.
- Times (`t`, `t_ask`): `%.6f` with trailing zeros and a trailing dot removed (`0.5`, `3`, `1.000001`). An empty `t_ask` means unasked.
- Integer wire fields: plain integers (`-12`).
- Float wire fields (f32 on the wire): the shortest decimal that reads back as the same f32, written as Python's `repr()` of that number. So `0.76`, not `0.7599999904632568`; integral values keep `.0` (`101325.0`); very small or large values use exponents (`1e-05`). `session::f32_value` gives the same number in Rust.
- truth.csv values: Python `repr()` of the value, which synth keeps to 6 decimals.
- Empty cells are missing values (NaN in the reader).
- `session.json`: JSON with 2-space indentation and a final newline (`json.dumps(meta, indent=2, ensure_ascii=False)` in Python). Key order does not matter to the reader.

In pandas, `pd.read_csv("position.csv")` gives float columns with NaN for an empty `t_ask`. To decode a command, `bytes.fromhex(row.payload)`.

## Round trip and malformed input

- `Session::save` followed by `Session::load` gives an equal `Session`. Times are rounded to the microsecond when they are written, so build in-memory sessions with `session::round_t` times when exact equality matters.
- Loading a folder and saving it again gives byte-identical CSV and JSON files for any folder written by the Rust writer, and for recorder folders that follow the text rules. A folder from another writer is rewritten in the canonical form above.
- Saving removes the telemetry tables and the `truth.csv` that the session no longer has. Other files are untouched.
- The reader refuses, naming the file and line: a missing `session.json`, `commands.csv` or `events.csv`; a header that differs from the pinned columns; a row with too few or too many cells; a cell that isn't a number; bad hex; an unknown `data_type` or device; an unterminated quote. A `session.json` with a newer `format` fails with `LogError::Format(n)` before its contents are parsed.

## The routine

`assets/calibration/routine.json` (`calibration::routine::Routine`) is what both the recorder and the synthesizer fly. It has 42 phases. Each flight phase is one flight from takeoff to landing with its own go, and the no-fly phases are capture blocks.

| Phases | Content |
| --- | --- |
| `capture-color` | 9 surfaces, 10 s each: the red and blue pad rings and bullseyes, the programming mat, green, blue and yellow track, the venue floor |
| `capture-range-front` | front sensor at 20, 50, 100, 150, 200 cm from a wall, a gate post and the netting, 5 s each, drone held at least 30 cm above the floor |
| `capture-range-bottom` | bottom sensor at the same heights above the floor, 5 s each |
| `capture-controller` | sticks centred, full travel per axis, three taps of every button (drone off) |
| `hover` | takeoff, 20 s hover, land |
| `takeoff-land-1` to `-3` | takeoff, 3 s hover, land |
| `steps-s<level>-<axis>` | 12 phases: pitch, roll, yaw and throttle pulses at speed levels 1, 2 and 3 |
| `move-<direction>-<distance>[-n]` | 20 phases: 50, 100 (three times) and 200 cm forward, backward, left and right, each followed by a truth measurement |
| `turns` | 90, 180 and 360 degrees left, then right |
| `battery` | hover until State.battery reads 35 % (at most 8 minutes) |

Every flight phase sets its speed level right after takeoff, so a replay doesn't depend on what an earlier phase left behind.

### What a segment sends

The recorder and the synthesizer send the same packets, so a sim session looks like a real one. The recorder keeps at least 6 ms between any two packets, and the poller's requests go between the commands.

| Kind | On the wire |
| --- | --- |
| `takeoff` | `drone.takeoff()`: three zero Controls 10 ms apart, TakeOff, then State requests and TakeOff resends until the state reads TakeOff (at most 4 s), then 4 s of waiting |
| `land` | `drone.land()`: three zero Controls, two Position requests and one Motion request, then a zero Control and Landing, resent until the state reads Landing (at most 4 s), then 4 s |
| `speed` | `drone.speed_change(level)`: one Command ControlSpeed |
| `hover` | `Control(0,0,0,0)` every 50 ms for `duration_s`, or until State.battery ≤ `until_battery` |
| `step` | Control with that one axis at `amount` every 50 ms for `duration_s`, three zero Controls about 6 ms apart, then zero Controls every 50 ms for `rest_s` |
| `move` | `move_forward(distance, "cm", speed)` and friends: ControlPosition, then State requests and resends every 0.1 s until the state reads Moving, then distance / speed + 1 s; then `rest_s` of zero Controls every 50 ms |
| `turn` | `drone.turn_left(degrees)` for positive (left) degrees, `drone.turn_right(-degrees)` for negative: the library's turn loop (Motion request, yaw Control, 5 ms; timeout 3 s, 6 s above 180°), then `rest_s` of zero Controls |
| `truth` | nothing is sent; the person measures the landing point from the takeoff mark |
| `capture` | requests for that kind only (CardColor or Range), or the controller's pushed Joystick and Button in link mode |

`turn_degree()` is not used. It turns to an absolute heading in [-180, 180) from the takeoff heading, so it cannot do a 360° turn and two 90° turns in one flight would go nowhere.

### Hard limits

`Routine::check` refuses a routine file that breaks any of these. The numbers are named constants in `routine.rs`; the drone's speeds come from the default profile.

- A flight phase starts with `takeoff`, has exactly one `takeoff` and one `land`, and only `truth` segments may follow the `land`. Captures are only allowed in no-fly phases, and no-fly phases hold nothing else.
- `min_battery` is at least 40 % on every flight phase. No hover runs below 35 %, the owner's floor.
- Every pulse is followed by a rest of at least 2.5 s, so the coast and settle are recorded.
- The predicted path stays within 1.0 m of the phase's start point in x and in y, and between 0.4 and 2.0 m high.
- The first throttle pulse of a phase stays in that height window with either throttle stick sign (see below).

The prediction (`Phase::predict`) is deliberately crude. A pulse moves at its full speed for its length plus a 0.5 s coast: 2.5 m/s (published top speed) × the speed level's share (30, 70, 100 %, published) × |amount| / 100. Throttle uses the 1.0 m/s top climb speed (assumed in the profile) the same way, starting from the 0.75 m takeoff height. A yaw pulse turns the heading by the 180°/s top yaw rate (assumed), and later pulses are rotated with it. A move goes exactly its distance. Steps before a `speed` segment count at S3. The prediction runs pulse by pulse, so positions add up across a phase.

### Pulses changed by the limits

With that prediction several of the spec's pulses (0.5 s and 1.5 s at 25, 50 and 100 %) would go further than 1 m. The routine keeps as many as it can:

- **Order instead of shortening.** Signs still alternate, but the order is chosen so the drone starts a long pulse from the far side of the mark. At S1 the 1.5 m pulse (100 % for 1.5 s) is flown from 0.75 m behind the mark, so every S1 pulse is kept.
- **S2 pitch and roll:** 100 % for 1.5 s is dropped (predicted 3.5 m, more than the 2 m between the two limits). 50 % for 1.5 s and 100 % for 0.5 s (1.75 m each) are flown from 0.875 m behind the mark. Rests are 3.0 s.
- **S3 pitch and roll:** both 100 % pulses are dropped (2.5 m even at 0.5 s). 50 % for 1.5 s is shortened to 0.7 s (1.5 m). Rests are 3.0 s.
- **Throttle:** 100 % for 1.5 s is shortened to 1.2 s at S2 and 0.7 s at S3, so the predicted climb stays under 2.0 m.
- Yaw pulses are not limited.

The 200 cm moves first move 100 cm the opposite way (segment `pre`), so the drone never goes more than 1 m from the mark; they land about 100 cm from it. Each phase's `instructions` say this.

The prediction overestimates (the drone accelerates and brakes rather than jumping to speed), so the real excursions should be smaller. Once real step data exists, the limit or the prediction can be revisited and the dropped pulses brought back.

The stick signs matter differently. A reversed pitch, roll or yaw sign mirrors the path, which still stays inside the limits. A reversed throttle sign does not: the pulses are ordered up first, because there is 1.25 m of room above the takeoff height and only 0.35 m below it. The throttle sign has never been checked on the real drone (`firmware.throttle_stick_sign` is assumed), so `Routine::check` requires the first throttle pulse of a phase to be small enough for either sign (the bundled phases start with +25 % for 0.5 s), and the instructions tell the person to land with Ctrl+C if the drone goes down instead.

## Sim sessions

`calibration::synth::synthesize(&Profile, &Routine, &SynthOptions)` flies the routine in sim-core and returns the session a recorder would have written. The fit's recovery test and the fidelity CI use it. The command line is `codrone-sim-calibrate synth`.

They differ from real sessions in these ways:

- `source` is `"sim"`, `sim` names the profile, realism and seed, and `truth.csv` exists. `routine.sha256` is empty because synth works from the parsed routine, not the file.
- Each flight phase is flown in a fresh `Sim` on the takeoff mark, on one session clock with `phase_gap_s` (30 s) between phases. The recorder polls for 1 s before the first segment.
- The battery's charge carries over from phase to phase. A phase starts on a fresh battery (`start_battery`) when the carried one is below its `min_battery`; a `note` event says so. The battery phase always starts fresh.
- The radio is the emulator's measured link (`device_emulator::link::RadioLink`): a 6.5 ms round trip, ±0.5 ms jitter and 1 in 8 replies lost in Realistic mode, and commands reaching the firmware half a round trip after they are sent. Replies are built by `device_emulator::replies` halfway through the round trip, as the emulator does. Times sit on the sim's 1 ms grid; reply arrivals include the jitter.
- `measured_cm` is the true landing point plus Gaussian tape noise (`truth_noise_cm`, 1 cm by default), rounded to the mm. `estimated_cm` is the last Position reply.
- The library waits for Moving without a timeout. Synth gives up after 5 s and marks the move `ok = false`.
- Captures are kept simple:
  - Colour: the drone sits landed on a floor colour card of the `class` in the params, or on the bare floor when there is none.
  - Front range: the drone sits on a narrow 0.5 m stand facing a flat wall at the given distance. Wall, gate post and netting all look the same in the sim.
  - Bottom range: the drone sits landed, and the emulator reports 0 mm while the drone is Ready, so these windows read 0. Whether the real drone does the same when held up by hand is one of the things the real captures will show.
  - Controller: Joystick pushes at the profile's push interval, centred (direction byte 0x22), a triangle sweep to ±100 on the named axis for travel windows, and three Down, Press, Up taps with the profile's timing for button windows.

Assumed values used only by synth (constants in `synth.rs`):

| Value | Why |
| --- | --- |
| 1 s of polling before the first segment | the recorder starts its poller before the takeoff |
| 30 s between phases | the person carries the drone back to the mark |
| 5 s limit on waiting for Moving | the library has none; a sim run must end |
| 1 cm tape noise | a landing point measured to the mm on a taped grid, placed by eye |
| 0.5 m stand, 0.13 m wide, for front range windows | the person holds the drone up; the stand only has to keep the beam off the floor |

The full bundled routine (42 phases, about 45 minutes of session) takes about 2 s in a release build and 25 MB on disk.

## Fixtures

- `crates/calibration/tests/fixtures/columns.json`: the column lists. Regenerate it with `CALIBRATION_WRITE_COLUMNS=1 cargo test -p calibration --test format`.
- `crates/calibration/tests/fixtures/sessions/sim-takeoff-land/`: the bundled `takeoff-land-1` phase, Realistic mode, seed 1, about 220 KB.
- `crates/calibration/tests/fixtures/sessions/sim-captures/`: the four capture phases with the windows shortened to 1 s (controller windows to 3 s) to stay small, about 270 KB.

Regenerate both with `CALIBRATION_WRITE_SAMPLES=1 cargo test -p calibration --test synth sample`. The test also checks that they load and save back byte for byte.
