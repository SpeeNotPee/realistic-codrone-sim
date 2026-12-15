# Recording calibration sessions (`codrone-sim record`)

`codrone-sim record` flies the calibration routine (`assets/calibration/routine.json`) and writes everything that goes over the link into a session folder. The fitting tools (`docs/calibration.md`) turn those folders into a drone profile.

It runs on the real drone through the controller on USB, or with `--sim` on the simulator. Both use the unmodified `codrone_edu` library, and both write the same folder format (`docs/log-format.md`).

The owner's first real session is a separate, step-by-step document: `docs/hw-check-6.md`.

**Status:** none of this has flown the real drone yet. It is tested against a fake drone that runs inside the real `codrone_edu` library, and against the headless simulator. The rows in `docs/hw-check-6.md` are the hardware check.

## Requirements

- Python 3.9 or newer, with `pyserial` and `codrone-edu` (tested with 2.10 and 2.11).
- The codrone-sim Python package: `pip install ./python` from the repository.
- For real sessions: the CoDrone EDU controller on USB, paired with the drone, and a normal terminal window. An IDE output pane or a pipe is not enough, because the go is typed and Space is read as a single key.
- For `--sim`: the simulator running (the app or `codrone-sim-headless`), the same way `codrone-sim run` needs it.

## Real drone or simulator

Without `--sim`, the recorder talks to the real controller. With `--sim`, it talks to the simulator through the codrone-sim hook. **It never falls back from one to the other.** A mistake there could fly the real drone while someone believes they are in the simulator (SPEC, anti-goals).

Real mode refuses to start when any of these is true:

- the codrone-sim simulator hook is active in the process;
- `codrone-sim enable` is on in this Python environment, or its hook is armed (run `codrone-sim disable`, or use a separate environment for recording);
- the process was started by `codrone-sim run`;
- `--yes` was given (every real flight needs the typed go);
- `fly` or `pilot` is not running in a terminal;
- no controller (USB vendor 0483) is plugged in, or more than one is and `--port` doesn't pick one, or `--port` names a simulator port or a device that is not a controller.

After pairing, it checks that the port really is a serial port and not the simulator's.

`--sim` refuses to start when no simulator is running or its control port doesn't answer. It also checks after pairing that the link really is the simulator's.

A session folder is either real or sim (`source` in `session.json`). `--session` refuses to add a sim recording to a real session and the other way round.

## Commands

```text
codrone-sim record check   [--sim]                           read-only check, no motion
codrone-sim record capture --phase ID [--phase ID] [--sim]   no-fly captures
codrone-sim record fly     --phase ID [--phase ID] [--sim]   flight phases, one go each
codrone-sim record pilot   --seconds N [--sim] [--no-link]   fly with the controller, through the PC
codrone-sim record list    [--out DIR]                       the sessions in the sessions folder
```

`codrone-sim record <command> --help` lists every option.

### check

`check` pairs and prints the drone's and the controller's firmware and model, the battery and the flight state. It then asks for every telemetry kind three times and shows which ones are live, meaning three replies with new timestamps. Nothing is recorded.

It sends only requests and the settings that the library's `pair()` sends itself: speed level, position control mode, headless off and one centred stick. A no-motion allowlist refuses everything else before it reaches the wire. The exit code is 0 when the drone's State is live, and 4 otherwise.

### capture

`capture` records the routine's no-fly phases: `capture-color`, `capture-range-front`, `capture-range-bottom` and `capture-controller`.

For each window the recorder prints the prompt from the routine (where to hold the drone, which surface, which button) and waits for Enter. Then it records for the window's `duration_s`:

- colour windows ask for CardColor;
- range windows ask for Range;
- controller windows switch the controller to LINK mode and ask the controller for Joystick, while the controller pushes Joystick and every Button event by itself. The controller goes back to remote-control mode at the end.

At the Enter prompt, `s` skips a window and `q` ends the phase. Captures use the same no-motion allowlist as `check`. The drone does not fly, and it can be off for the controller captures.

### fly

`fly` flies one or more flight phases of the routine. For each run it:

1. prints a banner. Real mode shows **REAL DRONE** with the Space and Ctrl+C keys; `--sim` shows **SIMULATOR**.
2. prints the routine's pre-flight checklist and waits until `yes` is typed.
3. for each phase, refuses to fly when the drone isn't Ready on the ground or the battery is below the phase's `min_battery`. It then prints the phase instructions, the battery and the active limits, and asks for the go: **the phase id typed in full**, for example `hover`. Anything else skips the phase. The go is logged as a `go` event.
4. flies the phase's segments and prints each one as it starts.
5. after a move phase, asks for the measured landing point (see "Ground truth" below).
6. stops after a phase that didn't end normally, so the next phase needs a fresh command and a fresh go.

With `--sim`, `--yes` skips the checklist and the go prompts. The ground truth is then read from the simulator.

### pilot

`pilot` is the pass-through: the person flies with the controller's sticks while the PC reads them and sends them on as Control packets. It measures the extra delay this path adds.

The phase is built in: takeoff, `--seconds` of pass-through, land. It takes the same go as `fly`; the phase id is `pilot`.

- By default the controller is switched to LINK mode first. In LINK the drone ignores the controller's own sticks and buttons (manual p.22–23), so it flies only what the PC sends. That also means the controller's own takeoff, landing and e-stop functions do nothing. Use Space and Ctrl+C on the laptop. `--no-link` leaves the controller in remote-control mode, where the drone hears the sticks twice (directly and through the PC); it is only useful for comparison.
- Every 50 ms the recorder asks the controller for Joystick and sends a Control: roll = right stick x, pitch = right stick y, yaw = −(left stick x), throttle = left stick y. The yaw sign is `pilot.yaw_sign` from the default profile, which is still assumed (hardware check 5, row A11).
- It asks the controller, not the drone as the library's `get_joystick_data()` does: the hardware notes found that the controller answers its own Joystick requests in under 1 ms, and doesn't answer drone-addressed ones itself.
- The delay from the Joystick reply's arrival to the Control's send is logged once a second as a `note` event (`pilot delay ms median … max … n …`). The total goes into the segment's notes.
- When no stick reading arrives for 0.5 s, the sticks are centred and the drone lands.
- The controller is switched back to remote-control mode at the end, also after an emergency stop.

### list

`list` shows the sessions in the sessions folder: drone, firmware, source, phases, and how many segments, truth measurements and captures each has.

### Options for capture, fly and pilot

| Option | Meaning |
| --- | --- |
| `--drone-name NAME` | the team's name for the drone, used in the folder name and in `session.json` |
| `--battery-id ID` | which battery, for example `B2` |
| `--floor KEY` | a `profiles/floors.toml` key, for example `gym_hardwood` |
| `--lighting`, `--lux`, `--temperature`, `--elevation`, `--humidity` | the venue, stored in `session.json` |
| `--notes TEXT` | free text for `session.json` |
| `--out DIR` | the sessions folder (default `<data>/sessions`, see `docs/log-format.md`) |
| `--session DIR` | add to an existing session folder instead of starting a new one |
| `--routine PATH` | another routine file (default: the repository's `assets/calibration/routine.json`, or `$CODRONE_SIM_ROUTINE`) |
| `--port PORT` | real mode: the controller's serial port. `--sim`: a drone TCP port instead of the discovery file |
| `--drone N` | `--sim`: which simulated drone |
| `--yes` | `--sim` only: skip the checklist and the go prompts |

One session per day and drone is the intended use: start it with the first `capture` or `fly`, then add every later command with `--session <that folder>`.

## The safety layer

The rules below apply to every flight, real or simulated. Each one writes an event to `events.csv`, and a segment that was cut short is stored with `ok = false`.

- **Space = emergency stop.** The key is read without Enter (termios cbreak mode on Linux and macOS, msvcrt on Windows) on a background thread. Stop goes out three times, about 6 ms apart, followed by the library's own `emergency_stop()`. After that, nothing that could move the drone leaves the PC for the rest of the run: only Stop, requests, centred sticks, and switching the controller back to remote-control mode. In real mode the recorder refuses to fly when the key can't be watched. The terminal settings are restored when the phase ends, also after an error.
- **Ctrl+C = land now.** During a flight Ctrl+C doesn't stop the program. It ends the current segment within about 0.1 s and lands. A second Ctrl+C only reminds you that Space is the emergency stop. At a prompt, Ctrl+C quits (exit code 130), or skips the ground-truth question.
- **Limits**, on the drone's own telemetry:
  - height (Position z) above 2.0 m;
  - outside the boundary: half the routine area minus 0.3 m from the takeoff mark, that is ±1.2 m for the 3 × 3 m area;
  - front range under 20 cm while flying, counted only with the bottom range above 30 cm, because a low drone sees the floor ahead.

  Any of these ends the segment and lands. They depend on the drone's own estimate, which drifts; they are a backstop, not a fence.
- **Low battery:** below 35 % (the owner's floor) for a full second, the drone lands. Each phase also refuses to start below its `min_battery` (40 % or more).
- **Landing is guaranteed to be tried.** If a takeoff was sent, the phase lands in a `finally`, whatever happened. The landing is the library's (resend until the state reads Landing, then 4 s), followed by a wait of up to 3 s for Ready. Without Ready, it tries once more, and then it e-stops.
- **Takeoff only from Ready.** A phase doesn't take off unless a fresh State says Ready on the ground.
- **Pre-flight checklist and one typed go per flight**, as described under `fly`.

## What gets recorded

The recorder wraps one `codrone_edu` `Drone` object and changes two things:

- its `transfer` function, so every packet the library sends goes through one lock, at least 6 ms after the previous one (the drone drops a packet that follows another within 5 ms, `docs/hardware-notes.md`), and is logged in `commands.csv` as it leaves;
- its receive handler, so every telemetry reply is logged in `<kind>.csv` with its arrival time and the time of the request it answers.

The bytes on the wire are the library's own.

While flying, a poller asks for State, Position, Attitude, Motion, Range, Altitude and RawFlow in turn, one request at a time. It waits up to 30 ms for each reply (replies take about 6.5 ms, and about 1 in 8 never comes). That gives about 10 rows a second per kind. Flight commands take turns with the requests under the same lock.

Rows are written as they arrive, and `session.json` is rewritten after every segment, so a crash keeps everything up to that moment. `session.json` gets:

- the drone and controller firmware and the drone's model number (from their Information replies);
- the venue options;
- the software versions (codrone-sim, codrone_edu, pyserial, Python, OS);
- the routine's name and sha256;
- the phase, segment, truth and capture records.

The format is in `docs/log-format.md`. The CSV text follows the same rules as the Rust writer, and the tests check that every cell of the Rust-written sample sessions is printed identically by the recorder.

## What a segment sends

The recorder rebuilds the library's blocking calls (`takeoff()`, `land()`, `move_forward()` …, `turn_left()` …) from the library's own send functions, with the same packets and waits. Those calls sleep for seconds and wait in loops that nothing can interrupt. The rebuilt versions check for Space, Ctrl+C and the limits at least every 50 ms. `docs/log-format.md`, "What a segment sends", has the full table. The differences from the library are:

- **takeoff:** refused unless the drone is Ready.
- **land:** after the library's landing, waits for Ready, tries a second time, then e-stops (see above).
- **move:** the library resends the move every 0.1 s until the state reads Moving, and never gives up. Every copy that arrives is flown, so a lost State reply could double a move. The recorder resends only after two answered State replies without Moving, sends at most 3 copies, and gives up (and lands) after 3 s.
- **turn:** the library's loop (P = 10 on Motion's yaw angle, 5–100 % yaw stick, 3 s timeout, 6 s above 180°). Positive degrees use `turn_left`, negative ones `turn_right`. If no Motion reply arrives for 0.5 s, the sticks are centred and the drone lands.

## Ground truth

After a move phase has landed, the recorder prints the commanded displacement and the drone's own estimate, then asks for the measured landing point. Measure it from the takeoff mark: x along the takeoff heading (forward), y to the left, both in cm.

- Type the two numbers, for example `98 -3` or `98, -3`.
- `skip`, an empty line or Ctrl+C stores no measurement.

The answer goes into `truth` in `session.json` with the commanded and estimated values, and a `truth` event is logged.

With `--sim --yes`, the true landing point comes from the simulator's control port instead.

## Exit codes

| Code | Meaning |
| --- | --- |
| 0 | done |
| 1 | a phase ended early (e-stop, limit, low battery, Ctrl+C, error) or was skipped, or the checklist was not confirmed |
| 2 | bad command line, bad routine file, or a phase of the wrong kind for the command |
| 3 | `--sim`: no simulator answers |
| 4 | the drone does not answer |
| 5 | refused for safety (the real-mode rules above) |
| 130 | Ctrl+C at a prompt; nothing flew after it |

## Tests

- `python/tests/test_record_*.py` run the real `codrone_edu` `Drone`, with only its serial port replaced by a fake drone and controller (`python/tests/fake_recorder_drone.py`). The fake drops packets sent closer than 4 ms apart, answers after 6.5 ms, and models takeoff, landing, moves, sticks and the e-stop.
  - The tests cover each safety rule (every one also fails against a mutant that removes the rule), the real-mode refusals, the typed go, `--sim` through the real hook, the session files, and the routine checks.
  - No test opens a serial port.
- `tests/conformance/test_record.py` runs `codrone-sim record fly --sim --yes` as a separate process against `codrone-sim-headless`. It flies `hover`, a step phase and a move phase, and presses Ctrl+C in the middle of a hover. It checks the folder against `columns.json` and the packet sizes, and confirms the flight state went Flight then Ready.
  - When `codrone-sim-calibrate` is built next to the headless binary (or named in `$CODRONE_SIM_CALIBRATE`), it also checks that the Rust side loads the folder.
