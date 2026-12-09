# Controller input (`controller-io`) and the emulated controller firmware

This document covers how the simulator reads the real CoDrone EDU controller, gamepads and the keyboard (`crates/controller-io`), and how the emulated controller firmware turns those inputs into what the real controller sends the drone (`crates/device-emulator/src/pilot.rs`). It also explains how to run the controller probe and how to set up Linux.

Contents:

- [Data flow](#data-flow)
- [The real controller over USB](#the-real-controller-over-usb)
- [Safety allowlist](#safety-allowlist)
- [Gamepads](#gamepads)
- [Keyboard flight](#keyboard-flight)
- [The emulated controller firmware (pilot path)](#the-emulated-controller-firmware-pilot-path)
- [Running the controller probe](#running-the-controller-probe)
- [Linux setup](#linux-setup)
- [Parameters](#parameters)
- [Tests](#tests)

## Data flow

```text
real controller --usb serial, LINK--> serial thread --.
gamepads        --gilrs-------------> gilrs thread  --+--> sink(PilotInput)  (on the device thread)
keyboard        --app, KeyboardFlight-----------------'          |
                                                                  v
             Emulator::pilot_sender(drone).send(input)  -> emulated controller firmware
             -> Control / flight events / trim / speed / led packets -> radio link (gap rule, delay)
             -> sim-core firmware -> physics
```

Every device produces one stream of `PilotInput { at, source, sticks, buttons, connected }`:

- `at` is the moment the sample was read.
- Sticks are `-100..=100` with the Joystick packet's signs: x positive right, y positive up.
- `buttons` is the controller's Button bitmask (L1 `0x0001`, L2 `0x0002`, R1 `0x0004`, R2 `0x0008`, H `0x0010`, Up `0x0040`, Left `0x0080`, Right `0x0100`, Down `0x0200`, S `0x0400`, P `0x0800`; measured, `docs/hardware-notes.md`). `0x0020` was never seen.
- `connected = false` is sent once when a device goes away; its sticks and buttons are neutral.

`InputHub::start(config, sink)` owns the device threads. The sink is called on the device's own thread, so the app can hand a sample to `PilotSender::send` with no frame delay. `PilotSender::send` runs the controller firmware on the calling thread, so a button gesture reaches the radio link within the same call. `InputHub::devices()` returns a `DeviceStatus` per device for the controller panel. `stop()` (or dropping the hub) ends the threads and restores remote-control mode.

## The real controller over USB

The behaviour mirrors `tools/hw_spike.py` and the measurements in `docs/hardware-notes.md` (drone off, controller firmware 25.2.1).

| Step | What `controller-io` does | Source |
| --- | --- | --- |
| Find | Every serial port whose USB vendor ID is 1155 (`0x0483`), the check `codrone_edu` makes. Opened at 57600 baud. | `codrone_edu` `_open_desktop` |
| LINK | Sends `Command ModeController 0x80` to the controller (`0x20`) and repeats it every 0.5 s until the Ack or the joystick push stream shows up. `DeviceStatus.link_mode` becomes `Some(true)`. | measured: Ack, then pushes at about 25 Hz |
| Sticks | Requests `Joystick` from the controller every 2 ms and also takes the pushed Joystick packets. Every sample becomes a `PilotInput`. | measured: 0.3 ms replies, 30/30 answered at 2 ms gaps |
| Buttons | Button events (Down, Press after 40 ms, Press every 80 ms, Up) become a held mask, with one `PilotInput` per event. A tap therefore always yields at least one sample with its bit set. A held bit with no Press for 0.3 s is released, in case an Up was missed. | measured: buttons only in LINK |
| Firmware | `Information` requests to the controller until it answers; the version is shown. | measured |
| Round trip | Median Joystick request-to-reply time over the last second. | — |
| Drone warning | An `Information` request addressed to the drone (`0x10`) every second. With the drone off nothing answers, so any frame from `0x10` sets `drone_detected`, and the app shows a danger banner. | measured: drone-addressed requests got no replies of their own with the drone off |
| Mode button | If no pushed Joystick or Button arrives for 0.5 s while in LINK, `link_mode` becomes `Some(false)` and LINK is requested again. | measured: a Mode press leaves LINK, and the push stream is LINK-only |
| Hot plug | The port list is scanned every second. Unplugging produces one `PilotInput` with `connected = false`; replugging opens the port and switches to LINK again. | — |
| Exit | `ModeController 0x10` is sent 3 times, 6 ms apart, on `stop()`, on drop, and while unwinding from a panic (in the sink, for example). | — |

Joystick replies and pushes can't be told apart byte for byte. A Joystick that arrives while a request is outstanding counts as its reply, and one that arrives with nothing outstanding counts as a push. At a 2 ms poll and 0.3 ms replies, pushes are still seen several times a second, which is enough for the LINK check.

The code is split so it can be tested without hardware:

- `session::Session` is a pure state machine on injected times: `step(now)` returns the packets to send and `on_bytes(now, bytes)` returns the samples.
- `session::drive` runs a session over any `transport::Transport` and does the restore.
- `serial` (feature `serial`) provides the serialport transport, discovery and the hot-plug scanner.

## Safety allowlist

The simulator never sends flight commands to the physical controller (spec, "Physical controller", Safety). All output goes through one encoder, `controller_io::safe`:

- `SafePacket` is a closed enum: `ModeLink`, `ModeRemoteControl`, `Request(Joystick | Information | State | Address | CpuId)`, `DroneProbe` (an `Information` request to the drone, a read only), `Backlight`, `DisplayClear`, `DisplayText`, `Buzzer`, `Vibrate` and `Led` (controller LED modes `0x20..0x29` only).
- `safe::encode` is the only function that turns anything into frames for the controller. `safe::check` inspects every finished frame again: the addressee, the data type, the command type and option, and the requested data type. `transport::SafeWriter` refuses any frame that fails the check, and it is the only writer the controller code has.
- The test `no_flight_packet_of_any_kind_can_leave` runs every data type (with every payload size from 0 to 40 bytes), every command type with every option, and Control, flight events, Stop, ControlSpeed, Trim, Motor, MotorSingle and ControlPosition (to both the controller and the drone) through the check. Only the allowlist passes.
- The fake-controller test `every_frame_that_reaches_the_controller_is_on_the_allowlist` records every frame a full session writes (LINK, polling, buttons, a Mode-button toggle, a powered drone, stop) and finds only mode switches and requests.

Keep the real drone switched off while the controller is connected to the simulator. If it is on, the app shows the danger banner and the probe prints a warning on every line.

## Gamepads

Feature `gamepad`. `gilrs` runs on its own thread with its default filters off, so values are raw. One `PilotInput` is produced per change.

**Default layout (mirrors Mode 2).** This is remappable through `GamepadMapping`, which is serde and takes defaults for missing fields.

| Gamepad (gilrs name) | Controller input |
| --- | --- |
| Left stick | Left stick: throttle (y), yaw (x) |
| Right stick | Right stick: pitch (y), roll (x) |
| LeftTrigger (LB / L1) | L1 |
| RightTrigger (RB / R1) | R1 |
| LeftTrigger2 (LT / L2), past 50 % travel | L2 |
| RightTrigger2 (RT / R2), past 50 % travel | R2 |
| D-pad (buttons, or a d-pad axis on some pads) | Up, Down, Left, Right (trim) |
| Select / Back / Share | H |
| Start / Options | P |
| North (Y / triangle) | S |
| South, East, West, Mode, thumb clicks | nothing by default |

**Stick processing.** Sticks are linear to `-100..100`, as on the real controller, whose raw report is linear with an exact 0 at centre and no deadzone (measured). No expo or smoothing is added. The one difference is `gamepad.deadzone` (8 %). This is a **simulator addition**: gamepad sticks rest slightly off centre, so values inside the deadzone read 0 and the rest is rescaled so full travel still gives 100. A mapping can override it with `deadzone = 0.0`.

Example mapping in TOML (only the fields that differ are needed):

```toml
deadzone = 0.05
left_y = { axis = "LeftStickY", invert = false }
buttons = [
  { pad = "LeftTrigger", button = "L1" },
  { pad = "RightTrigger", button = "R1" },
  { pad = "South", button = "H" },
]
```

## Keyboard flight

The keyboard is the last resort, and its input is ramped. `KeyboardFlight::update(&KeyboardState, dt)` moves each axis toward full deflection at `keyboard.ramp_rate` (250 per second, so 0 to 100 takes 0.4 s) while its key is held. A released key, or the opposite key, springs the axis back at `keyboard.return_rate` (500 per second). Both rates are assumed. The app owns the key bindings, maps them onto `KeyboardState`, and sends the result as a `PilotInput` from `InputSource::Keyboard`.

## The emulated controller firmware (pilot path)

`PilotSender::send` feeds the drone's emulated controller. In the remote-control state, its firmware sends the drone what the real controller would. The packets go through the same radio link as a script's packets (close-packet rule, command delay), so a pilot and a script compete for the radio as they would on hardware.

Sources are the CoDrone EDU User Manual v3.0 (`https://docs.robolink.com/files/co-drone-edu-manual-v-3-0.pdf`; printed page numbers), `docs/hardware-notes.md`, or *assumed*. Every assumed row is in `docs/hw-check-5.md`. Values are in `profiles/cde-default.toml` `[pilot]`.

| Input | What the emulated controller sends | Source |
| --- | --- | --- |
| Left stick up/down | Control throttle = left y | manual p.10–11, p.16 (Mode 2 default) |
| Left stick left/right | Control yaw = −left x (`pilot.yaw_sign`) | manual p.10–11, p.16; the sign flip is assumed (the library says + yaw turns left) |
| Right stick up/down | Control pitch = right y | manual p.10–11, p.16 |
| Right stick left/right | Control roll = right x | manual p.10–11, p.16 |
| Sticks off centre | Control every 20 ms; after the sticks centre, 3 centred packets, then quiet | assumed (`pilot.control_interval`, `pilot.neutral_repeats`) |
| L1 press (released before 1 s) | Command ControlSpeed, S1 → S2 → S3 → S1 (30/70/100 %) | manual p.10–11, p.17; the 1 s press/hold limit is assumed |
| L1 held 3 s | FlightEvent TakeOff when landed, Landing when flying, at the 3 s mark | manual p.15 (fires while held: assumed) |
| L1 held + left stick pulled down | Command Stop (motors off), at once | manual p.16 (packet type assumed: the one `emergency_stop()` sends) |
| Both sticks down and toward the middle, then left stick up within 2 s | FlightEvent TakeOff | manual p.16; the window and "takeoff event" are assumed (the real drone starts its motors at the pose; not emulated) |
| D-pad up / down | Trim pitch +1 / −1 | manual p.17 ("drifting back? press up"); step assumed (`pilot.trim_step`) |
| D-pad left / right | Trim roll −1 / +1 | manual p.17; step assumed |
| R1 press | LightModeColor BodyHold, next colour of `pilot.led_colors` | manual p.10–11, p.15; colours and mode assumed |
| R1 held 1 s, then right stick | FlightEvent Flip in that direction (front, back, left, right); right stick pitch and roll are not flown while R1 is held | manual p.10–11; hold time and stick hold-off assumed |
| H press | Controller backlight on/off (no radio packet) | manual p.10–11, p.22–23 |
| H held 1 s in flight | FlightEvent Return (sim-core logs "return home is not emulated") | manual p.10–11; hold time assumed |
| S press / hold | Previous screen / settings menu: notice only | manual p.10–11 (the button is identified by elimination: P is the pair button on p.14) |
| P press / hold 3 s | Next screen / pairing: notice only | manual p.10–11, p.14 |
| L2, R2 | Nothing (notice) | not in the manual; hardware check 5 |
| Any input while the emulated controller is in LINK | Nothing goes to the drone. Sticks show in the virtual controller's Joystick replies and pushes, and button presses are pushed to the script as Button events. | manual p.22–23 (in LINK the drone doesn't respond to the buttons or joysticks); buttons only in LINK is measured |
| Device lost (`connected = false`) | Sticks centred (3 centred packets), held buttons released, `PilotStatus.lost_signal` until the next connected sample | assumed; the real drone's lost-signal behaviour is hardware check 10 |

Every event packet (takeoff, land, stop, flip, speed, trim, LED, return) is sent once at once and repeated on the next 2 controller ticks (`pilot.event_repeats`). This means one copy lost to the close-packet rule doesn't lose the action. Each of these packets carries an absolute value, so a repeat changes nothing. The repeat is assumed.

**A script and a pilot at the same time.** `codrone_edu` on the desktop never switches the controller to LINK, and scripts work with the controller in the remote-control state. The emulated controller therefore stays quiet while the sticks are centred and no button is used. A connected script flies undisturbed until the pilot touches the sticks. From then on both reach the drone through the same radio link, and the drone obeys the latest packet (the gap rule can drop either one). If a script switches the emulated controller to LINK, the pilot no longer flies; the script reads the pilot's sticks and buttons instead. All of this is assumed and listed in `docs/hw-check-5.md`.

**What the app reads:** `Emulator::pilot_status(drone)` returns `speed_level` (the drone's S1–S3), `trim` (the drone's roll and pitch trim), `gesture` (for example "L1 held 1.2 / 3.0 s"), `last_action` (for example "takeoff (L1 hold)"), `source`, `inputs_per_s`, `lost_signal`, plus `sticks`, `buttons`, `link_mode`, `transmitting` and `input_to_radio_ms` (from `PilotInput.at` to the first packet it caused). The controller's own screens (S1, battery, signal) are not emulated; `controller_screen` only shows what scripts draw.

## Running the controller probe

The probe checks the real controller with the simulator's own controller code. It needs the controller plugged in by USB and **the drone switched off**.

```text
cargo run -p controller-io --example controller-probe
cargo run -p controller-io --example controller-probe -- --port /dev/ttyACM0 --seconds 60
```

It prints the port and USB ID, the controller firmware, then a line twice a second with:

- the LINK state;
- live sticks and held buttons;
- samples per second (about 500 expected);
- the joystick round trip (about 0.3 ms expected);
- a warning if a drone answers.

Move each stick to its corners and press every button once. Quit with Enter, `q` or Ctrl+C, then paste the summary it prints (sample count, min and max per axis, buttons pressed, firmware, LINK, round trip, drone detected) into `docs/hardware-notes.md`.

**Restoring remote-control mode.** On exit the probe always sends `ModeController 0x10` (3 times), so the controller screen leaves "Link". Ctrl+C can't be caught in Rust without unsafe code, which this workspace denies. The probe therefore runs its work in a child process in its own process group. Ctrl+C ends only the parent; the child sees its input close, restores `0x10` and prints the summary. With `--no-guard`, everything runs in one process and Ctrl+C skips the restore. If the controller is ever left in LINK, press its Mode button once (manual p.10–11) or run the probe again and quit with Enter.

If no port is found, the probe rescans every second. If the port can't be opened, it prints the error with a hint about permissions (see below).

## Linux setup

1. Plug the controller in (USB powers it). `lsusb` should show `0483:5740 STMicroelectronics Virtual COM Port`, and `ls -l /dev/serial/by-id/` a `/dev/ttyACM*` device.
2. Give your user access, either:
   - with the project's udev rule (recommended; it also stops ModemManager from probing the port and garbling the first packets):

     ```text
     sudo cp packaging/linux/99-codrone-edu.rules /etc/udev/rules.d/
     sudo udevadm control --reload-rules && sudo udevadm trigger
     ```

     then unplug and replug the controller; or
   - by joining the `dialout` group: `sudo usermod -aG dialout $USER`, then log out and back in.
3. If ModemManager is installed, `journalctl -u ModemManager` should show nothing for the controller after the rule is installed.
4. Building `controller-io` with its default features needs `pkg-config` and `libudev-dev` (serialport and gilrs use libudev). The headless emulator uses the crate without default features and needs neither.

On Windows the controller appears as a COM port with no extra driver (to be confirmed on a Windows PC before the first Windows release); discovery is by vendor ID there too.

## Parameters

- `crates/controller-io/data/inputs.toml`: serial timing (poll interval, LINK retry, push timeout, drone probe, restore repeats, rescan), gamepad deadzone and trigger threshold, keyboard ramp rates. Every value is `{value, unit, source, note}`.
- `profiles/cde-default.toml` `[pilot]`: the emulated controller firmware (control interval, repeats, hold times, quick-takeoff window, trim step, yaw sign, LED colours).
- `profiles/cde-default.toml` `[controller]`: measured button timing, push interval and the stick direction edges that the gestures use (an axis at ±51 or beyond counts as pushed).

## Tests

- `cargo test -p controller-io`:
  - the allowlist;
  - the session state machine on injected times;
  - `drive` against a strict fake controller (`src/fake.rs`): LINK handshake, firmware, sample rate, button press and tap, buttons only in LINK, Mode-button toggle, a powered drone, unplug, restore on stop and on a panic in the sink;
  - gamepad mapping and stick processing;
  - keyboard ramps;
  - the data file loader.
- `cargo test -p device-emulator`:
  - `pilot.rs` unit tests for every mapping row;
  - `tests/pilot.rs` end to end: L1 hold takeoff, stick flight through the link, e-stop, LINK hand-over to a script, Button pass-through, lost signal, the runtime API.
- The real serial path was also run against a fake controller on a pty (`controller-probe --port /dev/pts/N`): LINK, about 500 samples/s, firmware, an L1 press, and the restore (including after the parent was killed). Nothing in this document has been run against the real controller yet; that is what the probe is for.
