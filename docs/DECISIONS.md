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

## System packages for later milestones (Linux)

From M3 on, the machine that builds the app needs (Debian/Ubuntu names):

```bash
sudo apt install pkg-config libudev-dev libasound2-dev libwayland-dev libxkbcommon-dev \
    libvulkan-dev mesa-vulkan-drivers vulkan-tools python3-venv
```
