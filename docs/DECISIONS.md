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

## System packages for later milestones (Linux)

From M3 on, the machine that builds the app needs (Debian/Ubuntu names):

```bash
sudo apt install pkg-config libudev-dev libasound2-dev libwayland-dev libxkbcommon-dev \
    libvulkan-dev mesa-vulkan-drivers vulkan-tools python3-venv
```
