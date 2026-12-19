# Realistic CoDrone Sim

A desktop flight simulator for the Robolink CoDrone EDU, built for REC Foundation Aerial Drone Competition practice. It flies like the real drone, takes input from the real CoDrone EDU controller, and runs unmodified `codrone_edu` Python scripts.

**Status:** milestones M0 to M5 are done; M6 (calibration) has its software and calibration by hand; M7 (alliance, replays, batch testing) was skipped; M8 (installers and handoff) is in progress. See `docs/PROGRESS.md`.

## What it does

- **Pilots** fly with the real controller over USB (in LINK mode, every stick and button as on the drone), a gamepad or the keyboard, from the pilot station's point of view.
- **Coders** run their competition scripts, written with Robolink's `codrone_edu` library, without changing a line: `codrone-sim run my_script.py`.
- Free flight, ten practice drills, and the Mission 2027: Fast Track fields (solo piloting, solo autonomous, alliance) with the official scoring, a match timer and personal bests.
- An Ideal mode, and a Realistic mode with drift, battery fade and environment controls: temperature, humidity, elevation, drafts, lighting, floor surface, radio link, battery health and drone condition.
- Drone profiles (including calibrating your own drone by hand) and a course editor.
- Windows 10 and 11, and Linux (Ubuntu 22.04 and 24.04 as reference). Works offline.

## Using it

Read the **[user guide](docs/user-guide.md)**: installing on Windows and Ubuntu, the Python setup, flying, scripts and troubleshooting. The installers (Windows setup, `.deb`, AppImage) are on the [Releases page](https://github.com/SpeeNotPee/realistic-codrone-sim/releases).

## Building from source (Linux)

```bash
# system packages (Debian/Ubuntu names)
sudo apt install pkg-config libudev-dev libasound2-dev libwayland-dev libxkbcommon-dev \
    libvulkan-dev mesa-vulkan-drivers vulkan-tools python3-venv

# rust: rustup picks up the pinned toolchain from rust-toolchain.toml
cargo run --release -p app          # the desktop app
cargo test --workspace

# python: a virtual environment (recent Ubuntu blocks system pip installs)
python3 -m venv .venv
.venv/bin/pip install -e "./python[test]" codrone-edu==2.11
.venv/bin/pytest -q python/tests
```

Building the installers is described in `docs/packaging.md`.

## Layout

- `crates/sim-core`: headless simulation (dynamics, firmware emulation, sensors, environment)
- `crates/cde-protocol`: CoDrone packet framing, CRC16, packet types
- `crates/device-emulator`: virtual controller and drone that answer `codrone_edu` over TCP (`codrone-sim-headless`)
- `crates/controller-io`: physical controller (USB serial), gamepads, keyboard
- `crates/courses`: course files, validation, scoring
- `crates/calibration`: flight logs, replay, parameter fitting (`codrone-sim-calibrate`)
- `crates/app`: the Bevy desktop app (`realistic-codrone-sim`)
- `python/`: the `codrone-sim` Python package (script bridge, recorder, CLI)
- `assets/`, `profiles/`: courses, presets, scenes and drone profiles
- `packaging/`: packaging files and the Linux udev rule
- `tools/`: helper scripts, including the hardware spike
- `docs/`: the user guide, the spec, progress log, decisions, and one document per part

## Official documents

Put the official REC PDFs (the Mission 2027: Fast Track game manual and the field setup instructions) in `reference/`. That folder is gitignored because the documents are copyrighted.
