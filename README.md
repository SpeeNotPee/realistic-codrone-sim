# Realistic CoDrone EDU Simulator

A desktop flight simulator for the Robolink CoDrone EDU, built for REC Foundation Aerial Drone Competition practice. The goals are to fly like the real drone, take input from the real controller, and run unmodified `codrone_edu` scripts.

**Status:** milestone M0 (groundwork). Nothing flies yet. See `docs/PROGRESS.md`.

## Layout

- `crates/sim-core`: headless simulation (dynamics, firmware emulation, sensors, environment)
- `crates/cde-protocol`: CoDrone packet framing, CRC16, packet types
- `crates/device-emulator`: virtual controller and drone that answer `codrone_edu` over TCP
- `crates/controller-io`: physical controller (USB serial), gamepads, keyboard
- `crates/courses`: course files, validation, scoring
- `crates/calibration`: flight logs, replay, parameter fitting
- `crates/app`: Bevy front end (starts in M3)
- `python/`: the `codrone-sim` Python package (script bridge, recorder, CLI)
- `tools/`: helper scripts, including the hardware spike
- `docs/`: spec, progress log, decisions, protocol table, hardware notes

## Building (Linux)

```bash
# rust: rustup picks up the pinned toolchain from rust-toolchain.toml
cargo build --workspace
cargo test --workspace

# python: use a virtual environment (recent Ubuntu blocks system pip installs)
python3 -m venv .venv
.venv/bin/pip install -e "./python[test]" codrone-edu==2.11
.venv/bin/pytest -q python/tests
```

The system packages Bevy needs (Vulkan drivers, `libudev-dev`, `libasound2-dev`, and so on) aren't required until M3. `docs/DECISIONS.md` lists them.

## Official documents

Put the official REC PDFs (the Mission 2027: Fast Track game manual and the field setup instructions) in `reference/`. That folder is gitignored because the documents are copyrighted.
