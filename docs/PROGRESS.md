# Progress log

Read `docs/SPEC.md` at the start of every session, then this file. Update this file at the end of every session.

## Milestones

- [x] **M0: Groundwork and hardware spike** (done 2026-12-08)
- [ ] M1: Flight core, headless
- [ ] M2: The real library flies the headless simulator
- [ ] M3: Playable app with the real controller
- [ ] M4: Sensor and environment realism
- [ ] M5: Courses and scoring
- [ ] M6: Calibration
- [ ] M7: Alliance, replays and batch testing
- [ ] M8: Packaging and handoff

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

**Next: M1**, the headless flight core (`sim-core` rigid body, motors, battery, air density, ground effect, drag, firmware Position mode with takeoff, hover, land and stop, and flight states). Use the Codrone-TUI measurements (hover about 75 cm, state timing, coast and drift) as the first calibration targets, marked `measured`.
