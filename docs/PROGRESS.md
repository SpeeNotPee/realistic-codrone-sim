# Progress log

Read `docs/SPEC.md` at the start of every session, then this file. Update this file at the end of every session.

## Milestones

- [ ] **M0: Groundwork and hardware spike** (in progress)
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
- [ ] CI on `ubuntu-latest` and `windows-latest` (fmt, clippy `-D warnings`, test, pytest) green on GitHub
- [x] `docs/protocol.md` packet table from the `codrone_edu` 2.11 source. Coverage check (`tools/fixtures/check_protocol_coverage.py`):
  - all 85 library DataTypes accounted for: 61 in the packet table, 24 listed as unused
  - 80 of 85 payload classes have a Rust type; the other 5 are listed as unused
- [x] `cde-protocol`:
  - framing, CRC16, streaming decoder, 74 typed layouts
  - 61 Rust tests (crc, frame, decoder, packets, fuzz, fixtures), checked byte for byte against 168 packets built by the real library (`tools/fixtures/gen_cde_fixtures.py`, 6 pytest tests that regenerate and compare them)
- [x] `tools/hw_spike.py` plus instructions `docs/hw-spike.md` (hardware checks 1 to 4), the udev rule `packaging/linux/99-codrone-edu.rules`, and 323 offline tests (`tools/tests`)
- [ ] Team runs the spike; results recorded in `docs/hardware-notes.md`. The automatic steps ran 2026-12-08 on bebian: check 1 passed. Interactive steps pending.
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

**Next:** CI green, protocol table, `cde-protocol`, hardware spike script.
