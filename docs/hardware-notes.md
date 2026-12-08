# Hardware notes

Results from the real CoDrone EDU controller and drone. Every entry records the date, the edition (standard or JROTC), and the drone and controller firmware versions. Measurements here override published specs and assumptions.

## Measured before this project (Codrone-TUI sessions, November 2026)

These come from the team's earlier work on Codrone-TUI (a Python terminal app that flies the drone with `codrone_edu` 2.11), done on funnymachine (Linux).
- **Hardware:** one standard-edition drone, assumed (the edition wasn't recorded); drone and controller firmware 25.2.1.
- **Raw flight trails:** `~/projects/codrone-flight-data/` on funnymachine (not in this repo yet).

Treat these as `measured, single drone, single floor` until the M0 to M6 checks repeat them.

### Controller and link

- **USB:** `0483:5740` "STMicroelectronics Virtual COM Port". pyserial reports VID 1155 and the description "STM32 Virtual ComPort in FS Mode". On Linux it appears as `/dev/ttyACM0`. Access was granted with a udev rule (`GROUP=<user>, MODE="0660"`).
- **Packets sent too close together are lost.** This covers requests and control packets alike.
  - A data request sent 0 or 2 ms after a `Control` packet was answered 0 of 40 times; at 5 ms, 39 of 40; at 10 ms, 40 of 40. Measured landed, sticks zero.
  - Six requests sent back to back got 0 or 1 replies. With 5 to 20 ms gaps they got 3 to 6.
- **Reply timing:** one request at a time, waiting for each reply, gives a reply in about 6 to 7 ms or never.
  - About 1 in 8 requests is never answered. A longer timeout doesn't recover it; a retry does.
  - Under heavy CPU load on the PC, misses roughly doubled.
- **Working settings in Codrone-TUI:** 6 ms minimum gap between any two packets, 30 ms reply timeout, 1 retry. A full read of six telemetry kinds took about 42 ms, with 0 to 8% of fields missing.
- **Implication for the emulator:** the simulator must never answer faster or more reliably than this. Scripts that work only because the emulator answers back-to-back requests would fail on the real drone.

### Takeoff, hover and landing

- **State timing:** Ready → TakeOff about 0.5 s after the command → Flight about 2.2 s later.
- **Hover height:** the drone climbs to about 85 cm, then settles at 73 to 77 cm (bottom range). This is lower than the published "about 1 m". Attitude stays within ±2°.
- **Landing:** about 4.1 s from Flight to Ready, including about 1.1 s of descent in the Landing state.
- **Battery sag:** 81% before takeoff → 69% in flight → 65% right after a 12 s flight. In another flight, 100% → 88% after about 11 s in the air, recovering to 90% at rest.

### Motion and drift (Position mode, stick input)

- **Speed vs stick:** pitch 25 gave about 34 cm/s by optical flow, so full stick is about 126 to 135 cm/s (model fit across flights: 126 cm/s).
- **Coasting:** the drone keeps moving 0.3 to 0.6 s after the sticks centre, about 20 cm at 35 cm/s.
- **Hover drift:** the drone wanders 3 to 10 cm/s while hovering or turning (fitted mean 4.6 cm/s). A straight leg can slide about 25 cm sideways.
- **Position frame:** position and yaw are zeroed at takeoff, with the frame aligned to the heading at takeoff (x forward, y left).
- **Distance accuracy:** optical-flow distance matched a tape check (137 cm reported vs about 1.4 m measured).

### Sensors

- **Front range timeout:** with nothing in range it reads 999.9 cm (9999 mm). That's close to the spec's "10 m"; the exact raw value is to be confirmed.
- **Front range on the ground:** read 10 to 25 cm in every spot tried, then 999.9 at hover height. The likely cause is the floor or the drone's own body, not an obstacle (unconfirmed).
- **Not checked yet:** yaw and throttle stick signs on the real drone.

## Hardware checks for this project

Status of the checks listed in `docs/SPEC.md`. Paste the raw output under each check when it runs.

| # | Check | Status |
| --- | --- | --- |
| 1 | Controller answers without a drone | pending: `tools/hw_spike.py` |
| 2 | Fallback with the drone on, props removed | pending |
| 3 | Mode button / LINK mode switching | pending |
| 4 | Raw sticks and buttons | pending |
| 5 | Mapping on the real drone | pending |
| 6 | Telemetry rates | partly measured (see above) |
| 7 | Takeoff, landing and moves | partly measured (see above) |
| 8 | Height hold above 1.5 m and over obstacles | pending |
| 9 | Floors and light | pending |
| 10 | Lost signal and low battery | pending |
| 11 | Calibration sessions | pending |
