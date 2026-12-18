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
- **Landing:** about 1.2 to 1.8 s from the land command to Ready, with Landing lasting up to about 1.1 to 1.6 s.
  - Source: the raw log `codrone-flight-data/2026-11-27_hover3_flight1.json`, with telemetry every 0.54 s. Land was sent at about 9.7 s, Landing was seen at 10.39 and 10.93, and Ready was first seen at 11.48. A later explore run saw Landing → Ready in about 1.9 s.
  - **Correction (2026-12-08):** an earlier version of these notes said "4.1 s from Flight to Ready". That was how long the library's `land()` call took (it always sleeps 4 s after seeing Landing), not the drone's state timing.
- **Takeoff timing uncertainty:** the same log has TakeOff first seen at 2.68 s and Flight first seen at 4.34 s, so TakeOff lasts somewhere between 1.1 and 2.2 s. The "about 2.2 s" above is the upper end. The sim uses 2.2 s until a faster-sampled log narrows it.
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

## 2026-12-08: Hardware spike, automatic steps (check 1)

- **Run:** `tools/hw_spike.py --remote --phase auto`, run by the agent over SSH on bebian (Debian 13, Python 3.13.5, pyserial 3.5). Controller on `/dev/ttyACM0`, USB `0483:5740`, serial 346137613233.
- **Hardware:** drone switched off. Controller model 0x00042003 ("Drone_4_Controller_P3"), firmware 25.2.1. Edition not recorded; standard assumed.
- **Settings:** 6 ms gap, 40 ms timeout, 1 retry.
- **Raw data:** `docs/hw-results/2026-12-08_spike_auto_bebian.json`.

**Results**

- **The controller answers on its own, with no drone.** This answers check 1.
  - `Joystick`, `Information` and `State` requests addressed to the controller (0x20) were answered 100% of the time, 0.2 to 0.7 ms round trip (median 0.3 ms). The rate was limited only by our 6 ms gap (about 165 Hz).
  - **The controller hop doesn't drop close packets.** The open-loop gap sweep got 30/30 answers at 2, 4, 6, 10 and 20 ms gaps. The 2 to 4 ms losses measured in Codrone-TUI (see above) must happen on the radio hop to the drone, not on USB or in the controller. The emulator should model them as radio-link behaviour.
- **Before LINK mode the controller is silent:** 0 packets in a 3 s passive listen.
- **LINK mode is acknowledged and starts a joystick stream.**
  - `Command ModeController 0x80` got an `Ack` back.
  - The controller then pushes `Joystick` packets to Base unrequested, about 25 per second.
  - `ModeController 0x10` restored remote-control mode. Whether that stops the stream wasn't separately checked.
- **Requests addressed to the drone (0x10), with the drone off:**
  - `Information` and `State` got no replies, 0 of 20 each.
  - `Joystick` addressed to the drone "answered" 93% of attempts, but the replies came from the controller, mostly after about 40 ms. That matches the 25 Hz push period. Most likely the script counted the pushed stream as replies, and the controller doesn't answer drone-addressed requests itself (unconfirmed).
- **Controller `State` payload is 23 bytes.** The spike's parser expected the drone's layout and couldn't decode it. Raw example: `128009309c0a7c10000000000059771000030000001932`. Decode it against the library in `docs/protocol.md`.

**Still to run:** the interactive steps (sticks, buttons, L1 hold, Mode button) and check 2 (drone on, props off).

## 2026-12-08: Hardware spike, hands-on steps (checks 3 and 4)

- **Run:** `tools/hw_spike.py --phase sticks,buttons,hold,mode` (console mode), run by the owner on bebian. Same controller as above, drone off.
- **Raw data:** `docs/hw-results/2026-12-08_spike_interactive_bebian.json`.

**Sticks (check 4): good data**
- **Range:** all four axes read −100 to +100, centre exactly 0 with no jitter (497 samples over 3 s), resolution 1.
- **Deadzone:** no deadzone visible in the raw values. Whatever deadzone the real system has is applied later (firmware or library), not in the controller's report. Recorded as an open question for the mapping checks.
- **Direction byte per stick:** 0x22 at centre. The values seen (0x11, 0x12, 0x14, 0x21, 0x22, 0x24, 0x41, 0x42, 0x44, and occasionally 0) look like `(vertical << 4) | horizontal`, each 1, 2 or 4. Decode them against `docs/protocol.md`.
- **Mode switching doesn't matter for joystick requests:** they're answered in remote-control mode as well as LINK.

**Mode button (check 3)**
- **Manual press:** pressing Mode switched the controller screen to "Searching..." (the owner's note). Joystick requests kept being answered 100% before, during and after.
- **PC can force LINK back:** the PC's `ModeController 0x80` put the screen back to "Link".
- **Open question:** can the PC detect a manual toggle? Request replies don't reveal it. The candidate signal is the unrequested joystick stream, which is only seen in LINK mode.

**Buttons (check 4), first attempt: invalid**
- No `Button` packets arrived, because the script hadn't switched to LINK mode (the link step wasn't selected).
- The script now always switches to LINK before hands-on steps (regression test `test_buttons_alone_switch_to_link_first`).

## 2026-12-08: Hardware spike, buttons and L1 hold (check 4, redo)

- **Run:** `tools/hw_spike.py --phase buttons,hold` (console mode), run by the owner on bebian. Same controller, drone off; the script switched to LINK first.
- **Raw data:** `docs/hw-results/2026-12-08_spike_buttons_bebian.json`.

**Button codes** (`Button` packet, from Controller to Base, a u16 bitmask):

| Button | Code |
| --- | --- |
| L1 | 0x0001 |
| L2 | 0x0002 |
| R1 | 0x0004 |
| R2 | 0x0008 |
| H | 0x0010 |
| D-pad up | 0x0040 |
| D-pad left | 0x0080 |
| D-pad right | 0x0100 |
| D-pad down | 0x0200 |
| S | 0x0400 |
| P | 0x0800 |

- 0x0020 was never seen (Power and Mode weren't pressed in this step).
- **No dedicated flip or return-home button.** Nothing else produced a code. So the spec's "flip button" and "return-home button" must be some of the buttons above (likely L2/R2/S); hardware check 5 on the real drone confirms which.
- **Spec gap:** the spec's mapping table doesn't mention L2, R2 or S at all. They exist and send codes.

**Event timing**
- A press sends `Down`, then the first `Press` about 40 ms later, then `Press` every 80 ms while held (52 repeats over a 4.16 s L1 hold, intervals 79 to 80 ms), then `Up`.
- A quick tap is `Down`, one `Press`, `Up`, held 80 to 120 ms.
- **Implication:** the firmware can measure the "L1 hold 3 s" gesture by counting Press repeats or from Down to now. The simulator should reproduce the same event stream so the library's `*_pressed()` helpers behave the same.

**LINK stream confirmed:** during the 2-minute button step the controller pushed about 25 `Joystick` packets per second unrequested, plus every `Button` event. LINK was acked (`Ack` for `Command`) on both copies.

## 2026-12-09: controller-probe on the real controller (M3, automatic part)

- **Run:** `./controller-probe --seconds 8` on bebian over SSH, run by the agent; release build of commit afe026f. Same controller as before, drone off, nobody touching the sticks.
- **Result:** the simulator's own serial code (`controller-io`) works on the real controller.
  - LINK (0x80) acknowledged; firmware read as 25.2.1.
  - 3864 samples in 8 s: 470 to 498 samples per second at the 2 ms poll interval. Round trip 0.22 to 0.32 ms.
  - Sticks centred read exactly 0 on all four axes; no buttons pressed.
  - No drone detected (correct: it was off).
  - Remote-control mode (0x10) restored on exit.
- **Probe quirk:** with stdin at end of file (`< /dev/null`) the probe quits at once, because end of input means "quit". Run it from a terminal, or keep stdin open.
- **Still to do by hand:** sticks to full travel and every button (the probe prints min/max and the buttons seen), then flying the simulator with the controller (`docs/hw-check-5.md` part B).

## 2026-12-10: M3 benchmark on bebian (1080p, fullscreen)

- **Machine:** bebian, Ryzen 7 8745HS with Radeon 780M integrated graphics (RADV PHOENIX, Vulkan), 27 GiB RAM, Debian 13, GNOME on Wayland. The screen is a 1920x1080 capture card on HDMI, since bebian has no monitor.
- **Run:** `realistic-codrone-sim --no-devices --no-discovery --fullscreen --quality <q> --benchmark <csv>` (the fixed 40 s circuit: takeoff, stick circuit, land), release build of commit afe026f, started over SSH into the logged-in session.
- **Raw logs:** `docs/hw-results/2026-12-10_bench_low_1080_bebian.csv`, `docs/hw-results/2026-12-10_bench_high_1080_bebian.csv`.

| Preset | Median frame | Mean FPS | 1% low FPS | Max frame | Physics step |
| --- | --- | --- | --- | --- | --- |
| Low | 1.70 ms | 582 | 449 | 7.3 ms | 2.7 µs |
| High | 5.26 ms | 190 | 152 | 17.6 ms | n/a |

- **Against the spec (school laptop, Low, 1080p: at least 60 FPS, 1% lows at least 50):** passes by a wide margin. bebian's 780M is faster than the spec's reference school laptop (4 cores, Iris Xe or a basic Radeon iGPU), so this doesn't prove a weaker laptop passes. That still needs a run on such a machine.
- Startup to the first frame: 0.14 to 0.16 s.

## 2026-12-10: Owner flew the M3 simulator with the real controller

- **Setup:** bebian, real controller over USB in LINK, drone off, the app on a capture card (adds display lag, so feel isn't judged).
- **Verdict:** "pretty good" overall. Re-calibration against real flights is expected later (M6).
- **Difference found: auto landing near the floor.** The real drone lands by itself when a throttle descent brings it to about 20-30 cm. The simulator kept hovering there. Fixed: `firmware.auto_land_height` = 0.25 m (measured, by eye) and `firmware.auto_land_descent_speed` = 0.05 m/s (assumed). It applies to throttle descents (controller sticks or script Control packets) in Flight; position moves are left alone.
- **Open:** the exact height; whether a level hover at that height, or a script position move down to it, also lands.

## 2026-12-18: partial calibration session (hw-check-6, at home)

The owner flew part of `docs/hw-check-6.md` with `codrone-sim record` on bebian, then stopped calibration (DECISIONS, 2026-12-18). Nothing was fitted and the default profile is unchanged; these are the readings for a later calibration. The session folder stays on bebian: `~/.local/share/codrone-sim/sessions/2026-12-18_105327_team-drone-a`.

- **Setup:** a carpeted room of 269 x 371 cm (106 x 146 in), ceiling about 3.0 m, the grid taped at 45° to the walls with the mark in the middle; elevation about 22 m; drone and controller firmware 25.2.1. Batteries B1 to B4. Flown: the colour capture (red pads and the carpet), hover, the three takeoff-and-landing flights and all twelve step phases. Not flown: range and controller captures, moves, turns, battery, pilot pass-through.
- **Recorder:** the Space and Ctrl+C rehearsal on the headless simulator worked over SSH. All flights ended "done" except steps-s1-roll, which the owner e-stopped after 41 s when the drone hit the spotter (the spotter stood about 1 m from the mark). The front-range stop never fired: the drone came at the spotter sideways and the front sensor read 33 cm or more. **For a future session: the spotter stands off every taped axis, more than 1.5 m from the mark.**
- **Hover height:** 78.5 to 80 cm by the bottom range sensor in every flight (owner: about 31 in, ±0.5 in). The profile has 75 cm from the earlier floor. The climb overshoots to about 85 cm at 4.2 s after the takeoff command, as measured before.
- **Takeoff timing:** TakeOff state lasts about 2.0 s and is spin-up only (no height change), Flight starts at about 2.07 s, the climb starts at about 2.4 s. The simulator climbs during TakeOff, so a replay reports Flight about 0.7 s later than the drone did.
- **Drift at takeoff:** in all four hover and takeoff flights the drone's own position swung 2.4 to 3.2 in forward-left (+x +y) during the climb and was pulled back, and every real landing was 2.25 to 5 in back-right (−x −y) of the mark by the owner's tape, while the drone's estimate put it within 1 to 2 in in no fixed direction. Whether the drone really lurches and overcorrects, or the estimate errs on the climb over carpet, is open.
- **Battery sag:** the State % reads 20 to 30 points lower in flight than at rest (98 % at rest, 91 % after the 2 s spin-up, 69 % after a 24 s hover, back to 73 % three seconds after landing). A one-minute step phase cost 20 to 26 points in flight, and the reading recovers 8 to 14 points within a minute or two. Nothing reached the 35 % landing floor.
- **Stick signs:** throttle up climbs (first pulse up in all three throttle phases, the first check of this sign); pitch + goes forward, roll − goes left, yaw + turns the heading positive.
- **Rates at full stick:** turn rate about 65, 120 and 180 deg/s at speed levels 1, 2 and 3; forward and sideways at level 1 for 1.5 s about 0.75 m/s (the published level 1 top speed); climb 0.62, 0.79 and 1.09 m/s and descent 0.63, 0.91 and 0.88 m/s at levels 1, 2 and 3 (pulses of 1.5, 1.2 and 0.7 s, so not all at full speed). A trial fit of the speed groups put the level 1, 2 and 3 top speeds at about 0.62, 1.06 and 1.45 m/s; it isn't in any profile.
- **Other readings:** front range on the ground reads 10 to 20 cm, as noted under Sensors above; the bottom range reads 9999 for about 0.1 s right after the takeoff command; the highest point was 172 cm (s2-throttle).

## Checks proposed during M1

These would replace `assumed` parameters in `profiles/cde-default.toml`.

- **Airframe:** each motor's spin direction, prop diameter, motor spacing, centre-of-mass height, and the battery and motor masses (for the inertia estimate).
- **State logging** at 10 Hz or faster through takeoff, a stick flight and a landing. Look for the TakeOff duration (now somewhere in 1.1 to 2.2 s), the Landing → Ready time, whether Start ever shows, and what ModeMovement reads during takeoff, landing and stick flight.
- **Moves:** Moving → Hovering timing for `move_forward(100)` at 0.5 m/s, what a zero-length move reports, and what a second ControlPosition does mid-move.
- **Battery:** % (and voltage, if it can be read) at 10 Hz through a 30 s hover and the 60 s after landing. Also whether it force-lands at low battery (check 10), and the true hover endurance.
- **Speeds:** full-stick speed at S1/S2/S3, top climb speed and yaw rate, and the coast after centring at 2 to 3 speeds, with fast position logging.
- **Low hover near the floor:** how steady the height is at 3 to 5 cm. This shows whether ground effect is stronger than the formula's (very small) 0.4% motor-speed change.
- **E-stop drop:** only when the team uses one naturally, low over a soft surface, as the spec's safety rules require. Note how quickly the props stop.

## Checks proposed during M2

- **Close-packet limit:** a request sent 3.0 and 4.0 ms after a Control, 40 times each (the emulator assumes 2.5 ms).
- **Acks:** does the drone push an Ack after commands?
- **`reset_gyro()`:** how long `Motion_Calibrating` stays set.
- **Joystick requests addressed to the drone:** who answers them when the drone is on?
- **Button packets outside LINK mode** (the spike only saw them in LINK).
- **Flips:** how deep and how long a real flip is (high and over a soft surface only).
- **LostConnection:** the real defaults (the library can't read them back).
- **Colour sensor:** what it reports in the air.
- **Turns with no rotation speed:** with rotational velocity 0, does the drone turn at all? (The emulator clamps to 10 °/s.)
- **Motor packets:** with the **props off**, what `set_motor_speed` values do, whether they work in the air, and whether they time out.
- **Edition:** which model number a JROTC drone reports (P1 0x000C1002 or P3 0x000C1003). codrone-edu 2.10 crashes on P3.

## Checks proposed during M4

Every sensor and environment value below is assumed until one of these runs (details in `docs/sensors.md` and `docs/environment.md`):

- **Range sensors:** field of view and update rate; whether the 10-25 cm ground reading is the floor or the drone's body; reach on dark, glossy and bright floors and in sunlight; how the field netting reads.
- **Optical flow:** rate, minimum height and quality over the check-9 floors and in dim light. Our sim trusts the flow by quality; whether the real firmware has a hard cutoff is unknown.
- **IMU:** gyro and accelerometer noise and bias at rest (60 s RawMotion log); heading drift over 5 min.
- **Barometer and temperature:** 10 min Altitude log at rest; drone temperature after power-on and in hover.
- **Colour sensors:** readings in room light and sunlight; whether the firmware classifies like the library's kNN.
- **Battery:** discharge logs of a new and an aged battery at known temperatures.
- **Worn prop:** hover duty with a chipped prop vs a new one.
- **Air:** an anemometer profile of a fan or vent; a hover in front of a fan at known air speed (fits the rotor drag).
- **Lost signal (check 10, extended):** the real LostConnection defaults and what the drone does at each stage.
- **Venue data:** lux at a tournament gym, air speed near vents and doors, 2.4 GHz loss in a crowded hall.

## Checks proposed during M5

Every field position scaled from a drawing and every game-piece and contact value is a guess until one of these runs (details in `docs/fast-track-fields.md`, `docs/collisions.md`, `docs/game-pieces.md` and `docs/scoring.md`).

- **Field elements (tape measure on a real Fast Track field):** straight track piece length and the turn radii; track width, rim height and how far the loose piece lifts the loading end; mini keyhole sizes and their offsets on the spiral pole; whether "bottom of the keyhole" means the outer or inner edge of the ring; arch foot size and where the feet stand beside tracks 1 and 4; low switch rest angle and travel; high switch tip angle and wire slack (documents give 62 and 44 in, the geometry needs about 56 and 39 in); block size (manual 3.25 in vs the kit list's "6 in block"); pilot and observer station extents and the start strip as set up at events.
- **Elevated surfaces:** hover at 75 cm and fly slowly over the large cube: does the drone climb by the cube height and sink after it? `land()` on a cube: time from Landing to Ready. `takeoff()` from a cube: hover height above the top. Colour sensor and bottom range over landing pads, mats and cube tops.
- **Hits:** side hit on 1 in PVC at about 1 m/s and at full speed (rebound speed from video); full speed into a net (stretch, rebound, does it fall); a motor-cut drop onto a cube from 0.75 m; the tilt at which the frame touches before the feet; frame friction on PVC, painted wood and fabric.
- **Game pieces:** how far and how fast a hovering CoDrone EDU pushes a ball at 5, 10 and 20 cm height with the ball 10 cm behind and 10 cm beside; where a ball released on a loading zone stops; spring-scale force to tip a low switch and a loaded high switch; the angle at which a bean bag slides off a plate; whether hovering 10-20 cm over a bean bag end tips and clears it.
- **Referee readings:** the missed-step rule (3.3.3), what interrupts the spiral bonus (4.2.2), the direction of the second blue-arch pass in the alliance flight path on the v1.2 layout, whether a skid on a cube's top edge counts as a cube landing, and the countdown the event's timer uses.

## Hardware checks for this project

Status of the checks listed in `docs/SPEC.md`. Paste the raw output under each check when it runs.

| # | Check | Status |
| --- | --- | --- |
| 1 | Controller answers without a drone | **done 2026-12-08: yes** (see above) |
| 2 | Fallback with the drone on, props removed | pending |
| 3 | Mode button / LINK mode switching | **done 2026-12-08** (PC can force LINK; manual-toggle detection open) |
| 4 | Raw sticks and buttons | **done 2026-12-08** (sticks, button codes, press/hold timing) |
| 5 | Mapping on the real drone | pending |
| 6 | Telemetry rates | partly measured (see above) |
| 7 | Takeoff, landing and moves | partly measured (see above) |
| 8 | Height hold above 1.5 m and over obstacles | pending |
| 9 | Floors and light | pending |
| 10 | Lost signal and low battery | pending |
| 11 | Calibration sessions | partly flown 2026-12-18 (hover, takeoff and landing, steps; not fitted, see above) |
