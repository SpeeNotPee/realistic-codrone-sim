# Environment and realism

This document describes the environment factors of the simulator (SPEC "Environment and realism controls"): what each one changes, the model behind it, its units and ranges, where its numbers come from, and what the effect size next to it in the physics panel means. The sensor-side factors (lighting, floor surface, sensor biases) are described in `docs/sensors.md`; the radio link in detail in `docs/emulator.md`.

## Ground rules

- Every effect comes from a physical model or measured data, never from a multiplier chosen for effect. Each factor shows its size in the panel, computed by `sim_core::effects::all` with the same model code the flight uses.
- The firmware only knows its nominal airframe (`firmware/control.rs`) and its estimate of the drone. It cannot see the air, the battery's health or the drone's condition. It compensates for them the way the real one does, through its control loops. Thin air shows up as a higher hover throttle and less headroom; wind as a lean, more power and the drift that the estimator's own error lets through.
- **Ideal mode** has none of these effects: standard air, no drafts, a new battery without sag, a healthy drone, the measured radio link. The hard limits stay. `tests/ideal_clean.rs` checks that Ideal mode with every M4 group enabled at an extreme value flies bit for bit like Ideal with the defaults. The barometer and the drone temperature still read the room's air in Ideal mode; they are readings, not effects on the flight.
- **Realistic mode** applies every factor. Each M4 group has its own `enabled` switch, and a disabled group is neutral, bit for bit (`tests/ideal_clean.rs`).
- All randomness is seeded from the run seed. The drafts draw from their own stream (`drafts::AIR_STREAM`) and the radio conditions from theirs, so switching a group on does not change the noise of the others, and a replay repeats everything.
- Every assumed number lives in `profiles/cde-default.toml` with its unit, source and a note. Measured values cite `docs/hardware-notes.md`.

## Air: temperature, humidity, pressure

| Control | Units, range | Model |
| --- | --- | --- |
| Air temperature | °C, −10 to 45 | density (below); battery temperature follows it unless set |
| Relative humidity | %, 0 to 100 | density: moist air is lighter |
| Pressure or elevation | Pa (80 to 105 kPa) or m (−100 to 2,500 m, ISA) | density, barometer |

Density follows the SPEC formula, ρ = (p − e)/(R_d T) + e/(R_v T) with e = RH · e_s(T) (Buck), in `environment.rs`. Thrust at a given rotor speed scales with ρ/ρ₀ (`motors.rs`, ρ₀ = 1.225 kg/m³). Hover power at a given thrust scales with (ρ₀/ρ)^½ (momentum theory). The firmware's climb integral absorbs the change, so the drone does not drop; it hovers at a higher throttle and climbs at the same capped rate with less margin.

Effect line: `+x% thrust, +y% hover power (why)`, one per factor. Each compares the current air with the same air where only that factor is back at standard conditions (15 °C, dry, 101 325 Pa). The numbers are the same as the app's own computation (`crates/app/src/ui/effects.rs`), which the panel uses as a fallback.

Checked in `tests/sanity.rs`: humidity 0 → 100 % at 25 °C lowers density by 1.18 % (hover rotor speed +0.60 %). At 1600 m, density is 14.5 % lower, hover duty rises from 0.677 to 0.733, full-duty climb acceleration falls from 10.30 to 7.73 m/s² (thrust ∝ density predicts 7.71), and full-throttle climb stays at the firmware's capped rate in both.

## Battery: start charge, temperature, health

| Control | Units, range | Model (`battery.rs`) |
| --- | --- | --- |
| Start charge | %, 0 to 100 | state of charge at the start of the run |
| Battery temperature | °C (defaults to the air) | capacity × (1 − 0.005 per °C below 25 °C; warmth adds none), resistance × (1 + 0.02 per °C below 25 °C, warmth lowers it to at most half) (coefficients assumed) |
| Health: capacity | %, 30 to 100 | capacity × factor, on top of the temperature factor |
| Health: resistance | multiplier, 1 to 4 | both resistances (ohmic R0 and the RC branch R1) × factor |

The cell is an open-circuit voltage curve plus R0 and one RC branch. The firmware always flies at constant hover thrust, so the motors draw the same power whatever the voltage, and a sagging battery delivers it at more current. More resistance means more sag: less full-throttle thrust late in a flight (maximum rotor speed is proportional to the loaded voltage, so thrust goes with its square), and an earlier end when the loaded voltage can no longer hold a hover. Health applies only in Realistic mode with the group enabled.

Effect lines:

- *Battery start*: `-15.1% max thrust (3.87 V at rest), about 3.8 min of hover` (60 % charge, battery at 5 °C). The thrust change is (OCV(charge)/OCV(full))² − 1. The hover time is the battery model run at the hover power of the current environment and condition until it is empty or the loaded voltage can't hold the hover.
- *Battery temperature*: `capacity -10.0%, resistance x1.40: hover time -13.2%` (5 °C), against the same battery at its reference temperature.
- *Battery health*: `capacity 80%, resistance x2.00: flight time -28.5%, max thrust at 30% charge -10.2%`, against a new battery in the same conditions. The late thrust is full duty at the voltage the battery sags to under that load.

Measured in the flying sim (`tests/env_physics.rs`): hover endurance is 7.50 min for a new battery, 6.00 min at 80 % capacity, and 5.39 min at 80 % capacity with 2× resistance (the effect line above predicts −28.5 %, 5.36 min). Full-throttle thrust-to-weight is 2.05 when full and 1.68 at 30 % charge, or 1.43 at 30 % with 2.5× resistance. The hover endurance from full is 7.50 min in Realistic mode (8.07 min in Ideal, which has no sag), inside the 7–8 min the SPEC asks for (`tests/sanity.rs`).

## Drafts: wind, gusts, turbulence, vents, fans and doorways

| Control | Units, range (panel) | Model (`drafts.rs`) |
| --- | --- | --- |
| Steady wind | world m/s vector, 0 to 2 m/s (SPEC) | constant air velocity |
| Gust strength | m/s, 0 to 2 | 1 − cos pulses peaking at this speed |
| Turbulence | m/s rms, 0 to 1 | first-order Gauss–Markov per axis |
| Vents, fans, doorways (up to 4) | position (m), direction, outlet speed (0–8 m/s), radius (0.05–1.5 m), reach (0.5–15 m) | self-similar turbulent jets |

**How the air acts.** The air velocity is evaluated at the drone's centre of mass every physics tick. The aero model uses airspeed = drone velocity − air velocity in the body drag (quadratic) and the rotor drag (H-force, proportional to thrust × in-plane airspeed; `aero.rs`). Nothing else changes: the firmware sees only its estimate, so it leans into a steady wind once the drift shows up in its velocity estimate, and the lean costs thrust and battery. Not modelled: walls bending a jet, wind gradients across the airframe (no torque), and vertical air changing the rotor inflow.

**Jets.** Vents and fans are round jets; doorways are plane jets filling the door from the floor to `air.doorway_height` (2 m, assumed) and blowing level. Both are self-similar turbulent jets with a Gaussian profile and conserved momentum flux (Pope, *Turbulent Flows*, 2000, ch. 5):

```text
round (vent, fan): outlet radius r0, d = 2 r0, spread S = 0.094
  b(x)   = max(S x, r0)                                  velocity half width
  U_c(x) = U0 min(1, sqrt(ln2 / 2) / S * d / x)          = 6.3 U0 d / x far out
  U(x,r) = U_c(x) exp(-ln2 (r / b)^2)
plane (doorway): slot width w = 2 r0, spread S_p = 0.10
  U_c(x) = U0 min(1, sqrt(w / (S_p x sqrt(pi / (2 ln2)))))
  U(x,y) = U_c(x) exp(-ln2 (y / max(S_p x, r0))^2)
```

x runs along the jet axis from the outlet and r (or y) off it. Nothing blows upstream, and the jet fades out with a smoothstep over the last `air.jet_reach_taper` (20 %) of its reach. The round jet's 6.3 d/x is slightly above the measured 5.8–6.1 d/x (Hussein et al. 1994). Inside a jet the turbulence rms grows by `air.jet_turbulence_intensity` (25 %) of the local speed, typical of measured jets.

**Turbulence.** Each axis is a first-order Gauss–Markov process: filtered white noise with the shape of the Dryden spectrum. Its rms is the environment's turbulence; the vertical rms is that times `air.turbulence_vertical_share` (0.5, MIL-HDBK-1797 low altitude). Its correlation time τ satisfies 1/τ = 1/`air.turbulence_time` (0.5 s) + airspeed/`air.turbulence_length` (1 m). It is stepped exactly: z' = a z + √(1 − a²) n with a = e^(−dt/τ).

**Gusts.** Gusts are 1 − cos pulses, the MIL-F-8785C discrete gust shape. They peak at the gust strength, along the steady wind (or in a random level direction in still air). Gaps between gusts are exponential with mean `air.gust_interval` (8 s), and each gust lasts a uniform duration in `air.gust_duration` (1–3 s).

Effect lines:

- *Steady wind*: `steady 2.0 m/s: leans 5.3 deg into it, hover power -0.6%; Attitude mode drifts with it`. The lean and thrust come from the force balance of thrust, weight and the body and rotor drag on the tilted body. Leaning into the wind tips part of the rotor drag upward, so the thrust needed drops slightly. That is the model's answer, not a rounding error: the flying sim agrees, at −0.44 % thrust (model −0.42 %).
- *Gusts*: `gusts +1.5 m/s every ~10 s: an average one pushes it 5 cm off its spot`. This comes from a one-dimensional model of the firmware's own position and velocity loops (its gains from the profile) against an average gust.
- *Turbulence*: `turbulence 0.50 m/s rms: wobbles about +-1.1 deg, more work for the motors`. This is the quasi-steady lean the rotor drag gives at the rms speed. The flying sim shows 1.62° rms against 0.62° calm; the calm part is the sensors' own noise.
- *Each jet*: `fan 2: 3.0 m/s at 1 m, 1.9 m/s at 3 m, gone by 5.0 m`, read straight from the jet model on its axis.

Measured in the flying sim (`tests/env_physics.rs`, Realistic mode, sensor noise on):

| Case | Result |
| --- | --- |
| 2 m/s steady wind | leans 5.33° (model 5.33°), thrust −0.44 % (model −0.42 %), position hold keeps it within the sensors' own drift (0.06 m/s) |
| 0.8 m/s wind, Attitude mode | drifts with the air: +0.80 m/s after 8 s (rotor drag time constant 2.5 s) |
| fan 2 m away, 2 m/s outlet | 1.17 m/s at the drone (jet model 1.07 m/s incl. turbulence), leans 2.7° |
| 1.5 m/s gusts over 40 s | air peaked at 1.50 m/s, pushed the drone 6.7 cm off its spot |
| 0.5 m/s rms turbulence | pitch wobble 1.62° rms against 0.62° calm |

## Drone condition: motors, payload, centre of mass, trim offset

| Control | Units, range (panel) | Model (`condition.rs`) |
| --- | --- | --- |
| Per-motor thrust (FR, RR, RL, FL) | %, 50 to 100 (0 = dead motor allowed in code) | a motor's thrust and drag torque × factor |
| Payload | g, 0 to 5 (published maximum) | point mass at `condition.payload_offset` (15 mm under the centre, assumed): mass, inertia, centre of mass |
| Centre-of-mass offset | body mm, −20 to 20 | aerodynamic forces get the moment −c × F about the real centre of mass |
| Trim offset | deg roll and pitch, −5 to 5 | the thrust axis is tilted in the body frame |
| Vibration | 0 to 1 | not a body force (below); the IMU noise side is in `docs/sensors.md` |

- **Thrust loss.** A chipped prop loses thrust and drag torque by the same factor; both go with blade area (assumed). The firmware's mixer does not know it, so the weak motor's corner sags until the attitude loops push back. Their P-only control leaves a steady error: lean = torque / (I · k_rate · k_att). In Position mode the velocity integral absorbs that and the drone holds its spot. In Attitude mode it leans and drifts until the pilot trims. A dead motor (factor 0) must not break the sim; the drone comes down (`tests/env_physics.rs`).
- **Payload.** The payload is clamped to `airframe.max_payload` (5 g, tech specs v1.1). `condition::problems` reports the clamp, and the effect line says so.
- **Centre-of-mass offset.** The weight acts at the real centre of mass; thrust and drag act at the airframe's centre, so they get the moment −c × F. The few millimetres of shift are ignored for the feet and the sensors.
- **Trim offset.** A bent frame or tilted motor mounts point the total thrust a little off the body axis. The firmware holds the body level, so the drone slides; trimming by the same angle cancels it (0.05° per trim step, `firmware.trim_angle_per_step`).
- **Vibration as a body force is not modelled.** An unbalanced prop shakes at the rotor speed, about 300 Hz in hover, where the 55 g body moves by microns. Its real effect is IMU noise, which the sensor models add.

Effect lines: one per active part, then a combined line.

- `payload 3.0 g: +5.5% hover thrust, flight time -8.2%`
- `front right motor at 85%: leans 4.9 deg forward right = trim -71 roll / -67 pitch steps, hover power +2.1%`. The lean is the steady error of the attitude loops, and the steps are lean / 0.05°. A motor that cannot give its share of the weight at full throttle is reported as such.
- `centre of mass 2.0 mm off: leans 3.2 deg forward = trim 0 roll / -64 pitch steps` (the flying sim needs the same 64 steps)
- `trim offset: thrust axis tilted 1.0 deg forward = trim 0 roll / -20 pitch steps`
- `together: leans 8.3 deg forward right = trim -71 roll / -151 pitch steps; Position mode holds it, Attitude mode drifts at up to 293 cm/s until trimmed` (all four above at once). The drift is the steady speed at which rotor and body drag balance the level push of the lean.

Measured in the flying sim (`tests/env_physics.rs`):

| Case | Result |
| --- | --- |
| 5 g payload | hover thrust +9.13 % (model +9.12 %), power +13.7 % (model T^1.5: +14.0 %) |
| front right motor at 85 % | Position mode holds (drift 0.03 m/s); Attitude mode slides forward right at 1.38 m/s more than a healthy drone after 2 s |
| 2 mm nose heavy | steady lean 3.20° = 64 trim steps; Attitude mode drift 1.51 m/s, 0.005 m/s after trimming 64 steps |
| 1° trim offset | drift 0.495 m/s; 20 trim steps bring it to 0.012 m/s |
| dead motor at 0.75 m | it comes down, nothing panics or goes NaN |

## Radio link

| Control | Units, range (panel) | Model (`crates/device-emulator/src/link.rs`) |
| --- | --- | --- |
| Extra latency | ms each way, 0 to 500 | added to every hop |
| Jitter | ms, 0 to 200 | uniform ± per hop; commands stay in order |
| Packet loss | %, 0 to 100 | each packet on the air, uplink and downlink independently |
| Interference bursts | per minute (0–60), length in ms (0–5000) | Poisson arrivals, everything on the air lost during a burst |

These conditions sit on top of the measured link (6.5 ± 0.5 ms round trip, 1 in 8 requests lost, the close-packet rule). When bursts or loss starve the link, the drone runs its lost-signal behaviour: sticks centred after `timeNeutral`, landing after `timeLanding`, motors off after `timeStop`. It uses the LostConnection times a script sets, or the profile's placeholders of 1000, 3000 and 6000 ms. All of this is assumed until hardware check 10. Details are in `docs/emulator.md`, "Radio conditions".

Effect lines:

- `+25 ms each way (+-5 ms): commands after ~28 ms, replies after ~56 ms; 10% of packets lost` (5 % loss plus bursts 5 % of the time). The loss figure combines random loss with the share of time spent in bursts.
- `2.0 bursts/min of 1500 ms (5.0% of the time): each one centres the sticks, it hovers (lost signal after 1000 ms)`. Depending on length, a burst is too short for the timers, centres the sticks, or lands the drone.

## What the effect sizes mean

| Factor | Main number (`FactorEffect.value`, unit) | Compared with |
| --- | --- | --- |
| Air temperature, humidity, pressure | thrust change at the same rotor speed, % | that factor at standard conditions |
| Battery start | max thrust change at rest, % | a full battery |
| Battery temperature | hover time change, % | the reference temperature |
| Battery health | flight time change, % | a new battery |
| Drafts | lean (deg), gust push (cm), wobble (deg), jet speed at 1 m (m/s) | still air |
| Radio | extra latency (ms), share of time in bursts (%) | the measured link |
| Condition | payload (g), lean (deg), Attitude-mode drift (cm/s) | a healthy drone |

Ideal mode returns no effects. A disabled group returns none of its lines, and an enabled group at neutral says so ("calm", "healthy").

## Tests

- `crates/sim-core/tests/sanity.rs`: the SPEC's layer-3 physics sanity checks in both realism modes. Ideal hover holds ±1 cm and ±2 cm for 60 s. Top speed at S3 is about 2.5 m/s, with S1 and S2 scaled. Hover endurance is 7–8 min. At 1600 m, hover throttle and climb change consistently with thrust ∝ density. Humidity 0 → 100 % at 25 °C changes density by about 1.2 %. Hover throttle is lower just above the floor (ground effect). An emergency stop at 1 m hits the floor at about 4.4 m/s.
- `crates/sim-core/tests/ideal_clean.rs`: Ideal mode stays clean, and disabled or neutral groups are neutral, bit for bit, over a scripted flight.
- `crates/sim-core/tests/env_physics.rs`: each M4 physical factor against its model, with the sizes quoted above.
- `crates/device-emulator/tests/radio.rs` and `link.rs` unit tests: the radio conditions and the lost-signal behaviour.

## Assumptions and hardware checks

Every assumed value is in `profiles/cde-default.toml` (`[air.*]`, `[condition.*]`, `battery.*`, `firmware.lost_connection_times`) with a note. The parts that need the real drone:

- Lost-signal behaviour (hardware check 10): the real LostConnection defaults, what the drone does at each stage, and whether the controller's keep-alive matches the 20 ms assumed here.
- Battery health and temperature coefficients: a discharge log of a new and an old battery at known temperatures would replace the assumed coefficients.
- Thrust loss of a chipped prop: thrust-stand or hover-duty measurements of a damaged prop against a new one.
- Drafts: an anemometer profile across a gym vent or fan would check the jet spread and the reach taper.
