# Scoring, matches and drills

This document describes how the simulator scores a course (milestone M5): the rules file format, the scoring engine and what it measures, the match flow, the practice drills, the referee's manual entries, and the judgement calls the simulator cannot make. The code lives in `crates/courses/src/scoring/` (rules, engine, geometry), `crates/courses/src/matchflow.rs` and `crates/device-emulator/src/course.rs`.

All official rules come from the *ADC Mission 2027: Fast Track Game Manual*, **version 1.2 (2026-11-10)**. Section and page numbers below refer to that version. Every number and rule lives in the rules files under `assets/courses/rules/`, so a later manual (v2.0 is due 2026-12-22) only needs new data, not new code.

## Overview

```text
course file --rules--> Rules (assets/courses/rules/*.json)
     |                    |
     | elements           | tasks, events, path, manual, engine settings
     v                    v
 Trigger list ------> Scorer <---- one Snapshot per drone per tick, piece counts
 (courses::elements)      |
                          +--> tally, event log, score timeline, progress
                          +--> Rules::score(tally) = ScoreBreakdown
 Match (setup -> countdown -> running -> ended) drives the Scorer on sim time
```

- `Rules::score(&Tally) -> ScoreBreakdown` is the equivalent of the official online calculator (<https://games.recf.org/adc/calculator>). It knows nothing about flight: it takes task counts and landing outcomes and adds up points, caps and bonuses.
- The `Scorer` watches the simulation and produces that tally. It is fed one `sim_core::Snapshot` per drone and the game piece counts on every physics tick (1 kHz).
- A `Match` runs the clock and decides what the scorer may count.
- In the emulator the match runs on the physics thread, so the desktop app and the headless binary score in the same way (`docs/emulator.md`, "Courses and matches").

## Rules files

A rules file is JSON with a schema derived from the Rust types (`schemars`); it round-trips losslessly and is written in a canonical form (sorted, two-space indent, the same writer as course files). `courses::scoring::check` reports semantic errors (unknown ids, steps that name no event, and so on). `scoring::referenced_triggers(&Rules)` lists every trigger id the rules name, so the course validator can check that the course provides them.

Every task, event and setting carries `source` (`official`, `measured` or `assumed`) and `cite` entries in the same form as course files (`doc`, `page`, `section`, `figure`, `as_written`). Assumed values always carry a `note` explaining why.

Top-level fields:

| Field | Meaning |
| --- | --- |
| `format`, `mission`, `name`, `season`, `version`, `description`, `sources` | identity and the cited documents |
| `drones` | drones in a match (1 for solo, 2 for alliance) |
| `timing` | `length`, `countdown` (quantities with source), `resets` (whether a drone may be reset during the match), `end_when_done` (drills: the match ends when these tasks are done) |
| `events` | named detections: a gate pass (`trigger`, `direction` forward/reverse/any, `region` aperture/over), a volume pass, a `through` pair (enter one trigger, leave by another), a touchdown on a landing area |
| `tasks` | what scores: `id`, `label`, `points`, `max` per match, `max_per_drone`, `after` (only after another task), and a `kind` (below) |
| `path` | the solo flight path: `phases` (ids of phase tasks, in order) and `repeat` (events that start the path again after the last phase) |
| `manual` | the referee's buttons (below) |
| `engine` | engine settings, all assumed: crash impact speed, rest speed and time, surface tolerance, flight zone margin |
| `result` | drills only: the main result (`score` or `time`) and whether higher or lower is better |

Task kinds:

| Kind | Meaning |
| --- | --- |
| `takeoff` | the drone lifts entirely off the ground after the timer starts |
| `event` | each occurrence of a named event counts once |
| `sequence` | steps (event ids) in order. `strict` options void an attempt on a deviation: `other_tasks` (another scoring pass in between), `own_gates` (one of its own gates out of order or backwards), `touch` (touching one of its gates). `final_seconds` limits it to the end of the match; `speed_level` requires one speed level throughout |
| `phase` | one phase of the solo flight path (see below) |
| `landing` | the final landing: options with `points`, `areas` (landing triggers), `contact` (`all_feet` or `any_part`), `alone` (touching no other element), `max_per_area`, `max_drones`; the first option that fits wins, so they are listed by points |
| `pieces` | a game piece count: a goal, the scoring zone, bean bags cleared |
| `min_of` | the smallest of other tasks' counts (the alliance goal bonus) |
| `hold` | stay inside a zone for a number of seconds, optionally facing a heading; `per_second` counts each second of the longest hold |
| `turn` | turn a number of degrees inside a zone |
| `distance` | points by distance from a target at touchdown or rest, from `max_points` at 0 down to 0 at `zero_at`; touching an `avoid` element scores 0 |
| `manual` | counted by the referee only |

### Official files

| File | Mission | Length | Tasks |
| --- | --- | --- | --- |
| `fast-track-solo-piloting.json` | `solo_piloting` | 60 s (section 3) | takeoff, phase_1..phase_4, landing |
| `fast-track-solo-autonomous.json` | `solo_autonomous` | 180 s (section 4) | takeoff, arch_red, arch_blue, keyhole_green, keyhole_yellow, cube_large, mini_keyhole_1..3, spiral_bonus, tunnel, landing |
| `fast-track-alliance.json` | `alliance` | 90 s (section 5) | goal_1..goal_4, goal_bonus, scoring_zone, bean_bag, flight_path, landing |

The task ids are pinned in the M5 contract (3.3) and match the calculator fixtures in `crates/courses/tests/fixtures/calculator/`. The start countdown of 3 s is assumed: the manual specifies none.

## The engine

### Detection

- **Gate passes.** Each gate trigger is a plane with an aperture (circle, rectangle, arch, or a ring sector). Between two ticks the drone's centre is swept as a segment. A pass starts when the segment crosses the plane inside the aperture (or above it, for an `over` region). It completes once the drone's bounding radius, taken from the profile's body size, is entirely past the plane: "no part of the drone remains" (3.1.3 to 3.1.5). A pass also has to start with the whole drone on the near side, so hovering in the plane and drifting back and forth does not count twice. The direction is the gate's pass direction from the figures; reverse and any are available.
- **Volumes.** The large cube (3.1.6): the drone enters through one side with all of it inside, and leaves through one of the other three sides. Entering and leaving by the same side is no pass.
- **Through pairs.** The tunnel (3.1.5): enter by the top opening and leave by the bottom one.
- **Rest and touchdown.** A drone has landed when a foot or its body rests on something (`Snapshot.contact`), the firmware reports Ready, and its speed is under `rest_speed`.
- **Teleports.** A centre jump of more than 0.5 m in one tick (a reset or `Sim::place`) re-initialises the detectors without counting anything.

### Tasks

- **Take off (3.1.2).** Counted when a drone that was on the ground lifts entirely off it while the match runs. Lifting off during the countdown is a foul notice, and that flight does not count as a take off.
- **Flight path phases (3.3.2 to 3.3.4).** The phases are flown in order. A step of the current phase that is passed before the expected step spoils that phase: it earns no points, and the drone has to return to the missed step to continue. After phase 4, flying over the red arch (back to the start) starts the path again. Steps of other phases flown in the meantime neither count nor spoil anything; this is the simulator's reading of 3.3.3, recorded in the file's note. The loop around the yellow keyhole (3.1.7) is written as three steps: through the keyhole, back over the top between the 10 and 2 o'clock positions (the `over` sector), and through again.
- **Caps (4.2).** Each solo autonomous task is capped at 2 per match. A pass beyond a cap still appears in the event log, with 0 points.
- **Spiral bonus (4.2.2).** Mini keyholes 1, 2 and 3 in order, with no other scoring pass between them. A mini out of order or backwards, or another scoring pass (even one past its cap), ends the attempt.
- **Alliance flight path (5.1.5).** Five steps, only during the final 30 s, at most once per drone and twice per match. A pass through one of the path's gates that is not the next step, a pass in the wrong direction, or touching one of its gates voids the attempt. The direction of the second blue arch pass is assumed from figure 5.1.5, which predates the v1.2 layout change.
- **Game pieces (5.1).** Goal counts, the scoring zone and bean bags cleared come from `Snapshot.pieces` (sim-core's piece simulation). Each ball in a goal is worth 2 points. The goal bonus is 5 × the count of the goal with the fewest balls, once per match. Bean bags cleared are capped at 2. Counts freeze when the timer reaches 0.

### The final landing (3.1.12 to 3.1.15, 5.1.6)

Each drone's landing is judged once, when the timer reaches 0 (or when a drill ends, or the match is stopped):

- it must have landed before 0 (still and in Ready; a take off after the last landing leaves it not landed);
- not upside down;
- not touching the floor;
- **pad**: every foot that touches something is on the pad, and the drone touches no other element;
- **bullseye**: every foot that touches something is inside the centre ring (the line counts);
- **cube**: any part of the drone touches the top of a cube.

The best option that fits wins, following 3.1.1.3. In alliance matches each cube holds at most one drone; when two drones share one, the drone that landed first counts (5.1.6).

### Notices and fouls

Net contact, leaving the flight zone (the course perimeter or, without one, the elements' and start spots' extent plus `flight_zone_margin`, up to the course's flight zone height or 10 ft, 1.5.1), crashes (an impact faster than `crash_impact_speed`, assumed 1.5 m/s) and turning upside down are logged as notices. They do not change the score on their own. Lifting off before the start and taking off after the timer reaches 0 are logged as fouls.

### After the timer

Points earned after the timer reaches 0 do not count (3.1.1.2). Passes in that period are logged with 0 points and the note "after the timer reached 0: does not count".

### Outputs

- `tally()`: task counts and landing outcomes, the input of `Rules::score`.
- `breakdown()`: one line per task (`task`, `label`, `points`) and the `total`; a red card adds a `zero_score` line that takes the total to 0, so the lines always add up.
- `events()`: time (match seconds, negative in the countdown), drone (1-based, 0 for the match), kind (score, step, missed, voided, landing, pieces, notice, foul, manual, match), task, element, label, points and a note.
- `timeline()`: the total after every change.
- `progress()`: per task and drone, the steps of a sequence or phase, the steps done, whether it is active or spoiled, the count, the cap and the points, for the HUD.

The engine is deterministic: there are no hash-ordered maps and no random numbers, and the same ticks always give the same match. Everything is indexed at setup, and a tick costs a few dot products per trigger.

## Match flow

```text
Setup --start--> Countdown --countdown s--> Running --length s--> Ended
  ^                  |stop                    |stop / drill done     |
  '------------------'                        '----------------------'
```

- **Setup.** The drones stand on their start spots. In the emulator, `match_start` places them first unless told not to.
- **Countdown.** 3 s by default (assumed). Nothing scores, and lifting off is a foul.
- **Running.** The timer runs on sim time: one match tick per physics tick, so pausing and slow motion follow the simulation and replays are exact. In solo autonomous a drone may be reset to its start (4.1.3); the timer keeps running and the points stay. Other missions refuse resets during a running match.
- **Ended.** Reached on the tick the timer reaches 0, when a drill's `end_when_done` tasks are all done, or on `stop`. The final landing is judged at that moment. Stopping during the countdown returns to setup.

`Match::state()` gathers the phase, the clock, the breakdown, the tally, the events, the timeline, the progress, a drill's result, the end reason and the triggers the rules name that the course lacks. Its `revision` changes whenever anything other than the clock changes.

## Manual entries

Some calls are a referee's and cannot be measured cleanly by the simulator. These are buttons in the rules (`manual`) rather than guesses. Each entry is stamped with the match clock and logged.

| Effect | Example ids | What it does |
| --- | --- | --- |
| `zero_score` | `red_card` | the match scores 0 (1.6.3) |
| `grounded` | `grounded` | nothing more counts for that drone, and it earns no landing points (2.4.4, 2.4.5) |
| `adjust_task` | `ruling` | adds to or subtracts from a task count, for edge-of-aperture passes or a loop seen from the referee's angle (3.1.1.3) |
| `set_outcome` | `landing_ruling` | sets a drone's landing outcome |
| `notice` | `foul`, `touched_drone`, `vo_pushed_ball` | logged only |

## Practice drills

Drills are courses of kind `drill` in `assets/courses/drills/`, each with its rules in `assets/courses/rules/drill-<name>.json`. Their layouts and points are the simulator's own, so every placement and task is marked `assumed` with a note. Each drill has a main result for the app's personal bests.

| Drill | What it asks | Result |
| --- | --- | --- |
| hover-box | stay inside a 1 m square, 0.8 to 1.2 m up, for 30 s | score (seconds of the longest hold), higher is better |
| nose-in-pirouette | hold facing the pilot station for 10 s, then turn 360° in place | time, lower is better |
| figure-eight | a figure eight through two arches, then the other way round | time, lower is better |
| gate-run | arch, keyhole, arch, keyhole in order | time, lower is better |
| precision-landing | land on each colour pad once; points by distance from the centre | score, higher is better |
| speed-level-run | the gate run at speed levels 1, 2 and 3 (`Snapshot.speed_level`, one level per run) | time, lower is better |
| low-battery-run | the gate run starting at 30 % | time, lower is better |
| auto-move-and-land | take off, under the arch, land on the pad 2 m ahead | score, higher is better |
| auto-wall-approach | approach a wall with the front range sensor and stop; points by stopping distance, 0 for touching it | score, higher is better |
| auto-color-route | land on the red, green and blue cards in that order | time, lower is better |

## Verification

- `cargo test -p courses --test calculator`: `Rules::score` against the official calculator. There are 23 captured cases per mission (the acceptance minimum is 10); the cases are described in `docs/calculator-cases.md`.
- `cargo test -p courses --test scoring`: every rule above against hand-made snapshot sequences, plus a real `Sim` flown through a gate.
- `cargo test -p courses --test matchflow` and `--test drills`: the match flow, and each drill's scoring and files.
- `cargo test -p device-emulator --test course`: the emulator API and control port commands.
- `tests/conformance/test_course.py`: the real `codrone_edu` library flies a script against `codrone-sim-headless --course` (Ideal, plus a tolerant Realistic case), and the score is checked through `match_state`.

## Known judgement gaps

- **Gate touches.** A touch of a gate's frame counts against a pass if it happened up to 0.25 s before the pass completed (assumed). Glancing contacts that a referee would not see may void an alliance flight path attempt; `ruling` corrects these.
- **Edge-of-aperture passes.** The sim decides strictly by the bounding sphere. A referee gives the higher value when unsure (3.1.1.3); use `ruling`.
- **Out of bounds and crashes.** These are notices only. The manual's consequences (a reset in solo autonomous, a ruling elsewhere) are left to the referee.
- **Touching the drone during solo piloting**, the visual observer pushing a ball, and similar conduct rules are manual entries.
- **The phase rule (3.3.3)** is read as "a later step of the current phase done early spoils the phase". Steps of other phases are ignored rather than spoiling anything. A field check with a head referee would settle this.
- **Shared field in alliance.** Game pieces live with the first drone's sim; the second drone does not push pieces (M7).
- **Landing on a cube** uses "any part touching the top". The contact report cannot tell a skid resting on the top's edge from one hanging over it.
