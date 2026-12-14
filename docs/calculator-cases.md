# Calculator test cases (M5 acceptance)

The M5 acceptance criterion in `docs/SPEC.md` is that "scoring matches the
official calculator on at least 10 test cases per mission". This document
describes the official calculator, how its cases were captured, what they
cover, where the calculator and the game manual differ, and how to capture
them again when the manual changes.

| Item | Location |
| --- | --- |
| Fixtures (one per mission) | `crates/courses/tests/fixtures/calculator/{solo_piloting,solo_autonomous,alliance}.json` |
| Capture script | `crates/courses/tests/fixtures/calculator/capture.cjs` |
| Acceptance test | `crates/courses/tests/calculator.rs` (`cargo test -p courses --test calculator`) |
| Rules under test | `assets/courses/rules/fast-track-{solo-piloting,solo-autonomous,alliance}.json` |

## 1. The official calculator

The Fast Track score calculator is at <https://games.recf.org/adc/calculator>
("Fast Track Score Calculator", Aerial Drone Competition). It is part of RECF's
app-based manual site (games.recf.org), a Next.js single-page application. The
calculator has three tabs: **Teamwork** (the alliance mission), **Autonomous**
(solo autonomous flight) and **Piloting** (solo piloting). It also has a Reset
button and a match timer (1:30, 3:00 and 1:00 for the three tabs, with a chime
at 30 s left in Teamwork).

All scoring happens in the browser. The server sends a configuration object with
the page: the points for each task, the field limits (40 balls, 2 bean bags, 2
flight paths, 2 completions of each autonomous task) and the timer lengths. The
bundle carries an identical default configuration as a fallback. The page
computes the score from the inputs and that configuration, and shows the total
in a score card. In Teamwork it also shows the goal bonus ("Bonus +N") and the
number of balls entered ("n/40 balls"). It shows no other per-task breakdown.

How each tab takes input:

- **Teamwork:** +/- counters for goals 1 to 4, balls in scoring zones, bean bags
  cleared (max 2) and Fast Track flight paths (max 2, "one per drone"). There
  are two checkboxes, "Land on small cube" (20) and "Land on large cube" (15).
  Goals and scoring zones share a 40-ball limit: once 40 balls are entered,
  their + buttons are disabled.
- **Autonomous:** a take-off checkbox, +/- counters for the ten repeatable
  tasks (each capped at 2) and a landing selector (Cube 10, Pad 5, Bullseye 15).
  Clicking the selected option again clears it.
- **Piloting:** a take-off checkbox and +/- counters for phases 1 to 4 with no
  upper limit. Each phase also has a checklist of its steps: ticking the last
  step adds one completion and clears the ticks. When a later phase has more
  completions than the one before it, the tab shows a warning. Landing works
  the same way as in Autonomous.

At a cap, the + button is disabled and further clicks do nothing. The
calculator never clamps a value after it has been entered.

## 2. How the cases were captured

| | |
| --- | --- |
| Date | 2026-12-14, 17:24 UTC (`source.captured` in each fixture) |
| Method | Headless Chromium 156.0.8078.80, driven by puppeteer-core 26.1.0 against the live page. Each case gets a fresh page load with the calculator's saved state cleared, and the case's input is entered with real mouse clicks on the calculator's own buttons. The total is then read from the rendered score card, and in Teamwork the goal bonus as well. |
| Bundle | `/_next/static/chunks/0-hyhqzqaafek.js` (the calculator component and its scoring functions), sha256 `ea55cbd3ca40d7b91b8fd4d426e3fe2b62f779cd036d0a3d0fa14604631095ad`; `/_next/static/chunks/261yl04axgmtj.js` (default configuration), sha256 `3fb1e12c1baec1df4600852136aa4d54f7a9b01bab51d9118460e74e37341acd`. The hashes are of the files the browser received during the capture. |
| Configuration | Stored verbatim in `source.served_config` of every fixture. |
| Manual version | **1.2**. The calculator page shows no version of its own. Its "Manual" link goes to `/adc`, which redirects to `/adc/1.2` ("Version 1.2", November 10, 2026). This is the same version as `reference/adc-manual-v1.2.pdf`. |

Two complete captures, run a few minutes apart, gave identical totals for every
case. No expected value in the fixtures was computed by us: each
`expected_total` is the number the page displayed. The raw HTML and JS files
are kept in the scratch directory, outside the repository.

### Fixture format

```json
{
  "source": { "url", "captured", "method", "bundle_hash", "bundle_files", "manual_version",
              "manual_url", "calculator_tab", "served_config", "storage_restore_probe" },
  "mission": "solo_piloting",
  "cases": [{
    "name": "two_laps_cube",
    "description": "...",
    "actions": [ { "toggle": "Take off" }, { "plus": "Phase 1", "n": 2 }, { "landing": "Cube" } ],
    "inputs": { "pilotTakeoff": true, "pilotPhase1": 2, "...": "...", "pilotLanding": "cube" },
    "attempted": { "...": "only where the calculator refused part of the input" },
    "shown": { "total": "85", "bonus": "...", "goals_header": "...", "warnings": [], "increase_disabled": [] },
    "tally": { "counts": { "takeoff": 1, "phase_1": 2, "...": 0 }, "outcomes": { "landing": ["cube"] } },
    "tally_from": "calculator_state | attempted | mapping",
    "expected_total": 85,
    "expected_lines": { "goal_bonus": 0 },
    "note": "..."
  }]
}
```

- `inputs` are the calculator's own state fields after the clicks (read back
  from the page's saved state), restricted to the tab in use.
- `tally` is the input translated into the pinned task ids of the M5 contract
  (section 3.3). `tally_from` says how the tally was made:
  - `calculator_state`: a direct translation of `inputs`.
  - `attempted`: a cap case. The tally holds what the operator tried to enter
    (for example 4 bean bags), while the calculator held the capped value. Our
    rules must apply the same cap.
  - `mapping`: a case the calculator cannot express directly. Examples are a
    second take off, a second drone on the same cube, or drone order. The
    tally is the situation from a match, the total is what the calculator gives
    for it, and `note` explains the mapping.
- `expected_lines` is given only for the goal bonus (alliance), because that is
  the only part of the score the calculator shows separately.

### Field to task id mapping

| Tab | Calculator field | Task id | Note |
| --- | --- | --- | --- |
| Piloting | `pilotTakeoff` | `takeoff` | checkbox, 0 or 1 |
| Piloting | `pilotPhase1` ... `pilotPhase4` | `phase_1` ... `phase_4` | |
| Piloting | `pilotLanding` | `outcomes.landing[0]` | `pad`, `cube`, `bullseye`, `none` |
| Autonomous | `autoTakeoff` | `takeoff` | checkbox |
| Autonomous | `autoArchRed`, `autoArchBlue` | `arch_red`, `arch_blue` | |
| Autonomous | `autoKeyholeGreen`, `autoKeyholeYellow` | `keyhole_green`, `keyhole_yellow` | |
| Autonomous | `autoCube` | `cube_large` | fly through |
| Autonomous | `autoSmall1` ... `autoSmall3` | `mini_keyhole_1` ... `mini_keyhole_3` | |
| Autonomous | `autoSpiral` | `spiral_bonus` | |
| Autonomous | `autoTunnel` | `tunnel` | |
| Autonomous | `autoLanding` | `outcomes.landing[0]` | as in Piloting |
| Teamwork | `goals[0..3]` | `goal_1` ... `goal_4` | `goal_bonus` is computed by the rules, never tallied |
| Teamwork | `scoringZone` | `scoring_zone` | |
| Teamwork | `beanBags` | `bean_bag` | |
| Teamwork | `flightPaths` | `flight_path` | summed over both drones |
| Teamwork | `landSmallCube`, `landLargeCube` | `outcomes.landing` (two drones) | `small_cube`, `large_cube`, `none`; drone 1 gets the small cube when both are set |

No landing is written as the outcome `"none"`. The contract asks for one outcome
string per drone, and `none` is the rules' default for no landing.

## 3. The cases

There are 23 cases per mission, 69 in total.

**Solo piloting (Piloting tab).** The cases are:

- nothing entered;
- take off alone;
- each phase once, alone (phases 2 to 4 alone trigger the order warning);
- each landing alone (pad, cube, bullseye);
- a landing picked and then unpicked (none);
- a landing changed from pad to bullseye;
- take off clicked twice (back off);
- a tally with two take offs (mapping; scores once);
- phase 1 five times and twenty times (no cap);
- phases 1 and 3 entered through the step checklists;
- a half-ticked phase 3 checklist (scores nothing);
- phase 2 twice without phase 1;
- one full lap with a bullseye (60);
- two laps with a cube landing (85);
- the maximum plausible 60 s run, three laps and a bullseye (140);
- a cube landing without take off;
- a counter raised and lowered, with a minus click at 0.

**Solo autonomous (Autonomous tab).** The cases are:

- nothing entered;
- take off alone;
- each of the ten repeatable tasks once, alone;
- each landing alone;
- a landing unpicked;
- red arch clicked five times (stops at 2; tally 5, total 10);
- every repeatable task clicked three times, plus take off and a bullseye
  (stops at 2 each; tally 3 each, total 290);
- the maximum, every task twice with take off and a bullseye (290);
- a spiral run (three minis, spiral bonus, pad: 65);
- every gate, the cube and the tunnel once with a cube landing (95);
- three take offs from resets (mapping; scores once);
- a counter raised and lowered.

**Alliance (Teamwork tab).** The cases are:

- nothing entered;
- one ball in goal 1 (fewest goal 0, bonus 0);
- the goal bonus with the fewest goal at 1 (one ball in each goal: 13, bonus
  5), at 0 (0/5/5/5: 30), at 4 (4/5/6/7: 64, bonus 20) and at 10 (all 40 balls
  in goals: 130, bonus 50);
- seven balls in scoring zones;
- bean bags 1 and 2, and 4 attempted (stops at 2);
- flight paths 1 and 2, and 3 attempted (stops at 2);
- the small cube, the large cube, and both cubes (in both drone orders);
- a cube checkbox toggled off;
- both drones on the small cube (mapping; one counts);
- the 40-ball limit, reached with goals only and with goals plus scoring zones
  (further clicks refused; totals 130 and 121);
- a mid-match combination (70);
- the maximum plausible score (40 balls in goals, both bean bags, both flight
  paths, both cubes: 205).

## 4. Calculator and manual v1.2

**Point values.** All of them agree with the manual's scoring tables:

- 3.1 (page 22): take off 5, phases 5/10/15/10, landing pad 5, cube 10,
  bullseye 15.
- 4.2 (page 35): take off 5; arches 5; green keyhole 10; yellow keyhole 20;
  large cube 25; mini keyholes 15; spiral bonus 10; tunnel 15; the same
  landing points; each task max 2 and take off max 1.
- 5.1 (pages 37 to 41): ball in goal 2, goal bonus 5 x the fewest, scoring zone
  1, bean bag 10 (max 2), flight path 10 (1 per drone), small cube 20, large
  cube 15 (1 drone per cube).

The goal bonus reproduces all four examples in 5.1.2 (0, 1, 4 and 10 balls give
0, 5, 20 and 50). The match lengths agree as well (60 s, 3 min, 90 s).

**Inputs the calculator accepts but the manual rules out.** The cases keep
these because they pin the arithmetic, but no simulated match can produce them:

1. **Phase order (3.3.2, 3.3.3).** Phases must be flown in order, and a skipped
   step voids the phase. The calculator accepts any counts and only shows a
   warning; it scores phase 2 without phase 1 (cases `phase_2_once`,
   `phase_3_once`, `phase_4_once`, `phases_out_of_order`,
   `phase_steps_checklist`, `phase_4_plus_two_minus_one`). Enforcing the order
   is the scorer's job (event sequence), not `Rules::score`'s, which must score
   such a tally the way the calculator does.
2. **Spiral bonus (4.2.2).** The bonus needs mini keyholes 1, 2, 3 in order with
   no other task in between. The calculator lets the spiral bonus be entered
   alone, or more often than the minis (case `spiral_bonus_once`).
3. **Landing without take off.** The calculator scores a landing even when take
   off is not checked (case `landing_without_takeoff`). The manual's landing
   criteria (3.1.12) do not mention take off, so this is not a contradiction.
   It is listed because a real drone cannot land without taking off.
4. **Flight paths per drone (5.1.5).** The calculator caps flight paths at 2 in
   total and cannot tell which drone flew them. Two paths by the same drone
   would score 20 there, but 10 under the manual. Per-drone counting belongs to
   the scorer.
5. **Ball limit.** The calculator stops at 40 balls in goals and scoring zones
   combined. The manual has no scoring cap for balls; the limit is the field
   inventory (v1.2: two loading stations with 18 balls each plus 2 balls on
   each of tracks 2 and 3; v1.1 had 2 x 20). The ball-limit fixtures therefore
   tally the 40 balls the calculator held, not the refused clicks.
6. **Saved state.** On reload the calculator restores the inputs saved in the
   browser without applying any cap. 4 x 30 balls, 5 bean bags and 4 flight
   paths showed 480; 7 red arches with take off showed 40
   (`source.storage_restore_probe`). The buttons never allow this. It is
   recorded as a calculator quirk and is not used as a case.

**Disagreements.** No point value, cap or bonus rule differs between the
calculator and manual v1.2.

## 5. The acceptance test

`crates/courses/tests/calculator.rs`:

- Loads each fixture and the matching official rules file (`Rules::parse`),
  scores every case's tally with `Rules::score` and compares:
  - the total with `expected_total`;
  - the sum of the breakdown lines for each task in `expected_lines` (the goal
    bonus) with the calculator's value;
  - whether the breakdown lines add up to the total, when there are lines.
- Reports every failing case of a mission at once, by name, with its inputs and
  tally. `-- --nocapture` prints one pass/FAIL line per case.
- Also checks that every fixture has its source (URL, date, method, bundle
  hash, manual version) and at least 10 distinct cases. Every tally must use
  only the pinned task ids, with one landing outcome per drone.

## 6. Re-capturing (manual v2.0 is due 2026-12-22)

1. Make sure the calculator has been updated. The site's `/adc` should redirect
   to the new version, and the capture records it in `source.manual_version`.
   If the manual has changed but the calculator has not (same bundle hash,
   same `served_config`), do not re-capture yet. Note the gap here instead.
2. Prepare the tools in a scratch directory, never in the repository:
   `npm install puppeteer-core` and a Chromium build. On the development machine
   the bundled Chromium needs `libnss3`, `libnspr4` and `fonts-dejavu-core`:
   download them with `apt-get download`, unpack them with `dpkg -x`, then set
   `LD_LIBRARY_PATH` and a `FONTCONFIG_FILE` that point at the unpacked tree.
3. Run
   `NODE_PATH=<scratch>/node_modules CHROME=<chrome> node crates/courses/tests/fixtures/calculator/capture.cjs --raw <scratch>/raw`.
   It rewrites the three fixtures in place. It stops with an error if a label
   or button it clicks no longer exists. In that case, update the case
   `actions` in `capture.cjs`: the labels are the calculator's own.
4. Review `git diff` of the fixtures. Any total that changed should be
   explained by a change in the new manual's scoring tables. If the calculator
   and the new manual disagree, the manual wins for the rules files. Keep the
   calculator's value in the fixture, and record the disagreement in section 4.
5. If the new manual adds or renames tasks, the pinned task ids (contract 3.3),
   the mapping in `capture.cjs` (`mapTally`) and the table in section 2 change
   together. Add cases so that every new task is covered alone, at its cap and
   in a combination.
6. Run the capture twice and check that the totals are identical. Then run
   `cargo test -p courses --test calculator`.
