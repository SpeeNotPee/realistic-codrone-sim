# Hardware check 6: the calibration session on the real drone

This is part 2 of milestone M6. The owner records the calibration routine with the real drone, using `codrone-sim record`. The session folders it writes are what the fitting tools turn into a calibrated drone profile (`docs/calibration.md`).

Read `docs/recording.md` once before starting. It explains what each command does and what the recorder does on its own (limits, landing, emergency stop).

**How this session runs:**

- You climb a ladder of rungs, one command per rung. Every flight needs its own go: you type the phase id, so nothing flies by itself.
- You decide when to go on. Stop whenever something looks wrong; a half-finished ladder is still useful data.
- The ladder does not have to be finished in one day. Each day starts a new session folder.
- The agent prepares bebian and collects the results, but never starts a flight.

## What you need

- **An open floor** of at least 3 × 3 m on the team's usual floor, with nothing within 1.5 m of the takeoff mark and a ceiling above 2.5 m.
- **A taped grid:** a takeoff mark in the middle, and the x axis (forward) and y axis (left) marked every 10 cm out to 1.2 m. Mark the nose direction (+x) at the takeoff mark.
- **A tape measure**, for the landing points and the range captures.
- **Batteries labelled B1, B2, …, all charged.** The flights add up to about 30 minutes, plus up to 8 minutes for the battery phase. Every flight phase refuses to start below 40 or 50 %, so plan on several batteries and charging breaks.
- **A soft mat**, for the optional low emergency-stop check.
- **For the captures:** the landing pads, the programming mat and the track pieces (colours); a flat wall, a gate post and the netting (range).
- **A spotter.** A second person stands next to the flying area for every flight, ready to catch the drone or switch it off.
- **bebian**, with the controller plugged into its USB port, and a terminal on bebian (an SSH terminal is fine).

## Safety first

- Fly below 2 m, never over or toward people, with nothing fragile in the area (manual p.4–7).
- The spotter is the first line of safety. The recorder's limits use the drone's own position estimate, which drifts.
- Use undamaged propellers, on the right motors and pushed fully on (manual p.18–19).
- **Space = emergency stop** (the motors stop and the drone falls). **Ctrl+C = land now.** Both keys work in the terminal that runs the recorder, so keep that window focused while the drone flies. Over SSH, a key takes the network's delay too; stay on the local network.
- The drone also lands by itself when it goes higher than 2.0 m, more than 1.2 m from the mark in x or y, closer than 20 cm to something in front, or below 35 % battery.
- Put the drone on the takeoff mark, nose along +x, before every go.
- If a flight behaves unexpectedly, stop the ladder and note what happened before deciding to go on.

## Setup on bebian (the agent prepares it)

1. The agent copies the current `python/` and `assets/` folders into `~/codrone-sim` on bebian, together with `profiles/` and the `codrone-sim-headless` binary used for the rehearsal, and reinstalls:

   ```sh
   cd ~/codrone-sim
   uv pip install --python .venv/bin/python ./python codrone-edu==2.11
   .venv/bin/codrone-sim record --help
   ```

2. Run every command below **from `~/codrone-sim`**, so the recorder finds `assets/calibration/routine.json`.
3. Make sure `codrone-sim enable` is off: run `.venv/bin/codrone-sim disable`. Real mode refuses to run while it is on.
4. Optional, to keep a record of everything on screen: start `script -f ~/m6-$(date +%F).log` and type `exit` at the end.

Sessions are written to `~/.local/share/codrone-sim/sessions/<date>_<time>_<drone name>/`.

To save typing, the commands below use:

```sh
R=".venv/bin/codrone-sim record"
```

## Step 0: rehearse on the simulator (nothing real flies)

This runs the same prompts and keys against the simulator, so you see what the real session will look like. It also checks that Space and Ctrl+C reach the recorder through your terminal.

1. In a second terminal: `cd ~/codrone-sim && sleep 3600 | ./codrone-sim-headless`. It prints one line and keeps running. (It stops when its input closes; the `sleep` keeps it open.)
2. In your terminal: `$R fly --sim --phase hover --out ~/m6-rehearsal`
   - Type `yes` at the checklist, then `hover` at the go. The SIMULATOR banner must be shown.
   - About 10 s into the hover, press **Ctrl+C**. Expect "Ctrl+C: landing now" and "Phase hover ended: aborted".
3. Again with `--phase takeoff-land-1`. During the hover, press **Space**. Expect "Phase takeoff-land-1 ended: estop".
4. Stop the simulator with Ctrl+C in its terminal.

If a key did nothing, stop here and report it; the real session needs both.

## The ladder

Every rung below names its command. The first command of the day creates the session folder and prints its path. Copy that path into `S`, and add `--session "$S"` to every later command, so the whole day lands in one folder:

```sh
S=~/.local/share/codrone-sim/sessions/2026-12-17_140501_team-drone-a   # the path the recorder printed
```

Add `--battery-id Bn` to every command, so battery swaps are logged.

A phase that ended early (e-stop, limit, Ctrl+C) can be flown again, but **not into the same folder**: the recorder refuses, because the fit would only see the first copy. Run the same command without `--session`, and it starts a new folder.

### Rung 1: check (read-only)

Drone on, on the mark; controller plugged in.

```sh
$R check
```

The command sends only requests and the settings the library's own `pair()` sends. It flies nothing.

**Note down:**

- the drone and controller firmware;
- the battery;
- the table. Drone rows should show round trips of about 6–7 ms and the controller row under 1 ms. Note every row that says `NO`; nobody has checked yet which kinds the real drone answers while it sits on the ground.

State must say `yes`. A `NO` there means stop and check the pairing.

### Rung 2: captures (no flight)

```sh
$R capture --phase capture-color --drone-name team-drone-a --battery-id B1 \
    --floor gym_hardwood --lighting normal --temperature 21 --elevation 180
```

Use your own values. `--floor` is a key from `profiles/floors.toml`; the temperature is in °C and the elevation in metres above sea level.

This first command creates the session folder. Set `S` to the path it prints, then:

```sh
$R capture --session "$S" --battery-id B1 --phase capture-range-front
$R capture --session "$S" --battery-id B1 --phase capture-range-bottom
$R capture --session "$S" --battery-id B1 --phase capture-controller
```

- Each window prints what to do (which surface, which distance, which stick or button). Press Enter when it is set up; it then records for 5–10 s.
- `s` skips a window, `q` stops the phase.
- For `capture-controller`, **switch the drone off first**. The controller goes into LINK mode for these windows and back to normal at the end. Do not hold L1 for 3 s.

**Note down:**

- `capture-range-bottom`: whether the bottom sensor shows the held height or 0 while the drone sits in your hand (the simulator assumes 0 while landed; if it is 0, the bottom windows are blank and the fit says so).
- `capture-range-front`: the distance where the front reading drops out on the wall, the gate post and the netting.
- Any colour surface where the drone's own colour name looked wrong.

### Rung 3: hover

```sh
$R fly --session "$S" --battery-id B1 --phase hover
```

Type `yes` at the checklist, then `hover` at the go.

**Note down:**

- the hover height (tape or eye against the tape);
- how far it drifted in the 20 s;
- anything odd during the takeoff or landing.

### Rung 4: takeoff and landing

```sh
$R fly --session "$S" --battery-id B1 --phase takeoff-land-1 --phase takeoff-land-2 --phase takeoff-land-3
```

Three flights; each one asks for its own go. Put the drone back on the mark between them.

### Rung 5: step pulses

Twelve phases, about a minute each: speed level 1, then 2, then 3, each with pitch, roll, yaw and throttle.

```sh
$R fly --session "$S" --battery-id B2 --phase steps-s1-pitch
$R fly --session "$S" --battery-id B2 --phase steps-s1-roll
$R fly --session "$S" --battery-id B2 --phase steps-s1-yaw
$R fly --session "$S" --battery-id B2 --phase steps-s1-throttle
```

Then the same for `s2` and `s3`. Several phases may also go in one command, as in rung 4.

- The drone darts forward and back (or sideways, or turns) and rests between pulses. Watch that it comes back towards the mark.
- **Throttle phases:** the first pulse should go **up**. If it goes **down**, press Ctrl+C at once, and note it: the throttle sign has never been checked.
- Speed level 3 is the most aggressive. Make sure the spotter is ready.

**Note down** any pulse that went much further than the others, and where each phase landed relative to the mark.

### Rung 6: moves with landing points

Twenty phases. Each moves 50, 100 or 200 cm in one direction and lands:

- `move-forward-50`, `move-forward-100-1`, `move-forward-100-2`, `move-forward-100-3`, `move-forward-200`;
- the same for `backward`, `left` and `right`.

```sh
$R fly --session "$S" --battery-id B3 --phase move-forward-50
```

and so on, one phase or a few per command.

- The 200 cm phases first move 100 cm the other way, then 200 cm, so they land about 100 cm from the mark.
- **After each landing** the recorder asks for the landing point. Measure from the takeoff mark to the centre of the drone: x along the nose direction it took off with (+ forward), y to the left (+ left), both in cm. Type the two numbers, for example `98 -3`. If you can't measure, type `skip`.
- Put the drone back on the mark before the next go.

### Rung 7: turns

```sh
$R fly --session "$S" --battery-id B4 --phase turns
```

The drone turns left by 90, 180 and 360 degrees, then right by the same, resting in between.

**Note down** which way it faces at the end, compared with where it started.

### Rung 8: battery

```sh
$R fly --session "$S" --battery-id B5 --phase battery
```

Use a freshly charged battery. The drone hovers on the mark until the battery reads 35 % (at most 8 minutes), then lands. The spotter stays the whole time.

### Rung 9: pilot pass-through (new; needs this check)

```sh
$R pilot --session "$S" --battery-id B6 --seconds 60
```

Type `pilot` at the go. The drone takes off by itself. For 60 s you fly it with the controller's sticks: the PC reads them and sends them on. Then it lands.

The controller is in LINK mode during this. Its own takeoff, landing and e-stop functions don't work; use Ctrl+C and Space on the laptop.

**Check and note:**

| # | Check | Note |
| --- | --- | --- |
| P1 | Right stick forward, back, left, right: does the drone go that way? | |
| P2 | Left stick up and down: climbs and descends? | |
| P3 | Left stick right: does it turn right (clockwise seen from above)? This is the yaw sign the simulator assumes (hw-check-5 row A11). | |
| P4 | Does it feel slower to respond than normal flying? (The recorder logs the extra delay.) | |
| P5 | Near the end, press **Ctrl+C**: does it land at once? | |
| P6 | Optional, over the soft mat: fly down to about 30 cm and press **Space**. Do the motors stop at once? | |
| P7 | After the command ends, unplug the laptop: does the controller fly the drone normally again (it left LINK mode)? Check it with a short hover. | |

## What to send back

- The session folders: `tar czf ~/m6-sessions.tgz -C ~/.local/share/codrone-sim sessions`. The agent copies the file from bebian.
- Your notes for each rung, including every phase that didn't end with "done" and why.
- The `script` log, if you made one.
- The battery labels and roughly how old each battery is.

## Optional: the open rows of hardware check 5

Hardware check 5, part A (`docs/hw-check-5.md`) is still open. If there is time and battery left, fly these with the controller alone (laptop unplugged, so the controller is not in LINK). The safety rules and the "Simulator assumes" column are in that document.

| # | Do this | Record |
| --- | --- | --- |
| A1 | Landed, on the mat: hold L1, timing from the press. | Seconds to motor start; did it take off while held? |
| A2 | Hovering at about 1 m: hold L1 until it lands. | Seconds to the landing start |
| A3 | Landed: tap L1 three times; then hold it about 1.5 s. | The S1/S2/S3 sequence; does the hold change it? |
| A4 | Landed: both sticks down and inward, then left stick up (once more with a 3 s wait). | Motors at the first move? Takeoff to a hover? |
| A5 | Low hover (about 30 cm) over the mat: hold L1 and pull the left stick down. | Motors stop at once? |
| A6 | Hover at 1 m: d-pad left against a drift to the right; hold d-pad up for 2 s. | Presses needed, beeps, repeat while held |
| A7 | Hover at 1.5 m or higher, clear all round: hold R1, then right stick forward (other directions if there is room). | Hold time before the flip, flip direction, any movement while R1 is held |
| A8 | Fly 1–2 m from the mark, then hold H. | Hold time, what it does, where it ends up |
| A9 | Tap R1 a few times; tap H. | LED colour order; backlight |
| A10 | Press L2, R2, S, P while hovering. | Anything at all? |
| A11 | Hovering: left stick to the right. | Turns right (clockwise from above)? |
| A12 | Hover at 1 m and pull the left stick down slowly until it lands. | Height where it lands by itself |
