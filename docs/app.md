# The desktop app

`realistic-codrone-sim` is the Bevy front end: the gym, the course fields and
their elements, the drone, cameras, the flight views, the match flow, the
performance overlay and the benchmark. It
runs the device emulator in-process, so a Python script started with
`codrone-sim run` flies the drone you see, and it reads the physical
controller, gamepads and the keyboard through `controller-io`. The menus,
side panels and audio are described in `docs/app-ui.md`.

## Running it

```bash
export PATH=$HOME/.cargo/bin:$PATH
cargo run --release -p app                      # main menu
cargo run --release -p app -- --fly             # straight to free flight
cargo run --release -p app -- --fly-demo        # take off and hover on the pilot path
cargo run --release -p app -- --mission solo_piloting   # the Fast Track solo piloting field
```

Linux needs the system packages listed in `docs/DECISIONS.md` (Vulkan driver,
`libudev-dev`, `libasound2-dev`, `libxkbcommon`). Windows needs nothing extra.

Settings live in `~/.local/share/codrone-sim/settings.toml`
(`%APPDATA%\CoDroneSim\settings.toml`). Every section and field has a default,
so a missing or partial file is fine, and a broken one is reported and
ignored. Sections: `camera`, `video`, `keys`, `input`, `sim` (owned by the
core), `audio`, `ui` (owned by the UI, see `docs/app-ui.md`), `editor` (the
course editor) and `calibration` (the calibration screen's added session
folders, base profile, groups and seed) and `setup` (`done`: the Python
setup wizard ran or was skipped, so it doesn't open by itself again;
`python`: the interpreter codrone-sim was installed into). `sim.profile` is the drone profile
file the simulator flies, chosen on the calibration screen's Drone profile
page; empty means the bundled default.

## Command line

| Option | Effect |
| --- | --- |
| `--realism ideal\|realistic` | Emulator realism for this run (default: `sim.realism` in the settings, `ideal`). |
| `--seed S` | Per-run random seed (default: `sim.seed`, 1). |
| `--no-discovery` | Don't write the discovery file; `codrone-sim run` won't find the app. |
| `--no-devices` | Don't open the controller or gamepads; the keyboard is the only pilot device. |
| `--quality low\|medium\|high` | Graphics preset for this run, not saved. |
| `--fly` | Skip the main menu, straight to free flight. |
| `--course FILE` | Fly this course file (a path, or a path relative to `assets/courses`); implies `--fly`. |
| `--mission ID` | Fly the catalog course of this mission or drill id (`solo_piloting`, `solo_autonomous`, `alliance`, `drill_gate_run`, ...); with `--course`, the course's mission is checked against it. Implies `--fly`. |
| `--camera pilot\|chase\|onboard\|top-down\|orbit` | Start camera (implies `--fly`). |
| `--view match\|training` | Flight view (implies `--fly`). |
| `--fly-demo` | The scripted pilot holds L1 on the keyboard path until the drone takes off, then lets go (implies `--fly`). The keyboard is the pilot device for this run. |
| `--perf-overlay` | Open the performance overlay (F4) at start. |
| `--focus-drone` | Free orbit camera close up on the drone, following it (implies `--fly`); for screenshots of the model. |
| `--screenshot PATH [--frames N]` | Save the window after N frames (default 30) and exit. With `--fly-demo` it also waits for the hover (at most 60 s). |
| `--benchmark OUT.csv [--seconds N]` | Fly the fixed benchmark flight, write per-frame times and a summary, exit (default 40 s). |
| `--setup-python` | Install `codrone-sim` for codrone_edu scripts without opening a window, then exit: 0 when done, 1 when it failed or a step had a problem, 2 on bad usage. The same setup as the first-run wizard (`docs/app-ui.md`, "Python setup"). |
| `--python PATH` | With `--setup-python`: the interpreter to use (default: the first `python3`, `python` or `python3.N` on PATH, 3.9 or newer, that can do the job; on Windows the `py` launcher's list, `where python` and the usual install folders). |
| `--venv DIR` | With `--setup-python`: install into a virtual environment in DIR, made there or reused if DIR is one already. The default on Linux is `<data>/venv` (`~/.local/share/codrone-sim/venv`); Windows has no venv by default. |
| `--no-venv` | With `--setup-python`: install into the interpreter itself (`pip install --user` unless it is a virtual environment's Python). The Windows default; on Linux only for a Python that the system doesn't manage. |
| `--no-codrone-edu` | With `--setup-python`: don't install `codrone-edu` from PyPI (it is never bundled; installing it needs internet). |
| `--enable` | With `--setup-python`: also run `codrone-sim enable --python <that python>`. |
| `--help` | Usage. |

### Python setup command

`--setup-python` gets the `codrone-sim` package (and, unless told otherwise,
`codrone-edu` from PyPI) into a Python on this computer, so scripts can fly
the simulator:

```bash
realistic-codrone-sim --setup-python                      # linux: venv at ~/.local/share/codrone-sim/venv
realistic-codrone-sim --setup-python --python /usr/bin/python3.12 --enable
realistic-codrone-sim --setup-python --venv ~/school/venv --no-codrone-edu
```

On Linux it makes (or reuses) a virtual environment, because recent Ubuntu
and Debian releases refuse pip installs into the system Python (PEP 668). A
Python without the `venv` and `ensurepip` modules is reported with the
package that adds them (`sudo apt install python3.12-venv`); the setup never
runs apt itself. On Windows it installs into the chosen interpreter for the
user. Then `pip install` of the bundled wheel (`<R>/wheel/codrone_sim-*.whl`,
with `--find-links` on that folder, so other wheels bundled there install
offline; in a development checkout without a wheel folder, the `python/`
source folder), `pip install codrone-edu`, `codrone-sim enable` with
`--enable`, and `codrone-sim doctor`. A folder that exists and isn't a
virtual environment is never touched; a virtual environment whose Python no
longer runs is made again (`--clear`). The settings file records the
interpreter and marks the setup done. The last lines name the Python and the
command that runs a script, for example:

```text
python: /home/ann/.local/share/codrone-sim/venv/bin/python (3.13.5)
run scripts with: /home/ann/.local/share/codrone-sim/venv/bin/codrone-sim run /usr/lib/realistic-codrone-sim/assets/examples/hello.py
```

`assets/examples/hello.py` pairs, takes off, hovers three seconds and lands.
Without a virtual environment the command is `<python> -m codrone_sim run`,
because a per-user install's `Scripts` folder is often not on PATH. The code
is in `crates/app/src/setup/` (`docs/app-ui.md`, "Python setup").

## How scripts connect

At start the app runs the same `device_emulator::Emulator` as
`codrone-sim-headless`: one drone, the profile found the same way
(`profiles/cde-default.toml` above the executable or in the working directory,
else the bundled copy) unless `sim.profile` names another one, realism and
seed from the settings or the command line. A `sim.profile` that doesn't load
(moved, deleted or broken) falls back to the default profile with a warning
banner, so a bad choice never keeps the simulator from starting. Choosing a
profile on the calibration screen restarts the emulator in place
(`SimLink::rebuild`): the environment, the course and the time scale carry
over, the drone starts landed on its start spot, and a connected script has
to start again; the controller and gamepads stay connected (the input hub's
sink follows the new emulator).
It writes the same discovery file (`~/.local/share/codrone-sim/running.json`,
`%APPDATA%\CoDroneSim\running.json`) with the same ready json, and removes it
on exit if it still names this process. So with the app running:

```bash
.venv/bin/codrone-sim run my_script.py
```

finds the app and flies its drone. Only one simulator should be running; a
second one overwrites the discovery file. With `--no-discovery` scripts can't
find the app.

The library's `pair()` only prints "Connected to CoDrone EDU" when the drone
reports Ready; connecting while the drone is flying (for example during
`--fly-demo`) prints "Could not connect..." and then works normally, exactly as
with a real drone in the air.

The folder honours `$XDG_DATA_HOME` and `$CODRONE_SIM_DISCOVERY` overrides the discovery file path, the same way the Python hook resolves it.

## Keys

All keys are remappable (`[[keys.bindings]]` in the settings file, or the
settings page). A file whose bindings collide or name unknown keys is reported
and the defaults are used.

| Action | Default |
| --- | --- |
| Reset to the start | R |
| Pause / resume | Space |
| Next camera | C |
| Main menu | Esc |
| Orbit camera: focus the drone | F |
| Position grid | G |
| Mini-map | M |
| Pilot camera auto-look on/off | T |
| Narrower / wider field of view | [ / ] |
| Physics, Controller, Scripts panels | F1, F2, F3 |
| Performance overlay | F4 |
| Match / training view | Tab |
| Slow motion 0.25x, 0.5x, normal 1x | 1, 2, 3 |
| Emergency stop (motors off) | Backspace |

Keyboard flight (Mode 2, ramped; the last resort):

| Stick or button | Default |
| --- | --- |
| Throttle up / down (left stick) | W / S |
| Yaw left / right (left stick) | A / D |
| Forward / back (right stick) | Up / Down |
| Left / right (right stick) | Left / Right |
| L1 (tap: speed level, hold 3 s: take off or land) | E |
| L2, R1, R2 | Z, Q, V |
| D-pad (trim) | I, J, K, L |
| H, S, P | H, X, P |

Keyboard samples reach the drone only while the keyboard is the active pilot
device. The ramp rates come from `crates/controller-io/data/inputs.toml`. The
keyboard goes through the same emulated controller firmware as the physical
controller, so L1 holds, speed levels and trim behave the same.

Simulator-only actions (reset, pause, slow motion, cameras, emergency stop) are
keyboard and mouse only, never a controller input, as the spec requires.
Pause and slow motion set the emulator's time scale (physics only; scripts and
the radio keep wall time).

## Which device flies

`input.pilot_device` in the settings: `auto` (default), `controller`,
`gamepad` or `keyboard`. Auto picks a connected controller, else a gamepad,
else the keyboard. While the drone is airborne the choice sticks: unplugging
the active device in flight is a lost signal for the emulated firmware (with a
banner), not a silent switch to the keyboard; a device plugged in during a
flight takes over after the landing. Changing the setting switches at once.

Banners (top of the screen, every view):

- **Danger**: a real drone answered the controller. Switch it off.
- **Warning**: the pilot device was lost in flight; a controller was found but
  didn't switch to LINK mode (reported after a 3 s grace time while the hub
  retries, or at once when its push stream stops); the chosen kind of device
  isn't connected.
- **Danger**: the emulator couldn't start (ports, profile).
- **Warning**: the drone profile chosen on the calibration screen didn't load;
  the default profile is flown.
- **Info**: a script switched the emulated controller to LINK mode, so the
  script flies and the pilot device doesn't.

## Cameras

| Camera | What it does |
| --- | --- |
| Pilot station (default) | Fixed at the pilot's eye: middle of the pilot station's depth, in line with the start point, at the eye height (scene file default 1.6 m, `camera.eye_height_m` per pilot). It never moves. Auto-look turns it toward the drone like a head (time constant `camera.auto_look_time_s`); hold the right mouse button to look around, auto-look takes over again `camera.manual_hold_s` after you let go. |
| Chase | Behind and above the drone along its heading (yaw only, so it doesn't roll). |
| Onboard | The drone's eye, full attitude, just ahead of the nose. |
| Top-down | Orthographic, above the field centre, the whole field in view, far side up (true x / y, no perspective shift for a drone in the air). |
| Free orbit | Left or right drag orbits, middle drag or Shift + left drag pans, the wheel zooms. F focuses the drone and keeps following it until you pan. |

C cycles them in that order. G toggles a position grid on the field floor
(`camera.grid_spacing_m`, lines through the start point, red x and green y
arrows, a plumb line from the drone to the floor). M toggles the top-down
mini-map picture-in-picture. The field of view (all perspective cameras) is
50 to 90 degrees (`camera.fov_deg`).

## Flight views

- **Match view**: only the match timer and the live score, like a real match
  (and the countdown before the start). Without a match nothing is shown.
- **Training view**: battery (% and volts), speed level, flight state, true
  and estimated height, horizontal and vertical speed, what the sensors read
  last (`Snapshot::sensors`, the same values a script gets): front and bottom
  range (`timeout (9999 mm)` when nothing is within reach, `0.00 m (off while
  landed)` for the bottom sensor on the ground), optical-flow quality and
  speed, barometer pressure, the drone's internal temperature, the air moving
  past the drone when there is any (`Snapshot::wind`), the colour classes
  while landed; then link quality (commands and replies that got through,
  command delay, round trip), true and estimated position and the drift
  between them, the gesture in progress and the last pilot action (e.g. "L1
  held 1.2 / 3.0 s"), the stick overlay and held buttons of the active
  device. The 3D view draws the front range sensor's cone (`sensor_view.rs`):
  from the sensor along the nose, the profile's `range_cone_half_angle`, as
  long as the reading (blue) or out to `range_max` on a timeout (grey).
  Settings > Interface switches it off; the match view never shows it.

Both show the camera, the pilot device and a pause / slow-motion indicator.
On a course, the training view adds the course panel on the right (see
`docs/app-ui.md`, "Game modes and matches").

## The scene

`assets/scenes/free-flight.toml` describes the gym and, for runs without a
course file, the field. Every number
has a source: `official` ones name a document in `reference/` and a page,
`assumed` ones say why the value was picked. The loader refuses an official
value without a document, page and original wording, and an assumed one
without a note.

From the official documents:

| Value | Source |
| --- | --- |
| Field perimeter 20' x 20' (6.096 m) | Game Element Assembly Instructions v1.2, p40 (5.1 step 1) |
| Pilot station about 3' (0.914 m) deep, adjacent to the field | Game Manual v1.1, p13 (1.5.1 definitions) |
| Flight zone height limit about 10' (3.048 m) | Game Manual v1.1, p12 (1.5.1 definitions) |
| Boundary variance ±3" | Game Manual v1.1, p48 (7.3.2) |

The pilot station sits outside one side of the perimeter and the drone starts
on the floor adjacent to it, within arm's reach of the pilot (manual p41-42,
figure 5.2 and 5.2.2). The documents give no netting, gym, lights, the station's
length or position along its side, or the start strip's size; those are
assumed and listed in the file. The net is drawn at the flight zone height
limit as a see-through boundary.

The sim's frame has its origin at the drone's start point on the floor, x
pointing into the field away from the pilot. The drone's start pose faces +x,
so it starts with its nose (red props) pointing away from the pilot.

`assets/scenes/drone-model.toml` holds the drone's look (hub size, colours,
LEDs, prop blur threshold, blob shadow). Its outline, motor spacing, prop
diameter, rotor height and centre of mass height come from the drone profile,
so the model is 138.8 x 138.5 x 34.8 mm (the guards' outer edge sits on the
square outline, so both spans come out at the smaller 138.5 mm). Red props are at the front.
The body LED follows `Snapshot::led` (light modes: hold, blink, double blink,
dimming, fade in/out and rainbow, one cycle per `interval` ms, all timings
assumed); before any light packet it's drawn dim white because the real
power-on colour isn't recorded. The four navigation LEDs are green at the front
and red at the rear (assumed, hardware check). Props spin at the snapshot's
motor speeds and turn into a translucent disc above 60 rad/s. The disc is
always drawn (transparent while the blades show) so its pipeline is built at
startup, not at the first takeoff.

## The room follows the environment

`scene/env_visuals.rs` reads the environment the sim runs (not the physics
form) every frame and rebuilds only what changed, so the room shows what the
sensors get. It follows the enabled M4 groups in both realism modes (Ideal
switches the effects off, not the room); a disabled group looks like the scene
file.

- **Floor surface**: the gym floor's material: maple strips (hardwood), grey
  2 ft foam tiles (competition mat), dark blue-grey carpet, near-white glossy
  30 cm tiles (low roughness, high reflectance) or light grey concrete.
  Procedural textures, made on first use and cached (one 512 px texture each).
  Look only: the optical and infrared properties are sim-core's data.
- **Light level**: the overhead light and the ambient light follow the lux
  value with the scene file's direct / ambient split, and the ceiling panels
  dim with it. The camera exposure stays fixed (`lights.exposure_ev100`), so a
  dim room looks dim.
- **Sun patches**: unlit additive discs on the floor with a soft rim, brighter
  the more they outshine the room (log scale, capped so the floor shows
  through). No extra lights, so every quality preset can draw them.
- **Vents, fans, doorways**: a grille for a vent, a disc on a stand for a fan,
  a dark opening for a doorway, each with a sky-blue arrow along the jet
  (0.25 m per m/s, at most the reach). The arrows are training aids and only
  show in the training view.

## The sim world

`scene/world.rs` builds the gym's part of the range sensors' world from the
scene file: the four gym walls and the bleacher rows as boxes
(`room_world`). With a course, the course module hands the emulator the
course together with this room (`SimLink::set_course`, see "Courses" below);
the course brings its own solids, floor patches and perimeter nets
(`courses::world::build_world`). Without a course file the scene file's field
net is added instead (`sim_world`): four net panels from the floor to
`net.height` that return an infrared ray with `net.ir_hit_probability`
(assumed 0.1, about the area the cords cover; a hardware check). The world
stays over resets; walls a script adds through the control port go on top.

## Courses

Every mode flies a course file (`docs/courses.md` describes the format):
free flight flies `assets/courses/free-flight.json`, the drills
`assets/courses/drills/*.json` and the competition fields
`assets/courses/fast-track/*.json`. The course module
(`crates/app/src/course/`) puts the active course into the scene and the sim.

Courses are read against the element library `assets/courses/elements.json`
(the copy built into the binary if the file is missing or broken) and
validated. A course that parses but breaks one of the validator's rules (for
example two elements overlapping by a few centimetres) still loads: its
problems are logged and listed under the course in the menus, so a small
slip in a data file doesn't lock a field away. A file that doesn't parse
can't be chosen.

**Frames.** The course frame is the sim's world frame (x away from the main
pilot station, y left, z up). The one sim-to-Bevy conversion stays in
`frames.rs`.

**Element meshes** (`course/meshes.rs`). The element library describes each
element as simple parametric parts (`courses::visual::VisualPart`). Every
shape becomes a mesh in the part's own frame: boxes, cylinders along their z,
tori and flat discs and rings in their x-y plane (both faces), spheres, and
three shapes swept along a path: a band (a flat strip, its width inside the
path's plane and its thickness out of it, as for the arch banners), a round
tube (rotation-minimising frames, capped unless the path is closed) and an
open U channel (a floor and two side walls, open on top, tilting with a
ramp). The geometry is built and tested without Bevy, then mapped to Bevy's
axes once. `part_mesh` and `part_transform` are public; the editor uses them.

**Materials.** Each part keeps its real colour. The material sets the
finish: fabric (rough, a fine weave texture, both sides drawn), plastic
(semi-gloss, both sides), metal, foam (matt), vinyl (semi-gloss; a
programming mat also gets a printed grid with a dark border, an assumed look
since the documents don't show the print), netting (see-through cords),
wood, cloth (matt, woven) and sim-only markers, which are translucent and
only drawn in the training view. Roughness never goes below 0.3, so nothing
washes out under the overhead light. Parts of the same look share one
material, and the fixed parts of an element are merged into one mesh per
look (an arch is a fabric mesh and a metal mesh), which keeps the alliance
field's draw calls low; parts of game pieces stay separate.

**The field.** The course's perimeter is drawn as white floor lines (the
scene file's line width) with the net around it when the course has one (the
scene file's mesh, post and opacity look), turned with the perimeter.
Stations are flat floor markings: pilot stations red or blue by team (the M3
blue without one), visual observer stations grey, loading stations yellow
(assumed colours). Each start spot is a translucent disc with a bar pointing
along the start heading (training view only).

**The gym** keeps its place relative to the field. It hangs under one root
that moves so the scene file's field centre lands on the course's field
centre (`scene/field.rs`, `ActiveField::room_offset`). A course without a
perimeter (the solo field, the drills) is framed by its elements, starts and
drawn parts plus 0.6 m (assumed). The scene file's own field markings and
net only show while no course is active. The sim's room world moves the same
way, so sensors and pictures agree.

**Cameras.** The pilot station camera stands at the course's first pilot
station, at the pilot's own eye height (`camera.eye_height_m`) if set, else
the station's `eye_height`, else the scene file's 1.6 m. The top-down
camera, the mini-map and the position grid frame the course's field.

**Game pieces.** Parts that belong to a game piece (balls, switch plates,
blocks, bean bags) take their pose from the emulator's pieces snapshot every
frame (`SimLink::pieces`). A part keeps its offset from its piece: the offset
is taken from the pieces' start state (`Pieces::new` on the course's piece
setup), so a plate pivots round its switch's hinge.

**Highlights.** In the training view, the parts of an element glow green
for 1.5 s when the scorer reports an event at that element (a gate passed, a
landing).

**Hot reload.** The active course's file, its rules file and the element
library are polled once a second (`courses::watch::CourseWatcher`). A change reloads the
course: the scene is rebuilt and the sim gets the new course; the drone stays
where it is. A file that no longer loads keeps the old course and raises a
warning banner.

**Startup.** The app loads the free flight course at start (behind the main
menu). `--course`, `--mission` or `CODRONE_SIM_COURSE` load another one and go
straight to flight; `CODRONE_SIM_MATCH=start` starts a match at once (see
`docs/app-ui.md`, "Test hooks").

**Emulator API.** Everything the app asks the emulator about courses and
matches goes through `SimLink`'s passthroughs (`set_course`, `clear_course`,
`course`, `reset_to_start`, `match_start`, `match_stop`, `match_state`,
`manual_entry`, `load_ball`, `pieces`), which call the one adapter
`course/emu.rs` over `Emulator`'s course API (`docs/emulator.md`). The
emulator runs the match and the scorer on the physics thread every tick, so a
match scores the same in the app and headless; `course/emu.rs` turns its
`MatchState` into what the app shows for the drone it flies (match-wide rows
and events included). `SimLink::set_course` builds the gym's walls around the
course's field and hands both over; the emulator puts the drones on their
start spots. `R` (reset) puts the drone back on the course's start spot,
landed; during a match the match is told (a reset in solo autonomous), and a
match whose rules allow no resets refuses it (logged).

## Threads and latency

- The physics thread (device-emulator) steps sim-core at 1 kHz on its own. The
  render loop never blocks it.
- controller-io reads the controller and gamepads on their own threads and
  calls the app's sink for every sample on that thread. The sink forwards the
  sample to the emulator's `PilotSender`, which runs the emulated controller
  firmware right there, so a controller sample reaches the radio link model
  without waiting for a frame. The perf overlay shows the measured "input to
  radio" time.
- The keyboard is sampled once per frame in `PreUpdate` (keys only exist per
  frame) and sent the same way.
- Every frame reads the latest physics snapshot once in `PreUpdate`
  (`SimLink::latest`) and draws it directly. Physics publishes a snapshot every
  1 ms, so what's drawn is at most about 1 ms older than the read, well under
  a frame. Interpolating between two snapshots (as the spec's architecture
  section suggests) would only add latency at a 1 kHz physics rate, so it's not
  done.

## Quality presets

| Preset | Shadows | Shadow map | MSAA |
| --- | --- | --- | --- |
| Low (school laptop, integrated graphics) | blob shadow only | - | off |
| Medium (default) | blob + overhead light shadow maps | 2048 | 4x |
| High | blob + overhead light shadow maps | 4096 | 4x |

The drone's blob shadow is drawn on every preset (a depth cue). Presets apply
live. `video.resolution_scale` (0.5 to 1) renders the 3D view into a smaller
offscreen image that is stretched to the window; the UI stays at full
resolution. `video.vsync` is off by default (lowest latency present mode);
`video.fps_cap` caps the frame rate (off = uncapped).

## Performance overlay and benchmark

F4 shows FPS and the 1% low (the frame rate of the slowest 1 % of frames), the
median and maximum frame time, a frame-time graph, the physics step time
(budget 200 µs), the age of the active device's latest sample when the frame
read it, and the emulated controller's input-to-radio time.

`--benchmark out.csv [--seconds N]` flies a fixed flight on the pilot path (the
keyboard path, driven by a script): 1 s idle, an L1 hold to take off, a stick
circuit (forward, right, back, left, yaw) repeated, then an L1 hold to land.
It writes one row per frame (`frame,t_s,frame_ms,physics_step_us,flight_state,height_m,warmup`)
and a summary as `#` comment lines at the end, and prints the summary: median
frame time, mean FPS, 1% low FPS, max frame / median, mean physics step time,
whether the drone flew. The first 2 s are warm-up (shader compilation) and are
left out of the summary. Frame rates under a software renderer (llvmpipe, CI)
mean nothing; the real benchmark log comes from the school laptop:

Example summary (debug build, llvmpipe under xvfb, so the numbers only prove
the run works):

```text
benchmark written to /tmp/b1bench/bench-low.csv
quality: low
frames_measured: 449
median_frame_ms: 40.796
mean_fps: 19.5
one_percent_low_fps: 1.9
max_frame_ms: 1758.811
max_over_median: 43.11
physics_step_us_mean: 23.65
drone_flew: true
max_height_m: 0.85
```

On the laptop:

```bash
cargo run --release -p app -- --benchmark bench-low.csv --quality low --seconds 60
```

## Startup

The log reports `first frame (Menu) N s after launch`: from the start of
`main()` to the end of the first frame. A debug build under llvmpipe takes
about 0.35 s here (8-core i7, the emulator and scene included); the spec's
budget is 3 s to the main menu.

## Headless screenshots

```bash
LD_LIBRARY_PATH=$HOME/.local/lib/xvfb-extra/usr/lib/x86_64-linux-gnu \
  xvfb-run -a -s "-screen 0 1920x1080x24" \
  target/debug/realistic-codrone-sim --fly-demo --camera chase --screenshot /tmp/chase.png --frames 60
```

## Code layout (crates/app/src)

| Module | What |
| --- | --- |
| `main.rs` | registers the plugins |
| `args.rs` | command line |
| `settings.rs` | the settings file |
| `shared.rs` | app state, flight view, open panels, banners |
| `frames.rs` | the one sim (z up) to bevy (y up) conversion, positions and rotations |
| `sim_link.rs` | the emulator, the input hub, routing, banners |
| `pilot_input.rs` | key bindings, keyboard flight, sim keys |
| `scene.rs`, `scene/` | the scene file, procedural textures, the gym and field, the active field and where the gym goes (`field`), the room following the environment (`env_visuals`), the sim world (`world`) |
| `course/` | courses: element meshes and materials (`meshes`), the course scene (`scene`), game modes and the match flow (`mod`, `ui`, `flow`), personal bests (`bests`), the emulator adapter (`emu`) |
| `editor/` | the course editor and the free flight sandbox (`docs/editor.md`) |
| `drone_view.rs` | the drone model, props, LEDs, blob shadow |
| `sensor_view.rs` | the front range cone (training view) |
| `camera.rs` | the cameras, mini-map, grid |
| `hud.rs` | training view, banners (the match timer and score are in `course/ui.rs`) |
| `perf.rs` | quality presets, resolution scale, frame cap, overlay, benchmark |
| `automation.rs` | start options, fly demo, screenshots |
| `calib/` | the calibration screen and the drone profile picker (`docs/app-ui.md`, "Calibration") |
| `setup/` | the Python setup: `--setup-python` and the first-run wizard (`docs/app-ui.md`, "Python setup") |
| `ui/`, `sound.rs` | menus, panels and audio (`docs/app-ui.md`) |


## Window size and benchmark logs

`--window 1920x1080` sets the window size in physical pixels and `--fullscreen` opens borderless fullscreen on the current monitor. The benchmark summary records the window size and the GPU adapter, so a log shows which machine and resolution it belongs to. The M3 benchmark log is taken with `--window 1920x1080 --quality low --benchmark bench.csv` (or `--fullscreen` on a 1080p screen).
