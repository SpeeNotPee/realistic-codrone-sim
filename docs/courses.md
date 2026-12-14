# Course files

This is the reference for the course file format, the element library, the
geometry each element type produces, the validator and the JSON Schemas. The
code lives in `crates/courses` (`course.rs`, `units.rs`, `library.rs`,
`elements.rs` with `elements/`, `validate.rs`, `world.rs`, `watch.rs`).
Scoring rules files have their own reference in `docs/scoring.md`; the
official fields are described in `docs/fast-track-fields.md`.

## 1. Files and folders

| Path | Contents |
| --- | --- |
| `assets/courses/elements.json` | The element library: every element type, its parameters and their defaults with citations. Built into the binary (`ElementLibrary::bundled`). |
| `assets/courses/fast-track/*.json` | The official Mission 2027: Fast Track fields (solo piloting, solo autonomous, alliance). |
| `assets/courses/free-flight.json` | The competition enclosure without a mission. |
| `assets/courses/drills/*.json` | Practice drills. |
| `assets/courses/rules/*.json` | Scoring rules, named by the courses (`"rules": "../rules/x.json"`). |
| `assets/courses/schema/course.schema.json` | JSON Schema of course files, generated from the Rust types. |
| `assets/courses/schema/elements.schema.json` | JSON Schema of the element library. |

A course file names its element types by library key and its rules file by
path. Nothing else is shared between files.

## 2. Units and frames

- **Lengths and angles in files** are in the units the file declares:
  `meta.units` in a course (`{"length": "in", "angle": "deg"}`), `units` in
  the library. Length units: `m`, `cm`, `mm`, `in`, `ft`. Angle units: `deg`,
  `rad`. Element `params` are in the course's units; library defaults, `min`
  and `max` in the library's units. Files are never converted on save: a
  value typed as `102` (inches) stays `102`.
- **Inside the sim** everything is SI (metres, radians, kilograms). The only
  conversions are in `crates/courses/src/units.rs` (`Units::length_si`,
  `angle_si`, `point_si`, `length_from`, and `number_unit_si` for plain
  numbers with a `unit`).
- **World frame = course frame:** x forward (away from the main pilot
  station, the way the pilot looks), y left, z up. `meta.frame` says in words
  where the origin is.
- **Element pose:** `x`, `y` is the element's origin on the floor; `z`
  (optional, left out when 0) lifts it for stacked elements; `yaw` turns the
  element's own x left from the course x. Each element's own frame: x forward
  (the pass direction of gates), y left, z up.

## 3. Sources and citations

Every number has a `source`:

| Source | Meaning |
| --- | --- |
| `official` | Printed in an official document. |
| `figure` | Scaled from an official drawing (no number printed). |
| `measured` | Measured on a real field or drone. |
| `assumed` | Nobody gave it; `note` says why this value. Each one is a field check. |

A `cite` is a list of `{doc, page, section?, figure?, as_written?, note?}`.
`doc` is a key of `meta.sources` (course) or `sources` (library); `page` is
the PDF page (the printed page number is the same in the RECF documents);
`as_written` keeps the original wording, e.g. `"approximately 102\""`.

## 4. Course file (`format: 1`)

```json
{
  "format": 1,
  "meta": {
    "name": "Fast Track: Solo Piloting",
    "kind": "competition",
    "mission": "solo_piloting",
    "season": "Mission 2027: Fast Track (2026-2027)",
    "version": "1.0.0",
    "units": { "length": "in", "angle": "deg" },
    "sources": { "manual": { "title": "...", "version": "1.2", "date": "2026-11-10", "file": "reference/adc-manual-v1.2.pdf" } },
    "description": "...",
    "frame": "origin at ...; x points away from the pilot station"
  },
  "field": {
    "perimeter": { "size": [240, 240], "center": [0, 0], "source": "official", "cite": [...] },
    "net": { "height": 120, "ir_hit_probability": 0.1, "source": "assumed", "note": "..." },
    "floor": "gym_hardwood",
    "flight_zone_height": 120,
    "stations": [{ "id": "pilot", "kind": "pilot", "center": [-150, 0], "size": [36, 96], "eye_height": 62, "source": "figure", "cite": [...] }]
  },
  "elements": [
    { "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0, "yaw": 0 }, "params": { "color": "red" }, "source": "figure", "cite": [...] }
  ],
  "start": [{ "drone": 1, "pose": { "x": -100, "y": 0, "yaw": 0 }, "battery": 100, "source": "official", "cite": [...] }],
  "rules": "../rules/fast-track-solo-piloting.json"
}
```

| Field | Required | Meaning |
| --- | --- | --- |
| `format` | yes | `1`. Another number is refused with "format N: this version reads course format 1 only". |
| `meta.name`, `meta.version` | yes | Display name; version of this file. |
| `meta.kind` | yes | `competition`, `drill`, `free_flight` or `custom`. Competition courses get the citation checks (section 8). |
| `meta.mission`, `meta.season`, `meta.description`, `meta.frame` | no | Mission id (`solo_piloting`, `solo_autonomous`, `alliance`, or a drill's id), season, text. |
| `meta.units` | yes | Units of every length and angle in the file. |
| `meta.sources` | no | Documents the citations name. |
| `field.perimeter` | no | The netted or marked boundary: `size` [along x, along y], `center`, `yaw`. None for the solo field, whose flight zone is bounded by its elements. |
| `field.net` | no | `height` and `ir_hit_probability` (0..1, the share of infrared rays that return from the netting). |
| `field.floor` | no | A surface key of `profiles/floors.toml`. |
| `field.lighting_lux`, `field.flight_zone_height` | no | Defaults for the environment. |
| `field.stations` | no | Pilot, observer and loading stations: `id`, `kind`, `center`, `size` [own x, own y], `yaw`, `eye_height` (pilots), `team`, `supply` (loading: balls at the start), `serves` (loading: track ids). |
| `elements` | no | Placed elements: `id`, `type` (a library key), `pose`, `params` (overrides of the library defaults, course units). |
| `start` | no | Per drone (1-based): `pose`, `battery` (%, None = the environment's). |
| `rules` | no | A path relative to the course file's folder, or an inline rules object. |

Every object takes `source`, `cite` and `note` where it carries numbers.
Unknown fields are errors (they are usually typos).

### Loading (Rust)

```rust
let lib = ElementLibrary::bundled();                       // or ElementLibrary::load(path)?
let course = LoadedCourse::load(path, &lib)?;              // read, resolve rules, validate
let course = LoadedCourse::parse(text, Some(dir), &lib)?;  // same from text; dir = the course's folder
let draft = LoadedCourse::load_unchecked(path, &lib)?;     // the editor: no validation
let problems = draft.problems();                           // errors and warnings
draft.save(path)?;                                          // canonical text (to_json)
```

- **Format errors** (`CourseError::Format`) name the JSON path and the line:
  `c.json: elements[1].pose.x: invalid type: string "fifty", expected f64 at line 17 column 55`.
- **Rules**: a path is read relative to the course file's folder and parsed
  with `scoring::Rules::parse`; a missing file is `CourseError::Io(path, _)`.
  Parsing text without a folder refuses a rules path. Inline rules get the
  same checks as a file.
- **Validation errors** fail `load` and `parse` with `CourseError::Invalid`,
  one line per error (`error: elements[0] (x).type: unknown element type ...`).
  Warnings never fail a load.

### Canonical saving

`LoadedCourse::to_json` (and `ElementLibrary::to_json`) write canonical
text: struct fields in declaration order, map keys (`sources`, `params`)
sorted by name, two-space indent, an object or list on one line when it fits
in 100 columns, whole numbers without a fraction (`102`, not `102.0`), and a
trailing newline. Loading that text gives the same course (`load(save(x)) ==
x`), and saving again gives the same bytes. Element params keep their file
values and units. The writer sorts maps itself, so the output doesn't depend
on serde_json's `preserve_order` feature (which stays off). The crate turns
on serde_json's `float_roundtrip` so that every float reloads bit for bit.

## 5. Element library (`assets/courses/elements.json`)

```json
{ "format": 1,
  "units": { "length": "in", "angle": "deg" },
  "sources": { "manual": { "title": "...", "version": "1.2" } },
  "types": {
    "arch_gate": {
      "label": "Arch gate", "kit": "field", "description": "...",
      "params": {
        "color": { "kind": "choice", "choices": ["red", "blue"], "default": "red" },
        "outer_width": { "kind": "length", "default": 102, "source": "official", "cite": [...] } } } } }
```

| Param field | Meaning |
| --- | --- |
| `kind` | `length`, `angle`, `number`, `count` (whole number), `choice`, `bool`, `list`, `text` (any string, e.g. an element id). A `choice` without `choices` takes any string too. |
| `default` | The value when an element doesn't set it (library units). |
| `choices` | The allowed strings of a `choice`. |
| `min`, `max` | Limits in the library's units (or `unit`). |
| `unit` | For `number`: `g`, `kg`, `oz`, `lb`, `s`, `ms`, `%`, `1`. The resolved value is SI (grams become kilograms). |
| `follows`, `defaults` | A param whose default depends on a choice param: `"width": {"kind": "length", "default": 17, "follows": "size", "defaults": {"large": 17, "small": 12}}`. |
| `source`, `cite`, `note` | As everywhere. |

`ElementLibrary::resolve(element, course_units)` (or
`LoadedCourse::params(index)`) merges the defaults with the element's
`params`, checks each value (unknown param, wrong kind, a choice not offered,
out of `min`/`max`, list items) and converts to SI. `Params::length`,
`angle`, `number`, `count`, `choice`, `flag` and `list` read the result.

`ElementLibrary::check` finds problems in the library itself: a default that
doesn't fit its kind, a pinned param missing (`library::PINNED`, the M5
contract's table), `follows` naming no choice param, an unknown `unit`, a
citation of an unknown document. `ElementLibrary::load` fails on them.

**List params** have a fixed object shape:

- `spiral.rings`: `{outer_diameter, inner_diameter, center_height, offset_x,
  offset_y (lengths), yaw (angle)}`; the first three are required. Ring 1 is
  the lowest.
- `track.segments`: `{piece: straight | turn45 | turn90 | turn180, color:
  green | blue | yellow, side: left | right}`; `side` is required for turns.

**Optional params every type may have** (when the library defines them):
`reflectivity` (number: infrared reflectivity of the element's solids,
default 1 = the sensors' reference target), `flow_texture` and
`ir_reflectivity` (numbers: the optical-flow texture and infrared
reflectivity of its floor patches, default the floor's own), `color` on
cubes and pillars (drawing colour only).

## 6. Element types

Every type produces, from its resolved params and pose (`elements::geometry`):
**solids** (`sim_core::Solid`, `element` = the element's index in the
course), **floor patches**, **scoring triggers** (world frame, SI, ids
`<element id>.<name>`) and **visual parts** (`VisualShape`, colour,
`Material`). `elements::{solids, patches, triggers, visuals}` give one list;
`course_triggers` and `course_visuals` collect every element in order. An
element whose params don't resolve has no geometry (the validator says why).

Shapes and numbers that no document gives are assumed (constants at the top
of `elements/gates.rs`, `field.rs` and `game.rs`); each is listed as a field
check in the M5 summary.

| Type | Params | Origin | Solids / patches | Triggers |
| --- | --- | --- | --- | --- |
| `arch_gate` | `color` (red, blue), `outer_width`, `outer_height`, `inner_width`, `inner_height`, `wire_span`, `band_depth`, `foot_span` | floor point mid-opening; x = pass direction, the opening spans y | The outer and inner outlines are half ellipses on the floor (assumed shape); the fabric band between them is 12 soft boxes, `band_depth` deep, that never reach into the inner opening. A rigid tension wire across y, 1 in above the floor (assumed), `wire_span` long; rigid feet along x, `foot_span` long, at its ends. | `.under`: Gate, normal = pass direction, `Arch{half_width: inner_width/2, height: inner_height}` |
| `keyhole_gate` | `color` (yellow, green), `outer_diameter`, `inner_diameter`, `center_height`, `stand` (tripod, base, none, ...), `stand_offset` (length, optional) | floor point under the ring centre; ring in the local y-z plane | Ring: 12 soft capsules (8 for rings under 25 cm mid radius) whose sides touch the mid radius, as thick as the ring. Stand: a rigid pole up to the ring, or with `stand_offset` (along the ring's y) a pole beside it up to the ring centre and a bracket to the ring (legs and base drawn only). | `.through`: Gate, `Circle(inner/2)`; `.over`: Gate along **-x**, `Sector{inner: outer/2, outer: outer/2 + 24 in, from: -60°, to: +60°}` (10 to 2 o'clock). The 24 in reach is assumed; a library param `over_reach` overrides it. |
| `spiral` | `rings` (list, see above), `stand` | floor point under the support | Each ring like a keyhole ring at (`offset_x`, `offset_y`, `center_height`), turned `yaw`; a pole up to the highest ring's bottom with an arm to each ring. | `.mini_1`, `.mini_2`, `.mini_3`: Gates, `Circle(inner/2)`, normal = each ring's x |
| `cube` | `size` (large, small), `width`, `height` (defaults follow `size`), `open_sides` (bool), `color` (optional, drawing only) | floor centre; faces at ±x, ±y | Soft. Top: a plate (as thick as the side border when the sides are open). Open sides: four corner posts and a bottom rail per side, border = 20 % of the width (assumed). Closed sides: four thin walls. | `.top`: Landing `CubeTop`, `Rect` of the top face at `height`; `.through`: Volume of the whole cube (open sides only) |
| `landing_pad` | `color` (red, blue), `outer_diameter`, `bullseye_diameter`, `thickness`, `mount` (floor, vertical; optional), `center_height` (optional) | floor centre (floor) or the floor point under the pad centre (vertical) | Floor: patches, disc `outer/2` and disc `bullseye/2`, colour class = `color`. Vertical (hung on a stand): a soft disc in the local y-z plane at `center_height`. | Floor: `.pad`: Landing `Pad`, `Disc(outer/2)`; `.bullseye`: Landing `Bullseye`, `Disc(bullseye/2)`; both at `thickness`. Vertical: none. |
| `programming_mat` | `length`, `width`, `thickness` | floor centre; x along the length | Patch: rectangle, no colour class. | none |
| `tunnel` | `diameter`, `length`, `bottom_height`, `axis` (vertical, horizontal) | floor point under the tunnel centre | 8 soft staves around an open middle. Vertical: from `bottom_height` up `length`; the stand pole stands beside the tube so nothing is under its bottom opening (assumed). Horizontal: axis along x, bottom at `bottom_height`, pole under it. | Vertical: `.top` and `.bottom`: Gates with normal -z (top to bottom), `Circle(diameter/2)`; `.through`: Volume. Horizontal: `.top` = entry at -x, `.bottom` = exit at +x, normal +x. |
| `pillar` | `height`, `diameter`, `axis` (vertical, horizontal; optional) | floor centre (pose z: on a track) | Soft cylinder (foam), standing or lying along local x. | none |
| `track` | `segments`, `piece_length`, `turn_radius`, `channel_width`, `channel_depth`, `loading_raise` | the start of the path (loading zone end) on the floor; x along the first segment | Rigid boxes `channel_width` wide and `channel_depth` high, one per straight run (collinear pieces merged), turns cut into chords of at most 45°; floor patches the same way, one per run of one colour (colour class = segment colour). The first piece ramps from `loading_raise` down to the floor. `elements::track_path` gives the centre line (`TrackPath::point_at`). | none (yellow pieces are scoring zones for the pieces model) |
| `goal` | `side_length`, `wall_height`, `wall_thickness` | floor centroid of the triangle; one corner along +x | Three rigid walls on the edges of an equilateral triangle. | none |
| `low_switch` | `plate_color` (red_white, green_black), `plate_length`, `plate_width`, `pivot_height`, `rest_angle`, `travel`, `base_length`, `base_width` (optional) | floor point under the pivot axle; x along the plate, +x toward the end resting on the track | Rigid support pole up to the axle; the base frame is drawn only. The plate is a game piece: a seesaw lying on the axle (1/2 in PVC, assumed), its middle over it; a positive `rest_angle` puts its +x end down. | none |
| `high_switch` | `pole_height` (the stand's cross pole), `pivot_offset` (axle above it; optional), `plate_length`, `plate_width`, `level_plate_length`, `level_plate_width`, `rest_angle`, `travel`, `wire_to` (element id), `wire_length` (optional) | floor point under the plate's pivot; x along the plate, +x toward the wired block | Rigid: the stretch of the stand's cross pole under the switch (along local y, as long as the plate is wide; the rest belongs to the stand), the hanger up to the axle, and the level plate under the plate's +x half. The plate is the switch piece: a seesaw on the axle, positive `rest_angle` puts its +x end down. | none |
| `block` | `length`, `width`, `height` | floor centre; x along its length | A game piece. | none |
| `bean_bag` | `size`, `thickness`, `on` (a high_switch id or empty) | where it starts; with `on`, x and y come from the pose and it lies on that switch's plate (z from the plate) | A game piece. | none |
| `ball` | `diameter`, `on` (a track id or empty), `at` (length along that track) | ignored when `on` is set: the ball sits in the channel `at` along the track (on the rims when it's wider than the channel) | A game piece. | none |
| `zone` | `size_x`, `size_y`, `bottom`, `top` | floor centre | none (drawn translucent) | `.zone`: Zone box from `bottom` to `top` |
| `wall` | `width`, `height`, `thickness` | floor centre; the face points along +x | Rigid box. | none |
| `color_card` | `color` (white, red, yellow, green, light_blue, blue, purple, black), `length`, `width` | floor centre | Patch: rectangle, colour class = `color`. | `.pad`: Landing `Pad`, `Rect` |
| `blackout_curtain` | `width`, `height` | floor centre; the panel spans y | Soft thin panel. | none |

Ball and bean bag `mass` params are plain numbers with `"unit": "g"`.

### Game pieces

Balls, bean bags, blocks and switch plates move during a match. They are
never world solids; the pieces model (`sim_core::pieces`) moves them and
pushes back on the drone. Their visual parts carry `piece: Some(PieceRef)`.
The index is the element's rank among the course's elements of that piece
kind, in element order:

- `Ball(n)`: the n-th `ball` element,
- `Block(n)`: the n-th `block`,
- `BeanBag(n)`: the n-th `bean_bag`,
- `Switch(n)`: the n-th `low_switch` **or** `high_switch` (both counted
  together).

`elements::piece_ref(course, index)` computes it; `courses::pieces` numbers
the pieces the same way. A piece part's `position` and `attitude` are its
pose at the start of a match. A piece may have several parts (a high
switch's plate and level plate); the app moves each rigidly with the piece:
`part_now = pose_now(piece) * pose_start(piece)^-1 * part_start`.

### The world

`world::build_world(course)` puts every element's solids and patches into a
`sim_core::World` and adds the perimeter's net as four `NetPanel`s from the
floor up to `field.net.height`, seen by the range sensors with
`field.net.ir_hit_probability`. There is no floor-wide colour: the colour
sensors read the patches. An empty course gives an empty world.

## 7. Scoring triggers

Triggers are typed in `triggers.rs` (owner: scoring). Rules name them by id
(`arch_red.under`, `spiral.mini_2`, `cube_large.top`, `landing_pad.bullseye`).
A gate's `up` is +z for standing gates and the element's +x for the
tunnel's horizontal openings.

## 8. Validation

`validate::validate(course)` returns every `Problem {severity, at,
message}`. `at` names the place: `elements[3] (arch_red).params.color`,
`field.stations[1] (pilot_red)`, `start[0] (drone 1)`, `field.perimeter`,
`rules`, `library`.

| Rule | Severity | Example message |
| --- | --- | --- |
| Unknown element type | error | `elements[0] (x).type: unknown element type "trampoline" (the library has ...)` |
| Unknown param | error | `...params.colour: "colour" isn't a param of arch_gate (it has ...)` |
| Wrong kind | error | `...params.outer_width: wants a length (a number), not "wide"` |
| Choice not offered | error | `...params.color: "green" is not one of red, blue` |
| Out of range | error | `...params.outer_width: above the maximum 200 (library units)` |
| List item | error | `...params.segments[2].side: a turn needs a side (left or right)` |
| Duplicate ids | error | `elements[1] (p).id: duplicate element id "p"`; `field.stations[1] (pilot).id: duplicate station id`; `start[1]: drone 1 has two starts` |
| Ids with `.` or spaces | error | `...id: ids can't contain '.' or spaces (trigger ids are <element id>.<name>)` |
| Overlapping elements | error | `elements[1] (p2): overlaps elements[0] (p1) by 2.5 cm` |
| Element references | error | `...params.on: no track "track_9" in this course`; `...params.at: beyond the end of track_1`; `...params.wire_to: no element "block_9"`; `field.stations[2] (loading_1).serves: no track "track_7"` |
| Station inside the field | error | `field.stations[1] (x): inside the field (stations stand outside the perimeter)` |
| Start outside the field | error | `start[0] (drone 1): outside the field` (the perimeter; without one, competition courses use the box around their elements) |
| Start inside a solid | error | `start[0] (drone 1): inside elements[0] (p)` |
| Field numbers | error | `field.perimeter.size: both sizes must be positive`; `field.net.ir_hit_probability: must be 0 to 1`; `start[3] (drone 4).battery: must be 0 to 100 (%)` |
| Unknown document | error | `elements[1] (pad).cite[0]: "setup" isn't a key of meta.sources` |
| Missing citation (competition) | error | `elements[0] (arch_red).cite: no citation (...)` for every element, station, the perimeter and every start, unless its source is `assumed` |
| Assumed value (competition) | warning | `elements[2] (p): assumed value in a competition course (...)` |
| No source (competition) | warning | `start[0] (drone 1): no source (...)` |
| Rules naming unknown triggers | error | `rules: names trigger "box.zone", which no element of the course offers` (`scoring::referenced_triggers`) |
| Library problems | warning | `library: types.ball: no param "at" (...)` |

**Overlaps.** Each element's solids, and its pieces' bodies, are taken as
boxes (capsules and cylinders by their bounding box). Two elements overlap
when a pair of their boxes intersects deeper than 0.5 in
(`validate::OVERLAP_TOLERANCE`, separating axis test). Pads, mats and cards
are flat patches and never overlap anything, so pads under cubes and pads on
cube tops are fine. Pairs of types meant to touch are allowed
(`validate::ALLOWED_OVERLAPS`): ball and track, block and track, low switch
and track, goal and track, ball and goal, pillar and track, bean bag and
high switch, keyhole gate and landing pad (pads hang on keyhole stands),
track and track.

## 9. JSON Schema

`assets/courses/schema/course.schema.json` and `elements.schema.json` are
generated from the Rust types with `schemars` (draft 2020-12; doc comments
become descriptions; the course schema includes the rules types). A test
checks that the committed files equal the generated ones. After changing a
course, library or rules type, regenerate them:

```sh
COURSES_WRITE_SCHEMA=1 cargo test -p courses --test schema
```

Another test checks every course and library file under `assets/courses`
against its schema with the `jsonschema` crate (a dev-dependency, default
features off: no HTTP or file resolving). Editors that understand JSON
Schema can use the files for completion while editing by hand.

## 10. Updating a field when the manual changes

The v2.0 manual is due 2026-12-22. Every field number and rule is data, so
an update is a data change:

1. Read the new manual's change log; list each changed dimension, position
   and rule with its page.
2. Add the new document to `meta.sources` (and the library's `sources`)
   with its version, date and file; keep the old entry while any citation
   still names it.
3. Element dimensions: change the defaults in `assets/courses/elements.json`
   with the new `cite` (`page`, `section`, `as_written`) and `source`.
4. Positions: change the poses in `assets/courses/fast-track/*.json`, again
   with their citations. Moved elements must not overlap (the validator
   says which).
5. New element shapes: add an optional param to the library (and, when the
   geometry needs it, a few lines in `crates/courses/src/elements/`).
6. Rules: change `assets/courses/rules/*.json` (see `docs/scoring.md`) and
   re-run the calculator cases.
7. Run `cargo test -p courses`: the files must load without errors, fit the
   schema and survive a save. Look at each warning (assumed values).
8. Bump `meta.version` of each changed file.

## 11. Hot reload

`watch::CourseWatcher::new(&course, Some(library_path))` polls the
modification time and size of the course file, its rules file and the
library file (no file system events, no extra dependency).
`changed()` returns true once after any of them changed, appeared or
disappeared; `changed_files()` lists them. The app polls a few times a
second and reloads with `LoadedCourse::load`, keeping the old course when
the new text has errors.
