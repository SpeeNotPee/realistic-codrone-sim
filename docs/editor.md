# Course editor and sandbox

The course editor builds and changes course files (`docs/courses.md` describes the format) inside the app: elements of the element library, start spots, pilot, observer and loading stations, the field's perimeter, and the scoring rules. The free flight sandbox drops library elements into the course being flown. The code is in `crates/app/src/editor/`.

## Opening the editor

- **Main menu > Course editor** switches to `AppState::Editor`. The editor opens the course edited last (`editor.last_file` in the settings), else the course being flown, else a new empty field.
- **Esc** (or the toolbar's **Menu**) goes back to the main menu. With unsaved changes the editor asks first: save and leave, discard and leave, or cancel.
- For screenshots and tests, `CODRONE_SIM_EDITOR` opens the editor at startup. It takes a comma separated list: `open:<file>`, `new` or `new:free-flight`, `view:3d`, `select:<element or station id>`, `problems`, `rules`, `files`; for the sandbox `sandbox`, `drop:<type>` (repeatable) and `apply`.

```bash
CODRONE_SIM_EDITOR=open:assets/courses/fast-track/alliance.json,select:arch_red \
  target/debug/realistic-codrone-sim --no-devices --no-discovery --screenshot editor.png --frames 60
```

## Screen

| Part | What it does |
| --- | --- |
| Toolbar (top) | New (from a template), Open, Save, Save as, Undo, Redo, the view (Top-down / 3D), Fit, grid snapping and its size, the rotation step, track connector snapping, Validate, Scoring rules, Menu. The second line shows the course's name (`*` when unsaved), its file, counts and units. |
| Elements (left) | The library's types grouped by kit (field kit, game elements, markers) with their labels; hover for the type key and its description. Below: pilot, observer and loading stations and the start spot. Click one, then click the floor to place it (Shift keeps the tool for more). |
| Inspector (right) | The selection's properties, or the course's own (name, kind, mission, version, perimeter, net and flight zone heights, floor, description, sources) when nothing is selected. |
| Problems | The validator's errors and warnings. Clicking one selects what it is about and centres the view on it. |
| Scoring rules | A form over the course's rules. |
| Status line (bottom) | The last message, the pointer's floor position in course units, and the keys. |

The top-down view is orthographic, x (away from the pilot) up the screen and y to the left. The 3D view is a perspective orbit around the same point. Element ids, station ids and start spots are labelled on the floor. Grid lines closer than 8 pixels on screen are thinned out (every other line, so the ones drawn stay on the grid). **Show sources** in the inspector lists every parameter's source and citations under the parameters.

## Mouse and keys

| Input | Effect |
| --- | --- |
| Left click | Select an element, station or start spot (the smallest footprint under the pointer wins; stations and start spots before elements) or, with a tool armed, place it. An armed element type follows the pointer as a see-through preview, snapped to the grid. |
| Left drag | Move the selection along the floor. A click without moving only selects, so an element off the grid stays where it is. |
| Left drag on the handle | The yellow circle at the end of the selection's heading line: turn it to face the pointer. |
| Right or middle drag | Pan (top-down); in 3D right drag orbits and middle drag pans. |
| Wheel | Zoom. |
| Alt (held) | No snapping while moving or placing. |
| Q / E | Turn the selection left / right by one rotation step; Shift+Q / Shift+E by 90°. |
| Arrow keys | Move the selection by one grid step (up is +x, left is +y). |
| Delete, Backspace | Delete the selection. |
| Ctrl+D | Duplicate the selected element. |
| Ctrl+Z, Ctrl+Y (Ctrl+Shift+Z) | Undo, redo (200 steps). A whole drag is one step. |
| Ctrl+S, Ctrl+Shift+S, Ctrl+O, Ctrl+N | Save, save as, open, new empty field. |
| V | Switch between the top-down and the 3D view. |
| F | Fit the whole course in view. |
| Esc | Close an open dialog; else drop the armed tool; otherwise back to the menu. |

Keys are ignored while a text field has the keyboard.

## Snapping

All snapping works in the open course's units.

- **Grid.** Positions snap to multiples of the grid size. The size is stored in metres (`editor.grid_m`, default 0.1524 m) and shown and edited in the course's length unit (6 in for the Fast Track files). The grid is drawn over the perimeter with a heavier line every `editor.major_every` cells and the axes through the origin in red (x) and green (y).
- **Rotation.** Headings snap to 15°, 45° or 90° steps, or are free (`editor.angle_step_deg`). Headings are kept in (-180°, 180°].
- **Track connectors.** While a track is placed or moved, its start snaps onto another track's free end when it comes within `editor.connector_radius_m` (default 0.1 m), taking that end's position and heading, so the two pieces line up. Its end snaps onto another track's free start the same way. An end is free when no other track starts there. A duplicated track is placed at the original's end. Track ends are drawn as green (start) and orange (end) rings. The path is computed from the track's `segments`, `piece_length` and `turn_radius` (turns are arcs of `turn_radius` on the centre line); a test keeps it equal to the courses crate's track path, which the game pieces use.

Snapping applies to placing, dragging and nudging; typed values in the inspector are taken as typed.

## Editing elements

- **Place** with the palette. A new element gets the id `<type>_<n>` (the smallest free n from 1) and no parameter overrides, so the library's defaults apply.
- **Duplicate** gives the copy the original's id stem and the smallest free number from 2 (`arch_red` becomes `arch_red_2`, `track_1` becomes the next free `track_n`), the same parameters, and places it a little apart (a track continues at the original's end).
- **Rename** in the inspector. Ids must be unique and may not contain dots, quotes or spaces, because rules name triggers as `<id>.<trigger>`.
- **Parameters.** The inspector lists every parameter of the element's type with a widget for its kind (numbers, choices, true/false, text, lists) and its unit in the course's units. Overridden values are bold with a **reset** button; the others show the library's default (converted to the course's units, and following another choice where the library says so, as cube sizes do). Hovering a parameter's name shows its kind, default, range, choices, source, citations and note. A value is checked against the library before it is accepted (kind, choices, minimum and maximum, compared in the library's units); a rejected value leaves the course unchanged and says why in the status line.
- **Colours.** Elements with a colour parameter (`color`, `plate_color`) show a row of colour buttons.
- **Lists.** Track segments and spiral rings are edited as lists of objects: add (a copy of the last item), remove, and change each field; segment pieces, colours and sides are picked from the library's choices.

Element visuals come from the element library's geometry (`courses::elements`) drawn with the play scene's meshes and materials. An element type without visual parts is drawn as a flat translucent footprint in its colour. Selection is a yellow outline.

## Stations and start spots

Stations are placed from the palette. A new station gets the id of its kind (`pilot`, `observer`, `loading`, then `_1`, `_2`, ...), a 3' x 8' footprint (loading stations 2' x 2') and, for pilots, a 1.6 m eye height. These sizes are the editor's own defaults and are marked `assumed` with a note in the file. The inspector edits the id, kind, centre, size, heading, eye height, team (red, blue or none), and for loading stations the balls at the start and the tracks served.

A start spot is placed for the next drone number. The inspector edits the drone number, position, heading and starting battery (off = the environment's).

## Scoring rules

**Scoring rules** opens a form over the course's rules: objects are grids of fields, lists can grow (a copy of the last item) and shrink, numbers, strings and true/false values have their own widgets, and a field can be added to an object by name and kind. Each change is checked against the rules format (`courses::scoring::Rules`); a change that doesn't fit is kept in the form with the reason shown, and is not applied until it fits ("back to the rules in effect" drops it).

- Rules in their own file (the official courses name `../rules/*.json`): the form edits that file, and **Save** writes it too. Every course that names the file sees the change; **Put a copy into this course** makes the rules inline instead.
- Inline rules are saved inside the course file.
- A course without rules can name one of the files in `assets/courses/rules/` (once the course has been saved, since the path is relative to its folder) or copy one in.

## Validation

**Validate** runs the course validator (`courses::validate`, owned by the courses crate) and lists its problems, errors first. It checks, among others: unknown element types and parameters, parameter values against the library, duplicate ids, overlapping elements, stations and start spots, missing citations in official courses, and rules that name triggers no element offers. The loader refuses a course with errors, so a course with errors can be saved (to keep the work) but not flown until fixed. The editor itself opens broken courses so they can be fixed. Clicking a problem selects the element, station or start spot named in its location (`elements[3] (...)`, `field.stations[1]`, `start[0]`).

## Files

- **Open** lists the course files under `assets/courses` (the library, `schema/` and `rules/` are left out) and in the user's courses folder: `~/.local/share/codrone-sim/courses` (`%APPDATA%\CoDroneSim\courses` on Windows). A path can also be typed; a bare file name means the user's folder, and `.json` is added when missing. There is no native file dialog.
- **New** starts from a template: the empty field (the free flight enclosure without elements) or the free flight enclosure as it is (`assets/courses/free-flight.json`). New courses are of kind `custom`.
- **Save** writes the open file. **Save as** writes elsewhere. A rules path is relative to the course file's folder, so saving into another folder rewrites the path for the new folder; **Put the rules into the course file** embeds them instead, which makes the file self-contained.
- **Hot reload.** The editor polls the open file, its rules file and the element library twice a second. When the course or its rules change on disk and there are no unsaved edits, the course reloads in place, keeping the selection and the view. With unsaved edits it asks: reload (losing the edits) or keep the edits (the next save overwrites the file). A changed library reloads the library.
- **Closing the app** with unsaved edits writes them to `recovered/<name>.json` in the user's courses folder.

## Round trip

Saving is lossless:

- A course opened and saved without edits (or with edits that were all undone) is written back byte for byte, whatever its formatting.
- An edited course is written as canonical JSON (`LoadedCourse::to_json`, defined by the courses crate: declaration order, sorted maps, two-space indent, whole numbers without a fraction). Opening that text gives back exactly the edited course, and saving it again without edits gives the same bytes.
- Values the editor writes use the same number style: a whole number is written without a fraction.

The tests in `crates/app/src/editor/model.rs` check these for placement, moves, rotations, duplicates, deletes, parameters, colours, lists, stations, starts and rules files (`edits_survive_save_and_reload`, `saving_an_unedited_course_gives_the_same_bytes`, `save_as_elsewhere_rebases_the_rules_path`), and `every_bundled_course_round_trips` runs over every course file under `assets/courses`.

## Free flight sandbox

In free flight, **F6** (`editor.sandbox_key`) or the **Sandbox** button opens the sandbox panel. It works on a copy of the course being flown (or the free flight enclosure when none is loaded); nothing reaches the sim until **Apply**.

- Pick a type and **Drop in front of the drone** (1 m ahead, facing the way the drone faces) or **Click the floor** (the next click drops it; Shift keeps dropping).
- Click an element of the course to select it, drag it along the floor to move it (grid and connector snapping as in the editor; Alt for none), turn it with **left** / **right** (one rotation step) or **left 90** / **right 90**, and delete it with the **Delete** button or the Delete key. With the free orbit camera a left drag also turns the view; the pilot and top-down cameras leave the left button to the sandbox.
- New and changed elements are outlined in cyan and drawn as a preview; a live element removed in the sandbox is marked with a red cross.
- **Apply to the sim** hands the course to the app's active course, which respawns the scene and loads it into the sim (`SimLink::set_course`); the drone stays where it is. **Revert** goes back to the course the sim flies.
- **Save as course** writes a custom course file (the rules embedded) to the path given, by default `sandbox.json` in the user's courses folder. **Open in the editor** continues in the editor with the sandbox's course.

## Settings

`[editor]` in the settings file:

| Key | Default | Meaning |
| --- | --- | --- |
| `grid_m` | 0.1524 | grid size, m (6 in) |
| `major_every` | 4 | heavier grid line every n cells |
| `show_grid` | true | draw the grid |
| `snap_grid` | true | snap to the grid |
| `angle_step_deg` | 15 | rotation step (15, 45, 90; 0 = free) |
| `snap_connectors` | true | snap track connectors |
| `connector_radius_m` | 0.1 | connector snapping distance, m |
| `top_down` | true | open in the top-down view |
| `last_file` | none | the course opened or saved last |
| `sandbox_key` | "F6" | opens the sandbox panel in free flight |

## Code

| Module | What |
| --- | --- |
| `editor/model.rs` | `EditorDoc` (the course, its resolved rules, the library, the file, undo / redo, dirty state, save plans), the operations (`ops`), ids, footprints, track ends and connector snapping, picking, problem locations. Pure and unit tested. |
| `editor/geometry.rs` | Grid and angle snapping, floor frames, track paths, footprint shapes. Pure. |
| `editor/params.rs` | Library defaults in the course's units (lists too), `follows` defaults, units, checking a value against its spec. Pure. |
| `editor/files.rs` | Course file lists, templates, the recovery path. |
| `editor/form.rs` | The generic JSON form (rules, list params). |
| `editor/view.rs` | Camera, picking and dragging, element visuals, gizmos. |
| `editor/panels.rs` | The egui windows. |
| `editor/sandbox.rs` | The free flight sandbox. |
| `editor/adapter.rs` | The only calls into the courses crate's loader, writer, validator and geometry, the app's course scene, and the file watcher. |
