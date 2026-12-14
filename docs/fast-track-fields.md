# Fast Track fields

This note records how the official Mission 2027: Fast Track fields were built:
the element library (`assets/courses/elements.json`), the two solo courses
(`assets/courses/fast-track/solo-piloting.json`, `solo-autonomous.json`), the
alliance course (`assets/courses/fast-track/alliance.json`) and the free-flight
enclosure (`assets/courses/free-flight.json`). It lists where every position
and dimension came from, every assumption, the changes between manual v1.1 and
v1.2 that affect the fields, what to recheck when v2.0 is published, and what a
team should measure on a real field.

The file format is described in `docs/courses.md`; scoring rules are described
in `docs/scoring.md`.

## 1. Sources

| Key | Document | Version |
| --- | --- | --- |
| `manual` | ADC Mission 2027: Fast Track Game Manual (`reference/adc-manual-v1.2.pdf`) | 1.2, 2026-11-10 |
| `setup` | ADC Mission 2027: Fast Track Game Element Assembly Instructions (`reference/adc-fast-track-field-setup.pdf`) | 1.2, 2026-11-10 |
| `kit` | Robolink product page for the 2026-2027 game element kit (contents list) | retrieved 2026-12 |
| `forum` | RECF forum thread "Keyhole measurements" (a community answer, not an RECF ruling) | 2026-09-09 |

Manual v1.1 (2026-09-29) and the v1.1 assembly instructions were used only for
comparison. Page numbers in `cite` entries are PDF page numbers; they match the
printed numbers in both documents.

Every number in the files carries a `source`:

- **official**: printed in a document (or computed from printed numbers only,
  such as a ring centre height from a printed bottom height and diameter).
- **figure**: scaled from a drawing or render. The `note` says how.
- **assumed**: picked where no document gives a value. The `note` says why.

Every `as_written` quote was checked against the documents: the manual against
its text layer, and the assembly instructions against an OCR pass of the page
images (their text exists only in images). One label (`82"` on setup p47) was
read from a zoomed render.

## 2. Methods used to scale drawings

Four methods were used.

1. **Printed dimensions.** Used wherever a step prints a number: the solo
   setup steps (setup p6-p12), the alliance steps (p40-p52) and the technical
   drawings of the switches and goals (p21-p23, p34-p38).
2. **Top-down plan, setup p40 (v1.2 track layout).** The page was rendered at
   6x (4752 x 3672 px). The perimeter's outer lines are at columns 522-525 and
   2940-2943 and rows 723-726 and 3142-3145, giving 10.075 px/in for the 240 in
   square. The plan also prints the gaps between the tracks (26", 42", 60",
   42", 65"). Scaled by those gaps it reads 9.6 px/in, because the drawn tracks
   are wider than real ones. Each track was traced with per-row and
   per-column colour scans to get the order of colours, the positions of the
   turns, and the number of pieces.
3. **Floor homography of the 3D renders.** The four perimeter corners of the
   setup p39 render (4x) were found with a Hough transform on the white
   perimeter lines and mapped to the 240 in square. This was used only for
   relations the v1.2 text does not give, such as which side of a track an
   arch foot stands on. The p39 render predates the 2026-11-10 update, so these
   values are approximate.
4. **Edge scaling of manual figure 5.2 (v1.2).** The goal-side perimeter edge
   was found by Hough transform. The pilot station and the drone starting
   strip were measured along that edge, with a vanishing point taken from the
   station's own edges to correct for perspective.

Measured values were rounded to the nearest inch or half inch. The documents
allow positions to vary by up to 3 in (manual 7.3.2).

## 3. Element library

All lengths are in inches and all angles in degrees.

| Type | Values | Source |
| --- | --- | --- |
| arch_gate | outer 102 x 74, inner 60 x 63, wire 102 | official, manual 1.5.2 p13. Setup p41 repeats the 102 in wire. |
| arch_gate | foot_span 30 | figure: the feet drawn on setup p6, scaled against the 42 in mat |
| arch_gate | band_depth 1 | assumed: the band is a fabric sleeve |
| keyhole_gate | outer 30, inner 24 | official, manual 1.5.2 |
| keyhole_gate | center_height 57 | official: the solo green keyhole's bottom is 42 in up (setup p9), plus the 15 in outer radius |
| keyhole_gate | stand_offset (added) | where the pole stands relative to the ring. The solo yellow keyhole hangs beside its pole on a T-bracket (setup p9). |
| cube | large 17 x 17 x 20, small 12 x 12 x 13 | official, manual 1.5.2 |
| cube | open_sides true | figure: drawn with an opening in each side. Manual 3.1.6 allows entry through any side. |
| landing_pad | outer 30, bullseye 10 | official, manual 1.5.2 |
| landing_pad | thickness 0.25 | assumed |
| landing_pad | mount and center_height (added) | official: on the alliance field the pads hang on the keyhole stands with their top 1-2 in below the ring (setup p46) |
| programming_mat | 96 x 42 | official, manual 1.5.2 |
| programming_mat | thickness 0.06 | assumed |
| tunnel | diameter 23.5, length 19 | official, manual 1.5.2 |
| tunnel | bottom 29 above the mat, vertical | official, setup p9; flown top to bottom, manual 3.1.10 |
| pillar | 12 high, 3 diameter | official, manual 1.5.3 |
| pillar | axis (added) | official: standing or lying on a blue segment, setup p43 |
| track | piece_length 12 | figure: 15 straights on track 1 span 1754 px on p40, which is 11.6 in per piece by the perimeter scale and 12.1 in by the printed gaps. p52 gives 12.1 in. |
| track | turn_radius 3 | figure: track 2's 180 degree legs are 6 in apart; track 3's two-piece 45 degree jog moves the track sideways by 18.7 in, which fits a 3 in radius |
| track | channel_width 1.5 | figure: 1.4 in beside the printed 5 in on p50. The p40 gaps leave 1.25 in per track. The p49 photo shows a little over half a 2.25 in floor board. |
| track | channel_depth 0.5, loading_raise 0.5 | assumed. Manual 1.5.3 says only "slightly elevated by an unconnected track segment". |
| goal | side 24 | official, setup p37 drawing (24.000) and manual 1.5.3 ("2' long") |
| goal | wall_height 1.674, wall_thickness 2.285 | official, setup p38 folded drawing (labels 1.672 and 1.674; the manual rounds to 2 in) |
| low_switch | plate 20.079 x 9.055 | official, setup p23 |
| low_switch | pivot 5.126 | official, setup p21. Base frame 11.000 x 6.558 (added params). |
| low_switch | rest_angle 30, travel 64 | figure: computed from the drawings. The plate underside is about 5.6 in up at the axle (5.126 + half a 0.84 in pipe). Its +x end rests on a 0.5 in rim 10.04 in away (asin 5.1/10.04 = 30 degrees). Its other end reaches the floor at 34 degrees the other way. |
| high_switch | pole 43 (higher) / 29 (lower) | official, setup p32 |
| high_switch | pivot_offset 5.906 (15 cm) | official, setup p34 |
| high_switch | plate 20.079 x 9.055, level plate 18 x 14 cm | official, setup p25, p34, p36 |
| high_switch | rest_angle 0 | official, "level at the start of each match" (p33) |
| high_switch | travel 60 | assumed |
| high_switch | wire_length 62 / 44 (added) | official, setup p33 |
| block | 3.25 x 1.25 x 0.75, 1.55 oz (43.94 g) | official, manual 1.5.3. The kit list calls it a "6” Block", which disagrees. |
| bean_bag | 2.5 square, 0.25 oz (7.09 g) | official, manual 1.5.3 |
| bean_bag | thickness 0.5 | assumed |
| ball | 1.65 diameter, 0.12 oz (3.4 g) | official, manual 1.5.3 |
| spiral | ring heights 25 / 35 / 45 | from setup p11 ("Mini keyhole 1 = 24”", 34, 44 to the brackets) plus 1 in to the ring centre |
| spiral | ring size 19.5 outer / 15 inner | forum: the manual gives no size; a community answer matches the ADC Pro teal keyhole |
| spiral | ring layout | 11 in out from the pole, each ring 90 degrees round from the last, rings 1 and 3 parallel to the mat edge (setup p11), flown counterclockwise seen from above (manual figures 3.1.9, 4.2.2) |
| zone, wall, color_card | drill markers | assumed. These are sim-only marker types, not RECF elements. |
| blackout_curtain | 60 x 72 | assumed. It is in the element kit but not in the Fast Track documents. |

Ounces were converted at 28.3495 g/oz.

The kit list agrees with the v1.2 layout. The kit has 8 x 45 degree turns and
2 x 180 degree turns, and the four tracks use exactly that many. They also use
53 green, 9 blue and 4 yellow straights. The kit has 59 green, 11 blue and 4
yellow, so 4 green pieces are left over to lift the loading ends.

## 4. Solo field (both solo courses)

**Frame.** The origin is on the floor at the middle of the start edge of mat 1.
Course x points away from the pilot station (across the mats), y runs along
the long section toward its far end, and z is up. Mats 1 and 2 form the long
section, from y = 0 to 192 between x = -21 and 21. Mat 3 forms the short
section, from x = 21 to 117 at y = 150 to 192, with its outer edge in line
with the end of mat 2 (setup p6, logos aligned).

| Element | Position (x, y) | Derivation |
| --- | --- | --- |
| mat_1, mat_2, mat_3 | centres (0, 48), (0, 144), (69, 171) | figure: the layout of setup p6 with the 96 x 42 in mats |
| arch_red | (0, 24), yaw 90 | official: 2' from the end of the long section (setup p7), centred on the mat |
| arch_blue | (33, 171), yaw 0 | official: 7' from the end of the short section (setup p7) |
| keyhole_green | (3, 72), centre 57 up | official: pole 6' from the end of the long section and 2' from the pilot-side edge (setup p8); ring bottom 42 in (p9) |
| keyhole_yellow | ring (65, 174), centre 34 up; pole (81, 174) | official for the pole: 3' from the end of the short section and 2' from its inner edge (setup p8). The ring bottom is 19 in (p9). The ring hangs beside the pole toward the long section; its 16 in offset is figure. |
| tunnel | (99, 168), bottom 29 up | official: centred over the small cube (setup p12), hung from the yellow pole by T-brackets and a 4 in pipe (p9). The pole is 19 in from the tunnel axis, which fits that bracket. |
| cube_small | (99, 168) | official: 12" from the end of the short section and 18" from its outer edge, both measured to the cube's sides (setup p12) |
| cube_large | (0, 104.5) | official: centred, its near side 8' from the start end (setup p12) |
| spiral | pole (3, 168) | official: 2' from both outer edges at the corner of the L (setup p10) |
| landing_pad | (0, 39) | official: centred, its edge on the red arch's wire, on the far side (setup p12, manual figure 3.0.1) |

**Scored directions.** A gate's local +x is its scored direction.

| Gate | Course direction | Figures |
| --- | --- | --- |
| arch_red | +y, away from the start | 3.1.3, 3.1.8 (phase 1) |
| keyhole_green | +y | 3.1.4, 3.1.8 |
| cube_large | any side (manual 3.1.6) | 3.1.6, 3.1.8 |
| spiral rings 1 / 2 / 3 | ring 1 on the +x side flown +y, ring 2 on the +y side flown -x, ring 3 on the -x side flown -y | 3.1.9, 4.2.2 |
| arch_blue | +x, from the long section into the short one. Phase 3 step 4 passes under it again in -x. | 3.1.3, 3.1.10 |
| keyhole_yellow | +y, toward the short section's outer edge. The loop (3.1.7) passes through, back over the top, then through again. | 3.1.4, 3.1.10 |
| tunnel | top to bottom | 3.1.5, 3.1.10 |

**Flight zone and stations.** The solo field has no perimeter: its flight zone
is bounded by the outer edges of the elements (manual 1.5.1).
`flight_zone_height` is 120 in (approximately 10', manual 1.5.1). The pilot
station is 36 in deep (official, 1.5.1) and runs along the whole long section
on the side away from the short section (figure 3.2.2). The visual observer
moves along the field (3.2.1.2), so there is no observer station.

The red arch's 102 in wire puts its feet 30 in beyond each mat edge, so one
foot stands inside the pilot station.

**Start.** The drone starts in the middle of the first foot of mat 1, at
(0, 6), which is official (manual 3.2.2). The heading of +y (toward the red
arch) is assumed.

## 5. Alliance field

**Frame.** The origin is on the floor at the centre of the 20' x 20'
perimeter. Course x points away from the pilot station, from the goal side
toward the loading side, against the ball flow. Course y points toward the
audience side (the side of track 1), and z is up. The derivations below use
plan coordinates u and v, as on setup p40 with the loading end at the top:

- u is measured from the audience-side perimeter;
- v is measured from the loading-side perimeter;
- x = 120 - v and y = 120 - u.

### 5.1 Tracks and goals

The track centrelines come from the printed gaps on setup p40, which run edge
to edge: 26", 42", 60", 42". With 1.5 in wide tracks the centrelines are at
u = 26.75, 70.25, 131.75 and 175.25. That leaves 64 in to the far perimeter,
not the printed 65 in; the 1 in difference is within the stated tolerance. The
loading ends are drawn at the perimeter, so they are placed at v = 3.

The pieces were counted on the v1.2 plan (p40). The order of pieces is given
in the files and the counts are:

| Track | Pieces from the loading end | End (u, v) |
| --- | --- | --- |
| 1 | 15 straights in a line: G G G B Y G G G G G B G G G G | 26.75, 183 |
| 2 | 9 straights, 180 degree turn left, 3 straights back (G B G), 180 degree turn right, 9 straights | 82.25, 183 |
| 3 | 5 straights, a 45 degree jog through 2 diagonal pieces, 8 straights | 150.5, 180.2 |
| 4 | 5 straights, then three single-piece 45 degree jogs, each toward the keyhole side, with B, then 5 G, then 1 G between them | 206.0, 185.2 |

All four tracks start with G G G B Y. The yellow straight is the scoring zone.
The turns are blue pieces. The plan shows the track 4 jogs stepping the same
way three times, and the v1.2 photo on setup p47 shows the same.

Each goal sits at the end of its track. The track enters a corner of the goal
and reaches about 5 in inside (setup p50), so the goal's centroid is
24/sqrt(3) - 5 = 8.9 in beyond the end of the track.

### 5.2 Arch gates

Setup p41 says: "Align the arch gates with the 1' marks on the tracks."

**Red arch.** Its feet are "along track 1". Manual figure 5.2 (v1.2) shows one
foot just outside track 1 on the audience side and the other between tracks 2
and 3, with the wire near the goals.

**Blue arch.** Its feet are "along track 4". Figure 5.2 shows one foot just
outside track 4 and the other between tracks 2 and 3, near the loading end.

**Placement.** In both files the foot near the outer track was moved to the
inner side of that track, 1.25 in from its centreline. The sim models the
arch band at full width (21 in) all the way down to the floor. Placed outside
the track, the band would rest on the track, and the validator rejects that
overlap. The move is about 10 in for the red arch (the p39 render puts that
foot about 9 in outside the track) and less for the blue arch.

- **Red wire:** at track 1's second-to-last 1' mark, v = 159, 24 in before the
  end. The p39 render puts it about 17 in before the end. At the last mark the
  30 in foot would reach into goal 1.
- **Blue wire:** at the first 1' mark, v = 15.

This is listed under field checks (section 9) and is a candidate to undo once
the arch leg model is narrowed, or the arch_gate/track pair is allowed to
overlap.

### 5.3 High switch assembly, keyholes and landing pads

The v1.2 page for step 5.8 (setup p47) shows the v1.2 track 4 and has no
"does not reflect" note. It prints three dimensions:

- 82" from the loading-side perimeter to the yellow keyhole's stand, along v;
- 38" on the floor from under the higher switch to block 1;
- 28" on the floor from under the lower switch to block 2.

The positions follow from those and the step 5.6 parts:

- The yellow stand is at v = 82. The higher switch is at the end of the 18 in
  pole, 17 in from the stand toward the loading side (v = 65). The green
  stand is 30 in further toward the pilot (v = 112). That gap comes from the
  32 in lower pole between the stands. The lower switch is centred on that
  pole (v = 97).
- Block 1 lies across the centre of track 4's first blue straight
  (u = 175.25, v = 45). Block 2 lies across the blue straight after the first
  jog (u = 185.5, v = 81.7).
- The 38" then puts the assembly line at u = 207.6 and the 28" puts it at
  u = 208.9. The mean, u = 208.3, is used, so the stands are 31.7 in from the
  keyhole-side perimeter.
- A check: from the pivot (pole height + 5.9 in) to the block is 61.4 in for
  the higher switch and 43.4 in for the lower one. The wires are 62 and 44 in
  (setup p33).

The keyhole bottoms are 64 in up (setup p45), so the ring centres are at
79 in. Landing pads hang under the rings with their tops 1.5 in lower (setup
p46: 1-2 in), so their centres are at 47.5 in. The blue pad is on the yellow
stand and the red pad on the green stand (setup p47 render). Bean bags start
on the green square at the end of each plate away from the wire, about 6 in
from the pivot (setup p48 artwork).

### 5.4 Low switches, pillars, cubes, balls

**Low switches** (setup p42) sit on the blue straights: the red ones on track
1, at pieces 4 and 11, and the black ones on track 3, at pieces 4 and 11. Each
plate's +x end rests on the track centreline, with the pivot 8.7 in to the
side away from the audience (manual figure 5.2).

**Pillars** (setup p43) are all on track 2:

- pillar_1 stands at the 2' mark (v = 27);
- pillar_4 stands 5' from the end of the track (on the last leg, v = 123);
- three horizontal pillars lie on the three blue straights of track 2 (on the
  first, middle and last legs).

The kit has 5 foam cylinders.

**Cubes** (setup p44) are 3 in from both perimeter lines. The small cube is
in the loading-side corner by track 1 and the large cube in the corner by
track 4.

**Balls** (setup p52). Two balls start on each of tracks 2 and 3, at positions
scaled from the plan (3.8 px/in in a 2.5x render, from the printed gaps):

- track 2: at the 6th connector of the first leg, and at the 3rd connector of
  the last leg;
- track 3: at the joint in the middle of the diagonal, and at the first
  connector after the jog.

Each ball's `at` value is its path length from the loading end, using the
library's piece length and turn radius.

**Loading stations.** There are 18 balls in each (setup p51, manual 1.5.3).
The stations sit just outside the loading-side perimeter, midway between
tracks 1 and 2 and between tracks 3 and 4 (setup p39 render, manual figure
5.2). Their 12 x 24 in tray size is assumed.

### 5.5 Stations and starts

Manual figure 5.2 (v1.2) shows the audience on the side of track 1, the pilot
station outside the goal side, and the visual observer station along the
loading side with the loading stations.

- **Pilot station.** Along the goal side it measures about 126 to 243 in from
  the audience corner. The files use the half of the goal side away from the
  audience, 36 in deep (manual 1.5.1), split into `pilot_red` (u 120-180) and
  `pilot_blue` (u 180-240).
- **Observer station.** It runs along the whole loading side, split into
  `observer_red` and `observer_blue`.
- **The split into team halves is assumed;** the figure shows one shared area
  for each.
- **Starts.** The drone starting strip lies inside the goal-side perimeter, at
  about u 121-229 and about 15 in deep. Drone 1 (red) and drone 2 (blue) start
  8 in inside the perimeter in front of their pilots (u = 150 and 210),
  heading +x. Which drone is which, and the heading, are assumed.

### 5.6 Flight path (manual 5.1.5) and gate directions

The manual's steps are:

1. green keyhole;
2. yellow keyhole;
3. under the blue arch;
4. around and under the red arch;
5. under the blue arch again.

Figure 5.1.5 predates the 2026-11-10 update. Its floor chevrons were mapped
with the homography, and gives this route:

- from the starting strip, along the keyhole side, through green then yellow
  (+x, away from the pilot): both keyholes' local +x is course +x;
- back toward the goals under the blue arch, toward the pilot: arch_blue has
  yaw 180, so its local +x is course -x;
- round the pilot side of the red arch and under it away from the pilot:
  arch_red's local +x is course +x;
- under the blue arch again, this time in course +x.

### 5.7 Net and floor

No document describes a net; the boundary is "PVC pipe, tape, rope, or cones"
(setup p40). A see-through net up to the 10 ft flight zone height keeps the
sim's drones inside, as in free flight (assumed; the validator reports it as
an assumed value). The floor is a maple gym floor, as in the setup p49 photo
(assumed for the sim).

## 6. Free flight

`free-flight.json` converts the M3 scene (`assets/scenes/free-flight.toml`)
to the course format, in metres:

- the 20' x 20' perimeter, with the origin at the drone start 0.3 m inside the
  pilot-side edge (x away from the pilot);
- a 10 ft net with an infrared hit probability of 0.1;
- a 3 ft deep, 3 m long pilot station with a 1.6 m eye height;
- a maple floor;
- no elements and no rules.

The gym, lights, net mesh and posts stay in the scene file.

## 7. Assumptions

| Value | Where | Why |
| --- | --- | --- |
| band_depth 1 in | arch_gate | the band is a fabric sleeve; matters only for collisions |
| foot_span 30 in | arch_gate | scaled from setup p6 (figure) |
| landing pad thickness 0.25 in, mat thickness 0.06 in, bean bag thickness 0.5 in | library | not given |
| channel_depth 0.5 in, loading_raise 0.5 in | track | not given |
| piece_length 12 in, turn_radius 3 in, channel_width 1.5 in | track | scaled (figure) |
| travel 60 degrees | high_switch | not given |
| mini keyhole 19.5 / 15 in and the ring offsets | spiral | forum answer and figure |
| net 120 in, IR probability 0.1 | alliance, free flight | no net in the documents |
| floor gym_hardwood | all fields | from the setup photo |
| eye height 63 in (1.6 m) | stations | the sim's default pilot eye height |
| team halves of the pilot and observer stations | alliance | the figure shows one area each |
| tray 12 x 24 in | loading stations | not given |
| headings at the start; drone 1 red, drone 2 blue | starts | not given |
| arch feet on the inner side of the outer tracks | alliance arches | sim arch leg model (section 5.2) |
| 30 in between the two keyhole stands | alliance | from the 32 in pole |
| marker sizes (zone, wall, color_card), blackout curtain | library | not RECF elements, or not described |

## 8. Changes from v1.1 to v1.2 that affect the fields

From the manual's change log (p4) and a comparison of the two versions:

- The track layout was revised to remove the 90 degree segments (manual
  1.5.3; setup 5.1 has the new layout and measurements). The tracks now jog
  with 45 degree turns and track 2 doubles back with two 180 degree turns.
- The wooden blocks were rotated (setup 5.10); they now lie across the blue
  segments of track 4.
- Loading stations start with 18 balls; v1.1 had 20 (setup 5.12, manual
  1.5.3).
- New step 5.13: two balls start on each of tracks 2 and 3.
- Manual 3.1.6: the large cube may be entered from any side.
- Manual 3.1.7: the keyhole loop must pass through the keyhole, return over
  the top between 10 and 2 o'clock, and pass through again.
- Manual figure 5.2 now shows the audience location and the field orientation.
- Setup pages 32-33 (high switch steps), 39, 41-45 and 51, and manual
  figure 5.1.5, still show the old layout. They are marked "does not reflect
  changes to the field layout made in the November 10, 2026, update".
  Positions taken from them are flagged in the notes. Setup pages 40, 46-50
  and 52 and manual figure 5.2 are current.

## 9. What to recheck when manual v2.0 lands (2026-12-22)

- **Track layout (setup p40, p52):** piece order, gaps, where the loading ends
  sit, and the ball positions on tracks 2 and 3.
- **High switch placement (setup p47):** the 82/38/28 in dimensions, pole
  heights and wire lengths.
- **Arch placement (setup p41):** whether a v2.0 picture shows the feet
  inside or outside the outer tracks, and at which 1' mark.
- **Ball counts:** loading station supply, and the balls on the tracks.
- **Figures 5.1.5 and 5.2:** flight path order and directions, pilot and
  observer stations, and the starting strip.
- **Solo field:** setup section 1 dimensions, and the loop and cube rules
  (3.1.6, 3.1.7).
- **Sizes in manual 1.5.2 and 1.5.3,** especially the block. The manual says
  3.25 in while the kit says "6” Block".
- **Pages marked as pre-update:** whether they have been redrawn. Any redrawn
  page should replace the render-based values in section 2, method 3.

## 10. Field checks

These are things a team can measure on a real field to replace figure and
assumed values:

1. The length of a straight track piece, connector to connector, and the
   centreline radius of the 45 and 180 degree turns.
2. The track's width and rim height. How much a loose piece lifts the loading
   end.
3. The mini keyhole outer and inner diameters, and where each ring's centre
   sits relative to the spiral pole and its bracket height.
4. The arch foot: its size and shape. Where the foot stands relative to track
   1 (red) and track 4 (blue) on a field built from the v1.2 instructions.
5. The arch band's width near the floor. This is what the arch_gate/track
   overlap question turns on.
6. Whether "the bottom of the keyhole" (42 in, 19 in, 64 in) means the outer
   or the inner edge of the ring. The files assume the outer edge.
7. The low switch's resting angle on the track, and how far it turns before
   its other end reaches the floor.
8. How far the high switch plate tips when the bean bag leaves it, and what
   stops it.
9. The block's size and mass. The manual and the kit disagree.
10. The distance between the two keyhole stands, which depends on how the
    32 in pole sits in its T-connectors.
11. The pilot and observer station extents used at events, and the starting
    strip.
12. Whether the front range sensor sees a net, if an event uses one.
