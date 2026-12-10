# Hardware check 5: controller mapping on the real drone

This check confirms or corrects the simulator's controller mapping (`docs/controller.md`, "The emulated controller firmware"). The owner flies the **real** drone with the **real** controller. Part B then repeats each row in the simulator.

Write the results into `docs/hardware-notes.md` with the date, edition (standard or JROTC) and the drone and controller firmware versions. A phone video of part A helps with the timings.

## Safety first

- Fly in an open indoor area with nothing fragile around, **below 3 m**, and **never over or toward people** (manual p.4–7).
- A second person stands next to the flying area, ready to catch or switch off the drone. The pilot keeps the drone in sight.
- Use a fresh, fully charged battery. Check that every propeller is undamaged, on the right motor and pushed fully on (manual p.18–19).
- The controller is **not** connected to a computer, so it is in the remote-control state, not LINK (manual p.22–23).
- The emergency stop is tried **only from a low hover (about 30 cm) over a soft surface** (a mat or a folded blanket). The manual warns that a stop from above 3 m or at speed can damage the drone (p.16).
- Stop the session if anything behaves unexpectedly. Don't force crashes.

Equipment: a stopwatch (or a phone video with a timer), a tape measure, tape to mark the takeoff spot, and a soft mat.

## Part A: on the real drone

Do the steps in order. Note what happened and the time you measured.

| # | Do this | Record | Simulator assumes |
| --- | --- | --- | --- |
| A1 | Drone on the mat, landed. **Press and hold L1**; start the stopwatch on the press. Let go as soon as the motors start. | Seconds from press to motor start. Did it take off at the moment you held, or after you let go? | Takeoff at 3.0 s, while still held (manual p.15) |
| A2 | Hovering at about 1 m: hold L1 again until it lands. | Seconds to the landing start | Land at 3.0 s, while held |
| A3 | Landed: tap L1 (shorter than 0.5 s) 3 times and read the screen's top-left corner after each tap. Then hold L1 for about 1.5 s and let go (no takeoff). | The S1/S2/S3 sequence. Does a 1.5 s hold change the speed? | Each short press steps S1 → S2 → S3 → S1; a hold longer than 1 s changes nothing |
| A4 | Landed: push **both sticks down and toward the middle**, then push the **left stick up**. Repeat once with a 3 s wait between the two moves. | Do the motors start at the first move? Does it take off and climb to a hover, or follow the throttle? Does the 3 s wait still work? | No motor start at the pose; left stick up within 2 s sends a normal takeoff |
| A5 | Hover low (about 30 cm) over the soft mat. **Hold L1 and pull the left stick down.** | Motors stop at once? Did you have to hold L1 first for some time? | Motors off immediately, no minimum L1 time |
| A6 | Hover at 1 m. Count how many **d-pad left** presses stop a slow drift to the right, then trim back. Hold d-pad Up for 2 s. | Presses needed, any beep, whether holding repeats the trim | 1 trim step per press, no repeat while held |
| A7 | Hover at 1.5 m or higher, with clear space all around. **Hold R1**, then push the **right stick** forward. Time how long R1 had to be held. Repeat for back, left and right if space allows. | Hold time before the flip is armed, flip direction for each push, does the drone move with the stick while R1 is held? | R1 held 1 s arms the flip, the right stick picks the direction, and the drone doesn't fly with the right stick while R1 is held |
| A8 | Fly 1–2 m away from the taped takeoff spot, then **hold H**. | Hold time until it reacts, what it does (fly back? land? height?), where it ends up (tape measure) | H held 1 s sends Return (not emulated yet in the simulator) |
| A9 | Tap R1 a few times; tap H. | LED colour order on drone and controller; backlight toggles | R1 cycles red, yellow, green, cyan, blue, magenta, white (assumed order) |
| A10 | Press L2, R2, S, P briefly while hovering. | Anything at all? | L2 and R2 do nothing; S and P only change screens |
| A12 | Hover at 1 m, then pull the left stick down slowly until it lands. Then a script: hover at 50 cm and `drone.move_distance(0, 0, -0.35, 0.3)`. | Height where it starts landing by itself (tape measure or video); does the script move land too? | Throttle descents land at 0.25 m (owner, by eye); position moves don't |
| A11 | Hovering, yaw with the left stick to the right. | Does the drone turn right (clockwise seen from above)? | Yes; the stick is sent with its sign flipped (`pilot.yaw_sign` = −1) |

If the controller's settings menu (hold S) offers other stick modes, note their names. The spec asks the simulator to mirror them.

## Part B: fly the simulator with the real controller

Setup: the drone is **switched off**. The controller is connected by USB. Run the simulator (or first `cargo run -p controller-io --example controller-probe` to see the controller working). The controller panel should show LINK, firmware 25.x and about 500 samples/s, with no drone warning.

Tick each row when the simulator matches what you saw in part A, or note the difference.

| ✓ | Input | Expected in the simulator |
| --- | --- | --- |
| ☐ | Left stick up / down | Climbs / descends |
| ☐ | Left stick left / right | Turns left / right |
| ☐ | Right stick up / down | Flies forward / back |
| ☐ | Right stick left / right | Flies left / right |
| ☐ | L1 short press | Speed S1 → S2 → S3 → S1 on the HUD |
| ☐ | L1 hold (landed / flying) | Takes off at about 1 m / lands, at the time measured in A1 and A2 |
| ☐ | L1 held + left stick down | Motors stop at once |
| ☐ | Both sticks down-inward, then left stick up | Takes off (compare with A4) |
| ☐ | D-pad (each direction) | Trim changes by the step measured in A6; the drift goes the opposite way |
| ☐ | R1 press | LED colour changes in the order seen in A9 |
| ☐ | R1 hold, then right stick | Flips in that direction (compare with A7) |
| ☐ | H press / H hold in flight | Backlight toggles / return home (shown as "not emulated" until it is) |
| ☐ | S, P, L2, R2 | Nothing that moves the drone |
| ☐ | Unplug the USB cable in flight | Sticks centre, the drone hovers, "lost signal" banner (the real behaviour is check 10) |
| ☐ | Press the controller's Mode button | Panel shows "not LINK", then LINK again within about a second |

Also report:

- anything that felt different, such as response delay, stick feel, or speed at S1/S2/S3;
- the probe's summary (it prints min/max per axis and the buttons pressed).
