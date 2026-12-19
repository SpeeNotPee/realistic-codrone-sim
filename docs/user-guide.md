# Realistic CoDrone Sim: user guide

This guide is for pilots and coders on a team in the REC Foundation Aerial Drone Competition. It covers installing the simulator, flying it, running your `codrone_edu` scripts on it, and fixing the usual problems. Read section 2 first: it gets you from download to flying in about 15 minutes.

Contents:

1. [What it is](#1-what-it-is)
2. [Quick start](#2-quick-start)
3. [For pilots](#3-for-pilots)
4. [For coders](#4-for-coders)
5. [Where your files live](#5-where-your-files-live)
6. [Troubleshooting](#6-troubleshooting)
7. [Uninstalling](#7-uninstalling)
8. [Getting help](#8-getting-help)

## 1. What it is

Realistic CoDrone Sim is a desktop flight simulator for the Robolink CoDrone EDU. It flies like the real drone, takes input from the real CoDrone EDU controller over USB (or a gamepad, or the keyboard), and runs your competition Python scripts written with Robolink's `codrone_edu` library without changing a line. It has free flight, practice drills, and the Mission 2027: Fast Track fields (solo piloting, solo autonomous, alliance) with official scoring. An Ideal mode gives a perfect drone; a Realistic mode adds drift, battery fade, air, drafts, lighting, floor, radio and drone wear.

It runs on Windows 10 and 11 (64-bit) and on Linux (Ubuntu 22.04 and 24.04 are the reference; Wayland and X11 both work). It works offline, except for one download of the `codrone-edu` library during the Python setup.

**Safety.** Keep the real drone switched off while you practise with the simulator. The simulator never sends flight commands to the real controller, but a script started outside the simulator can reach a real drone. Section 4.7 explains this.

## 2. Quick start

### 2.1 What you need

- A Windows 10 or 11 (64-bit) PC, or an Ubuntu 22.04 or 24.04 PC. Integrated graphics (Intel Iris Xe, AMD Radeon) are enough.
- For scripts: Python 3.9 or newer, and an internet connection once to download `codrone-edu`. Ubuntu already has Python; on Windows, install it from [python.org](https://www.python.org/downloads/) if you don't have it.
- Optional: the CoDrone EDU controller and a USB data cable, or a gamepad (Xbox, PlayStation or generic). The keyboard always works.

### 2.2 The steps at a glance

| Step | Windows 10 / 11 | Ubuntu 22.04 / 24.04 |
| --- | --- | --- |
| 1. Download | `realistic-codrone-sim_0.1.0_x64-setup.exe` | `realistic-codrone-sim_0.1.0_amd64.deb` (or the `.AppImage` for other distributions) |
| 2. Install | Run the file. At the blue SmartScreen window click **More info**, then **Run anyway**. No administrator rights are needed. | `sudo apt install ./realistic-codrone-sim_0.1.0_amd64.deb` |
| 3. Start | Start menu > **Realistic CoDrone Sim** | Show Applications > **Realistic CoDrone Sim**, or `realistic-codrone-sim` in a terminal |
| 4. Python setup | The **Python setup** wizard opens by itself: **Next**, **Install**, wait a minute | The same |
| 5. Fly | **Free flight**, then hold **E** for 3 s to take off | The same |
| 6. Run a script | Paste the command from the wizard's last page into PowerShell | Paste the command from the wizard's last page into a terminal |

The rest of this section explains each step.

### 2.3 Download

Download the file for your computer from the project's [Releases page](https://github.com/SpeeNotPee/realistic-codrone-sim/releases).

| File | For |
| --- | --- |
| `realistic-codrone-sim_0.1.0_x64-setup.exe` | Windows 10 and 11, 64-bit |
| `realistic-codrone-sim_0.1.0_amd64.deb` | Ubuntu, Debian and other distributions that use `apt` |
| `realistic-codrone-sim_0.1.0_x86_64.AppImage` | Any other 64-bit Linux |

<!-- TODO: confirm the Releases page has a published (not draft) release with these three files -->

### 2.4 Install

**Windows.**

1. Double-click `realistic-codrone-sim_0.1.0_x64-setup.exe`.
2. The installer isn't signed, so Windows shows a blue "Windows protected your PC" window (SmartScreen). Click **More info**, then **Run anyway**. Some school computers block this; ask your IT staff if there is no **Run anyway** button.
3. Follow the installer. It installs for your user only, so it doesn't need an administrator password. It adds a Start menu shortcut and an uninstaller.

<!-- TODO: walk through the Windows install, the wizard and the run command on a Windows PC; this part is written from the NSIS config and the setup code, not run -->

**Ubuntu (.deb).** Open a terminal in the folder with the download and run:

```bash
sudo apt install ./realistic-codrone-sim_0.1.0_amd64.deb
```

The `./` matters: without it `apt` looks for a package online. `apt` also installs the Vulkan graphics driver (`mesa-vulkan-drivers`) and `python3-venv`, which the Python setup needs, and the package installs the udev rule that lets you use the real controller (section 3.6).

**Other Linux (AppImage).** Make the file executable and run it:

```bash
chmod +x realistic-codrone-sim_0.1.0_x86_64.AppImage
./realistic-codrone-sim_0.1.0_x86_64.AppImage
```

The AppImage mounts itself with FUSE, which Ubuntu 22.04 and 24.04 desktops already have (the `fuse3` package). It is built with the newer AppImage runtime, so it doesn't need `libfuse2` (`libfuse2t64` on 24.04), which older AppImages ask for. If it says `Cannot mount AppImage, please check your FUSE setup` or `No suitable fusermount binary found`, install `fuse3`, or add `--appimage-extract-and-run` after the file name. The AppImage does not install the udev rule; see section 3.6 for the controller.

**Graphics on Linux.** The simulator draws with Vulkan. Ubuntu with Intel or AMD graphics needs the Mesa Vulkan driver, which most desktop installs already have. If the window doesn't open, install it with `sudo apt install mesa-vulkan-drivers` (section 6). NVIDIA cards use the NVIDIA driver from **Additional Drivers**.

### 2.5 First launch and the Python setup

Start the simulator from the Start menu (Windows) or the application list (Linux). On the first launch the **Python setup** wizard opens over the main menu. It gets your computer ready to run `codrone_edu` scripts on the simulator. It has four pages:

![The Python setup wizard, first page](images/user-guide/python-setup.png)

1. **Python.** The wizard lists the Pythons it found, marked **ready** or with the reason one can't be used. Keep the one it selected, or type the path of another one under **Another Python** and click **Use it**. Below, keep the recommended place to install:
   - Linux: **The simulator's own virtual environment** (`~/.local/share/codrone-sim/venv`). Ubuntu doesn't allow `pip install` into the system Python, so the simulator makes an environment of its own.
   - Windows: **Into the chosen Python, for this user**.

   Click **Next**.
2. **Options.** Leave **Install codrone-edu from PyPI (needs internet)** ticked. Robolink's library isn't shipped with the simulator, so it is downloaded once. Leave **Run codrone-sim enable** unticked for now (section 4.3 explains it). The page lists the commands the setup will run. Click **Install**.
3. **Install.** The setup installs `codrone-sim` (shipped with the simulator) and `codrone-edu`, then checks the result. This takes a minute or two. The simulator keeps running.
4. **Done.** The page names the Python and shows the command that runs the example script, with a **Copy** button. Copy it; you need it in section 2.7. Click **Close**.

If you click **Skip for now**, the wizard doesn't open by itself again. Open it at any time with **Python setup** in the main menu. On Linux you can also run the same setup in a terminal:

```bash
realistic-codrone-sim --setup-python
```

It prints each step and ends with the command that runs a script.

After the wizard, the main menu shows:

![The main menu](images/user-guide/main-menu.png)

### 2.6 Fly a course

1. In the main menu, click **Free flight**. You stand at the pilot station, looking at the drone on its start spot in the field.
2. **Keyboard:** hold **E** for 3 seconds. The drone takes off and hovers at about 75 cm. Fly with **W / S** (up and down), **A / D** (turn), and the arrow keys (forward, back, left, right). Hold **E** for 3 seconds again to land.
3. **Real controller:** plug it in with the USB cable while the app runs (drone switched off). The app switches the controller to LINK mode by itself. Hold **L1** for 3 seconds to take off, and fly as you would at a match.
4. Press **R** to put the drone back on its start spot, and **Esc** to go back to the menu.

To fly a real field: **Competition** > **Fast Track: Solo Piloting** > **Start match**. A 3, 2, 1 countdown starts the match timer, and the score shows at the top of the screen.

![Flying the solo piloting field from the pilot station, training view](images/user-guide/flying-solo-piloting.png)

### 2.7 Run your first script

Leave the simulator running. Open a terminal (Windows: PowerShell from the Start menu; Ubuntu: Terminal), paste the command you copied on the wizard's **Done** page, and press Enter. It looks like this:

**Windows** (the Python and user names differ on your computer):

```powershell
C:\Users\you\AppData\Local\Programs\Python\Python312\python.exe -m codrone_sim run "C:\Users\you\AppData\Local\Realistic CoDrone Sim\assets\examples\hello.py"
```

If the command starts with a quote (a path with a space in it), PowerShell needs `&` and a space in front of it; the wizard says so when that is the case.

**Ubuntu (.deb):**

```bash
/home/you/.local/share/codrone-sim/venv/bin/codrone-sim run /usr/lib/realistic-codrone-sim/assets/examples/hello.py
```

With the AppImage, the setup copies `hello.py` to `~/.local/share/codrone-sim/examples/hello.py` (the AppImage's own files disappear when it closes), and the command it prints uses that copy.

The drone in the window takes off, hovers for three seconds and lands. The terminal shows:

```text
Running codrone-edu library version 2.11
Pairing with the drone...
Detected CoDrone EDU controller at port SIM-DRONE-1
[codrone-sim] Flying the SIMULATOR (drone 1)
Connected to CoDrone EDU.
Battery = 100%
Battery: 100%
Taking off
Hovering for 3 seconds at 75 cm
Landing
Done
```

The line `[codrone-sim] Flying the SIMULATOR` tells you the script flies the simulator, not a real drone. You are done with the quick start.

To change the example, copy it to a folder of your own first:

- Windows: `copy "$env:LOCALAPPDATA\Realistic CoDrone Sim\assets\examples\hello.py" .`
- Ubuntu (.deb): `cp /usr/lib/realistic-codrone-sim/assets/examples/hello.py .`
- AppImage: the setup already put a copy in `~/.local/share/codrone-sim/examples/`; copy it from there. `./realistic-codrone-sim_0.1.0_x86_64.AppImage --appimage-extract usr/lib/realistic-codrone-sim/assets/examples/hello.py` also writes it, under `squashfs-root/`.

## 3. For pilots

### 3.1 The main menu

| Button | What it does |
| --- | --- |
| Free flight | The competition field enclosure and pilot station in a gym, with no mission and no timer. |
| Practice drills | Short drills with a timer or a score, and your personal best. |
| Competition | The Mission 2027: Fast Track fields: solo piloting, solo autonomous, alliance. |
| Scripts | Free flight with the Scripts panel open, to run a script from the app. |
| Calibration | Choose the drone profile the simulator flies, or make one for your own drone. |
| Course editor | Build or change a course. |
| Settings | Graphics, audio, interface, keys and input device. |
| Python setup | Opens the Python setup wizard again. |
| Quit | Closes the app. |

Below the buttons, a status line says whether the simulator runs and whether a script is connected, and the next line names the drone profile it flies. The simulator keeps running while the menu is open.

### 3.2 Free flight, drills and matches

**Free flight** has no timer and no score. Use it to get used to the drone.

**Practice drills** are the simulator's own exercises (not official REC tasks):

| Drill (as listed) | What it asks |
| --- | --- |
| Drill: hover box | Stay inside a 1 m square, 0.8 to 1.2 m up, for 30 s. |
| Drill: nose-in hover and pirouette | Hold facing the pilot station for 10 s, then turn 360° in place. |
| Drill: figure eight | A figure eight through two arches, then the other way round. |
| Drill: gate run | Arch, keyhole, arch, keyhole, in order. |
| Drill: precision landing | Land on each colour pad once; points by distance from the centre. |
| Drill: speed-level run | The gate run at speed levels 1, 2 and 3. |
| Drill: low-battery run | The gate run starting at 30 % battery. |
| Autonomous drill: move and land | For scripts: take off, under the arch, land on the pad 2 m ahead. |
| Autonomous drill: approach a wall | For scripts: approach a wall with the front range sensor and stop. |
| Autonomous drill: colour route | For scripts: land on the red, green and blue cards in that order. |

**Competition** lists the three Fast Track fields (Fast Track: Solo Piloting, Solo Autonomous, Alliance). Pick one to open the match setup: the start battery, the realism (Ideal or Realistic) and your personal best. **Start match** places the drone on its start spot and starts the countdown. **Fly without a match** loads the field only; press **Enter** later to start a match.

During a match:

- The timer and the live score are at the top centre.
- In the training view (section 3.3) the course panel on the right lists the tasks, the newest scoring events, and buttons for the calls a referee makes (for example a red card). On the alliance field it also has a button per loading station to load a ball; **B** and **N** do the same for stations 1 and 2.
- **R** puts the drone back on its start spot, landed. Solo autonomous allows this during a match, as the game manual does (the timer keeps running); solo piloting and alliance refuse it.
- **Stop match** in the course panel ends the match at once.

When the match ends, a summary shows the score line by line, a plot of the score over time and your personal best. **Run again** starts a new match on the same course, **Keep flying** closes the summary, **Main menu** goes back.

The desktop app flies one drone. On the alliance field you fly your own drone; a second drone for your partner is not available yet.

### 3.3 Views and cameras

There are two flight views. **Tab** switches between them.

- **Match view** shows only the match timer and score, like a real match.
- **Training view** adds the battery, speed level, flight state, height, speed, what the sensors read, the radio link, the stick positions, and the course panel. It also draws the front range sensor's cone.

**C** cycles the cameras:

| Camera | What you see |
| --- | --- |
| Pilot station (default) | Your eye at the pilot station, at 1.6 m. It turns toward the drone by itself (**T** switches this off); hold the right mouse button to look around. |
| Chase | Behind and above the drone. |
| Onboard | From the drone's nose. |
| Top-down | The whole field from above. |
| Free orbit | Drag to orbit, the wheel zooms, **F** follows the drone. |

**M** shows a small top-down map, **G** a position grid on the floor, and **[** / **]** narrow or widen the field of view.

### 3.4 The keyboard

The keyboard is the last resort: it works, but a controller or gamepad gives finer control. Its sticks ramp up over 0.4 s while you hold a key.

| Controller input | Key |
| --- | --- |
| Throttle up / down (left stick) | W / S |
| Turn left / right (left stick) | A / D |
| Forward / back (right stick) | Up / Down |
| Left / right (right stick) | Left / Right |
| L1 (tap: speed level, hold 3 s: take off or land) | E |
| L2, R1, R2 | Z, Q, V |
| D-pad (trim) | I, J, K, L |
| H, S, P | H, X, P |

Simulator keys (they never come from a controller):

| Action | Key |
| --- | --- |
| Reset the drone to its start spot | R |
| Pause / resume | Space |
| Slow motion 0.25x, 0.5x, normal | 1, 2, 3 |
| Emergency stop (motors off) | Backspace |
| Start a match | Enter |
| Next camera | C |
| Match / training view | Tab |
| Physics, Controller, Scripts panels | F1, F2, F3 |
| Performance overlay | F4 |
| Main menu | Esc |

You can change the key bindings in the settings file (section 5); the **Controls** tab of the settings page shows them.

### 3.5 A gamepad

Plug in an Xbox, PlayStation or generic gamepad. The layout follows the CoDrone EDU controller (Mode 2):

| Gamepad | Controller input |
| --- | --- |
| Left stick | Throttle and turn |
| Right stick | Forward, back, left, right |
| LB / L1 | L1 |
| RB / R1 | R1 |
| LT / L2, RT / R2 (past half way) | L2, R2 |
| D-pad | Trim |
| Back / Select / Share | H |
| Start / Options | P |
| Y / Triangle | S |

Gamepad sticks rest slightly off centre, so the simulator ignores the first 8 % of travel. The real controller has no such dead zone.

### 3.6 The real controller

The simulator reads the real CoDrone EDU controller over USB, with every stick and button behaving as on the real drone.

1. **Switch the drone off.** If a drone answers the controller, the app shows a red danger banner. Switch the drone off before you go on.
2. Plug the controller into the computer with a USB data cable. USB powers it; batteries aren't needed. Some cables only charge; if nothing happens, try another cable.
3. Start the app (or plug in while it runs). The app switches the controller to LINK mode, and the controller's screen shows it. When you close the app, it switches the controller back.
4. Open the **Controller** panel (**F2**) to check it: the controller should show as connected and in LINK mode, and the sticks move in the plot when you move them. **Start** in the centre-and-extent check tests both sticks.

The controller does on the simulator what it does on the real drone:

| Input | Effect |
| --- | --- |
| L1 tap | Next speed level (1, 2, 3, then 1) |
| L1 held 3 s | Take off when landed, land when flying |
| L1 held + left stick down | Emergency stop (motors off) |
| D-pad | Trim (up/down: pitch, left/right: roll) |
| R1 tap | Next LED colour |
| R1 held 1 s, then the right stick | Flip in that direction |

If you press the controller's **Mode** button, it leaves LINK mode; the app switches it back within a second. A warning banner shows if the controller doesn't switch to LINK.

**Which device flies.** Settings > **Input**: Automatic (the default: the controller, else a gamepad, else the keyboard), or one fixed device. While the drone is in the air the choice doesn't change: unplugging the active device in flight counts as a lost signal, with a banner.

**Windows.** The controller appears as a COM port without any extra driver.
<!-- TODO: confirm on a Windows PC that the controller shows up as a COM port with no driver (SPEC, still open) -->

**Linux.** Your user needs access to the serial port (`/dev/ttyACM0` or similar).

- The `.deb` package installs a udev rule (`/usr/lib/udev/rules.d/99-codrone-edu.rules`) that gives the logged-in user access and keeps ModemManager away from the port. If the controller was plugged in during the install and isn't found, unplug and replug it.
- With the AppImage, install the rule yourself. The AppImage carries a copy:

  ```bash
  ./realistic-codrone-sim_0.1.0_x86_64.AppImage --appimage-extract usr/lib/realistic-codrone-sim/packaging/linux/99-codrone-edu.rules
  sudo cp squashfs-root/usr/lib/realistic-codrone-sim/packaging/linux/99-codrone-edu.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```

  Then unplug and replug the controller.
- Or join the `dialout` group instead: `sudo usermod -aG dialout $USER`, then log out and back in.

`lsusb` should list `0483:5740 STMicroelectronics Virtual COM Port` while the controller is plugged in.

### 3.7 Realism and the physics panel

The simulator has two modes:

- **Ideal**: a perfect drone in still, standard air. It hovers without drifting. Use it to learn a course.
- **Realistic**: the drone drifts like the real one, the battery fades, and every environment factor you switch on acts on it. Practise in this mode before a competition.

Press **F1** in flight to open the **Physics** panel.

![The physics panel with the worst-case venue preset](images/user-guide/physics-panel.png)

- **Ideal / Realistic** at the top switches the mode at once.
- **Presets** fill the form with a set of conditions: Ideal, Home practice, Typical tournament gym, Worst-case venue and Worn drone. Nothing changes in the flight until you click **Apply**. **Revert** goes back to what the simulator flies now.
- **Randomize every run** draws new conditions from the preset's ranges at every Apply and every reset (**R**), so no two runs are the same.
- **Air**: temperature, humidity, and venue elevation or air pressure. Each has its own switch.
- **Groups**: drafts (wind, gusts, vents and fans), lighting, floor surface, radio link, battery health and drone condition. Each group has a switch and shows its effect size, for example how much thrust the air costs. These numbers come from the flight model itself.
- **Save as preset** saves the form under a name of your own, to use again later.

The presets are plausible conditions, not measurements of real venues. If you know your venue (a hot gym, a high elevation, a shiny floor), set those values yourself.

### 3.8 Scoring and personal bests

The competition fields score with the official Mission 2027: Fast Track rules; the scoring was checked against the REC Foundation's online score calculator. Some calls need a referee (a red card, a ball pushed by a visual observer, a pass on the edge of a gate). These are buttons in the course panel, not guesses.

The simulator keeps a personal best per course and per realism (Ideal and Realistic separately) in `bests.toml` (section 5). A higher score wins; on the same score, less time wins. Drills ranked by time compare times. Free flight records nothing.

### 3.9 Drone profiles and calibrating your own drone

The drone profile holds the numbers the simulator flies with: weight, speeds, hover height, battery and so on. The bundled profile, `cde-default`, comes from Robolink's published specifications, measurements on one team drone, and assumptions where neither was available. Your drone may differ, for example after a firmware update or with an old battery.

You can type in what you measured on your own drone: main menu > **Calibration** > **Set by hand**.

![The Set by hand page](images/user-guide/set-by-hand.png)

Measure these with a tape measure, a stopwatch and the controller. Time each value two or three times and type in the average. Hover a value's name in the app for the same hints.

| Value | How to measure it |
| --- | --- |
| Hover height after takeoff (cm) | Take off, wait a few seconds for the drone to settle, measure from the floor to the bottom of the drone. |
| Top speed at speed level 3 (m/s) | Full stick forward at level 3 over a measured stretch of 3 m or more, timed after it has sped up: distance / time. |
| Speed level 1 and 2 (% of level 3) | Time the same stretch at each level: level-3 time / level-n time x 100. |
| Turn rate at full stick, level 3 (deg/s) | Hover, full left stick to one side, time several full turns: 360 x turns / seconds. |
| Climb rate at full throttle, level 3 (m/s) | From a low hover, full throttle up, time the climb past a 1 m mark on a wall. |
| Auto-land height (cm) | Pull the left stick down slowly from a hover; note the height where the drone stops following the stick and lands by itself. |
| Battery capacity (mAh) | Printed on the battery (530 mAh stock); lower it for an old battery that ends flights early. |

Then, under **Save**, give the profile a name (or keep `my-drone`), fill in the drone and how you measured, and click **Save and fly it**. The profile is saved in your data folder (section 5) and the simulator flies it from then on. The page refuses values far out of range (usually a typo in the units), speed levels that don't rise from 1 to 3, and an auto-land height at or above the hover height.

The **Drone profile** page of the same screen lists every profile. **Fly the selected profile** switches to another one (the default included); **Edit by hand** opens it on the Set by hand page; **Import** and **Export** copy profile files in and out, to share them with teammates; and a **team average** of several profiles can be written for a team with several drones.

The calibration screen can also fit a profile to recorded flight logs. That takes an open room, a spotter and an hour or two; `docs/calibration.md` describes it.

### 3.10 Course editor and sandbox

**Course editor** in the main menu builds and changes course files: place elements from the library, stations and start spots, and set the scoring rules. **Save** writes the course to your courses folder (section 5). In free flight, **F6** opens a sandbox that drops elements (an arch, a keyhole, a cube) into the field in front of the drone; **Apply to the sim** flies them at once. `docs/editor.md` has the details.

The menus list only the courses that come with the simulator. To fly a course you made, start the app from a terminal with `--course` and the file's path:

```bash
realistic-codrone-sim --course ~/.local/share/codrone-sim/courses/my-course.json
```

On Windows, in PowerShell:

```powershell
& "$env:LOCALAPPDATA\Realistic CoDrone Sim\realistic-codrone-sim.exe" --course "$env:APPDATA\CoDroneSim\courses\my-course.json"
```

### 3.11 Settings and frame rate

Settings > **Video** sets the quality preset (Low, Medium, High), the resolution scale, VSync and a frame-rate cap. On a school laptop with integrated graphics use **Low**; if it is still slow, lower the resolution scale. **F4** shows the frame rate. Settings > **Interface** sets the UI scale and a colour-blind-safe palette (on by default). Changes apply at once; **Save** keeps them.

## 4. For coders

### 4.1 How scripts reach the simulator

Your script uses Robolink's real `codrone_edu` library, unchanged. The `codrone-sim` package, installed by the Python setup, changes only what the serial port layer sees:

- The port list shows one virtual port, `SIM-DRONE-1`, that looks like the controller. Real controllers are hidden.
- Opening that port connects to the simulator on your own computer (127.0.0.1), and the bytes are exactly what the controller's USB port would carry.
- Any real port name (`COM3`, `/dev/ttyACM0`) is refused, so the script can't reach real hardware by accident.

Because the real library does the work, every function keeps its real timing. A `takeoff()` takes about 4.5 seconds, as it does on the drone.

The simulator must be running before the script starts. It writes a small file, `running.json`, to your data folder so scripts can find it.

### 4.2 `codrone-sim run`

With the simulator running, run a script from a terminal. Use the Python the setup prepared (the wizard's **Done** page names it):

| | Command |
| --- | --- |
| Linux | `~/.local/share/codrone-sim/venv/bin/codrone-sim run my_script.py` |
| Windows | `py -m codrone_sim run my_script.py` |

On Linux, to type only `codrone-sim`, activate the environment first; it stays active in that terminal:

```bash
source ~/.local/share/codrone-sim/venv/bin/activate
codrone-sim run my_script.py
```

On Windows the setup installs into your Python for your user, and pip's `Scripts` folder is usually not on the PATH, so call it through Python: `python -m codrone_sim` works with any Python that has it. `py` starts the newest Python on the computer; if the setup used another one, use that Python's full path, as in the command the wizard showed. In this section, `codrone-sim` stands for whichever form you use.

The script runs exactly as `python my_script.py` would: as `__main__`, with its own folder on the import path. Arguments after the script name go to the script.

`run` **never falls back to the real controller.** If no simulator is running, it stops before the script starts, with exit code 3. Other exit codes: the script's own exit code, 1 if the script raised an exception, and 4 if the script never opened a simulator port.

Check your environment at any time:

```bash
codrone-sim doctor
```

It reports the Python, pyserial and `codrone-edu` versions, whether a simulator is running and answering, whether the `enable` hook is installed, and whether a real controller is plugged in.

### 4.3 The Run button in your editor: `enable` and `disable`

`codrone-sim enable` makes the normal Run button in VS Code, Thonny, PyCharm or IDLE use the simulator, without `codrone-sim run`:

```bash
codrone-sim enable
```

(Or tick **Run codrone-sim enable** in the wizard's Options page.) It installs a small hook into that Python. From then on, a script that imports `codrone_edu` flies the simulator while the simulator runs. When the simulator isn't running, the script uses the real controller as usual and prints a line saying so.

To remove the hook:

```bash
codrone-sim disable
```

The editor must run your script with the same Python that has `codrone-sim` installed:

- **VS Code**: Ctrl+Shift+P > **Python: Select Interpreter** > **Enter interpreter path**, then the setup's Python (Linux: `~/.local/share/codrone-sim/venv/bin/python`; Windows: the `python.exe` the wizard named).
- **Thonny**: Tools > Options > Interpreter > **Alternative Python 3 interpreter or virtual environment**, then the same Python.

On a computer that must never fly a real drone (a practice-only lab machine), use strict mode:

```bash
codrone-sim enable --strict
```

In strict mode, when the simulator isn't running, the real controller is blocked as well.

### 4.4 The banner

Every run says where it flies, before the library's own messages:

```text
[codrone-sim] Flying the SIMULATOR (drone 1)
Connected to CoDrone EDU.
Battery = 100%
```

With the `enable` hook and no simulator running, it says:

```text
[codrone-sim] Simulator not running: using the real controller
```

**Read this line before every flight.** If it doesn't say `SIMULATOR`, the script is talking to real hardware.

### 4.5 The example script

`hello.py` comes with the simulator (section 2.7 shows where). It pairs, prints the battery, takes off, hovers for three seconds and lands. It is plain `codrone_edu` code: the same file flies a real CoDrone EDU when run with `python` on a computer with the controller plugged in and no simulator hook. Use it as a start for your own scripts.

### 4.6 Running a script from the app

Main menu > **Scripts** (or **F3** in flight) opens the Scripts panel. Type the script's path, pick the drone and click **Run**; the script's output shows in the panel's console. **Stop** stops the drone if it is in the air and ends the script. The panel uses the Python the Python setup installed into; without a setup it looks for `codrone-sim` on the PATH. The small line under **Run** shows what it will run. If it says it can't find `codrone-sim`, run **Python setup** from the main menu, or run scripts from a terminal as in section 4.2.

### 4.7 Safety

- **Keep the real drone switched off** while practising with the simulator. `codrone-sim run` can't reach it, but a script started some other way can.
- **`enable` is not a guarantee.** Without `--strict`, a script started while the simulator is closed (or after it crashed) flies the real drone if one is connected and switched on. The banner says so; check it, or use `codrone-sim run`, which refuses instead.
- **If the simulator closes during a run,** the script stops with a serial error, as if the controller's cable were pulled. It never switches to the real controller part-way through.
- **Real port names are refused.** A script that calls `drone.pair("COM3")` fails to connect instead of reaching a real controller.

### 4.8 Two scripts at once (alliance practice)

The desktop app flies one drone. To test two scripts together, close the app and start the headless simulator that comes with it (no window) with two drones, in its own terminal:

| | Command |
| --- | --- |
| Linux (.deb) | `codrone-sim-headless --drones 2` |
| Windows | `& "$env:LOCALAPPDATA\Realistic CoDrone Sim\codrone-sim-headless.exe" --drones 2` |

Then, in two other terminals:

```bash
codrone-sim run my_script.py
codrone-sim run --drone 2 partner_script.py
```

`--drone 2` shows the script only drone 2's port, so a plain `drone.pair()` picks it, and the banner says `(drone 2)`. Stop the headless simulator with Ctrl+C. Run only one simulator at a time: a second one takes over the `running.json` file.

<!-- TODO: check the Windows paths of codrone-sim-headless.exe and realistic-codrone-sim.exe in the install folder on a Windows PC -->

### 4.9 What doesn't work

- Robolink's browser editors (Blockly and Python in the browser) reach the controller through Web Serial and can't see the simulator.
- `Drone(swarm=True)` and the library's swarm module are not supported yet.

## 5. Where your files live

Your settings and everything you make live in one data folder. Installing, updating or removing the app doesn't touch it.

| | Windows | Linux |
| --- | --- | --- |
| Data folder | `%APPDATA%\CoDroneSim` | `~/.local/share/codrone-sim` |

Inside it:

| Path | What |
| --- | --- |
| `settings.toml` | Your settings (video, audio, keys, input device, the drone profile flown). Delete it to go back to the defaults. |
| `bests.toml` | Personal bests. |
| `profiles/` | Drone profiles you saved or imported. |
| `presets/` | Physics presets you saved. |
| `courses/` | Courses you made in the editor or the sandbox. |
| `sessions/` | Recorded calibration sessions. |
| `venv/` | The Python environment the Linux setup made. |
| `running.json` | Written while the simulator runs, so scripts can find it. |

**Sharing.** Courses (`.json`), drone profiles (`.toml`) and presets (`.toml`) are plain text files. To share one, send the file; your teammate puts it into the same folder on their computer. For drone profiles you can also use **Import** and **Export** on the Calibration screen's Drone profile page.

## 6. Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| Windows: "Windows protected your PC" when installing | The installer isn't code-signed. | Click **More info**, then **Run anyway**. |
| Linux: the window doesn't open, or the terminal shows a Vulkan or `wgpu` error | No Vulkan driver. | Intel or AMD: `sudo apt install mesa-vulkan-drivers`. NVIDIA: install the NVIDIA driver (Software & Updates > Additional Drivers). Check with `vulkaninfo --summary` (package `vulkan-tools`). |
| Windows: the window doesn't open, or closes at once | An old graphics driver. | Update the graphics driver (Windows Update, or the Intel, AMD or NVIDIA website). |
| The AppImage doesn't start: `Cannot mount AppImage, please check your FUSE setup` or `No suitable fusermount binary found` | FUSE's `fusermount` program is missing. | `sudo apt install fuse3`, or run it with `--appimage-extract-and-run` after the file name. `libfuse2` is not needed. |
| The frame rate is low or the flight stutters | The quality preset is too high for the graphics chip. | Settings > Video: **Low**, then lower the resolution scale. Close other programs. **F4** shows the frame rate. |
| The controller isn't found (Controller panel empty) | A charge-only cable, or (Linux) no permission for the port. | Try another USB cable. Linux: install the udev rule or join `dialout` (section 3.6), then replug. Check with `lsusb` for `0483:5740`. |
| The controller is found but doesn't switch to LINK, or the first seconds are garbled (Linux) | ModemManager probes the port as a modem. | Install the udev rule (section 3.6) and replug. `journalctl -u ModemManager` should show nothing about the controller. |
| Windows: the controller doesn't show up | Another program has the COM port open, or the cable only charges. | Close other programs that use the controller (Robolink's tools, a script still running), try another cable, then replug. |
| A red banner says a real drone answered | The real drone is switched on and paired with the controller. | Switch the drone off. |
| The Python setup says "No Python found on this computer" (Windows) | Python isn't installed. The Microsoft Store's `python` placeholder, which only opens the Store, doesn't count. | Install Python 3.9 or newer from [python.org](https://www.python.org/downloads/) (or the real Python from the Microsoft Store), then click **Look again**. |
| A Python in the list is marked "can't be used: too old" | It is older than Python 3.9. | Pick another one, or install a newer Python. |
| A Python is marked "can't be used: no venv module" (Ubuntu, Debian) | The `python3-venv` package is missing; the `.deb` normally brings it. | Install the package the wizard names (hover the reason), for example `sudo apt install python3-venv`, then click **Look again**. |
| "managed by the system", or `pip` says `externally-managed-environment` (Linux) | Ubuntu blocks `pip install` into the system Python (PEP 668). | Choose **The simulator's own virtual environment** in the wizard (the default). Don't use `--break-system-packages`. |
| The **Done** page shows an orange problem about `codrone-edu` | No internet, or a school network blocks PyPI. `codrone-sim` is installed; only Robolink's library is missing. | Connect to the internet and run **Python setup** again (it reuses what is there). After that the simulator works offline. |
| `codrone-sim run: no simulator is running` | The simulator isn't open. | Start the simulator first, then run the script again. |
| `... does not answer on control port ...` | The simulator closed or crashed and left its file behind. | Start the simulator again. |
| `codrone-sim: command not found` | The setup's environment isn't active. | Use the full path the setup printed (Linux: `~/.local/share/codrone-sim/venv/bin/codrone-sim`), activate the environment, or use `python -m codrone_sim`. |
| `ModuleNotFoundError: No module named 'codrone_edu'` | The script runs with a different Python than the one the setup prepared. | Run it with `codrone-sim run`, or point your editor at the setup's Python (section 4.3). |
| `[codrone-sim] Refusing to open COM3 ...` | The script names a real port. | Use `drone.pair()` with no port name. |
| The script flew the real drone | The `enable` hook without `--strict`, with the simulator closed. | Use `codrone-sim run`, or `codrone-sim enable --strict` on practice machines. Always read the banner. |
| `Could not connect to CoDrone EDU` but the script then flies | The script connected while the drone was already in the air. The real drone does the same. | Nothing to fix; land first if you want a clean start. |
| `The simulator hook could not load` | `codrone-sim` was removed but the `enable` hook is still there. | Reinstall with **Python setup**, or run `codrone-sim disable` before removing it. |
| A warning banner says the chosen drone profile didn't load | The profile file was moved, deleted or broken. | The default profile flies instead. Pick another one on the Calibration screen's Drone profile page. |

## 7. Uninstalling

1. If you used `codrone-sim enable`, run `codrone-sim disable` first, so no hook is left in that Python.
2. Remove the app:
   - **Windows**: Settings > Apps > Installed apps > **Realistic CoDrone Sim** > Uninstall. The uninstaller offers to delete your data folder too (unticked by default).
   - **Ubuntu**: `sudo apt remove realistic-codrone-sim`. This also removes the controller's udev rule.
   - **AppImage**: delete the file, and the udev rule `/etc/udev/rules.d/99-codrone-edu.rules` if you installed it.
3. On Linux, and on Windows unless you ticked the box, your data folder stays (section 5). Delete it by hand to remove your settings, bests, profiles and the Linux Python environment.
4. On Windows the setup installed `codrone-sim` into your Python. Remove it with `py -m pip uninstall codrone-sim` (and `codrone-edu` the same way) if you want.

## 8. Getting help

Before you ask, collect:

- The version: the release file name (for example `0.1.0`), and the output of `codrone-sim --version` for the Python package.
- The output of `codrone-sim doctor`.
- The log. On Linux, start the app from a terminal with `realistic-codrone-sim` and copy what it prints. On Windows a console window opens next to the app and shows the same log.
  <!-- TODO: confirm on Windows that a console window with the log opens next to the app (the app has no windows_subsystem attribute today) -->
- What you did, what you expected and what happened instead; a screenshot helps.

Report problems on the project's [GitHub issues page](https://github.com/SpeeNotPee/realistic-codrone-sim/issues), or ask the team member who maintains the simulator.

More detail for each part is in the other documents in the repository's `docs/` folder: `app.md` and `app-ui.md` (the app), `controller.md` (input devices), `scripts.md` (scripts), `environment.md` (realism), `calibration.md` (profiles), `editor.md` (course editor) and `scoring.md` (scoring).
