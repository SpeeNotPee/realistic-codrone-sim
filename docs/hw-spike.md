# Hardware spike: `tools/hw_spike.py`

This script runs hardware checks 1 to 4 from `docs/SPEC.md` on the real CoDrone EDU controller. It answers the questions the simulator's controller support depends on:

1. Does the controller answer joystick requests on its own, with no drone powered on? How fast, and how reliably?
2. If not, does it answer with the drone on (propellers removed)?
3. What does the Mode button do, and can the PC switch LINK mode back on?
4. What do the raw sticks and buttons look like: range, centre, step size, deadzone, button codes and hold timing?

The script prints a report to paste back and writes every raw packet to a JSON file. The results go into `docs/hardware-notes.md`.

## Safety

- **Keep the drone switched off** for checks 1, 3 and 4.
- **Check 2 only:** the drone is powered on, **propellers removed**, sitting on the desk.
- Do not press the controller's Power button during a run.
- The script can only send two kinds of packet: controller mode switches (LINK and remote control) and data requests (Joystick, Information, State). Every packet passes through a single send function that refuses anything else, and the tests prove it. It never sends flight, motor, trim, buzzer or display commands.
- It always puts the controller back in remote-control mode when it ends, including after Ctrl+C or an error.
- If a drone answers when it should be off, the script prints a large warning and will not start the interactive steps (which move the sticks and hold L1).

## One-time Linux setup

Do this once per computer. It needs `sudo` for the permission step only.

**1. Find the controller.** Plug it in with a USB data cable (USB powers it), then run:

```bash
lsusb
ls -l /dev/serial/by-id/
```

`lsusb` should list `0483:5740 STMicroelectronics Virtual COM Port`, and `/dev/serial/by-id/` should have an entry pointing to `/dev/ttyACM0` or similar. If neither appears, try another cable; some cables only charge.

**2. Allow your user to open the port.** Pick one option.

Option A, the project's udev rule (recommended; it also keeps ModemManager away from the port). From the repo root:

```bash
sudo cp packaging/linux/99-codrone-edu.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Then unplug the controller and plug it back in.

Option B, the `dialout` group:

```bash
sudo usermod -aG dialout $USER
```

Log out and back in (or reboot). `groups` should now list `dialout`.

**3. Check ModemManager.** If ModemManager is installed, it may probe the port as a modem and garble the first packets. With the udev rule installed, plug the controller in and run:

```bash
journalctl -u ModemManager --since "5 minutes ago"
```

There should be no lines about `ttyACM0` or the controller. If there are, check that the rule file is in `/etc/udev/rules.d/` and replug the controller. If ModemManager isn't installed, `journalctl` reports no entries, which is fine.

**4. Create a Python environment with pyserial.** The script needs Python 3.9 or newer and pyserial, nothing else. In the repo root:

```bash
python3 -m venv .venv
.venv/bin/pip install pyserial
```

On Debian and Ubuntu, `python3 -m venv` needs the `python3-venv` package (`sudo apt install python3-venv`). If you use `uv`, `uv venv .venv && uv pip install --python .venv/bin/python pyserial` works as well. The script is a single file, so copying `tools/hw_spike.py` to another machine is enough.

## Running the checks

All commands run from the repo root. The run takes about 20 seconds for the automatic steps (a to e). The interactive steps take about 3 more minutes in a terminal, or about 5 minutes in `--remote` mode.

| Step | Letter | What happens | Needs a person |
| --- | --- | --- | --- |
| `listen` | a | Listens for 3 s without sending anything | no |
| `link` | b | Switches the controller to LINK mode, logs what comes back | no |
| `joystick-controller` | c | 100 joystick requests addressed to the controller, one at a time, then a gap sweep (2, 4, 6, 10 and 20 ms) | no |
| `joystick-drone` | d | The same, addressed to the drone | no |
| `info` | e | Information and State requests to the controller and to the drone | no |
| `centre` | f | Sticks centred, hands off | yes |
| `travel` | f | Sticks moved to full travel in every direction, then circles | yes |
| `buttons` | g | Each button pressed once | yes |
| `hold` | g | L1 held for about 3 s | yes |
| `mode` | h | Mode button pressed once; the PC then forces LINK mode again | yes |

Restoring remote-control mode (step i) always runs at the end and can't be skipped.

### Check 1: controller alone, drone off

```bash
.venv/bin/python tools/hw_spike.py --no-interactive
```

### Check 2: drone on, propellers removed

Only if check 1 shows the controller doesn't answer on its own. Remove the propellers, switch the drone on, and leave it on the desk:

```bash
.venv/bin/python tools/hw_spike.py --drone-on
```

`--drone-on` runs only the automatic steps. A "drone answered" message is expected here; it reminds you to check the propellers.

### Checks 3 and 4: sticks, buttons and the Mode button, drone off

```bash
.venv/bin/python tools/hw_spike.py
```

This runs every step. Before each interactive step the script prints what to do and waits for Enter. In the buttons step it names one button at a time: press it once, then press Enter (or wait 8 s to skip a button the controller doesn't have). After the Mode press it asks what the controller screen shows; type a few words.

### Remote mode: someone else holds the controller

`--remote` (or `--timed`) is for running the script over SSH while a teammate holds the controller and follows instructions by chat. It never reads the keyboard. Each interactive step is a fixed window that starts with a line like

```
PHASE buttons START 2026-12-09T16:02:11.204-06:00 [   12.345 s] (g) button presses, window 60 s
  DO NOW: Press and release each button once, slowly, about 2 s apart, in this order: ...
```

and ends with `PHASE buttons END ...`. Output is flushed line by line, and button presses are printed as they arrive, so progress shows over SSH. Run one step at a time so each window starts right after the teammate says they are ready:

```bash
.venv/bin/python tools/hw_spike.py --remote --phase auto      # steps a-e, nobody needed
.venv/bin/python tools/hw_spike.py --remote --phase centre
.venv/bin/python tools/hw_spike.py --remote --phase travel
.venv/bin/python tools/hw_spike.py --remote --phase buttons
.venv/bin/python tools/hw_spike.py --remote --phase hold
.venv/bin/python tools/hw_spike.py --remote --phase mode
```

Default windows in remote mode: centre 30 s, travel 60 s, buttons 60 s, hold 45 s, mode 60 s. `--phase-seconds N` sets all of them; `--centre-s`, `--travel-s`, `--buttons-s`, `--hold-s` and `--mode-s` set one. Chat messages can take up to a minute to arrive, so a workable routine is:

1. Send the teammate the instruction for the step (the `DO NOW` text) and ask them to reply "ready" without starting.
2. When "ready" arrives, start the step, then send "go".
3. The teammate starts when "go" arrives. If messages are slow, lengthen the window (for example `--phase-seconds 120`) so it outlasts the delay plus the action.

The buttons step in remote mode records the order in which button codes first appear, so the teammate should press the buttons in the order given. The Mode step polls for 3 s before the window opens, so the teammate must not press Mode until "go" arrives. Each run writes its own JSON file, and every run starts with a quick check that no drone is answering.

### Useful options

| Option | Default | Meaning |
| --- | --- | --- |
| `--port /dev/ttyACM0` | first USB device with vendor 0483 | Choose the port |
| `--list-ports` | | List serial ports and exit |
| `--phases abcde` | all | Run steps by letter |
| `--phase sticks,mode` | all | Run steps by name (`auto` = a to e, `sticks` = centre and travel) |
| `--gap-ms 6` | 6 | Minimum gap between any two packets the script sends |
| `--timeout-ms 40` | 40 | How long to wait for each reply |
| `--retries 1` | 1 | Retries after a missed reply (misses are still counted) |
| `--count 100` | 100 | Joystick samples per destination |
| `--sweep 2,4,6,10,20` | as shown | Gap sweep in ms; `--sweep ""` skips it |
| `--out-dir DIR` | current directory | Where the JSON report goes |

## What to send back

1. The report block at the end of the output, everything between the two `====` lines. Paste it as text.
2. The JSON file named on the last line (`hw_spike_report_<date>-<time>.json`). Attach it. It holds every packet sent and received with timestamps, the per-request timings, the operating system, Python and pyserial versions, and the port's description, vendor and product IDs and serial number.
3. Say which check you ran, the edition (standard or JROTC), and anything the controller screen showed that the script couldn't see.

A run where nothing answers is a valid result, not a failure; send it back the same way.

## Exit codes and problems

| Code | Meaning | What to do |
| --- | --- | --- |
| 0 | Finished (even if nothing answered) | Send the report |
| 2 | No controller found, or pyserial missing | Check the cable, `lsusb`, `--list-ports`; `pip install pyserial` |
| 3 | The port couldn't be opened | Permission denied: see setup step 2. Busy: close other programs using the controller (a `codrone_edu` script, the simulator, a serial monitor); `fuser -v /dev/ttyACM0` shows who has it |
| 4 | The port failed mid-run, usually an unplugged cable | Plug it back in. If the screen still shows LINK, switch the controller off and on |
| 130 | Stopped with Ctrl+C | Remote-control mode was still restored; the partial report is still written |

Results go into `docs/hardware-notes.md` under "Hardware checks for this project", with the date, edition and firmware versions (the script reports the firmware from the controller's Information reply).
