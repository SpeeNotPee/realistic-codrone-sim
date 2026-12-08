# Running codrone_edu scripts on the simulator

This guide is for coders. It explains how a competition script written with Robolink's `codrone_edu` library flies the simulator instead of the real drone, without changing a line of the script.

## How it works

The `codrone_edu` library finds the CoDrone EDU controller by asking pyserial for the serial port with USB vendor ID 1155, then talks to it byte by byte. The `codrone-sim` package changes what pyserial reports:

- **Port list:** `serial.tools.list_ports.comports()` lists one virtual port per simulated drone, `SIM-DRONE-1` (and `SIM-DRONE-2` in alliance practice), with vendor ID 1155. Real controllers are hidden.
- **Opening the port:** `serial.Serial("SIM-DRONE-1")` opens a TCP connection to the simulator on 127.0.0.1. The connection carries exactly the bytes the controller's USB port would carry.
- **Refusal:** in simulator mode, opening any other port name (`COM3`, `/dev/ttyACM0`) is refused with an error. A script cannot reach real hardware by accident.

Because the real library does all the work, every function keeps its real behaviour, including its waits and timing. A `takeoff()` still takes about 4.5 seconds, as it does on the drone.

The simulator must be running before the script starts. It writes its connection details to a small file (`running.json` in the user data folder: `~/.local/share/codrone-sim/` on Linux, `%APPDATA%\CoDroneSim\` on Windows) and removes it when it exits.

## Install

Install `codrone-sim` into the same Python environment as `codrone-edu`:

```bash
python -m pip install codrone-edu codrone-sim
```

Then check the setup:

```bash
codrone-sim doctor
```

`doctor` reports the Python, pyserial and `codrone-edu` versions, whether a simulator is running and answering, whether the `enable` hook is installed, and whether a real controller is plugged in.

## Option 1: `codrone-sim run`

Run a script against the simulator from a terminal:

```bash
codrone-sim run my_script.py
```

or, equivalently:

```bash
python -m codrone_sim run my_script.py
```

The script runs exactly as `python my_script.py` would: as `__main__`, with its own folder on the import path and any arguments after the script name passed through:

```bash
codrone-sim run my_script.py --laps 3
```

`run` **never falls back to the real controller.** If no simulator is running, or the one listed in `running.json` no longer answers, it stops with an error before the script starts, and exits with code 3.

Other exit codes: the script's own exit code, 1 if the script raised an exception, and 4 if the script ended normally but never managed to open a simulator port (for example because it asked for a real port by name).

### Alliance practice: `--drone`

With two simulated drones, `--drone 2` exposes only drone 2's port, so a plain `drone.pair()` picks it:

```bash
codrone-sim run --drone 2 partner_script.py
```

`--drone` may go before or after the script name. To pass an argument called `--drone` to your own script instead, put `--` before your script's arguments: `codrone-sim run my_script.py -- --drone 1`. The environment variable `CODRONE_SIM_DRONE=2` has the same effect as `--drone 2`.

## Option 2: `codrone-sim enable`

`enable` makes the normal Run button in VS Code, Thonny, PyCharm or IDLE use the simulator, with no change to how the script is started:

```bash
codrone-sim enable
```

This installs a small `.pth` file into the current Python environment. To change a different environment, give its interpreter (that environment needs `codrone-sim` installed too):

```bash
codrone-sim enable --python path/to/venv/bin/python
```

With the hook installed, each script decides where to fly when it imports `codrone_edu`:

- If the simulator is running with **Capture scripts** switched on, the script flies the simulator.
- If the simulator is running with Capture scripts off, or isn't running at all, the script uses the real controller as usual, and says so.

To remove the hook:

```bash
codrone-sim disable
```

The hook costs nothing for other programs in the environment. At start-up it only registers a check that runs the first time something imports `codrone_edu`; pip, pytest and other tools never trigger it and never print anything. If the hook itself fails for any reason, it changes nothing and prints one line on stderr.

### Strict mode

On computers where scripts must never fly a real drone, such as a lab machine used only for practice, use:

```bash
codrone-sim enable --strict
```

In strict mode, when the simulator isn't running (or Capture scripts is off), the real controller is blocked as well: the script sees no controller and cannot open one.

## The banner

Every run states where it is flying, before the library's own messages:

```text
[codrone-sim] Flying the SIMULATOR (drone 1)
Connected to CoDrone EDU.
Battery = 100%
```

or, with the `enable` hook and no simulator:

```text
[codrone-sim] Simulator not running: using the real controller
```

Read this line before every flight. If it doesn't say `SIMULATOR`, the script is talking to real hardware.

## Safety notes

- **Keep the real drone switched off** while practising with the simulator. `codrone-sim run` cannot reach it, but a script started some other way can.
- **`enable` is not a guarantee.** Without `--strict`, a script started while the simulator is closed (or after it crashed) flies the real drone if one is connected and switched on. The banner says so; check it, or use `codrone-sim run`, which refuses instead.
- **If the simulator closes during a run,** the script stops with a serial error, the same way it would if the controller's USB cable were pulled. It never switches to the real controller part-way through.
- **Real port names are refused** in simulator mode. A script that calls `drone.pair("COM3")` fails to connect instead of reaching the controller on COM3.
- **Child processes stay in the simulator.** Under `codrone-sim run`, any Python the script starts gets the same simulated ports, as soon as it imports `codrone_edu`. That covers `subprocess`, `multiprocessing` and Windows' default "spawn" start method. If the child can't set that up, it blocks the real controller instead. The exception is a child started with `python -I` or `-E`: those ignore the `PYTHONPATH` setting this relies on.

## Troubleshooting

| Message | Meaning | What to do |
| --- | --- | --- |
| `codrone-sim run: no simulator is running` | No `running.json` file | Start the simulator, then run again |
| `... does not answer on control port ...` | The simulator closed or crashed and left its file behind | Start the simulator again |
| `drone 2 is not running in the simulator` | `--drone 2` with only one simulated drone | Start the simulator with two drones, or drop `--drone` |
| `[codrone-sim] Refusing to open COM3 ...` | The script names a real port | Use `drone.pair()` with no port name |
| `[codrone-sim] The simulator closed the connection` | The simulator stopped during the run | Restart the simulator and the script |
| `The simulator hook could not load` | `codrone-sim` was removed but the `enable` hook is still there | Reinstall `codrone-sim`, or delete the `zz_codrone_sim_hook.pth` file that `doctor` would have shown |

## Unsupported

- Robolink's browser editors (Blockly, Python for Robolink) reach the controller through Web Serial and can't see the simulator.
- `Drone(swarm=True)` and the library's swarm module are not covered yet.
