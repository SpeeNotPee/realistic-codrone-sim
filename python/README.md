# codrone-sim

The Python side of the realistic CoDrone EDU simulator. It lets competition scripts written with Robolink's `codrone_edu` library fly the simulator without changes, by pointing pyserial at the simulator's virtual ports. It will also hold the flight recorder for the real drone (M6) and batch runs (M7).

```bash
codrone-sim run my_script.py      # fly a script on the running simulator; never the real drone
codrone-sim enable                # make the IDE's Run button use the simulator while it runs
codrone-sim disable               # undo enable
codrone-sim doctor                # check Python, pyserial, codrone-edu, the simulator and the hook
```

See `docs/scripts.md` in the repository for the full guide, including `--drone`, `enable --strict` and the safety notes.

`codrone_edu` is not bundled. Install it from PyPI yourself (`pip install codrone-edu`). The only runtime dependency is pyserial.

## Layout

- `hook.py`: the pyserial patch (virtual ports, the socket-backed `SimSerial`, refusing real ports)
- `cli.py`, `runner.py`: the `codrone-sim` command and `run`
- `autohook.py`, `pthhook.py`: the lazy hook that `enable` installs as a `.pth` file
- `discovery.py`, `control.py`: finding a running simulator and talking to its control port

Unit tests live in `python/tests`; the protocol conformance suite, which runs real scripts against `codrone-sim-headless`, lives in `tests/conformance` at the repository root.
