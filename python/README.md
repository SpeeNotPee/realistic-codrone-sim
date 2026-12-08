# codrone-sim

The Python side of the realistic CoDrone EDU simulator. Once milestone M2 lands, it will let competition scripts written with Robolink's `codrone_edu` library fly the simulator without changes. It also holds the flight recorder for the real drone and the `codrone-sim` command.

**Status:** skeleton. Only `codrone-sim doctor` and `codrone-sim --version` work so far.

`codrone_edu` is not bundled. Install it from PyPI yourself (`pip install codrone-edu`).
