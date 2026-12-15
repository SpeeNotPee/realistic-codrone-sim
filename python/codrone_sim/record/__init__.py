"""codrone-sim record: the calibration recorder (M6).

flies the shared routine (assets/calibration/routine.json) on the real drone, or with
--sim on the simulator, and writes every packet sent and every telemetry reply into a
session folder (docs/log-format.md). docs/recording.md is the guide for the team,
docs/hw-check-6.md the owner's session on the real drone.

nothing here imports codrone_edu at module import time, so the format and safety code
can be tested without it.
"""
