"""codrone_sim: lets unmodified codrone_edu scripts fly the simulator.

hook.py patches pyserial so the library finds the simulator's virtual ports,
cli.py is the codrone-sim command (run, enable, disable, doctor), and
autohook.py is the lazy switch the `enable` .pth file arms. the real-drone
flight recorder (M6) and batch runs (M7) come later.
"""

__version__ = "0.1.0"
