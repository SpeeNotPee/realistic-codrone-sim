"""hello.py: a first codrone_edu script for the simulator.

It pairs with the drone, takes off, hovers for three seconds and lands.
Start the simulator first, then run it from a terminal:

    codrone-sim run hello.py

The script is plain codrone_edu code: the same file flies a real
CoDrone EDU when run with python on a computer with the controller plugged in.
"""

from codrone_edu.drone import Drone

drone = Drone()
print("Pairing with the drone...")
drone.pair()
try:
    print("Battery: {}%".format(drone.get_battery()))
    print("Taking off")
    drone.takeoff()
    print("Hovering for 3 seconds at {:.0f} cm".format(drone.get_height()))
    drone.hover(3)
    print("Landing")
    drone.land()
except KeyboardInterrupt:
    print("Stopped: landing")
    drone.land()
finally:
    drone.close()
print("Done")
