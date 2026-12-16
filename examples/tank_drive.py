# Tank drive: the left stick drives the left side, the right stick the right side.
# Ports and reversal match ../robot.json (the simulator's robot); change both for your robot.
#
#   mpremote connect /dev/cu.usbmodemXXXX run examples/tank_drive.py
#   or in VS Code: VEX: Simulate Current File (W/S and I/K are the sticks)
import time

from vex import *

left = [Motor(Ports.PORT1), Motor(Ports.PORT2)]
right = [Motor(Ports.PORT9, True), Motor(Ports.PORT10, True)]
imu = Inertial(Ports.PORT5)
controller = Controller()
brain = Brain()
screen = brain.screen

screen.clear_screen()
while True:
    for m in left:
        m.spin(FORWARD, controller.axis3.position())
    for m in right:
        m.spin(FORWARD, controller.axis2.position())

    screen.set_cursor(1, 1)
    screen.print(f"heading {imu.heading():6.1f}")

    screen.set_cursor(2, 1)
    screen.print(f"left {left[0].position():7.0f} deg")

    time.sleep_ms(20)
