# Hello world for the VEX V5 Brain (vex-py MicroPython firmware).
#
#   mpremote connect /dev/cu.usbmodemXXXX run main.py
from vex import *

print("Hello, world!")

brain = Brain()
screen = brain.screen
battery = brain.battery

screen.clear_screen()
screen.print("Hello, world!")
screen.new_line()
screen.print(f"Battery: {battery.capacity():.0f}%")
