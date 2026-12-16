"""VEX V5 API in the shape of VEXcode Python, for MicroPython on the V5 Brain (the ``vex`` module).

Type stubs for editor completion and checking; the implementation is ``port/modules/vex.py``,
frozen into the firmware on top of the C module ``_vex``. It follows the official VEXcode V5 Python
API, so VEXcode programs port with few changes, and adds a few extensions of its own. Where this
port does something VEXcode's documentation doesn't specify, the docstring says so.

Conventions
-----------
* Import as VEXcode does: ``from vex import *``. Ports are ``Ports.PORT1`` to ``Ports.PORT21``
  (plain ints 1-21 also work). 3-wire ports are ``brain.three_wire_port.a`` to ``.h`` (or
  ``Triport(Ports.PORT5).a`` on a 3-wire expander); the strings ``"A"``-``"H"`` also work.
* Every smart-device method checks its port first and raises :class:`PortError` if nothing is
  plugged in or a different kind of device is. Constructors don't check, so devices can be created
  before they are plugged in. ``installed()`` never raises. 3-wire devices cannot be detected, so
  they only raise when their expander is missing.
* Units are enum members (``DEGREES``, ``RPM``, ``MM``, ...). A method given units it doesn't
  support raises ``ValueError``. Percentages are 0-100.
* Callbacks (``pressed(cb)``, ``changed(cb)``, ``Event``, ``Timer.event``, ...) are checked every
  10 ms by one background thread and each call runs in a thread of its own, as in VEXcode. A
  callback registered once keeps firing for the life of the program.
* Colors are :class:`Color` objects; every method that takes a color also takes a plain
  ``0xRRGGBB`` int or a ``"#RRGGBB"`` string.
* A docstring that starts with "Extension:" describes something VEXcode doesn't have.
* Values come from VEXos's device cache, refreshed every 10 ms (5 ms for some sensors), so
  polling faster than that returns repeated values.

Example::

    from vex import *

    brain = Brain()
    controller = Controller()
    left = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
    right = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)

    while True:
        left.spin(FORWARD, controller.axis3.position(), PERCENT)
        right.spin(FORWARD, controller.axis2.position(), PERCENT)
        brain.screen.set_cursor(1, 1)
        brain.screen.print("battery", brain.battery.capacity(), "%")
        wait(20, MSEC)

See: https://api.vex.com/v5/home/python/
"""

import math as _math
import urandom as _urandom
from typing import Any, Callable, Final, NamedTuple, Sequence, overload

math = _math
"""The standard ``math`` module (``from vex import *`` brings it in, as VEXcode does)."""
urandom = _urandom
"""The ``urandom`` module (``from vex import *`` brings it in, as VEXcode does)."""

# ---------------------------------------------------------------------------------------------
# Enums and units
# ---------------------------------------------------------------------------------------------
# Each unit family is a class whose members are instances of it (``RotationUnits.DEG``), with
# module-level aliases (``DEGREES``). Compare with ``is`` or ``==``.

class _Enum:
    """Base of the enum classes: each member is an instance of its class, e.g. ``RotationUnits.DEG``."""
    name: str
    """The member's name, ``"DEG"``."""
    value: int
    """The member's index within its class."""

class PercentUnits(_Enum):
    """Percent (0 to 100) as a unit."""
    PERCENT: Final[PercentUnits]
    """Percent."""

class RotationUnits(_Enum):
    """Units of angle and rotation."""
    DEG: Final[RotationUnits]
    """Degrees."""
    REV: Final[RotationUnits]
    """Revolutions (turns); 1 REV = 360 degrees."""
    RAW: Final[RotationUnits]
    """Raw sensor counts. Defined for VEXcode compatibility; no method accepts it (ValueError)."""

class VelocityUnits(_Enum):
    """Units of angular velocity. ``VelocityUnits.PERCENT`` is the :class:`PercentUnits` member."""
    RPM: Final[VelocityUnits]
    """Revolutions per minute."""
    DPS: Final[VelocityUnits]
    """Degrees per second (1 RPM = 6 DPS)."""
    PERCENT: Final[PercentUnits]
    """Percent of the motor's maximum speed; the same object as :data:`PERCENT`."""

class TimeUnits(_Enum):
    """Units of time."""
    SECONDS: Final[TimeUnits]
    """Seconds."""
    MSEC: Final[TimeUnits]
    """Milliseconds."""

class DistanceUnits(_Enum):
    """Units of length."""
    MM: Final[DistanceUnits]
    """Millimetres."""
    IN: Final[DistanceUnits]
    """Inches."""
    CM: Final[DistanceUnits]
    """Centimetres."""

class VoltageUnits(_Enum):
    """Units of voltage."""
    VOLT: Final[VoltageUnits]
    """Volts."""
    MV: Final[VoltageUnits]
    """Millivolts."""

class CurrentUnits(_Enum):
    """Units of current."""
    AMP: Final[CurrentUnits]
    """Amperes."""

class PowerUnits(_Enum):
    """Units of power."""
    WATT: Final[PowerUnits]
    """Watts."""

class TorqueUnits(_Enum):
    """Units of torque."""
    NM: Final[TorqueUnits]
    """Newton-metres."""
    INLB: Final[TorqueUnits]
    """Inch-pounds."""

class TemperatureUnits(_Enum):
    """Units of temperature."""
    CELSIUS: Final[TemperatureUnits]
    """Degrees Celsius."""
    FAHRENHEIT: Final[TemperatureUnits]
    """Degrees Fahrenheit."""

class AnalogUnits(_Enum):
    """Resolution of an analog reading. ``AnalogUnits.PCT`` is the :class:`PercentUnits` member."""
    EIGHTBIT: Final[AnalogUnits]
    """0 to 255."""
    TENBIT: Final[AnalogUnits]
    """0 to 1023."""
    TWELVEBIT: Final[AnalogUnits]
    """0 to 4095 (the sensor's native resolution)."""
    PCT: Final[PercentUnits]
    """Percent, 0 to 100; the same object as :data:`PERCENT`."""

class DirectionType(_Enum):
    """Direction of a motor or drivetrain."""
    FORWARD: Final[DirectionType]
    """Forward."""
    REVERSE: Final[DirectionType]
    """Reverse."""
    FWD: Final[DirectionType]
    """Alias of ``FORWARD``."""
    REV: Final[DirectionType]
    """Alias of ``REVERSE``."""

class TurnType(_Enum):
    """Direction of a turn."""
    LEFT: Final[TurnType]
    """Counter-clockwise."""
    RIGHT: Final[TurnType]
    """Clockwise."""

class BrakeType(_Enum):
    """What a motor does when it stops."""
    COAST: Final[BrakeType]
    """Free-spin, no braking."""
    BRAKE: Final[BrakeType]
    """Resist motion by shorting the windings."""
    HOLD: Final[BrakeType]
    """Actively hold the position where it stopped."""

class GearSetting(_Enum):
    """A motor's gear cartridge. It must match the cartridge installed."""
    RATIO_36_1: Final[GearSetting]
    """Red cartridge, 36:1, 100 rpm."""
    RATIO_18_1: Final[GearSetting]
    """Green cartridge, 18:1, 200 rpm."""
    RATIO_6_1: Final[GearSetting]
    """Blue cartridge, 6:1, 600 rpm."""

class ControllerType(_Enum):
    """Which controller."""
    PRIMARY: Final[ControllerType]
    """The primary controller."""
    PARTNER: Final[ControllerType]
    """The partner controller."""

class AxisType(_Enum):
    """A sensor axis (acceleration, gyro rate). ``AxisType.ROLL``, ``PITCH`` and ``YAW`` are the :class:`OrientationType` members, so orientation() calls accept ``AxisType.PITCH``."""
    XAXIS: Final[AxisType]
    """The x axis."""
    YAXIS: Final[AxisType]
    """The y axis."""
    ZAXIS: Final[AxisType]
    """The z axis."""
    ROLL: Final[OrientationType]
    """Same object as ``OrientationType.ROLL``."""
    PITCH: Final[OrientationType]
    """Same object as ``OrientationType.PITCH``."""
    YAW: Final[OrientationType]
    """Same object as ``OrientationType.YAW``."""

class OrientationType(_Enum):
    """An angle of a sensor's orientation."""
    ROLL: Final[OrientationType]
    """Rotation about the x axis."""
    PITCH: Final[OrientationType]
    """Rotation about the y axis."""
    YAW: Final[OrientationType]
    """Rotation about the z axis."""

class ObjectSizeType(_Enum):
    """Size class of an object seen by a Distance sensor."""
    NONE: Final[ObjectSizeType]
    """Nothing detected."""
    SMALL: Final[ObjectSizeType]
    """Small."""
    MEDIUM: Final[ObjectSizeType]
    """Medium."""
    LARGE: Final[ObjectSizeType]
    """Large."""

class LedStateType(_Enum):
    """State of an LED."""
    OFF: Final[LedStateType]
    """Off."""
    ON: Final[LedStateType]
    """On."""

class VexlinkType(_Enum):
    """Role of a VEXlink radio."""
    MANAGER: Final[VexlinkType]
    """The manager (transmitter) end of a link."""
    WORKER: Final[VexlinkType]
    """The worker end of a link."""
    GENERIC: Final[VexlinkType]
    """Defined for VEXcode compatibility; SerialLink rejects it (ValueError)."""

class FontType(_Enum):
    """A Brain screen font; see :meth:`Brain.Lcd.set_font`. The number is the cell height in pixels; MONO fonts have fixed-width cells."""
    MONO12: Final[FontType]
    """Monospaced, 6 x 12 px cells (8 x 13 px glyphs)."""
    MONO15: Final[FontType]
    """Monospaced, 7 x 15 px cells (8 x 13 px glyphs)."""
    MONO20: Final[FontType]
    """Monospaced, 10 x 20 px cells, 48 x 12 characters on the screen (10 x 17 px glyphs); the default."""
    MONO30: Final[FontType]
    """Monospaced, 15 x 30 px cells (15 x 25 px glyphs)."""
    MONO40: Final[FontType]
    """Monospaced, 20 x 40 px cells (15 x 25 px glyphs)."""
    MONO60: Final[FontType]
    """Monospaced, 30 x 60 px cells (15 x 25 px glyphs)."""
    PROP20: Final[FontType]
    """Proportional in VEXcode; here drawn in 10 x 20 px cells like MONO20 (10 x 17 px glyphs)."""
    PROP30: Final[FontType]
    """Proportional in VEXcode; here 15 x 30 px cells (15 x 25 px glyphs)."""
    PROP40: Final[FontType]
    """Proportional in VEXcode; here 20 x 40 px cells (15 x 25 px glyphs)."""
    PROP60: Final[FontType]
    """Proportional in VEXcode; here 32 x 60 px cells (15 x 25 px glyphs)."""

LEDStateType = LedStateType
"""Alias of :class:`LedStateType` (VEXcode spells it both ways)."""

class Ports:
    """The smart ports: ``Ports.PORT1`` to ``Ports.PORT21``, plain ints 1 to 21 (a plain int works too)."""
    PORT1: Final[int]
    PORT2: Final[int]
    PORT3: Final[int]
    PORT4: Final[int]
    PORT5: Final[int]
    PORT6: Final[int]
    PORT7: Final[int]
    PORT8: Final[int]
    PORT9: Final[int]
    PORT10: Final[int]
    PORT11: Final[int]
    PORT12: Final[int]
    PORT13: Final[int]
    PORT14: Final[int]
    PORT15: Final[int]
    PORT16: Final[int]
    PORT17: Final[int]
    PORT18: Final[int]
    PORT19: Final[int]
    PORT20: Final[int]
    PORT21: Final[int]

PERCENT: Final[PercentUnits]
"""``PercentUnits.PERCENT``: percent, 0 to 100."""
DEGREES: Final[RotationUnits]
"""``RotationUnits.DEG``."""
TURNS: Final[RotationUnits]
"""``RotationUnits.REV``: revolutions."""
RPM: Final[VelocityUnits]
"""``VelocityUnits.RPM``."""
DPS: Final[VelocityUnits]
"""``VelocityUnits.DPS``."""
VOLT: Final[VoltageUnits]
"""``VoltageUnits.VOLT``."""
MV: Final[VoltageUnits]
"""``VoltageUnits.MV``: millivolts."""
AMP: Final[CurrentUnits]
"""``CurrentUnits.AMP``."""
WATT: Final[PowerUnits]
"""``PowerUnits.WATT``."""
MSEC: Final[TimeUnits]
"""``TimeUnits.MSEC``."""
SECONDS: Final[TimeUnits]
"""``TimeUnits.SECONDS``."""
MM: Final[DistanceUnits]
"""``DistanceUnits.MM``."""
INCHES: Final[DistanceUnits]
"""``DistanceUnits.IN``."""
CM: Final[DistanceUnits]
"""``DistanceUnits.CM``."""
FORWARD: Final[DirectionType]
"""``DirectionType.FORWARD``."""
REVERSE: Final[DirectionType]
"""``DirectionType.REVERSE``."""
LEFT: Final[TurnType]
"""``TurnType.LEFT``."""
RIGHT: Final[TurnType]
"""``TurnType.RIGHT``."""
COAST: Final[BrakeType]
"""``BrakeType.COAST``."""
BRAKE: Final[BrakeType]
"""``BrakeType.BRAKE``."""
HOLD: Final[BrakeType]
"""``BrakeType.HOLD``."""
PRIMARY: Final[ControllerType]
"""``ControllerType.PRIMARY``."""
PARTNER: Final[ControllerType]
"""``ControllerType.PARTNER``."""
XAXIS: Final[AxisType]
"""``AxisType.XAXIS``."""
YAXIS: Final[AxisType]
"""``AxisType.YAXIS``."""
ZAXIS: Final[AxisType]
"""``AxisType.ZAXIS``."""
ROLL: Final[OrientationType]
"""``OrientationType.ROLL``."""
PITCH: Final[OrientationType]
"""``OrientationType.PITCH``."""
YAW: Final[OrientationType]
"""``OrientationType.YAW``."""

# ---------------------------------------------------------------------------------------------
# Time, threads and events
# ---------------------------------------------------------------------------------------------

def wait(time: float, units: TimeUnits = MSEC) -> None:
    """Wait ``time`` ``units`` (``MSEC`` by default, or ``SECONDS``); other threads keep running.

    Args:
        time: How long to wait. Truncated to whole milliseconds.
        units: ``MSEC`` or ``SECONDS``.

    Raises:
        ValueError: any other units.

    See: https://api.vex.com/v5/home/python/Logic/Timer.html
    """

class Timer:
    """Counts time from its creation or its last :meth:`clear`.

    Example::

        t = Timer()
        wait(2, SECONDS)
        print(t.time(SECONDS))   # about 2.0

    See: https://api.vex.com/v5/home/python/Logic/Timer.html
    """
    def __init__(self) -> None: ...
    def time(self, units: TimeUnits = MSEC) -> float:
        """Time since creation or the last clear(), in ``MSEC`` (default) or ``SECONDS``.

        Raises:
            ValueError: other units.
        """
    def value(self) -> float:
        """Seconds since creation or the last clear() (VEXcode C++'s ``timer.value()``)."""
    def clear(self) -> None:
        """Restart the timer from 0."""
    def reset(self) -> None:
        """Same as :meth:`clear`."""
    def event(self, callback: Callable[..., Any], delay: float, arg: Any = None) -> Thread:
        """Call ``callback`` once, in a thread of its own, ``delay`` ms from now.

        Args:
            callback: The function to call.
            delay: Milliseconds to wait first (not affected by clear()).
            arg: Passed to ``callback``; a tuple is unpacked into several arguments.

        Returns:
            The :class:`Thread` that waits and then calls ``callback``.
        """

class Event:
    """A broadcast event: every function registered with ``event(callback)`` runs, each in a thread
    of its own, on :meth:`broadcast`.

    Args:
        callback: Optional first callback to register.
        arg: Passed to ``callback``; a tuple is unpacked into several arguments.

    Example::

        go = Event()

        def on_go():
            brain.screen.print("go")

        go(on_go)
        go.broadcast()

    See: https://api.vex.com/v5/home/python/Logic/Events.html
    """
    def __init__(self, callback: Callable[..., Any] | None = None, arg: Any = None) -> None: ...
    def __call__(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Register ``callback`` (and its ``arg``) to run on every broadcast.

        Raises:
            TypeError: ``callback`` isn't callable.
        """
    def broadcast(self) -> None:
        """Start every registered callback, each in its own thread, and return at once."""
    def broadcast_and_wait(self, timeout: int | None = None) -> None:
        """Start every registered callback and wait for them to finish.

        Args:
            timeout: Longest wait in ms for each callback in turn; None waits as long as it takes.
        """

class PortError(OSError):
    """A smart-device method was called on a port with no device, or with a different kind of device.

    The message reads ``port N: no device`` or ``port N: expected X, found Y``. Also raised for
    a 3-wire device whose expander is missing. Constructors and ``installed()`` never raise it.
    Catch it to survive a cable that comes loose mid-match::

        try:
            motor.spin(FORWARD, 50, PERCENT)
        except PortError:
            pass
    """

class Thread:
    """Run a function alongside the rest of the program, starting now.

    Args:
        fn: The function to run; ``fn(*args, **kwargs)``.

    Notes:
        Threads take turns on the one CPU: one runs at a time and they switch while one waits
        (``wait``, ``Motor.spin_for``, ``Thread.join``, reading input, ``lock.acquire``) and
        every few dozen loop iterations, so a loop without a wait doesn't starve the others. A
        wait only holds up its own thread. Code between those points runs without interruption.

        An uncaught exception in a thread prints its traceback, shows it on the screen and stops
        the smart motors that thread commanded; the rest of the program keeps running. In the main
        program it stops every motor. Ctrl-C reaches the main program only; a soft reset (or the
        next upload) stops every thread. A :class:`Competition` stops the threads started during a
        period when the period ends. Each thread has a 64 KiB stack from the heap
        (``_thread.stack_size()`` changes it for threads started after).

    Example::

        def pulse():
            while True:
                intake.spin(FORWARD, 100, PERCENT)
                wait(500, MSEC)
                intake.stop()
                wait(500, MSEC)

        t = Thread(pulse)
        arm.spin_for(FORWARD, 90, DEGREES)   # blocks this thread only; the intake keeps pulsing
        t.stop()

    See: https://api.vex.com/v5/home/python/Logic/Threads.html
    """
    def __init__(self, fn: Callable[..., Any], *args: Any, **kwargs: Any) -> None: ...
    def stop(self) -> None:
        """End the thread at its next line of Python or wait (as an uncaught SystemExit would).

        Stopping a thread that has finished does nothing.
        """
    def running(self) -> bool:
        """True until the function returns, raises, or the thread is stopped."""
    def join(self, timeout: int | None = None) -> bool:
        """Wait until the thread finishes; other threads keep running meanwhile.

        Args:
            timeout: Longest wait in ms; None (default) waits as long as it takes.

        Returns:
            True if the thread has finished, False on a timeout.

        Raises:
            RuntimeError: a thread joining itself.
        """

# ---------------------------------------------------------------------------------------------
# Color
# ---------------------------------------------------------------------------------------------

class Color:
    """A color: ``Color(0xRRGGBB)``, ``Color("#RRGGBB")``, ``Color(r, g, b)`` or a constant such
    as ``Color.RED``. ``Color()`` is black.

    Every method that takes a color also takes a plain ``0xRRGGBB`` int or a ``"#RRGGBB"``
    string. ``Color.TRANSPARENT`` draws nothing where a pen or fill color is expected.

    Args:
        *args: One value (a Color, an ``0xRRGGBB`` int or a web string) or three channels
            (r, g, b), each 0-255.

    Raises:
        TypeError: two arguments, or more than three.

    Example::

        brain.screen.set_pen_color(Color(255, 128, 0))
        brain.screen.set_fill_color("#00FF00")
        print(Color.RED == 0xFF0000)   # True

    See: https://api.vex.com/v5/home/python/Logic/Color_objects.html
    """
    BLACK: Final[Color]
    """0x000000."""
    WHITE: Final[Color]
    """0xFFFFFF."""
    RED: Final[Color]
    """0xFF0000."""
    GREEN: Final[Color]
    """0x00FF00."""
    BLUE: Final[Color]
    """0x0000FF."""
    YELLOW: Final[Color]
    """0xFFFF00."""
    ORANGE: Final[Color]
    """0xFFA500."""
    PURPLE: Final[Color]
    """0xFF00FF (magenta; VEXcode's purple)."""
    CYAN: Final[Color]
    """0x00FFFF."""
    TRANSPARENT: Final[Color]
    """No color: pen and fill colors set to it draw nothing."""
    @overload
    def __init__(self) -> None: ...
    @overload
    def __init__(self, value: Color | int | str, /) -> None: ...
    @overload
    def __init__(self, r: int, g: int, b: int, /) -> None: ...
    @overload
    def rgb(self) -> int:
        """Get the color as ``0xRRGGBB``, or set it from an ``0xRRGGBB`` int or from (r, g, b).

        Args:
            r: Red, 0-255.
            g: Green, 0-255.
            b: Blue, 0-255.

        Returns:
            The color as ``0xRRGGBB`` (after setting it, the new value). Setting also clears
            "transparent".
        """
    @overload
    def rgb(self, value: int, /) -> int: ...
    @overload
    def rgb(self, r: int, g: int, b: int, /) -> int: ...
    def hsv(self, hue: float, saturation: float, value: float) -> int:
        """Set the color from hue 0-359 degrees, saturation 0.0-1.0 and value 0.0-1.0.

        Returns:
            The new color as ``0xRRGGBB``.
        """
    def web(self, value: str) -> int:
        """Set the color from a web string, ``"#RRGGBB"`` or ``"#RGB"`` (the ``#`` is optional).

        Returns:
            The new color as ``0xRRGGBB``.
        """
    def value(self) -> int:
        """The color as ``0xRRGGBB`` (0 for transparent)."""
    def is_transparent(self) -> bool:
        """True for ``Color.TRANSPARENT`` and copies of it."""
    def __eq__(self, other: object) -> bool:
        """Equal to another Color of the same value and transparency, or to an int of the same
        ``0xRRGGBB`` (a transparent Color equals no int)."""
    def __hash__(self) -> int: ...

# ---------------------------------------------------------------------------------------------
# Console
# ---------------------------------------------------------------------------------------------
# The console is the terminal the program prints to (VEXcode's Terminal), not the Brain screen.
# See: https://api.vex.com/v5/home/python/Console.html

def clear_console() -> None:
    """Clear the console (the terminal ``print()`` goes to) and move to its top-left.

    Sends an ANSI escape, so the terminal decides how it looks; nothing happens on a screen.
    """

def set_console_text_color(color: Color | int | str) -> None:
    """Color the console text printed after this call.

    Sends an ANSI escape: the terminal decides how it looks. The nine :class:`Color` constants
    map to the matching ANSI colors (``ORANGE`` to bright red); any other color, and
    ``TRANSPARENT``, print as white.
    """

# ---------------------------------------------------------------------------------------------
# Brain
# ---------------------------------------------------------------------------------------------
# The Brain's screen, battery, SD card, timer and 3-wire ports.
# See: https://api.vex.com/v5/home/python/Brain.html

class Triport:
    """Eight 3-wire ports ``.a`` to ``.h``: a 3-wire expander on a smart port,
    ``Triport(Ports.PORT5)``, or the Brain's own, ``brain.three_wire_port``.

    Pass a port to a 3-wire device's constructor::

        expander = Triport(Ports.PORT5)
        bumper = Bumper(expander.a)
        led = Led(brain.three_wire_port.b)

    Args:
        port: The smart port (1-21) the expander is plugged into.

    Raises:
        ValueError: ``port`` isn't 1-21.

    See: https://api.vex.com/v5/home/python/3-wire/index.html
    """
    class TriportPort:
        """One 3-wire port, as ``brain.three_wire_port.a`` or ``Triport(port).a``: pass it to a
        3-wire device's constructor. (A string ``"A"``-``"H"`` also works there, on the Brain.)"""
    a: Triport.TriportPort
    """Port A."""
    b: Triport.TriportPort
    """Port B."""
    c: Triport.TriportPort
    """Port C."""
    d: Triport.TriportPort
    """Port D."""
    e: Triport.TriportPort
    """Port E."""
    f: Triport.TriportPort
    """Port F."""
    g: Triport.TriportPort
    """Port G."""
    h: Triport.TriportPort
    """Port H."""
    def __init__(self, port: int) -> None: ...
    def index(self) -> int | None:
        """The expander's smart port, or None for the Brain's own ports."""
    def installed(self) -> bool:
        """True if the expander is plugged in (always True for the Brain's own ports). Never raises."""
    def connected(self) -> bool:
        """Same as :meth:`installed`."""

class Brain:
    """The V5 Brain. Every ``Brain()`` shares the same screen state and timer.

    Attributes:
        screen: The 480 x 240 touch screen, as :class:`Brain.Lcd`.
        battery: The robot battery, as :class:`Brain.Battery`.
        sdcard: The SD card, as :class:`Brain.Sdcard`.
        timer: A :class:`Timer` that has run since the program started.
        three_wire_port: The Brain's eight 3-wire ports, a :class:`Triport`.

    Example::

        brain = Brain()
        brain.screen.print("Hello")
        if brain.battery.capacity() < 20:
            brain.screen.print("low battery")

    See: https://api.vex.com/v5/home/python/Brain.html
    """
    class Lcd:
        """The Brain's screen, 480 x 240 pixels below the status bar: ``brain.screen``.

        Coordinates are pixels, (0, 0) at the top-left of the area below the 32 px status bar,
        x to the right and y down. Colors are :class:`Color`, ``0xRRGGBB`` or ``"#RRGGBB"``.
        Text is placed on a grid of character cells by row and column (both counted from 1; the
        cell size depends on the font, ``MONO20``'s is 10 x 20 px: 48 columns by 12 rows).
        VEXos draws text in only three glyph sizes (8 x 13, 10 x 17 and 15 x 25 px), so
        each font is drawn with the nearest one (see :class:`FontType`) and the proportional
        ``PROP`` fonts are drawn in fixed cells. Drawing is immediate until :meth:`render` is
        first called.

        Example::

            brain.screen.set_pen_color(Color.RED)
            brain.screen.set_fill_color(Color.BLUE)
            brain.screen.draw_rectangle(10, 10, 100, 50)
            brain.screen.set_cursor(2, 1)
            brain.screen.print("x =", 3.14159)   # x = 3.14

        See: https://api.vex.com/v5/home/python/Screen.html
        """
        # -- text at the cursor --
        def print(self, *args: object, sep: str = " ", precision: int = 2) -> None:
            """Print at the cursor and move it along the row.

            Args:
                *args: Values to print; each is converted with ``str()``, but floats are
                    printed with ``precision`` decimals.
                sep: Put between the values.
                precision: Decimals for floats.

            Text is drawn with the pen color on the fill color, in the current font. Nothing is
            drawn (the cursor still moves) when the pen color is ``Color.TRANSPARENT``. It does not
            wrap or clip at the end of the row.
            """
        def set_cursor(self, row: int, column: int) -> None:
            """Move the text cursor; rows and columns count from 1 (1, 1 is the top-left cell)."""
        def next_row(self) -> None:
            """Move the cursor to column 1 of the next row."""
        def new_line(self) -> None:
            """Same as :meth:`next_row`."""
        def row(self) -> int:
            """The cursor's row (from 1)."""
        def column(self) -> int:
            """The cursor's column (from 1)."""
        def clear_row(self, row: int | None = None, color: Color | int | str = Color.BLACK) -> None:
            """Fill a row of the text grid with ``color`` (black by default).

            Args:
                row: The row, from 1; the cursor's row if not given.
                color: Fill color. ``Color.TRANSPARENT`` does nothing.
            """
        def clear_line(self, row: int | None = None, color: Color | int | str = Color.BLACK) -> None:
            """Same as :meth:`clear_row`."""
        def print_at(self, *args: object, x: int, y: int, sep: str = " ", precision: int = 2,
                     opaque: bool = True) -> None:
            """Print with the text's top-left at pixel (x, y), leaving the cursor alone.

            Args:
                *args: As for :meth:`print`.
                x: Left edge in pixels.
                y: Top edge in pixels.
                sep: Put between the values.
                precision: Decimals for floats.
                opaque: Fill behind the text with the fill color first; if False the text is
                    drawn over what is there.
            """
        def get_string_width(self, string: object) -> int:
            """Width in pixels of ``string`` in the current font (``str()`` of it if not a str)."""
        def get_string_height(self, string: object) -> int:
            """Height in pixels of ``string`` in the current font."""
        # -- settings --
        def clear_screen(self, color: Color | int | str = Color.BLACK) -> None:
            """Fill the whole screen with ``color`` (black by default; ``TRANSPARENT`` counts as
            black) and move the cursor to row 1, column 1."""
        def set_font(self, font: FontType) -> None:
            """Set the font for later text.

            Raises:
                ValueError: not a :class:`FontType`.
            """
        def set_pen_width(self, width: int) -> None:
            """Set the outline width in pixels, clamped to 0-32. Width 0 draws no lines or outlines."""
        def set_pen_color(self, color: Color | int | str) -> None:
            """Set the color of text, lines, outlines and pixels. ``Color.TRANSPARENT`` draws nothing."""
        def set_fill_color(self, color: Color | int | str) -> None:
            """Set the fill color of shapes and the background of text. ``Color.TRANSPARENT``
            leaves shapes unfilled."""
        def set_origin(self, x: int, y: int) -> None:
            """Make (x, y) the origin of later pixel coordinates (drawing, ``print_at``, clipping);
            the text grid moves with it."""
        def set_clip_region(self, x: int, y: int, width: int, height: int) -> None:
            """Limit drawing to a rectangle (relative to the origin)."""
        # -- drawing --
        def draw_pixel(self, x: int, y: int) -> None:
            """Set one pixel to the pen color."""
        def draw_line(self, start_x: int, start_y: int, end_x: int, end_y: int) -> None:
            """Draw a line in the pen color, as thick as the pen width (extra width is added as
            parallel lines)."""
        def draw_rectangle(self, x: int, y: int, width: int, height: int,
                           color: Color | int | str | None = None) -> None:
            """Draw a rectangle with its top-left at (x, y): filled with ``color`` (the fill color
            if not given), then outlined with the pen."""
        def draw_circle(self, x: int, y: int, radius: int, color: Color | int | str | None = None) -> None:
            """Draw a circle centred on (x, y): filled with ``color`` (the fill color if not
            given), then outlined with the pen (a pen width of n gives n concentric circles)."""
        def render(self) -> None:
            """Show what was drawn since the last render().

            The first call turns double buffering on: from then on drawing goes to a back buffer
            and appears only when ``render()`` is called, which stops flicker when redrawing every
            frame. Call it once per frame.
            """
        def double_buffer(self, enable: bool) -> None:
            """Extension: turn double buffering on or off (:meth:`render` turns it on)."""
        # -- touch --
        def pressing(self) -> bool:
            """True while the screen is being touched."""
        def x_position(self) -> int:
            """X of the last touch, in pixels (it persists after release)."""
        def y_position(self) -> int:
            """Y of the last touch, in pixels (a touch on the status bar can be negative)."""
        def pressed(self, callback: Callable[..., Any], arg: Any = None) -> None:
            """Call ``callback`` (in a thread of its own) each time the screen is pressed.

            Args:
                callback: The function to call.
                arg: Passed to ``callback``; a tuple is unpacked into several arguments.
            """
        def released(self, callback: Callable[..., Any], arg: Any = None) -> None:
            """Call ``callback`` each time a touch is released (see :meth:`pressed`)."""

    class Battery:
        """The robot battery (the 12.8 V pack, not the controller's): ``brain.battery``.

        See: https://api.vex.com/v5/home/python/Sensing/Battery.html
        """
        def voltage(self, units: VoltageUnits = VoltageUnits.MV) -> float:
            """Battery voltage, in ``MV`` (the default, about 10000-14400) or ``VOLT``.

            Raises:
                ValueError: other units.
            """
        def current(self, units: CurrentUnits = AMP) -> float:
            """Current drawn from the battery, in amps (``AMP`` is the only unit)."""
        def capacity(self, units: PercentUnits = PERCENT) -> float:
            """Charge remaining, 0-100 % (``PERCENT`` is the only unit)."""
        def temperature(self, units: TemperatureUnits = TemperatureUnits.CELSIUS) -> float:
            """Battery temperature, in ``CELSIUS`` (the default) or ``FAHRENHEIT``."""

    class Sdcard:
        """The SD card: ``brain.sdcard``. File names are relative to the card's root (``/sd``;
        a name starting with ``/`` is used as is). The card is also an ordinary filesystem at
        ``/sd``, for ``open()`` and ``os``.

        Example::

            brain.sdcard.savefile("log.txt", b"hello")
            data = brain.sdcard.loadfile("log.txt")

        See: https://api.vex.com/v5/home/python/SDcard.html
        """
        def is_inserted(self) -> bool:
            """True if a card is inserted and mounted."""
        def loadfile(self, filename: str, buffer: bytearray | None = None) -> bytearray:
            """Read a file.

            Args:
                filename: The file name.
                buffer: A buffer to read into; if not given a new bytearray holding the whole
                    file is returned. With a buffer, at most ``len(buffer)`` bytes are read and
                    the buffer is returned (a shorter slice if the file is shorter).

            Raises:
                OSError: no such file or no card.
            """
        def savefile(self, filename: str, buffer: bytes | bytearray = b"") -> int:
            """Write a file, replacing it.

            Returns:
                The number of bytes written (VEXcode returns a bool).

            Raises:
                OSError: no card or a write error.
            """
        def appendfile(self, filename: str, buffer: bytes | bytearray) -> int:
            """Append to a file, creating it if needed; returns the number of bytes written."""
        def filesize(self, filename: str) -> int:
            """Size of a file in bytes, or 0 if it doesn't exist."""
        def size(self, filename: str) -> int:
            """Same as :meth:`filesize`."""
        def exists(self, filename: str) -> bool:
            """True if the file or directory exists."""

    screen: Brain.Lcd
    """The Brain's screen."""
    battery: Brain.Battery
    """The robot battery."""
    sdcard: Brain.Sdcard
    """The SD card."""
    timer: Timer
    """Time since the program started (shared by every ``Brain()``)."""
    three_wire_port: Triport
    """The Brain's own eight 3-wire ports, ``.a`` to ``.h``."""
    def __init__(self) -> None: ...
    def program_stop(self) -> None:
        """Stop every motor and end the program (returns to the VEXos home screen)."""

# ---------------------------------------------------------------------------------------------
# Competition
# ---------------------------------------------------------------------------------------------

class Competition:
    """Runs ``autonomous`` and ``driver_control`` when the field or competition switch starts
    that period.

    Each function runs in a thread of its own. When the period ends (a change of mode, or the
    robot being disabled) the library stops that function and every thread it started (the
    library's own callback and supervisor threads excepted), waits up to 500 ms for them to end,
    and stops every motor; then it starts the function of the next period, if any. Nothing runs
    while disabled. With no field or switch connected the robot counts as in driver control, so
    ``driver_control`` starts at once. The mode is checked every 10 ms. The supervisor is itself a
    thread: keep the main program running (a ``while True: wait(...)`` loop).

    Args:
        driver_control: Function run in the driver-control period.
        autonomous: Function run in the autonomous period.

    Example::

        def driver():
            while True:
                left.spin(FORWARD, controller.axis3.position(), PERCENT)
                wait(20, MSEC)

        def auton():
            drivetrain.drive_for(FORWARD, 24, INCHES)

        comp = Competition(driver, auton)

    See: https://api.vex.com/v5/home/python/Competition.html
    """
    def __init__(self, driver_control: Callable[[], Any], autonomous: Callable[[], Any]) -> None: ...
    @staticmethod
    def is_enabled() -> bool:
        """True unless the robot is disabled."""
    @staticmethod
    def is_driver_control() -> bool:
        """True in the driver-control period (and with no field or switch, when enabled)."""
    @staticmethod
    def is_autonomous() -> bool:
        """True in the autonomous period (and enabled)."""
    @staticmethod
    def is_competition_switch() -> bool:
        """True if a competition switch (not a field controller) is connected."""
    @staticmethod
    def is_field_control() -> bool:
        """True if a field controller is connected."""

# ---------------------------------------------------------------------------------------------
# Controller
# ---------------------------------------------------------------------------------------------

class Controller:
    """A V5 Controller (276-4820): two joysticks, 12 buttons, a 3 x 19 character screen, rumble.

    Args:
        controller_type: ``PRIMARY`` (default) or ``PARTNER``.

    Raises:
        ValueError: any other value.

    Attributes:
        buttonL1: The L1 button (likewise ``buttonL2``, ``buttonR1``, ``buttonR2``).
        buttonUp: The D-pad up button (likewise ``buttonDown``, ``buttonLeft``, ``buttonRight``).
        buttonX: The X button (likewise ``buttonB``, ``buttonY``, ``buttonA``).
        axis1: Right stick, horizontal (right is positive).
        axis2: Right stick, vertical (up is positive).
        axis3: Left stick, vertical (up is positive).
        axis4: Left stick, horizontal (right is positive).
        screen: The 3 x 19 character screen, as :class:`Controller.Lcd`.
        remote_control_code_enabled: Kept for code that sets it; this port has no
            Devices-menu actions, so it changes nothing.

    Notes:
        Methods never raise PortError; with no controller connected the axes and buttons read 0 /
        False. Axes have no built-in dead band: apply your own.

    Example::

        controller = Controller()
        controller.buttonA.pressed(lambda: controller.rumble("."))
        while True:
            speed = controller.axis3.position()   # -100..100
            wait(20, MSEC)

    See: https://api.vex.com/v5/home/python/Controller.html
    """
    class Button:
        """One controller button: ``controller.buttonA`` etc."""
        def pressing(self) -> bool:
            """True while the button is held."""
        def pressed(self, callback: Callable[..., Any], arg: Any = None) -> None:
            """Call ``callback`` (in a thread of its own) each time the button goes down.

            A button already held when the callback is registered doesn't count.

            Args:
                callback: The function to call.
                arg: Passed to ``callback``; a tuple is unpacked into several arguments.
            """
        def released(self, callback: Callable[..., Any], arg: Any = None) -> None:
            """Call ``callback`` each time the button goes up (see :meth:`pressed`)."""

    class Axis:
        """One joystick axis: ``controller.axis1`` to ``axis4``."""
        def position(self, units: PercentUnits = PERCENT) -> int:
            """Stick position, -100 to 100 % (up and right are positive; ``PERCENT`` is the only unit).

            Raises:
                ValueError: other units.
            """
        def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
            """Call ``callback`` (in a thread of its own) each time the axis value changes.

            Args:
                callback: The function to call.
                arg: Passed to ``callback``; a tuple is unpacked into several arguments.
            """

    class Lcd:
        """The controller's 3 x 19 character screen: ``controller.screen``. Rows 1-3, columns
        1-19, counted from 1.

        VEXos sends one update per ~50 ms, so printing faster than that drops updates; print
        once per loop iteration of 50 ms or more. Text outside the screen is cut off.
        """
        def print(self, *args: object, sep: str = " ", precision: int = 2) -> None:
            """Print at the cursor and move it along the row (floats get ``precision`` decimals;
            see :meth:`Brain.Lcd.print`). Doesn't clear the rest of the row."""
        def set_cursor(self, row: int, column: int) -> None:
            """Move the cursor; rows 1-3, columns 1-19."""
        def row(self) -> int:
            """The cursor's row."""
        def column(self) -> int:
            """The cursor's column."""
        def next_row(self) -> None:
            """Move the cursor to column 1 of the next row."""
        def new_line(self) -> None:
            """Same as :meth:`next_row`."""
        def clear_screen(self) -> None:
            """Clear the whole screen and move the cursor to row 1, column 1."""
        def clear_row(self, row: int | None = None) -> None:
            """Clear a row (the cursor's row if not given)."""

    buttonL1: Controller.Button
    buttonL2: Controller.Button
    buttonR1: Controller.Button
    buttonR2: Controller.Button
    buttonUp: Controller.Button
    buttonDown: Controller.Button
    buttonLeft: Controller.Button
    buttonRight: Controller.Button
    buttonX: Controller.Button
    buttonB: Controller.Button
    buttonY: Controller.Button
    buttonA: Controller.Button
    axis1: Controller.Axis
    axis2: Controller.Axis
    axis3: Controller.Axis
    axis4: Controller.Axis
    screen: Controller.Lcd
    remote_control_code_enabled: bool
    def __init__(self, controller_type: ControllerType = PRIMARY) -> None: ...
    def rumble(self, pattern: str) -> None:
        """Vibrate the controller.

        Args:
            pattern: Up to 8 characters of ``"."`` (short), ``"-"`` (long) and ``" "`` (pause).

        Raises:
            ValueError: pattern longer than 8 or with other characters.
        """
    def installed(self) -> bool:
        """Extension: True while this controller is connected to the Brain (radio link up)."""
    def connected(self) -> bool:
        """Extension: same as :meth:`installed`."""
    def battery(self) -> int:
        """Extension: the controller's battery charge, 0-100 %."""

# ---------------------------------------------------------------------------------------------
# Motors
# ---------------------------------------------------------------------------------------------
# See: https://api.vex.com/v5/home/python/Motion/motor_and_motor_group.html

class _MotorBase:
    """What Motor and MotorGroup share: the default velocity, stopping mode and timeout."""
    def set_velocity(self, velocity: float, units: VelocityUnits | PercentUnits = RPM) -> None:
        """Set the velocity that ``spin()``, ``spin_for()`` and ``spin_to_position()`` use when
        not given one (50 % until set).

        Args:
            velocity: The speed (signed for ``spin_for``/``spin_to_position``: a negative speed
                reverses a relative move).
            units: ``RPM`` (default), ``DPS`` or ``PERCENT`` of the motor's maximum speed.
        """
    def set_stopping(self, mode: BrakeType) -> None:
        """Set what the motor does when ``stop()`` is called without a mode and when a
        ``spin_for()`` / ``spin_to_position()`` finishes (``BRAKE`` until set).

        Raises:
            ValueError: not ``COAST``, ``BRAKE`` or ``HOLD``.
        """
    def set_timeout(self, value: float, units: TimeUnits = MSEC) -> None:
        """Set the longest a blocking ``spin_for()`` / ``spin_to_position()`` waits (0 or negative
        restores the default: the move's own time estimate).

        Args:
            value: The time.
            units: ``MSEC`` (default) or ``SECONDS``.
        """
    def get_timeout(self) -> int:
        """The timeout in ms (0 if none set)."""

class Motor(_MotorBase):
    """A V5 Smart Motor: ``Motor(port, gears=GearSetting.RATIO_18_1, reverse=False)``.

    The gear setting must match the cartridge installed: the firmware doesn't detect it, and a
    wrong one makes speeds and ``PERCENT`` wrong by the ratio. ``Motor(port, True)`` also works
    (reversed, default gears).

    Args:
        port: Smart port, ``Ports.PORT1``-``Ports.PORT21``.
        gears: ``GearSetting.RATIO_36_1`` (100 rpm), ``RATIO_18_1`` (200 rpm, default) or
            ``RATIO_6_1`` (600 rpm).
        reverse: True to reverse the direction of every move and reading.

    Raises:
        ValueError: ``port`` isn't 1-21 or ``gears`` isn't a GearSetting.

    Example::

        arm = Motor(Ports.PORT4, GearSetting.RATIO_36_1, False)
        arm.set_velocity(50, PERCENT)
        arm.spin_for(FORWARD, 90, DEGREES)
        arm.stop(HOLD)

    See: https://api.vex.com/v5/home/python/Motion/motor_and_motor_group.html
    """
    @overload
    def __init__(self, port: int, gears: GearSetting = GearSetting.RATIO_18_1, reverse: bool = False) -> None: ...
    @overload
    def __init__(self, port: int, reverse: bool, /) -> None: ...
    # -- actions --
    def spin(self, direction: DirectionType, velocity: float | None = None,
             units: VelocityUnits | PercentUnits | VoltageUnits | None = None) -> None:
        """Spin until told otherwise (``stop()`` or another command).

        Args:
            direction: ``FORWARD`` or ``REVERSE``.
            velocity: Speed; if not given, the one set by :meth:`set_velocity` (50 % at first).
            units: ``RPM`` (default when ``velocity`` is given), ``PERCENT``, ``DPS``, or
                ``VOLT`` / ``MV`` to drive by voltage instead of velocity.

        Raises:
            PortError: no motor on the port.
            ValueError: unsupported units.
        """
    def spin_for(self, direction: DirectionType, value: float, units: RotationUnits = DEGREES,
                 velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                 wait: bool = True) -> bool:
        """Turn by ``value`` relative to where it is now.

        Args:
            direction: ``FORWARD`` or ``REVERSE``.
            value: The angle or number of turns.
            units: ``DEGREES`` (default) or ``TURNS``.
            velocity: Speed; if not given, the one set by :meth:`set_velocity`. A negative speed
                reverses the move.
            units_v: ``RPM`` (default when ``velocity`` is given), ``DPS`` or ``PERCENT``.
            wait: Block until the move is done (then stop with the stopping mode); if False return
                at once.

        Returns:
            With ``wait``: True when the target was reached, False if the timeout ran out first
            (the timeout is :meth:`set_timeout`, or by default the firmware's estimate for the
            move). False when ``wait`` is False.
        """
    def spin_to_position(self, rotation: float, units: RotationUnits = DEGREES,
                         velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                         wait: bool = True) -> bool:
        """Turn to an absolute position (the scale :meth:`position` reads).

        Arguments and result as for :meth:`spin_for`, except ``rotation`` is the target position.
        """
    def stop(self, mode: BrakeType | None = None) -> None:
        """Stop the motor.

        Args:
            mode: ``COAST``, ``BRAKE`` or ``HOLD``; if not given, the one set by
                :meth:`set_stopping` (``BRAKE`` until set).
        """
    # -- settings --
    def set_max_torque(self, value: float, units: PercentUnits | TorqueUnits | CurrentUnits = PERCENT) -> None:
        """Limit the torque, which is done as a limit on the motor's current.

        Args:
            value: The limit.
            units: ``PERCENT`` of the default current limit (2.5 A), ``TorqueUnits.NM`` /
                ``TorqueUnits.INLB`` (converted using the cartridge's maximum torque, 2.1 / 1.05 /
                0.35 N-m for 36:1 / 18:1 / 6:1), or ``AMP``.
        """
    def set_reversed(self, value: bool) -> None:
        """Reverse (or restore) the direction of the motor."""
    def set_position(self, position: float, units: RotationUnits = DEGREES) -> None:
        """Make the motor's current position read ``position``."""
    def reset_position(self) -> None:
        """Make the motor's current position read 0."""
    # -- readings --
    def is_done(self) -> bool:
        """True once a ``spin_for()`` / ``spin_to_position()`` has finished (and while the motor
        isn't doing a move)."""
    def is_spinning(self) -> bool:
        """True while a move is running (``not is_done()``)."""
    def position(self, units: RotationUnits = DEGREES) -> float:
        """Position since the motor was created, :meth:`set_position` or :meth:`reset_position`
        (``DEGREES`` default, or ``TURNS``)."""
    def velocity(self, units: VelocityUnits | PercentUnits = RPM) -> float:
        """Measured speed in ``RPM`` (default), ``DPS`` or ``PERCENT`` of the maximum speed."""
    def current(self, units: CurrentUnits | PercentUnits = AMP) -> float:
        """Motor current in amps (default) or ``PERCENT`` of 2.5 A."""
    def power(self, units: PowerUnits = WATT) -> float:
        """Output power in watts."""
    def torque(self, units: TorqueUnits = TorqueUnits.NM) -> float:
        """Output torque in N-m (default) or inch-pounds."""
    def efficiency(self, units: PercentUnits = PERCENT) -> float:
        """Efficiency, 0-100 %."""
    def temperature(self, units: TemperatureUnits | PercentUnits = TemperatureUnits.CELSIUS) -> float:
        """Motor temperature in Celsius (default), Fahrenheit, or ``PERCENT`` (of 70 degrees C,
        clamped to 0-100)."""
    def installed(self) -> bool:
        """True if a motor is on the port. Never raises."""
    # -- extensions --
    def connected(self) -> bool:
        """Extension: same as :meth:`installed`."""
    def telemetry(self) -> MotorTelemetry:
        """Extension: voltage (mV), current (mA), power, torque, efficiency, temperature, current
        limit and raw fault/status bits in one named tuple."""
    def voltage(self, units: VoltageUnits = VOLT) -> float:
        """Extension: the voltage applied to the motor, in volts (default) or millivolts."""

class MotorTelemetry(NamedTuple):
    """All of a motor's electrical and status readings in one call, from :meth:`Motor.telemetry`."""
    voltage: int            # mV applied
    current: int            # mA
    power: float            # W
    torque: float           # Nm
    efficiency: float       # %
    temperature: float      # C
    current_limit: int      # mA
    at_current_limit: bool  # True while the current limit is throttling the motor
    faults: int             # raw VEXos fault bits
    flags: int              # raw VEXos status bits

class MotorGroup(_MotorBase):
    """Several motors driven as one: ``MotorGroup(motor1, motor2, ...)``.

    Commands go to every motor. Readings: ``position()`` and ``velocity()`` are the first motor's;
    ``current``, ``power`` and ``torque`` are totals; ``efficiency`` and ``temperature`` are
    averages. The group has its own default velocity, stopping mode and timeout (set on the group,
    not the motors). The default timeout is twice the move's travel time plus a second.

    Args:
        *motors: The :class:`Motor` objects (or one list of them). Give them the same gear setting.

    Raises:
        ValueError: no motors.

    Example::

        left = MotorGroup(Motor(Ports.PORT1, False), Motor(Ports.PORT2, False))
        left.spin(FORWARD, 100, PERCENT)

    See: https://api.vex.com/v5/home/python/Motion/motor_and_motor_group.html
    """
    def __init__(self, *motors: Motor) -> None: ...
    def count(self) -> int:
        """The number of motors in the group."""
    def spin(self, direction: DirectionType, velocity: float | None = None,
             units: VelocityUnits | PercentUnits | VoltageUnits | None = None) -> None:
        """Spin every motor until told otherwise (see :meth:`Motor.spin`)."""
    def spin_for(self, direction: DirectionType, value: float, units: RotationUnits = DEGREES,
                 velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                 wait: bool = True) -> bool:
        """Turn every motor by ``value`` (see :meth:`Motor.spin_for`).

        Returns:
            With ``wait``: True when every motor finished, False if the timeout ran out first.
            False when ``wait`` is False.
        """
    def spin_to_position(self, rotation: float, units: RotationUnits = DEGREES,
                         velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                         wait: bool = True) -> bool:
        """Turn every motor to an absolute position (see :meth:`Motor.spin_to_position`)."""
    def stop(self, mode: BrakeType | None = None) -> None:
        """Stop every motor (with the group's stopping mode if ``mode`` isn't given)."""
    def set_max_torque(self, value: float, units: PercentUnits | TorqueUnits | CurrentUnits = PERCENT) -> None:
        """Limit every motor's torque (see :meth:`Motor.set_max_torque`)."""
    def set_position(self, position: float, units: RotationUnits = DEGREES) -> None:
        """Make every motor's position read ``position``."""
    def reset_position(self) -> None:
        """Make every motor's position read 0."""
    def is_done(self) -> bool:
        """True when every motor is done with its move."""
    def is_spinning(self) -> bool:
        """True while any motor is moving."""
    def position(self, units: RotationUnits = DEGREES) -> float:
        """The first motor's position."""
    def velocity(self, units: VelocityUnits | PercentUnits = RPM) -> float:
        """The first motor's speed."""
    def current(self, units: CurrentUnits | PercentUnits = AMP) -> float:
        """The total current of the motors (``PERCENT`` is summed too)."""
    def power(self, units: PowerUnits = WATT) -> float:
        """The total power."""
    def torque(self, units: TorqueUnits = TorqueUnits.NM) -> float:
        """The total torque."""
    def efficiency(self, units: PercentUnits = PERCENT) -> float:
        """The average efficiency, %."""
    def temperature(self, units: TemperatureUnits | PercentUnits = TemperatureUnits.CELSIUS) -> float:
        """The average temperature."""
    def installed(self) -> bool:
        """True if every motor is present. Never raises."""
    def connected(self) -> bool:
        """Extension: same as :meth:`installed`."""

# ---------------------------------------------------------------------------------------------
# Drivetrain
# ---------------------------------------------------------------------------------------------
# See: https://api.vex.com/v5/home/python/Drivetrain.html

class DriveTrain:
    """A two-sided drivetrain: drive in a straight line and turn in place.

    Distances are worked out from ``wheelTravel`` and turns from ``trackWidth``, without a sensor
    (so wheel slip makes them inexact); use :class:`SmartDrive` for closed-loop turns. ``wheelBase``
    is accepted for VEXcode compatibility and not used.

    Args:
        lm: The left side, a :class:`Motor` or :class:`MotorGroup`.
        rm: The right side. Motors on the right normally need ``reverse=True``.
        wheelTravel: The wheel's circumference, in ``units`` (default 300 mm).
        trackWidth: Distance between the left and right wheels, in ``units`` (default 320 mm).
        wheelBase: Distance between the front and rear wheels (default 320 mm).
        units: ``MM`` (default), ``INCHES`` or ``CM`` for the three lengths.
        externalGearRatio: Motor turns per wheel turn when gears sit between them (default 1.0).

    Notes:
        Default velocities are 50 % until set. Speeds use the left side's gear setting for
        ``PERCENT``. A blocking move's default timeout is twice its travel time plus a second.

    Example::

        drivetrain = DriveTrain(left, right, 319.19, 295, 295, MM, 1)
        drivetrain.set_drive_velocity(50, PERCENT)
        drivetrain.drive_for(FORWARD, 24, INCHES)
        drivetrain.turn_for(RIGHT, 90, DEGREES)

    See: https://api.vex.com/v5/home/python/Drivetrain.html
    """
    def __init__(self, lm: Motor | MotorGroup, rm: Motor | MotorGroup, wheelTravel: float = 300,
                 trackWidth: float = 320, wheelBase: float = 320, units: DistanceUnits = MM,
                 externalGearRatio: float = 1.0) -> None: ...
    # -- actions --
    def drive(self, direction: DirectionType, velocity: float | None = None,
              units: VelocityUnits | PercentUnits | None = None) -> None:
        """Drive until told otherwise.

        Args:
            direction: ``FORWARD`` or ``REVERSE``.
            velocity: Speed; if not given, the drive velocity (:meth:`set_drive_velocity`).
            units: ``RPM`` (default when ``velocity`` is given), ``DPS`` or ``PERCENT``.
        """
    def drive_for(self, direction: DirectionType, distance: float, units: DistanceUnits = INCHES,
                  velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                  wait: bool = True) -> bool:
        """Drive a distance.

        Args:
            direction: ``FORWARD`` or ``REVERSE``.
            distance: How far.
            units: ``INCHES`` (default), ``MM`` or ``CM``.
            velocity: Speed; if not given, the drive velocity. A negative speed reverses the move.
            units_v: ``RPM`` (default when ``velocity`` is given), ``DPS`` or ``PERCENT``.
            wait: Block until done (then stop with the stopping mode); if False return at once.

        Returns:
            With ``wait``: True if both sides reached the target, False if the timeout ran out
            first. False when ``wait`` is False.
        """
    def turn(self, direction: TurnType, velocity: float | None = None,
             units: VelocityUnits | PercentUnits | None = None) -> None:
        """Turn in place until told otherwise, at the turn velocity (:meth:`set_turn_velocity`)
        unless ``velocity`` is given. ``direction`` is ``LEFT`` or ``RIGHT``."""
    def turn_for(self, direction: TurnType, angle: float, units: RotationUnits = DEGREES,
                 velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                 wait: bool = True) -> bool:
        """Turn in place by ``angle`` (``DEGREES`` or ``TURNS``), worked out from the track width
        here and measured by the sensor on a :class:`SmartDrive`.

        Returns:
            As for :meth:`drive_for`.
        """
    def stop(self, mode: BrakeType | None = None) -> None:
        """Stop both sides (with the stopping mode if ``mode`` isn't given; ``BRAKE`` until set)
        and cancel a non-blocking move."""
    # -- settings --
    def set_drive_velocity(self, velocity: float, units: VelocityUnits | PercentUnits = RPM) -> None:
        """Set the speed of ``drive()`` and ``drive_for()`` (50 % until set)."""
    def set_turn_velocity(self, velocity: float, units: VelocityUnits | PercentUnits = RPM) -> None:
        """Set the speed of ``turn()`` and ``turn_for()`` (50 % until set)."""
    def set_stopping(self, mode: BrakeType) -> None:
        """Set how the drivetrain stops: ``COAST``, ``BRAKE`` or ``HOLD``."""
    def set_timeout(self, value: float, units: TimeUnits = MSEC) -> None:
        """Set the longest a blocking move waits (0 restores the default estimate)."""
    def get_timeout(self) -> int:
        """The timeout in ms (0 if none set)."""
    def set_gear_ratio(self, ratio: float) -> None:
        """Extension: set the motor turns per wheel turn."""
    # -- readings --
    def is_done(self) -> bool:
        """True when the last move has finished (or none is running)."""
    def is_moving(self) -> bool:
        """True while either side is moving."""
    def velocity(self, units: VelocityUnits | PercentUnits = RPM) -> float:
        """The average of the two sides' speeds."""
    def current(self, units: CurrentUnits | PercentUnits = AMP) -> float:
        """The total current of both sides."""
    def power(self, units: PowerUnits = WATT) -> float:
        """The total power."""
    def torque(self, units: TorqueUnits = TorqueUnits.NM) -> float:
        """The total torque."""
    def efficiency(self, units: PercentUnits = PERCENT) -> float:
        """The average efficiency, %."""
    def temperature(self, units: TemperatureUnits | PercentUnits = TemperatureUnits.CELSIUS) -> float:
        """The average temperature."""

class SmartDrive(DriveTrain):
    """A :class:`DriveTrain` with a heading sensor: an :class:`Inertial`, :class:`Gps` or 3-wire
    :class:`Gyro`.

    Turns are closed-loop on the sensor. VEXcode doesn't specify the turn controller; this one
    slows the turn in proportion to the angle left (speed = velocity * turn constant * error / 45
    degrees, capped at the turn velocity and floored at 5 % of it, at least 2 rpm) and finishes
    when the error is within the turn threshold. Tune it with :meth:`set_turn_threshold` and
    :meth:`set_turn_constant`.

    Args:
        lm: The left side.
        rm: The right side.
        g: The heading sensor.
        wheelTravel: The wheel's circumference (default 300 mm).
        trackWidth: Distance between the left and right wheels (default 320 mm).
        wheelBase: Distance between the front and rear wheels (default 320 mm).
        units: ``MM`` (default), ``INCHES`` or ``CM`` for the three lengths.
        externalGearRatio: Motor turns per wheel turn (default 1.0).

    Example::

        imu = Inertial(Ports.PORT10)
        drivetrain = SmartDrive(left, right, imu, 319.19, 295, 295, MM, 1)
        drivetrain.calibrate_drivetrain()
        drivetrain.turn_to_heading(90, DEGREES)

    See: https://api.vex.com/v5/home/python/Drivetrain.html
    """
    def __init__(self, lm: Motor | MotorGroup, rm: Motor | MotorGroup, g: Inertial | Gps | Gyro,
                 wheelTravel: float = 300, trackWidth: float = 320, wheelBase: float = 320,
                 units: DistanceUnits = MM, externalGearRatio: float = 1.0) -> None: ...
    def set_turn_threshold(self, value: float) -> None:
        """Finish a turn when within ``value`` degrees of the target (default 1.0)."""
    def set_turn_constant(self, value: float) -> None:
        """Set the turn constant, clamped to 0.1-4.0 (default 1.0): larger turns faster and
        overshoots sooner."""
    def set_turn_direction_reverse(self, value: bool) -> None:
        """Count heading and rotation the other way (True reverses)."""
    def heading(self, units: RotationUnits = DEGREES) -> float:
        """The sensor's heading, 0-360 degrees (``TURNS`` for turns)."""
    def rotation(self, units: RotationUnits = DEGREES) -> float:
        """The sensor's unbounded rotation."""
    def set_heading(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current heading read ``value``."""
    def set_rotation(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current rotation read ``value``."""
    def calibrate_drivetrain(self) -> None:
        """Calibrate the sensor (keep the robot still) and wait until it's done."""
    def turn_for(self, direction: TurnType, angle: float, units: RotationUnits = DEGREES,
                 velocity: float | None = None, units_v: VelocityUnits | PercentUnits | None = None,
                 wait: bool = True) -> bool:
        """Turn by ``angle`` relative to the current rotation, measured by the sensor.

        Returns:
            With ``wait``: True if the target was reached within the threshold, False if the
            timeout ran out first. False when ``wait`` is False (the turn runs in a thread that
            :meth:`stop` or the next turn cancels).
        """
    def turn_to_heading(self, angle: float, units: RotationUnits = DEGREES, velocity: float | None = None,
                        units_v: VelocityUnits | PercentUnits | None = None, wait: bool = True) -> bool:
        """Turn the shorter way to the heading ``angle`` (result as for :meth:`turn_for`)."""
    def turn_to_rotation(self, angle: float, units: RotationUnits = DEGREES, velocity: float | None = None,
                         units_v: VelocityUnits | PercentUnits | None = None, wait: bool = True) -> bool:
        """Turn to the rotation ``angle`` (result as for :meth:`turn_for`)."""

# ---------------------------------------------------------------------------------------------
# Smart sensors
# ---------------------------------------------------------------------------------------------
# Each takes a smart port, ``Ports.PORT1``-``Ports.PORT21``, and raises PortError from any method
# but ``installed()`` when its sensor is missing.

class _Smart:
    """What every smart sensor shares."""
    def installed(self) -> bool:
        """True if the right kind of device is on the port. Never raises."""
    def connected(self) -> bool:
        """Extension: same as :meth:`installed`."""

class Inertial(_Smart):
    """V5 Inertial Sensor (276-4855): 3-axis gyroscope and 3-axis accelerometer.

    Heading and rotation are clockwise-positive (``set_turn_type(LEFT)`` makes them
    counter-clockwise).

    Args:
        port: Smart port.

    Notes:
        Call ``calibrate()`` once at program start, with the robot still. Calibration takes about
        2 s and can be done in any of the six mounting orientations. The gyro saturates above
        1000 deg/s and the accelerometer measures up to 4 g. ``set_heading()`` and
        ``set_rotation()`` are software offsets kept in this Python object (the sensor itself is
        not changed), so a second Inertial object on the same port starts without them.

    Example::

        imu = Inertial(Ports.PORT10)
        imu.calibrate()
        print(imu.heading(DEGREES))

    See: https://api.vex.com/v5/home/python/Inertial.html
    """
    def __init__(self, port: int) -> None: ...
    def calibrate(self, wait: bool = True) -> None:
        """Calibrate (about 2 s; keep the robot still). Blocks until done unless ``wait=False``
        (the ``wait`` argument is an extension; poll :meth:`is_calibrating`)."""
    def is_calibrating(self) -> bool:
        """True while calibration is running (from the call to calibrate() until it finishes)."""
    def heading(self, units: RotationUnits = DEGREES) -> float:
        """Heading, 0 to 360 degrees (or 0 to 1 ``TURNS``), clockwise-positive."""
    def rotation(self, units: RotationUnits = DEGREES) -> float:
        """Unbounded yaw (two full turns read 720 degrees), clockwise-positive."""
    def set_heading(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current heading read ``value`` (a software offset)."""
    def set_rotation(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current rotation read ``value`` (a software offset)."""
    def reset_heading(self) -> None:
        """Make the current heading read 0."""
    def reset_rotation(self) -> None:
        """Make the current rotation read 0."""
    def orientation(self, axis: OrientationType, units: RotationUnits = DEGREES) -> float:
        """Roll, pitch or yaw of the sensor (``ROLL``, ``PITCH``, ``YAW``, or ``AxisType.PITCH``
        etc.), in degrees (or ``TURNS``)."""
    def gyro_rate(self, axis: AxisType, units: VelocityUnits | PercentUnits = DPS) -> float:
        """Angular rate about ``axis`` (``XAXIS``, ``YAXIS`` or ``ZAXIS``), in ``DPS`` (default),
        ``RPM``, or ``PERCENT`` of the gyro's 1000 deg/s range."""
    def acceleration(self, axis: AxisType) -> float:
        """Acceleration along ``axis``, in g (up to +/-4; a still sensor reads 1 g on its vertical axis)."""
    def set_turn_type(self, turntype: TurnType) -> None:
        """``RIGHT`` (default) makes heading and rotation clockwise-positive, ``LEFT``
        counter-clockwise."""
    def get_turn_type(self) -> TurnType:
        """The turn type."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the heading changes by more than 0.1 degree."""
    def collision(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` on a jolt: horizontal acceleration above 0.5 g, at most once a second.
        (VEXcode doesn't specify the threshold.)"""
    def quaternion(self) -> Quaternion:
        """Extension: orientation as a :class:`Quaternion`."""

class Quaternion(NamedTuple):
    """Orientation as a unit quaternion: vector part (x, y, z) and scalar part w."""
    x: float
    y: float
    z: float
    w: float

class Distance(_Smart):
    """V5 Distance Sensor (276-4852): Class 1 laser time-of-flight range finder.

    Measures one object straight ahead (narrow field of view), about 20-2000 mm. With nothing in
    range (or while the sensor starts up) ``object_distance()`` reads **9999 mm** (VEXcode
    doesn't specify; in other units, 9999 mm converted). Accuracy is about +/-15 mm below 200 mm
    and about 5 % above; shiny, dark or very small targets read less reliably.

    Args:
        port: Smart port.

    Example::

        d = Distance(Ports.PORT4)
        if d.object_distance(MM) < 150:
            ...  # object close

    See: https://api.vex.com/v5/home/python/Sensing/distance-sensor.html
    """
    def __init__(self, port: int) -> None: ...
    def object_distance(self, units: DistanceUnits = MM) -> float:
        """Distance to the object, in ``MM`` (default), ``INCHES`` or ``CM``; 9999 mm if none."""
    def object_velocity(self) -> float:
        """Speed of the object in m/s, positive when approaching (0.0 if none)."""
    def object_size(self) -> ObjectSizeType:
        """``NONE`` with no object, else ``SMALL``, ``MEDIUM`` or ``LARGE`` from the sensor's
        relative size value (below 100, below 200, above). VEXcode doesn't specify the
        thresholds."""
    def is_object_detected(self) -> bool:
        """True if an object is in range."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the distance changes."""

class Optical(_Smart):
    """V5 Optical Sensor (276-7043): color, proximity and gestures.

    It has a white LED (:meth:`set_light`) that helps color reading in low light; color is most
    reliable closer than about 100 mm. Proximity uses a built-in infrared LED, so readings also
    depend on ambient light and on the object's reflectivity.

    Args:
        port: Smart port.

    Example::

        o = Optical(Ports.PORT5)
        o.set_light(LedStateType.ON)
        if o.is_near_object() and o.color() == Color.RED:
            ...

    See: https://api.vex.com/v5/home/python/Sensing/optical-sensor.html
    """
    def __init__(self, port: int) -> None: ...
    def set_light(self, state: LedStateType | bool) -> None:
        """Turn the white LED on (at the power set by :meth:`set_light_power`, 100 % at first) or off."""
    def set_light_power(self, value: int, units: PercentUnits = PERCENT) -> None:
        """Set the LED brightness, 0-100 % (clamped), and apply it."""
    def hue(self) -> float:
        """Hue, 0-360 degrees on the color wheel (red wraps around 0)."""
    def brightness(self, readraw: bool = False) -> float:
        """Reflected light, 0-100 %. (``readraw`` is accepted and ignored.)"""
    def is_near_object(self) -> bool:
        """True when :meth:`proximity` is at or above the threshold (0.5 by default)."""
    def color(self) -> Color:
        """The nearest of ``Color.RED``, ``ORANGE``, ``YELLOW``, ``GREEN``, ``CYAN``, ``BLUE``,
        ``PURPLE``, ``WHITE`` and ``BLACK``.

        VEXcode doesn't specify how: here, a saturation below 0.2 is ``WHITE`` (brightness
        0.3 or more) or ``BLACK``; otherwise the hue decides: red below 20 or from 310 degrees,
        orange below 40, yellow below 70, green below 140, cyan below 200, blue below 240,
        purple above.
        """
    def object_detected(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when an object comes near (``is_near_object()``
        turns True)."""
    def object_lost(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` when the object goes away (``is_near_object()`` turns False)."""
    def saturation(self) -> float:
        """Extension: color saturation, 0.0-1.0."""
    def proximity(self) -> float:
        """Extension: closeness of an object, 0.0 (far) to 1.0 (near)."""
    def set_proximity_threshold(self, value: float) -> None:
        """Extension: the proximity (0.0-1.0, default 0.5) at which ``is_near_object()`` turns True."""
    def rgb(self) -> Rgb:
        """Extension: processed color as an :class:`Rgb` named tuple (red, green, blue, brightness)."""
    def gesture_enable(self) -> None:
        """Turn gesture detection on (needed before :meth:`gesture` reports anything)."""
    def gesture_disable(self) -> None:
        """Turn gesture detection off."""
    def gesture(self) -> Gesture | None:
        """Extension: the last hand gesture seen (:meth:`gesture_enable` first), or None."""

class Rgb(NamedTuple):
    """Processed color from Optical.rgb(): channel values and overall brightness."""
    red: float
    green: float
    blue: float
    brightness: float

class Gesture(NamedTuple):
    """A hand gesture detected by an Optical sensor (see Optical.gesture())."""
    direction: str   # "up", "down", "left", "right"
    up: int          # raw per-direction sensor values
    down: int
    left: int
    right: int
    count: int
    time: int        # ms

class Rotation(_Smart):
    """V5 Rotation Sensor (276-6050): absolute shaft angle, accumulated position and speed.

    Args:
        port: Smart port.
        reverse: Count the opposite way.

    Notes:
        ``angle()`` is absolute and survives power cycles; ``position()`` is a running total that
        is not saved across power cycles. Readings are in 0.01 degree steps.

    Example::

        r = Rotation(Ports.PORT3, True)
        r.reset_position()
        print(r.angle(), r.position())

    See: https://api.vex.com/v5/home/python/Sensing/rotation-sensor.html
    """
    def __init__(self, port: int, reverse: bool = False) -> None: ...
    def angle(self, units: RotationUnits = DEGREES) -> float:
        """Absolute shaft angle, 0 to 360 degrees (or 0 to 1 ``TURNS``)."""
    def position(self, units: RotationUnits = DEGREES) -> float:
        """Accumulated rotation since reset/set (unbounded, signed)."""
    def velocity(self, units: VelocityUnits = RPM) -> float:
        """Shaft speed in ``RPM`` (default) or ``DPS``."""
    def set_position(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current position read ``value`` (doesn't affect ``angle()``)."""
    def reset_position(self) -> None:
        """Make the current position read 0."""
    def set_reversed(self, value: bool) -> None:
        """Change the counting direction; ``position()`` continues from its current value."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the position changes by more than 0.5 degree."""

class Gps(_Smart):
    """V5 GPS Sensor (276-7405): field position and heading from the field's code strips, plus an IMU.

    Positions are field coordinates from the field's centre (edges about +/-1.8 m); heading is
    0 at the top of the field, clockwise. A camera reads the printed code on the field walls, so
    mount it upright, high enough to see the strip. Position is most accurate when the robot is
    still. It also contains a gyro (+/-1000 deg/s) and accelerometer (+/-4 g).

    Args:
        port: Smart port.
        origin_x: Where the robot's reference point is relative to the sensor, x, in ``units``.
        origin_y: Same, y.
        units: ``MM`` (default), ``INCHES`` or ``CM`` for the origin.
        heading_offset: How far the sensor is turned clockwise from the robot's front, in
            degrees (180 when it faces backwards).

    Example::

        gps = Gps(Ports.PORT6, 0, -100, MM, 180)
        print(gps.x_position(MM), gps.y_position(MM), gps.heading())

    See: https://api.vex.com/v5/home/python/Sensing/gps-sensor.html
    """
    def __init__(self, port: int, origin_x: float = 0, origin_y: float = 0, units: DistanceUnits = MM,
                 heading_offset: float = 0) -> None: ...
    def x_position(self, units: DistanceUnits = MM) -> float:
        """Field x of the robot's reference point, in ``MM`` (default), ``INCHES`` or ``CM``."""
    def y_position(self, units: DistanceUnits = MM) -> float:
        """Field y of the robot's reference point."""
    def heading(self, units: RotationUnits = DEGREES) -> float:
        """Field heading of the robot, 0 to 360, clockwise from the top of the field."""
    def rotation(self, units: RotationUnits = DEGREES) -> float:
        """Extension: unbounded heading (keeps counting past 360)."""
    def set_heading(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current heading read ``value`` (a software offset)."""
    def set_rotation(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current rotation read ``value`` (a software offset)."""
    def set_origin(self, x: float, y: float, units: DistanceUnits = MM) -> None:
        """Set the robot's reference point relative to the sensor."""
    def set_location(self, x: float, y: float, units: DistanceUnits = MM, angle: float = 0,
                     units_r: RotationUnits = DEGREES) -> None:
        """Tell the sensor where the robot is and which way it faces, an initial estimate used
        until it sees the field strip."""
    def calibrate(self) -> None:
        """Does nothing: VEXos calibrates the GPS's own IMU."""
    def is_calibrating(self) -> bool:
        """Always False."""
    def acceleration(self, axis: AxisType) -> float:
        """Acceleration along ``axis``, in g."""
    def gyro_rate(self, axis: AxisType, units: VelocityUnits | PercentUnits = DPS) -> float:
        """Angular rate about ``axis``, in ``DPS`` (default), ``RPM`` or ``PERCENT`` of 1000 deg/s."""
    def orientation(self, axis: OrientationType, units: RotationUnits = DEGREES) -> float:
        """Roll, pitch or yaw of the sensor."""
    def quality(self) -> int:
        """Position quality, 0-100 %: 100 with an error estimate of 0, falling to 0 at 0.5 m of
        error. (VEXcode doesn't specify the scale.)"""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the position moves by more than 1 mm."""

# ---------------------------------------------------------------------------------------------
# Vision
# ---------------------------------------------------------------------------------------------
# The legacy V5 Vision Sensor (276-4850): 316 x 212 px, 7 color signatures and color codes.
# See: https://api.vex.com/v5/home/python/Vision/Vision.html

class VisionObject:
    """One object from :meth:`Vision.take_snapshot`. Pixels on the sensor's 316 x 212 image.

    Attributes:
        exists: True for a real object, False for the empty one.
        id: The signature (1-7) or color-code id; 0 if none.
        originX: Left edge, pixels.
        originY: Top edge, pixels.
        width: Width, pixels.
        height: Height, pixels.
        centerX: Horizontal centre, pixels.
        centerY: Vertical centre, pixels.
        angle: Angle in degrees (color codes only).
    """
    exists: bool
    id: int
    originX: int
    originY: int
    width: int
    height: int
    centerX: int
    centerY: int
    angle: float

class Signature:
    """A Vision color signature, with the numbers VEXcode's Vision Utility shows.

    Args:
        index: Signature number, 1-7.
        uMin: U minimum.
        uMax: U maximum.
        uMean: U mean.
        vMin: V minimum.
        vMax: V maximum.
        vMean: V mean.
        rgb: The utility's range (detection range scale factor; VEXcode's name for it).
        type: 0 for a normal signature.

    Raises:
        ValueError: ``index`` outside 1-7.

    Example::

        RED_BOX = Signature(1, 5000, 8000, 6500, -3000, -1000, -2000, 2.5, 0)
    """
    id: int
    """The signature number."""
    def __init__(self, index: int, uMin: int, uMax: int, uMean: int, vMin: int, vMax: int,
                 vMean: int, rgb: float, type: int = 0) -> None: ...

class Code:
    """A Vision color code: 2-5 Signatures side by side, ``Code(sig1, sig2, ...)``.

    Its ``id`` is the signatures' numbers read as an octal number, as the sensor reports a code.
    """
    id: int
    """The code's id."""
    def __init__(self, sig1: Signature, sig2: Signature, sig3: Signature | None = None,
                 sig4: Signature | None = None, sig5: Signature | None = None) -> None: ...

class Vision(_Smart):
    """Legacy V5 Vision Sensor: ``Vision(port, brightness=None, *signatures)``.

    Args:
        port: Smart port.
        brightness: Camera brightness, 0-100 % (the sensor's own if not given). May be left out
            and the signatures given straight after ``port``.
        *signatures: The :class:`Signature` and :class:`Code` objects to load into the sensor.
            They are sent on the first call to ``take_snapshot()``.

    Example::

        vision = Vision(Ports.PORT7, 50, RED_BOX)
        vision.take_snapshot(RED_BOX)
        if vision.object_count:
            print(vision.largest_object().centerX)

    See: https://api.vex.com/v5/home/python/Vision/Vision.html
    """
    largest: VisionObject
    """The largest object of the last snapshot (``exists`` is False if none)."""
    def __init__(self, port: int, brightness: int | Signature | Code | None = None,
                 *signatures: Signature | Code) -> None: ...
    def take_snapshot(self, signature: Signature | Code | int, count: int = 8) -> tuple[VisionObject, ...]:
        """Read the objects matching ``signature`` (a Signature, Code or id), largest width first.

        Args:
            signature: What to look for.
            count: The most objects to keep (at least 1; default 8).

        Returns:
            A tuple of up to ``count`` objects (also in :attr:`objects`); empty if none.
        """
    def largest_object(self) -> VisionObject:
        """The largest object of the last snapshot (same as :attr:`largest`)."""
    @property
    def objects(self) -> tuple[VisionObject, ...]:
        """The objects of the last snapshot."""
    @property
    def object_count(self) -> int:
        """How many objects the last snapshot found."""

# ---------------------------------------------------------------------------------------------
# VEXlink
# ---------------------------------------------------------------------------------------------
# See: https://api.vex.com/v5/home/python/VEXlink/SerialLink.html

class SerialLink(_Smart):
    """A VEXlink byte stream between two robots over V5 Robot Radios.

    One robot uses ``VexlinkType.MANAGER`` and the other ``VexlinkType.WORKER``, both with the same
    ``name``. Nothing is sent or received until :meth:`is_linked` is True. Wired links aren't
    supported.

    Args:
        port: Smart port of the Robot Radio.
        name: Link name, 1-8 characters; pick a distinctive one so other teams' links don't collide.
        linktype: ``VexlinkType.MANAGER`` or ``VexlinkType.WORKER``.
        wired: Must be False.

    Raises:
        ValueError: ``wired`` is True, or ``linktype`` isn't MANAGER or WORKER.

    Example::

        link = SerialLink(Ports.PORT11, "TEAM1234", VexlinkType.MANAGER)
        if link.is_linked():
            link.send("go")

    See: https://api.vex.com/v5/home/python/VEXlink/SerialLink.html
    """
    def __init__(self, port: int, name: str, linktype: VexlinkType, wired: bool = False) -> None: ...
    def is_linked(self) -> bool:
        """True while the link to the other robot is established."""
    def send(self, buffer: str | bytes | bytearray) -> None:
        """Send a str or bytes; waits while the transmit buffer is full. (VEX documents about 1040
        bytes/s from the manager and 520 bytes/s from the worker.)"""
    def receive(self, length: int, timeout: int = 300000) -> bytearray | None:
        """Wait for ``length`` bytes.

        Args:
            length: How many bytes.
            timeout: Longest wait in ms (default 5 minutes).

        Returns:
            The bytes, or None if ``length`` is 0 or less or the timeout ran out first.
        """
    def received(self, callback: Callable[[bytearray, int], Any]) -> None:
        """Call ``callback(buffer, length)`` (in a thread of its own) whenever data arrives, with
        whatever is waiting."""

# ---------------------------------------------------------------------------------------------
# 3-wire devices
# ---------------------------------------------------------------------------------------------
# The Brain has eight 3-wire ports A-H; a 3-wire expander (276-5299) adds eight more on one smart
# port. Pass a port as ``brain.three_wire_port.a`` (or ``Triport(Ports.PORT5).a`` on an expander,
# or the string "A"-"H" for the Brain). 3-wire devices cannot be detected: construction and reads
# never fail for a missing sensor (an unplugged input just floats), only a missing expander
# raises PortError. A two-wire device (Encoder, Sonar) is named by its first port (a, c, e or g)
# and uses the next one too.
# See: https://api.vex.com/v5/home/python/3-wire/index.html

class _Adi:
    """What every 3-wire device shares."""
    def installed(self) -> bool:
        """True if the Brain or the expander is reachable (3-wire devices can't be detected)."""
    def connected(self) -> bool:
        """Extension: same as :meth:`installed`."""

class DigitalIn(_Adi):
    """3-wire digital input: any high/low signal.

    Args:
        port: The 3-wire port.

    Raises:
        ValueError: a bad port.

    See: https://api.vex.com/v5/home/python/3-wire/digital-in.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def value(self) -> int:
        """1 when the input is high (about 5 V), 0 when low."""
    def high(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the input goes high."""
    def low(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` when the input goes low."""

class DigitalOut(_Adi):
    """3-wire digital output.

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/3-wire/digital-out.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def set(self, value: bool | int) -> None:
        """Drive the output high (True / 1) or low."""
    def value(self) -> int:
        """Extension: the level last set, 1 or 0."""

class Bumper(_Adi):
    """Bumper switch.

    Args:
        port: The 3-wire port.

    Example::

        bumper = Bumper(brain.three_wire_port.a)
        bumper.pressed(lambda: print("hit"))
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def pressing(self) -> bool:
        """True while the switch is pressed."""
    def pressed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) each time the switch is pressed."""
    def released(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` each time the switch is released."""

class Limit(Bumper):
    """Limit switch (the same as a :class:`Bumper`).
    """

class Led(_Adi):
    """3-wire LED indicator.

    Args:
        port: The 3-wire port.
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def on(self) -> None:
        """Turn the LED on."""
    def off(self) -> None:
        """Turn the LED off."""

class Pneumatics(_Adi):
    """A V5 pneumatic solenoid on a 3-wire port.

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/Pneumatics/v5_pneumatics.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def open(self) -> None:
        """Energize the solenoid."""
    def close(self) -> None:
        """De-energize the solenoid."""
    def value(self) -> int:
        """Extension: 1 while open, 0 while closed."""

class AnalogIn(_Adi):
    """3-wire analog input (0-5 V).

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/3-wire/analog.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def value(self, units: AnalogUnits | PercentUnits = AnalogUnits.TWELVEBIT) -> int:
        """The reading: 0-4095 (``TWELVEBIT``, default), 0-1023 (``TENBIT``), 0-255
        (``EIGHTBIT``) or 0-100 (``PERCENT``)."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the reading changes by more than 4 counts (of 4095)."""

class Accelerometer(_Adi):
    """One axis of the 3-wire accelerometer.

    Args:
        port: The 3-wire port.
        sensitivity: True for the +/-2 g jumper setting, False (default) for +/-6 g.

    See: https://api.vex.com/v5/home/python/3-wire/accelerometer.html
    """
    def __init__(self, port: Triport.TriportPort | str | int, sensitivity: bool = False) -> None: ...
    def acceleration(self) -> float:
        """Acceleration along the axis, in g."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the acceleration changes by more than 0.01 g."""

class Light(_Adi):
    """3-wire light sensor.

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/3-wire/light-sensor.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def brightness(self, units: PercentUnits = PERCENT) -> int:
        """Ambient light, 0-100 % (``PERCENT`` is the only unit)."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the brightness changes."""

class Line(_Adi):
    """3-wire line tracker.

    Args:
        port: The 3-wire port.
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def reflectivity(self, units: PercentUnits = PERCENT) -> int:
        """Reflected light, 0-100 % (``PERCENT`` is the only unit); a dark line reads low."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the reflectivity changes."""

class ObjectDetector(_Adi):
    """3-wire object sensor (a line tracker used as a proximity sensor).

    An object is detected when reflectivity is at or above the threshold (50 % by default).

    Args:
        port: The 3-wire port.
        reverse_det: True to detect when reflectivity is *below* the threshold.
    """
    def __init__(self, port: Triport.TriportPort | str | int, reverse_det: bool = False) -> None: ...
    def reflectivity(self) -> int:
        """Reflected light, 0-100 %."""
    def set_threshold(self, value: float) -> None:
        """Set the detection threshold, 0-100 % (default 50)."""
    def is_object_detected(self) -> bool:
        """True while an object is detected."""
    def object_detected(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when an object is detected."""
    def object_lost(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` when the object goes away."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` when the reflectivity changes."""

class Potentiometer(_Adi):
    """3-wire potentiometer (the original, 0-250 degrees).

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/3-wire/potentiometer.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def angle(self, units: RotationUnits | PercentUnits = DEGREES) -> float:
        """The angle, 0-250 degrees (0-333 on a V2), in ``DEGREES`` (default), ``TURNS`` or
        ``PERCENT`` of the range."""
    def changed(self, callback: Callable[..., Any], arg: Any = None) -> None:
        """Call ``callback`` (in a thread of its own) when the angle changes by more than 0.5 degree."""

class PotentiometerV2(Potentiometer):
    """3-wire Potentiometer V2 (0-333 degrees); the same methods as :class:`Potentiometer`."""

class Encoder(_Adi):
    """3-wire optical shaft encoder, on two ports named by the first.

    Args:
        port: The first port: a, c, e or g (``Encoder(brain.three_wire_port.a)`` uses a and b).

    Raises:
        ValueError: ``port`` isn't a, c, e or g.
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def position(self, units: RotationUnits = DEGREES) -> float:
        """Position in degrees (whole degrees, an int, in ``DEGREES``) or ``TURNS``."""
    def set_position(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current position read ``value``."""
    def reset_position(self) -> None:
        """Make the current position read 0."""
    def velocity(self, units: VelocityUnits = RPM) -> float:
        """Speed, in ``RPM`` (default) or ``DPS``, from the change in position since the
        previous call (at least 20 ms apart; the first call waits 20 ms to measure)."""

class Gyro(_Adi):
    """Legacy 3-wire yaw gyro. It calibrates when created (about 1.3 s, keep it still); readings
    wait for calibration to finish.

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/3-wire/gyro.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def calibrate(self) -> None:
        """Calibrate again (keep it still); later readings wait for it. Non-blocking."""
    def is_calibrating(self) -> bool:
        """True while calibrating."""
    def rotation(self, units: RotationUnits = DEGREES) -> float:
        """Unbounded rotation, in degrees (or ``TURNS``)."""
    def heading(self, units: RotationUnits = DEGREES) -> float:
        """Heading, 0 to 360 degrees."""
    def set_rotation(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current rotation read ``value`` (a software offset)."""
    def set_heading(self, value: float, units: RotationUnits = DEGREES) -> None:
        """Make the current heading read ``value`` (a software offset)."""
    def reset_heading(self) -> None:
        """Make the current heading read 0."""
    def reset_rotation(self) -> None:
        """Make the current rotation read 0."""

class Sonar(_Adi):
    """3-wire ultrasonic range finder on two ports, named by the first.

    With nothing in range, ``distance()`` reads **9999 mm**. The usable range is about 30-3000 mm.

    Args:
        port: The OUTPUT cable's port: a, c, e or g; the INPUT cable goes on the next one.

    Raises:
        ValueError: ``port`` isn't a, c, e or g.
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def distance(self, units: DistanceUnits = MM) -> float:
        """Distance to the object, in ``MM`` (default; whole centimetres), ``INCHES`` or ``CM``;
        9999 mm if none."""
    def found_object(self) -> bool:
        """True if an object is in range."""

class Pwm(_Adi):
    """3-wire PWM output: ``state(-100..100 %)``; 0 is a 1.5 ms pulse, 100 % is 2.0 ms and -100 %
    is 1.0 ms.

    Args:
        port: The 3-wire port.
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def state(self, value: float, units: PercentUnits = PERCENT) -> None:
        """Set the output, -100 to 100 % (clamped)."""
    def value(self) -> float:
        """The last state set, % (0 until one is set)."""

class AddressableLed(_Adi):
    """WS2812-style addressable LED strip.

    Args:
        port: The 3-wire port.
        length: Number of LEDs, 1-64 (an extension; VEXcode doesn't take it). Default 64.

    Raises:
        ValueError: ``length`` outside 1-64.

    See: https://api.vex.com/v5/home/python/3-wire/addressable_led.html
    """
    def __init__(self, port: Triport.TriportPort | str | int, length: int = 64) -> None: ...
    def set(self, data: Color | int | str | Sequence[Color | int | str], offset: int = 0) -> None:
        """Set LEDs from ``offset`` on, one color per LED (a single color sets one LED)."""
    def clear(self) -> None:
        """Turn every LED off."""
    def fill(self, color: Color | int | str) -> None:
        """Extension: set every LED to one color."""

class _AdiMotorBase(_Adi):
    """Legacy motor through a 3-wire port. RPM is relative to 100 rpm (a 393 motor's free speed
    at the standard gearing)."""
    def __init__(self, port: Triport.TriportPort | str | int, reverse: bool = False) -> None: ...
    def spin(self, direction: DirectionType, velocity: float | None = None,
             units: VelocityUnits | PercentUnits | None = None) -> None:
        """Spin until told otherwise.

        Args:
            direction: ``FORWARD`` or ``REVERSE``.
            velocity: Speed; if not given, the one set by :meth:`set_velocity` (50 % at first).
            units: ``RPM`` (default when ``velocity`` is given; 100 rpm is full power),
                ``PERCENT`` or ``DPS`` (600 dps is full power).
        """
    def stop(self) -> None:
        """Stop the motor (output 0)."""
    def set_velocity(self, velocity: float, units: VelocityUnits | PercentUnits = RPM) -> None:
        """Set the speed used when ``spin()`` isn't given one."""
    def set_reversed(self, value: bool) -> None:
        """Reverse (or restore) the direction."""

class Motor29(_AdiMotorBase):
    """393 motor through a Motor Controller 29.

    Args:
        port: The 3-wire port.
        reverse: True to reverse the direction.

    See: https://api.vex.com/v5/home/python/Motion/motor_393.html
    """

class MotorVictor(_AdiMotorBase):
    """Victor 883 motor controller.

    Args:
        port: The 3-wire port.
        reverse: True to reverse the direction.

    See: https://api.vex.com/v5/home/python/Motion/victor_motor.html
    """

class Servo(_Adi):
    """3-wire servo: ``set_position(0..100)``; 50 is the centre.

    Args:
        port: The 3-wire port.

    See: https://api.vex.com/v5/home/python/Motion/servo_motor.html
    """
    def __init__(self, port: Triport.TriportPort | str | int) -> None: ...
    def set_position(self, value: float, units: PercentUnits | RotationUnits = PERCENT) -> None:
        """Move to ``value``, clamped to 0-100 (50 is the centre). ``DEGREES`` is accepted as
        ``units`` but the value is still read as 0-100, not as an angle."""

# ---------------------------------------------------------------------------------------------
# Extensions
# ---------------------------------------------------------------------------------------------
# Not in VEXcode: the firmware's own devices, diagnostics and host link, from the C module.

def time_us() -> int:
    """Extension: microseconds since the Brain booted (64-bit, never wraps)."""

class Device(NamedTuple):
    """One occupied smart port, from :func:`devices`."""
    port: int
    type: int  # DEVICE_*

def devices() -> list[Device]:
    """Extension: occupied smart ports (1-21) and their device types, in port order.

    Returns:
        list of Device(port, type); ``type`` is one of the DEVICE_* constants (or a raw VEXos
        type code this module has no constant for). Empty ports are omitted. 3-wire devices
        are not listed (only the expander, as DEVICE_ADI).
    """

DEVICE_MOTOR: Final[int]
"""Device type: V5 Smart Motor."""
DEVICE_ROTATION: Final[int]
"""Device type: V5 Rotation Sensor."""
DEVICE_IMU: Final[int]
"""Device type: V5 Inertial Sensor."""
DEVICE_DISTANCE: Final[int]
"""Device type: V5 Distance Sensor."""
DEVICE_RADIO: Final[int]
"""Device type: V5 Robot Radio (before a VEXlink or serial connection is opened)."""
DEVICE_VISION: Final[int]
"""Device type: legacy V5 Vision Sensor."""
DEVICE_ADI: Final[int]
"""Device type: 3-wire expander."""
DEVICE_OPTICAL: Final[int]
"""Device type: V5 Optical Sensor."""
DEVICE_MAGNET: Final[int]
"""Device type: V5 Electromagnet."""
DEVICE_GPS: Final[int]
"""Device type: V5 GPS Sensor."""
DEVICE_AI_VISION: Final[int]
"""Device type: V5 AI Vision Sensor."""
DEVICE_SERIAL: Final[int]
"""Device type: generic serial (a port opened with SerialPort, or a VEXlink radio)."""

def stop_motors() -> None:
    """Extension: coast every connected motor at 0 V.

    The firmware also does this on soft reset (Ctrl-D), on any crash or uncaught exception, and
    while a debugger has the program paused.
    """

def host_connected() -> bool:
    """Extension: True while the hostlink daemon (``host/hostlink.py``) holds the USB link.

    With the daemon attached, the USB user port carries several channels (console, debugger,
    state); without it, the port is plain stdio. The Brain drops back to plain stdio 3 s after
    the daemon goes quiet.
    """

def smartlink(port: int | str | None, baudrate: int = 460800) -> None:
    """Extension: also run the console on a smart port, for the WiFi bridge (``esp32/``) on RS-485.

    Console output then goes to USB and the smart port both, and input comes from both; the
    browser console served by the bridge works as it does over USB. The port is put in generic
    serial mode (it shows as DEVICE_SERIAL; don't open a SerialPort on it). Stays on across soft
    resets. At boot, ``/sd/smartlink.txt`` containing ``PORT [BAUDRATE]`` or ``auto [BAUDRATE]``
    does the same.

    With ``"auto"`` the bridge is found: every 2 s while there's none (every 10 s after a
    minute), the ports that have read empty for 10 s, and have had no device since the program
    started, are put in generic serial mode one at a time and listened on for about 0.1 s, then
    given back. (A device can't connect while its port is in serial mode, and reads as empty
    while connecting.) When the
    bridge goes quiet for 2 s, its port is given back and the search starts again. Giving ports
    back resets every port's serial mode (an undocumented VEXos call), so nothing is given back
    while the program has a SerialPort or SerialLink open: auto mode then stays on the port it has, or
    stops looking until the next soft reset. ``None`` also gives the port back.

    Args:
        port: smart port 1-21, ``"auto"``, or None to turn it off.
        baudrate: must match the bridge's (``esp32/platformio.ini``).

    Raises:
        ValueError: port isn't 1-21 or ``"auto"``, or baudrate isn't 1-921600.
        OSError: ``"auto"`` on a VEXos whose port reset isn't known (only 1.1.3 is).
    """

class SmartlinkInfo(NamedTuple):
    """From :func:`smartlink_info`."""
    port: int | None  # None: off, or auto mode still looking
    baudrate: int
    connected: bool      # the bridge polled within the last second
    frames_ok: int       # valid frames from the bridge
    frames_bad: int      # corrupt frames (noise, collisions)
    dups: int            # resent input already taken (a reply was lost)
    refused: int         # input refused because stdin was full (the bridge resends it)
    replies_dropped: int # replies VEXos had no transmit room for
    out_dropped: int     # output bytes dropped because the bridge stopped taking output
    auto: bool           # auto mode (port is None while it's still looking)

def smartlink_info() -> SmartlinkInfo:
    """Extension: state and counters of the smart-port console (:func:`smartlink`)."""

class SDCard:
    """Extension: the microSD card as a block device, for ``vfs.VfsFat``. The firmware already mounts it at
    ``/sd`` (see the ``vexsd`` module): use this only to format a card or mount it yourself::

        import vfs, vex
        vfs.VfsFat.mkfs(vex.SDCard())     # erases the card: one FAT filesystem, no partitions

    Sectors go through VEXos's internal SD driver, found by VEXos version (1.1.3 so far) and
    checked against the recorded code. Calls block the program while the card works (a 4 KiB
    write takes up to ~26 ms).

    Raises:
        OSError: on an unsupported VEXos version (with the reason), ENODEV without a card, EIO
            if VEXos can't start the card.
    """
    def __init__(self) -> None: ...
    def readblocks(self, block: int, buf: bytearray) -> None:
        """Read ``len(buf) // 512`` sectors from ``block`` on. Raises OSError(EIO)."""
    def writeblocks(self, block: int, buf: bytes) -> None:
        """Write ``len(buf) // 512`` sectors from ``block`` on. Raises OSError(EIO)."""
    def ioctl(self, op: int, arg: int) -> int:
        """Block device control: 4 the sector count, 5 the sector size (512); others 0."""

class HostChannel:
    """Extension: a hostlink channel as a byte stream (requires the daemon, see :func:`host_connected`).

    Channel 1 carries the debugger (relayed by the daemon to TCP 5678); channel 2 carries data
    from a coprocessor or host program (TCP 5679). A stream: ``read()``, ``readinto()``,
    ``readline()`` and ``write()``, pollable with ``select``. Reads never block and return None
    when nothing is waiting. Incoming data is buffered (8 KiB for channel 1, 2 KiB for channel
    2); frames that don't fit are dropped and counted by :meth:`dropped`.

    Example::

        ch = vex.HostChannel(2)
        while True:
            line = ch.readline()
            if line:
                print("from host:", line)

    Args:
        channel: 1 (debug) or 2 (state).
    """
    def __init__(self, channel: int) -> None: ...
    def any(self) -> int:
        """Bytes waiting to be read."""
    def read(self, n: int = -1) -> bytes | None:
        """Up to ``n`` waiting bytes (all if ``n`` < 0), or None if none."""
    def readinto(self, buf: bytearray, n: int = -1) -> int | None: ...
    def readline(self) -> bytes | None: ...
    def write(self, data: bytes) -> int:
        """Send ``data``; raises OSError(ENOTCONN) when the daemon isn't attached."""
    def close(self) -> None: ...
    def dropped(self) -> int:
        """Frames dropped so far because the receive buffer was full."""

class SmartDevice:
    """Base class of the extension devices on a smart port (1-21): :class:`Electromagnet` and :class:`SerialPort`."""
    port: int
    """The smart port number, 1-21."""
    def connected(self) -> bool:
        """True if the expected kind of device is on the port. Never raises."""

class Electromagnet(SmartDevice):
    """Extension: V5 Electromagnet: a permanent magnet that an energizing pulse boosts or cancels.

    Args:
        port: Smart port 1-21.

    Notes:
        Intended for the V5 Workcell. The magnet holds a part on its own; a pulse of one polarity
        strengthens the hold and the opposite polarity releases the part. After an energizing
        pulse it needs a rest (VEX documents about 1 s after a 1 s pulse) before it accepts
        another. power() does not block: the pulse ends by itself.

    Example::

        em = vex.Electromagnet(9)
        em.power(100, 500)     # strong pulse for 500 ms
        em.power(-100, 500)    # opposite polarity

    See: https://api.vex.com/v5/home/blocks/magnet.html
    """
    def __init__(self, port: int) -> None: ...
    @overload
    def power(self) -> float:
        """Get, or energise when given, the magnet.

        Args:
            percent: -100..100 (clamped, truncated to whole percent); the sign selects the
                polarity.
            ms: Pulse length, 0-2000 ms (clamped), default 1000.

        Returns:
            The current power in % when called without arguments, else None. Does not block.
        """
    @overload
    def power(self, percent: float, ms: int = 1000) -> None: ...
    def current(self) -> float:
        """Coil current in A."""
    def temperature(self) -> float:
        """Magnet temperature in degrees C."""
    def status(self) -> int:
        """Raw VEXos status bits."""

class SerialPort(SmartDevice):
    """Extension: RS-485 serial on a smart port: a non-blocking byte stream.

    Args:
        port: Smart port 1-21 (the port's RS-485 lines, not a smart device).
        baudrate: 1-921600, default 115200.

    Notes:
        A stream: read(), readinto(), readline(), write(), and select/asyncio polling work, and
        none of them block (``read`` returns None when no data is waiting). The port reports as
        DEVICE_SERIAL once VEXos has processed the enable request, a few milliseconds after
        construction, so a call made immediately may raise PortError. An unplugged port makes
        a poll report an error so waiting tasks wake and the next read raises PortError.

    Example::

        s = vex.SerialPort(10, 115200)
        s.write(b"ping\\n")
        data = s.read()          # None if nothing arrived yet

    See: https://api.vex.com/v5/home/python/
    """
    def __init__(self, port: int, baudrate: int = 115200) -> None: ...
    def any(self) -> int:
        """Bytes waiting to be read."""
    def read(self, n: int = -1) -> bytes | None:
        """Up to n bytes without blocking (all waiting bytes if n < 0); None if none."""
    def readinto(self, buf: bytearray, n: int = -1) -> int | None:
        """Read into ``buf`` (at most ``n`` bytes, default len(buf)) without blocking.

        Returns:
            Number of bytes stored, or None if nothing was waiting.
        """
    def readline(self) -> bytes | None:
        """Read a line (up to a newline) without blocking; None if nothing is waiting."""
    def write(self, data: bytes) -> int:
        """Queue bytes for sending.

        Returns:
            How many bytes fit in the transmit buffer (can be less than ``len(data)`` or 0 when
            full; check write_free() or retry with the rest).
        """
    def write_free(self) -> int:
        """Bytes of free space in the transmit buffer."""
    def flush(self) -> None:
        """Discard buffered input and output."""
    def baudrate(self, baudrate: int) -> None:
        """Change the baud rate (1-921600).

        Raises:
            ValueError: baudrate out of range.
        """
