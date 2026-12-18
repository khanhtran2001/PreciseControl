"""Game controller input.

Uses SDL's GameController layer (through pygame), so Xbox, PlayStation and Switch Pro pads
all report the same names: A/B/X/Y means the button in that position on an Xbox pad
(on a DualSense: A=Cross, B=Circle, X=Square, Y=Triangle).

    python -m precisecontrol.gamepad     # live printout of sticks and buttons, to test your pad
"""
import os
import time
from dataclasses import dataclass, field

from .config import DEADZONE

BUTTONS = ["a", "b", "x", "y", "lb", "rb", "back", "start", "guide", "ls", "rs",
           "up", "down", "left", "right"]


@dataclass
class PadState:
    """One snapshot of the pad. Sticks in [-1, 1] with up/right positive; triggers in [0, 1]."""
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    lt: float = 0.0
    rt: float = 0.0
    buttons: dict = field(default_factory=lambda: {b: False for b in BUTTONS})
    connected: bool = True

    def held(self, b):
        return self.buttons.get(b, False)


def deadzone(v, dz=DEADZONE):
    """Rescaled deadzone: 0 inside dz, then a smooth ramp to 1, squared for fine control near zero."""
    a = abs(v)
    if a < dz:
        return 0.0
    s = (a - dz) / (1 - dz)
    return (s * s) * (1 if v > 0 else -1)


class Edges:
    """Turns held buttons into press events (rising edges)."""

    def __init__(self):
        self.prev = {b: False for b in BUTTONS}

    def update(self, state):
        pressed = {b for b in BUTTONS if state.held(b) and not self.prev[b]}
        self.prev = dict(state.buttons)
        return pressed


class PygamePad:
    def __init__(self, index=0):
        os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
        import pygame
        from pygame._sdl2 import controller
        self.pg, self.ctl = pygame, controller
        pygame.init()
        controller.init()
        self.index = index
        self.c = None
        self._connect()

    def _connect(self):
        pg, ctl = self.pg, self.ctl
        pg.event.pump()
        n = pg.joystick.get_count()
        pads = [i for i in range(n) if ctl.is_controller(i)]
        if pads:
            self.c = ctl.Controller(self.index if self.index in pads else pads[0])
            return True
        if n:
            raise RuntimeError(
                f"Found {n} joystick(s) but SDL has no GameController mapping for them. "
                "Tell me the controller model and I'll add a mapping.")
        return False

    @property
    def name(self):
        return self.c.name if self.c else "no controller"

    def read(self):
        pg = self.pg
        pg.event.pump()
        if self.c is None or not self.c.attached():
            self.c = None
            if not self._connect():
                return PadState(connected=False)
        c = self.c
        ax = lambda a: max(-1.0, c.get_axis(a) / 32767.0)
        b = lambda k: bool(c.get_button(k))
        return PadState(
            lx=ax(pg.CONTROLLER_AXIS_LEFTX), ly=-ax(pg.CONTROLLER_AXIS_LEFTY),
            rx=ax(pg.CONTROLLER_AXIS_RIGHTX), ry=-ax(pg.CONTROLLER_AXIS_RIGHTY),
            lt=max(0.0, ax(pg.CONTROLLER_AXIS_TRIGGERLEFT)),
            rt=max(0.0, ax(pg.CONTROLLER_AXIS_TRIGGERRIGHT)),
            buttons={
                "a": b(pg.CONTROLLER_BUTTON_A), "b": b(pg.CONTROLLER_BUTTON_B),
                "x": b(pg.CONTROLLER_BUTTON_X), "y": b(pg.CONTROLLER_BUTTON_Y),
                "lb": b(pg.CONTROLLER_BUTTON_LEFTSHOULDER), "rb": b(pg.CONTROLLER_BUTTON_RIGHTSHOULDER),
                "back": b(pg.CONTROLLER_BUTTON_BACK), "start": b(pg.CONTROLLER_BUTTON_START),
                "guide": b(pg.CONTROLLER_BUTTON_GUIDE),
                "ls": b(pg.CONTROLLER_BUTTON_LEFTSTICK), "rs": b(pg.CONTROLLER_BUTTON_RIGHTSTICK),
                "up": b(pg.CONTROLLER_BUTTON_DPAD_UP), "down": b(pg.CONTROLLER_BUTTON_DPAD_DOWN),
                "left": b(pg.CONTROLLER_BUTTON_DPAD_LEFT), "right": b(pg.CONTROLLER_BUTTON_DPAD_RIGHT),
            })


class ScriptedPad:
    """A pad driven by a function of time, for tests and demos without hardware."""

    def __init__(self, fn, clock=time.monotonic):
        self.fn, self.clock, self.t0 = fn, clock, clock()
        self.name = "scripted"

    def read(self):
        return self.fn(self.clock() - self.t0)


def _main():
    pad = PygamePad()
    print("Controller:", pad.name)
    if pad.c is not None:
        print("GUID mapping:", pad.c.get_mapping())
    print("Move sticks / press buttons. Ctrl-C to quit.")
    try:
        while True:
            s = pad.read()
            on = [k for k, v in s.buttons.items() if v]
            print(f"\rL({s.lx:+.2f},{s.ly:+.2f}) R({s.rx:+.2f},{s.ry:+.2f}) "
                  f"LT {s.lt:.2f} RT {s.rt:.2f}  {' '.join(on):<30}", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    _main()
