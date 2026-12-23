"""Game controller input.

Two ways to read a pad:

1. SDL GameController (Xbox, PlayStation, Switch Pro, and the many pads SDL knows): buttons
   come with standard names, nothing to set up.
2. A learned mapping, for generic pads (e.g. the USB "PS2-style" pads with buttons 1-4,
   SELECT/START and an ANALOG switch). Run the wizard once:

       python -m precisecontrol.inputs.gamepad --learn

   It asks you to press each button and push each stick, and saves ~/.config/precisecontrol/pad.json.
   A saved mapping always wins over SDL's guess.

Check what the program sees:

       python -m precisecontrol.inputs.gamepad

Logical names used by the rest of the code (Xbox positions):
   a = bottom face button, b = right, x = left, y = top,
   lb/rb = L1/R1, lt/rt = L2/R2, back = SELECT, start = START, up/down/left/right = D-pad.
"""
import argparse
import json
import os
import time
from dataclasses import dataclass, field

from ..config import DEADZONE

BUTTONS = ["a", "b", "x", "y", "lb", "rb", "back", "start", "guide", "ls", "rs",
           "up", "down", "left", "right"]
MAPPING_PATH = os.path.expanduser("~/.config/precisecontrol/pad.json")

# What the wizard asks for, in order: (logical name, prompt). Labels match a PS-style pad;
# Xbox names in brackets.
LEARN_STEPS = [
    ("rb", "Press R1  (right shoulder, front)  [RB]  -- this will be the DEADMAN"),
    ("lb", "Press L1  (left shoulder, front)   [LB]"),
    ("rt", "Press R2  (right shoulder, back)   [RT]"),
    ("lt", "Press L2  (left shoulder, back)    [LT]"),
    ("y", "Press the TOP face button     (1 / Triangle) [Y]"),
    ("b", "Press the RIGHT face button   (2 / Circle)   [B]"),
    ("a", "Press the BOTTOM face button  (3 / Cross)    [A]"),
    ("x", "Press the LEFT face button    (4 / Square)   [X]"),
    ("back", "Press SELECT"),
    ("start", "Press START"),
    ("up", "Press D-pad UP"),
    ("down", "Press D-pad DOWN"),
    ("left", "Press D-pad LEFT"),
    ("right", "Press D-pad RIGHT"),
    ("ly", "Push the LEFT stick UP, then let go"),
    ("lx", "Push the LEFT stick RIGHT, then let go"),
    ("ry", "Push the RIGHT stick UP, then let go"),
    ("rx", "Push the RIGHT stick RIGHT, then let go"),
]
STICKS = ("lx", "ly", "rx", "ry")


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


# --- bindings for learned mappings ----------------------------------------------------------
# ["button", i]            pressed when button i is down
# ["hat", h, dx, dy]       pressed when hat h points (dx, dy)
# ["axis", i, sign, rest]  for buttons: pressed when sign*(value-rest) > 0.5;
#                          for sticks: value = sign*(value-rest), clipped to [-1, 1]

def read_binding(js, b, as_button):
    kind = b[0]
    if kind == "button":
        v = float(js.get_button(b[1]))
        return v > 0.5 if as_button else v
    if kind == "hat":
        hx, hy = js.get_hat(b[1])
        on = (b[2] != 0 and hx == b[2]) or (b[3] != 0 and hy == b[3])
        return on if as_button else float(on)
    if kind == "axis":
        v = b[2] * (js.get_axis(b[1]) - b[3])
        v = max(-1.0, min(1.0, v))
        return v > 0.5 if as_button else v
    raise ValueError(f"unknown binding {b}")


def state_from_mapping(js, mapping):
    b = mapping["bindings"]
    s = PadState()
    for name in BUTTONS:
        if name in b:
            s.buttons[name] = read_binding(js, b[name], True)
    for name in STICKS:
        if name in b:
            setattr(s, name, read_binding(js, b[name], False))
    for name in ("lt", "rt"):
        if name in b:
            setattr(s, name, max(0.0, read_binding(js, b[name], False)))
    return s


class PygamePad:
    def __init__(self, index=0, mapping_path=MAPPING_PATH, use_mapping=True):
        os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
        import pygame
        from pygame._sdl2 import controller
        self.pg, self.ctl = pygame, controller
        pygame.init()
        controller.init()
        self.index = index
        self.mapping = None
        if use_mapping and os.path.exists(mapping_path):
            with open(mapping_path) as f:
                self.mapping = json.load(f)
        self.c = None   # SDL GameController
        self.js = None  # raw joystick (learned mapping)
        self._connect()

    def _connect(self):
        pg, ctl = self.pg, self.ctl
        pg.event.pump()
        n = pg.joystick.get_count()
        if n == 0:
            return False
        i = self.index if self.index < n else 0
        if self.mapping is not None:
            self.js = pg.joystick.Joystick(i)
            self.js.init()
            return True
        pads = [k for k in range(n) if ctl.is_controller(k)]
        if pads:
            self.c = ctl.Controller(i if i in pads else pads[0])
            return True
        raise RuntimeError(
            f"Found a controller ({pg.joystick.Joystick(i).get_name()}) that SDL doesn't know. "
            "Run `python -m precisecontrol.inputs.gamepad --learn` once to map its buttons.")

    @property
    def name(self):
        if self.js is not None:
            return f"{self.js.get_name()} (learned mapping)"
        return self.c.name if self.c else "no controller"

    def read(self):
        pg = self.pg
        pg.event.pump()
        if self.mapping is not None:
            if self.js is None or pg.joystick.get_count() == 0:
                self.js = None
                if not self._connect():
                    return PadState(connected=False)
            return state_from_mapping(self.js, self.mapping)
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


# --- the wizard ----------------------------------------------------------------------------
def snapshot(js):
    return {
        "buttons": [js.get_button(i) for i in range(js.get_numbuttons())],
        "hats": [tuple(js.get_hat(i)) for i in range(js.get_numhats())],
        "axes": [js.get_axis(i) for i in range(js.get_numaxes())],
    }


def detect(s, rest, used, want_axis):
    """First control in snapshot s that moved away from rest, as a binding, or None."""
    if want_axis:
        best = None
        for i, v in enumerate(s["axes"]):
            d = v - rest["axes"][i]
            if abs(d) > 0.6 and (best is None or abs(d) > best[1]):
                best = (i, abs(d), 1 if d > 0 else -1)
        return None if best is None else ["axis", best[0], best[2], round(rest["axes"][best[0]], 3)]
    for i, v in enumerate(s["buttons"]):
        if v and not rest["buttons"][i] and ("button", i) not in used:
            return ["button", i]
    for i, (hx, hy) in enumerate(s["hats"]):
        if (hx, hy) != (0, 0) and (hx, hy) != tuple(rest["hats"][i]):
            return ["hat", i, hx if hy == 0 else 0, hy if hx == 0 else 0]
    # some pads report L2/R2 or the D-pad as axes
    for i, v in enumerate(s["axes"]):
        d = v - rest["axes"][i]
        if abs(d) > 0.6:
            return ["axis", i, 1 if d > 0 else -1, round(rest["axes"][i], 3)]
    return None


def released(s, rest):
    return (s["buttons"] == rest["buttons"] and s["hats"] == rest["hats"]
            and all(abs(a - b) < 0.3 for a, b in zip(s["axes"], rest["axes"])))


def learn(path=MAPPING_PATH, timeout=10.0):
    import pygame
    pygame.init()
    pygame.joystick.init()
    pygame.event.pump()
    if pygame.joystick.get_count() == 0:
        raise SystemExit("No controller found. Plug it in (and turn ANALOG on if it has the switch).")
    js = pygame.joystick.Joystick(0)
    js.init()
    print(f"Controller: {js.get_name()}  ({js.get_numbuttons()} buttons, {js.get_numaxes()} axes, "
          f"{js.get_numhats()} hats)")
    print("If your pad has an ANALOG switch, turn it ON now (LED lit), so the sticks work.")
    input("Then take your hands off the pad and press Enter...")
    time.sleep(0.3)
    pygame.event.pump()
    rest = snapshot(js)
    bindings, used = {}, set()
    for name, prompt in LEARN_STEPS:
        print(f"\n{prompt}   (or wait {timeout:.0f} s to skip)")
        t_end = time.monotonic() + timeout
        b = None
        while time.monotonic() < t_end:
            pygame.event.pump()
            b = detect(snapshot(js), rest, used, want_axis=name in STICKS)
            if b:
                break
            time.sleep(0.01)
        if b is None:
            print("  skipped")
            continue
        bindings[name] = b
        used.add(tuple(b[:2]))
        print(f"  -> {b}")
        while True:
            pygame.event.pump()
            if released(snapshot(js), rest):
                break
            time.sleep(0.01)
        time.sleep(0.15)
    mapping = {"name": js.get_name(), "guid": js.get_guid() if hasattr(js, "get_guid") else "",
               "bindings": bindings}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(mapping, f, indent=2)
    missing = [n for n, _ in LEARN_STEPS if n not in bindings]
    print(f"\nSaved {path}")
    if "rb" not in bindings:
        print("WARNING: no deadman (R1) mapped, so the arm will never move. Run --learn again.")
    if missing:
        print("Not mapped:", ", ".join(missing))
    print("Check it with: python -m precisecontrol.inputs.gamepad")
    return mapping


def _monitor(sdl_only):
    pad = PygamePad(use_mapping=not sdl_only)
    print("Controller:", pad.name)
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


def main(argv=None):
    p = argparse.ArgumentParser(description="Check or map your game controller.")
    p.add_argument("--learn", action="store_true", help="map a generic pad, button by button")
    p.add_argument("--sdl", action="store_true", help="ignore a saved mapping, use SDL's")
    a = p.parse_args(argv)
    if a.learn:
        learn()
    else:
        _monitor(a.sdl)


if __name__ == "__main__":
    main()
