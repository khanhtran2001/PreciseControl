"""PadInput: PadState -> Commands. The only place that knows which button does what.

Reading the pad itself stays in inputs/gamepad.py.
"""


class PadInput:
    name = "pad"

    def poll(self, pad, state):
        """Commands for this tick. `state` (JogState) is only read, e.g. to know which axis the left
        stick means in the active mode."""
        raise NotImplementedError("M2: pad -> commands")
