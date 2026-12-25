"""PadInput: the gamepad as a contracts.ports.Input. The only place that knows which button does what.

Reading the pad itself stays in inputs/gamepad.py.
"""


class PadInput:
    name = "pad"

    def __init__(self, pad):
        self.pad = pad            # anything with read() -> PadState
        self.connected = False

    def poll(self, jog):
        raise NotImplementedError("M2: pad -> commands")
