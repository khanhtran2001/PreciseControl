"""ControlCore: plugs into contracts.ports.Control. Commands in, joint target out.

For a "jog" it asks the arbiter, turns the stick or step into an amount (override speed * dt, or one
step; m or rad, from mode.axes), and calls the active mode.
"""


class ControlCore:
    def __init__(self, modes, arbiter, jog, q0):
        self.modes = modes          # {coord name: Mode}
        self.arbiter = arbiter
        self.jog = jog
        self.q_target = q0

    def tick(self, dt):
        raise NotImplementedError("M2: control core")

    def handle(self, command, dt):
        raise NotImplementedError("M2: control core")

    def sync_to(self, q):
        """Also calls begin() on the active mode: its reference is out of date."""
        raise NotImplementedError("M2: control core")

    def why_idle(self):
        raise NotImplementedError("M2: control core")
