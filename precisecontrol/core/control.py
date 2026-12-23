"""ControlCore: takes Commands, holds JogState and the joint target, asks the active mode to move it."""


class ControlCore:
    def __init__(self, modes, arbiter, state, q0):
        self.modes = modes          # {coord name: Mode}
        self.arbiter = arbiter
        self.state = state
        self.q_target = q0

    def handle(self, command, dt):
        """Apply one Command. Returns modes.base.Result. State commands change self.state; "jog" goes
        to self.modes[self.state.coord] and, if not refused, replaces self.q_target."""
        raise NotImplementedError("M2: control core")

    def sync_to(self, q):
        """Restart the target from a measured pose (after an E-STOP, a reconnect, a hand move)."""
        raise NotImplementedError("M2: control core")
