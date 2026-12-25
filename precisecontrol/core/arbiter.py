"""Arbiter: may this command act now? It never moves anything, it only says yes or why not."""


class Arbiter:
    """Rules (docs/PLAN.md section 5): nothing moves without a deadman; a locked axis does not move;
    no mode, frame or lock change while jogging; the stick returns to centre after select_joint;
    pad over screen over external."""

    def refuse(self, command, jog, jogging):
        """None if the command may act, else the reason, in words for the screen."""
        raise NotImplementedError("M2: arbiter rules")
