"""Arbiter: may this command act now? It never moves anything, it only says yes or why not."""

MOVES = ("jog", "gripper")
SETUP = ("set_coord", "set_user_frame", "set_lock", "select_joint")


class Arbiter:
    """Rules (docs/PLAN.md section 5). TRIAL: screen steps work without the deadman, because each one
    is small and bounded; a held stick always needs it."""

    def refuse(self, command, state, jogging):
        """None if the command may act, else the reason, in words for the screen."""
        k = command.kind
        if k in SETUP and jogging:
            return "not while the arm is moving"
        if k not in MOVES:
            return None
        if state.estop:
            return "E-STOP is on: clear it first"
        if k == "jog" and state.position_lock:
            return "position lock is on"
        if command.source == "pad":
            if not state.deadman:
                return "hold R1 to move"
            if k == "jog" and state.stick_centre_pending:
                return "let the stick return to the centre first"
        elif jogging:
            return "the pad is driving"
        return None
