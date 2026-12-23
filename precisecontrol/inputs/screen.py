"""ScreenInput: buttons on the web page -> Commands. Single steps only, never a held speed."""
import queue

from ..commands import Command

ALLOWED = ("jog", "gripper", "select_joint", "set_coord", "set_override", "set_lock",
           "position_lock", "estop", "clear_estop")


class ScreenInput:
    name = "screen"

    def __init__(self):
        self._q = queue.Queue(maxsize=20)

    def push(self, message):
        """Called by the web server thread with the page's JSON {kind, args}. Returns the answer."""
        try:
            kind, args = message.get("kind"), message.get("args") or {}
            if kind not in ALLOWED:
                raise ValueError(f"the screen can't send {kind!r}")
            if kind in ("jog", "gripper"):
                args = {**args, "how": "step", "value": 1 if float(args.get("value", 0)) > 0 else -1}
            self._q.put_nowait(Command(kind, args, source=self.name))
        except (ValueError, TypeError) as e:
            return {"ok": False, "error": str(e)}
        except queue.Full:
            return {"ok": False, "error": "too many requests waiting"}
        return {"ok": True}

    def poll(self):
        """Commands since the last tick, called by the control loop."""
        out = []
        while not self._q.empty():
            out.append(self._q.get_nowait())
        return out
