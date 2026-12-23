"""ScreenInput: buttons on the web page -> Commands. Single steps only, never a held speed."""


class ScreenInput:
    name = "screen"

    def push(self, message):
        """Called by the web server thread with the page's JSON {kind, args}."""
        raise NotImplementedError("M2: screen -> commands")

    def poll(self):
        """Commands since the last tick, called by the control loop."""
        raise NotImplementedError("M2: screen -> commands")
