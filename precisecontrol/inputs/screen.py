"""ScreenInput: buttons on the web page as a contracts.ports.Input. Single steps, never a held speed."""


class ScreenInput:
    name = "screen"
    connected = True

    def push(self, message):
        """Called by the web server thread with the page's JSON {kind, args}."""
        raise NotImplementedError("M2: screen -> commands")

    def poll(self, jog):
        raise NotImplementedError("M2: screen -> commands")
