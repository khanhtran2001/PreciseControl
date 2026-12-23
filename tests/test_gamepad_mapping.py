import unittest

from precisecontrol.inputs.gamepad import detect, released, state_from_mapping


class FakeJS:
    """A generic PS2-style pad: 12 buttons, 4 axes, 1 hat."""

    def __init__(self):
        self.buttons = [0] * 12
        self.axes = [0.0, 0.0, 0.0, 0.0]
        self.hat = (0, 0)

    def get_button(self, i):
        return self.buttons[i]

    def get_axis(self, i):
        return self.axes[i]

    def get_hat(self, i):
        return self.hat

    def snap(self):
        return {"buttons": list(self.buttons), "hats": [self.hat], "axes": list(self.axes)}


class TestLearnedMapping(unittest.TestCase):
    def test_detect_button_hat_axis(self):
        js = FakeJS()
        rest = js.snap()
        js.buttons[7] = 1
        self.assertEqual(detect(js.snap(), rest, set(), False), ["button", 7])
        self.assertFalse(released(js.snap(), rest))
        js.buttons[7] = 0
        self.assertTrue(released(js.snap(), rest))
        js.hat = (0, 1)
        self.assertEqual(detect(js.snap(), rest, set(), False), ["hat", 0, 0, 1])
        js.hat = (0, 0)
        js.axes[1] = -1.0  # stick up reads negative on most pads
        self.assertEqual(detect(js.snap(), rest, set(), True), ["axis", 1, -1, 0.0])

    def test_state_from_mapping(self):
        mapping = {"bindings": {
            "rb": ["button", 7], "rt": ["button", 5], "up": ["hat", 0, 0, 1],
            "ly": ["axis", 1, -1, 0.0], "lx": ["axis", 0, 1, 0.0]}}
        js = FakeJS()
        js.buttons[7] = js.buttons[5] = 1
        js.hat = (0, 1)
        js.axes[1] = -0.5
        js.axes[0] = 0.25
        s = state_from_mapping(js, mapping)
        self.assertTrue(s.held("rb") and s.held("up"))
        self.assertFalse(s.held("down"))
        self.assertEqual(s.rt, 1.0)
        self.assertAlmostEqual(s.ly, 0.5)
        self.assertAlmostEqual(s.lx, 0.25)
