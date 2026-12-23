import os
import unittest

from precisecontrol.config import DEFAULT_MODEL
from precisecontrol.inputs.gamepad import PadState

HAVE_MODEL = os.path.exists(DEFAULT_MODEL)
needs_model = unittest.skipUnless(HAVE_MODEL, f"MuJoCo model not found at {DEFAULT_MODEL}")


def pad(**kw):
    """PadState with sticks/triggers from kw and buttons from the names given as True."""
    s = PadState()
    for k, v in kw.items():
        if k in s.buttons:
            s.buttons[k] = v
        else:
            setattr(s, k, v)
    return s
