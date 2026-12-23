"""The shape of the project: who may import whom, and that the contracts agree with each other."""
import ast
import pathlib
import unittest

import precisecontrol
from precisecontrol.commands import KINDS, Command
from precisecontrol.config import JOINTS, SHORT
from precisecontrol.core.state import COORDS
from precisecontrol.profile import ArmProfile

ROOT = pathlib.Path(precisecontrol.__file__).parent
FILES = {str(p.relative_to(ROOT)): ast.parse(p.read_text()) for p in ROOT.rglob("*.py")}
PURE = ("commands.py", "state.py", "profile.py", "core/", "modes/", "arm/calib.py")


def imports(rel):
    """Every module this file imports, as absolute names."""
    pkg = ["precisecontrol", *pathlib.Path(rel).parent.parts]
    out = set()
    for n in ast.walk(FILES[rel]):
        if isinstance(n, ast.Import):
            out |= {a.name for a in n.names}
        elif isinstance(n, ast.ImportFrom):
            base = ".".join(pkg[:len(pkg) - n.level + 1]) + "." if n.level else ""
            mod = base + (n.module or "")
            out |= {mod} | {f"{mod.rstrip('.')}.{a.name}" for a in n.names}
    return out


class TestLayers(unittest.TestCase):
    def test_pure_modules_have_no_hardware_or_gui(self):
        for rel in FILES:
            if rel.startswith(PURE):
                bad = {i for i in imports(rel) if i.split(".")[0] in ("pygame", "mujoco", "scservo_sdk", "http")}
                self.assertFalse(bad, f"{rel} imports {bad}")

    def test_only_the_bus_file_talks_to_the_servo_library(self):
        users = {rel for rel in FILES if any(i.startswith("scservo_sdk") for i in imports(rel))}
        self.assertEqual(users, {"arm/feetech.py"})

    def test_only_the_arm_folder_writes_to_the_motors(self):
        for rel, tree in FILES.items():
            calls = {n.func.attr for n in ast.walk(tree)
                     if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
            if calls & {"write_counts", "torque"}:
                self.assertIn(rel, {"arm/feetech.py", "arm/bridge.py", "arm/connection.py"})

    def test_control_and_modes_do_not_know_inputs_screens_or_motors(self):
        for rel in FILES:
            if rel.startswith(("core/", "modes/")):
                bad = {i for i in imports(rel)
                       if i.startswith(tuple(f"precisecontrol.{x}" for x in ("inputs", "ui", "arm", "today")))}
                self.assertFalse(bad, f"{rel} imports {bad}")


class TestContracts(unittest.TestCase):
    def test_command_rejects_typos(self):
        Command("jog", {"axis": "Z", "value": 1, "how": "step"})
        with self.assertRaises(ValueError):
            Command("jogg")
        with self.assertRaises(ValueError):
            Command("jog", {"axis": "Z"})
        self.assertIn("estop", KINDS)

    def test_profile_agrees_with_config(self):
        p = ArmProfile.load("so101")
        self.assertEqual(list(p.joints), JOINTS)
        self.assertEqual(list(p.labels), [SHORT[j] for j in JOINTS])
        self.assertEqual(p.coords, COORDS)


if __name__ == "__main__":
    unittest.main()
