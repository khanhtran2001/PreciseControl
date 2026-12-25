"""The shape of the project: who may import whom, and that the contracts agree with each other."""
import ast
import pathlib
import unittest

import precisecontrol
from precisecontrol.contracts.commands import KINDS, Command
from precisecontrol.config import JOINTS, SHORT
from precisecontrol.contracts.state import COORDS
from precisecontrol.profile import ArmProfile

ROOT = pathlib.Path(precisecontrol.__file__).parent
FILES = {str(p.relative_to(ROOT)): ast.parse(p.read_text()) for p in ROOT.rglob("*.py")}
PURE = ("contracts/", "profile.py", "app.py", "core/", "modes/", "arm/calib.py")
# each module, and the only parts of the project it may import (docs/DESIGN.md)
SHARED = ("contracts", "config")
MODULES = {"contracts/": (), "inputs/": SHARED, "core/": SHARED, "modes/": SHARED, "kinematics.py": SHARED,
           "arm/": SHARED, "sim.py": SHARED, "ui/": SHARED, "runlog.py": SHARED, "profile.py": (),
           "app.py": SHARED}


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

    def test_modules_only_know_the_contracts(self):
        for rel in FILES:
            for module, allowed in MODULES.items():
                if not rel.startswith(module):
                    continue
                own = "precisecontrol." + module.rstrip("/").removesuffix(".py")
                ok = (own, *(f"precisecontrol.{a}" for a in allowed))
                bad = {i for i in imports(rel) if i.startswith("precisecontrol.")
                       and not any(i == o or i.startswith(o + ".") for o in ok)}
                self.assertFalse(bad, f"{rel} imports {bad}")

    def test_every_file_belongs_to_a_module(self):
        whole_program = ("__init__.py", "config.py", "__main__.py", "twin.py", "today/")
        for rel in FILES:
            self.assertTrue(rel.startswith((*MODULES, *whole_program)), f"{rel}: add it to MODULES")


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
