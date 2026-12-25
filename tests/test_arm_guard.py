"""The Claude Code hook that stops agents from arming the real arm (CLAUDE.md rule 3)."""
import json
import os
import subprocess
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HOOK = os.path.join(ROOT, ".claude", "hooks", "guard_arm.py")


def run_hook(stdin):
    return subprocess.run([sys.executable, HOOK], input=stdin, capture_output=True, text=True)


def code(command):
    return run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": command}})).returncode


class TestArmGuard(unittest.TestCase):
    def test_blocks_arming(self):
        for c in ["python -m precisecontrol --real armed",
                  "python -m precisecontrol --real=armed --yes",
                  "python -m precisecontrol --rea armed",
                  "echo ARM | .venv/bin/python -m precisecontrol --real 'armed'",
                  "cd ~/Projects/Precise_Control && python3 -m precisecontrol \\\n  --real armed"]:
            self.assertEqual(code(c), 2, c)

    def test_blocks_direct_servo_writes(self):
        for c in ["python -c 'arm = FeetechArm(allow_write=True)'",
                  "python3 - <<'E'\narm.torque(False)\nE",
                  "python -c 'ph.write1ByteTxRx(port, 1, 40, 1)'"]:
            self.assertEqual(code(c), 2, c)

    def test_allows_normal_work(self):
        for c in ["python -m precisecontrol --demo",
                  "python -m precisecontrol --real mirror",
                  "python -m unittest discover -s tests -t .",
                  "grep -rn 'allow_write=True' .",
                  "git status"]:
            self.assertEqual(code(c), 0, c)

    def test_unreadable_input_is_blocked(self):
        self.assertEqual(run_hook("not json").returncode, 2)

    def test_settings_run_the_hook(self):
        with open(os.path.join(ROOT, ".claude", "settings.json")) as f:
            hook = json.load(f)["hooks"]["PreToolUse"][0]
        self.assertEqual(hook["matcher"], "Bash")
        self.assertIn("guard_arm.py", hook["hooks"][0]["command"])


if __name__ == "__main__":
    unittest.main()
