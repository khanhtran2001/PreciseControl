#!/usr/bin/env python3
"""Claude Code PreToolUse hook: block shell commands that would arm or drive the real arm.

Rule 3 in CLAUDE.md. Exit 2 blocks the command and shows the reason to the agent.
This catches the normal ways to do it, not every possible way (a script file that opens the
servo port is not seen). The sure protection is switching off the arm's power supply.
"""
import json
import re
import sys

RUNS_CODE = re.compile(r"\bpython[\d.]*\b|\bprecisecontrol\b|\buv\s+run\b")
# argparse accepts "--real armed", "--real=armed" and shortened names such as "--rea armed"
ARMS = re.compile(r"--re(?:a|al)?(?:\s+|=)[\"']?armed\b")
SERVO_WRITE = re.compile(
    r"allow_write\s*=\s*True|\.torque\(|\bwrite_counts\(|GroupSyncWrite|\bwrite[124]Byte")


def reason(command):
    """Why this command is blocked, or None if it may run."""
    # a backslash at the end of a line continues the command
    command = command.replace("\\\n", " ")
    if not RUNS_CODE.search(command):
        return None
    if ARMS.search(command):
        return "it would arm the real arm"
    if SERVO_WRITE.search(command):
        return "it contains a direct servo write"
    return None


def main():
    try:
        command = json.load(sys.stdin)["tool_input"]["command"]
        why = reason(command)
    except Exception as e:  # unreadable input: block, don't guess
        why = f"the arm guard could not read it ({e!r})"
    if why:
        print(f"Blocked: {why}. Agents never power or move the arm (CLAUDE.md rule 3). "
              "Give khanh the command to run by hand.", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
