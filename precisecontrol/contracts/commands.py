"""The vocabulary: every input (pad, screen, later keyboard or failure detector) sends these.

    Command("jog", {"axis": "Z", "value": 1, "how": "step"}, source="screen")

See docs/PLAN.md section 5 for what each one means. An unknown kind or argument is an error here,
so a typo in an input fails at once instead of being ignored.
"""
from dataclasses import dataclass, field

# kind -> the arguments it takes (all required)
KINDS = {
    "jog": {"axis", "value", "how"},     # how = "speed" (value -1..1) or "step" (value +1 / -1)
    "gripper": {"value", "how"},         # + opens; how as for jog
    "select_joint": {"to"},              # "next", "prev" or an index 0..4
    "set_coord": {"to"},                 # "next" or a name from contracts.state.COORDS
    "set_user_frame": {"to"},            # which taught frame USER uses
    "set_override": {"to"},              # "up", "down", "next" (wraps) or a level name
    "set_lock": {"to"},                  # "next" or a name from contracts.state.LOCKS
    "position_lock": {"on"},
    "deadman": {"on"},                   # an input reports its enable switch (pad: R1)
    "stick_centred": set(),              # the pad reports the stick is back (after select_joint)
    "estop": set(),
    "clear_estop": set(),
    "home": set(),
    "teach_point": {"name"},
    "go_to": {"name"},
    "teach_user_frame": {"n", "step"},   # step 1..3: origin, a point on +X, a point in the XY plane
}


@dataclass(frozen=True)
class Command:
    kind: str
    args: dict = field(default_factory=dict)
    source: str = "pad"
    t: float = 0.0

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"unknown command {self.kind!r}")
        if set(self.args) != KINDS[self.kind]:
            raise ValueError(f"{self.kind} takes {sorted(KINDS[self.kind])}, got {sorted(self.args)}")
