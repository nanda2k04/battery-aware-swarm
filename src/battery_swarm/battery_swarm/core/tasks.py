"""Task kinds. Pure logic, no ROS.

By default robots are type-agnostic (any robot can do any task, like the identical
drive units of a goods-to-person warehouse); `typed_fleet` gives each one a tool
(see `TOOL_FOR`). What differs is the *task*: how long it
ties a robot up, how much battery the work itself uses, and whether it moves a
load from a pickup point to a drop-off point (travel while loaded drains more,
see `SwarmConfig.loaded_drain`). Where tasks appear is up to the floor layout
(`layout.py`).
"""
from dataclasses import dataclass
import random
from typing import Dict, Optional, Tuple

PICK = 'pick'
TRANSPORT = 'transport'
SCAN = 'scan'
RESTOCK = 'restock'


@dataclass(frozen=True)
class TaskKind:
    name: str
    label: str
    work_time: float                    # simulated seconds of on-site work (load+unload for transport)
    work_energy: Tuple[float, float]    # battery % the work itself uses (uniform range)
    weight: float                       # share of automatically generated tasks
    two_point: bool = False             # pickup -> drop-off


KINDS: Dict[str, TaskKind] = {k.name: k for k in (
    TaskKind(PICK, 'Pick', 3.0, (1.5, 3.0), 0.40),
    TaskKind(TRANSPORT, 'Transport', 4.0, (2.0, 4.0), 0.35, two_point=True),
    TaskKind(SCAN, 'Inventory scan', 8.0, (2.0, 4.0), 0.15),
    TaskKind(RESTOCK, 'Restock', 15.0, (6.0, 10.0), 0.10),
)}

MIN_TRANSPORT = 150.0   # a generated drop-off is at least this far from its pickup

# Typed fleet (`SwarmConfig.typed_fleet`): each robot carries one tool and each task kind
# needs one. The fleet mix repeats by robot id and roughly matches the task mix
# (gripper 50 % of robots for picks + restocks 50 %, fork 33 % for transports 35 %,
# vision 17 % for scans 15 %).
GRIPPER, FORK, VISION = 'gripper', 'fork', 'vision'
TOOL_FOR = {PICK: GRIPPER, RESTOCK: GRIPPER, TRANSPORT: FORK, SCAN: VISION}
FLEET_MIX = (GRIPPER, FORK, GRIPPER, FORK, GRIPPER, VISION)


def robot_tool(robot_id: int, typed: bool) -> str:
    """The tool robot `robot_id` carries ('' in an untyped fleet: it can do everything)."""
    return FLEET_MIX[(robot_id - 1) % len(FLEET_MIX)] if typed else ''


def can_do(robot_id: int, kind: Optional[str], typed: bool) -> bool:
    return not typed or TOOL_FOR[kind_of(kind).name] == robot_tool(robot_id, True)


def kind_of(name: Optional[str]) -> TaskKind:
    return KINDS.get(name or PICK, KINDS[PICK])


def draw_kind(rng: random.Random) -> TaskKind:
    """A task kind drawn from the generation mix (`TaskKind.weight`)."""
    names = list(KINDS)
    return KINDS[rng.choices(names, weights=[KINDS[n].weight for n in names])[0]]


def task_args(rng: random.Random, kind: TaskKind, x: float, y: float,
              drop: Optional[Tuple[float, float]]) -> dict:
    """Keyword arguments for Allocator.add_task: random priority and work energy."""
    return dict(x=x, y=y, priority=rng.randint(1, 5),
                work_cost=rng.uniform(*kind.work_energy), kind=kind.name, drop=drop)
