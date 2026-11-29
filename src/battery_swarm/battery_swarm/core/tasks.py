"""Task kinds. Pure logic, no ROS.

Robots are type-agnostic (any robot can do any task, like the identical drive
units of a goods-to-person warehouse). What differs is the *task*: how long it
ties a robot up, how much battery the work itself uses, and whether it moves a
load from a pickup point to a drop-off point (travel while loaded drains more,
see `SwarmConfig.loaded_drain`).
"""
from dataclasses import dataclass
import math
import random
from typing import Dict, Optional, Sequence, Tuple

from .config import DEFAULT_BASES
from .layout import SHELF_CLEAR, Rect, inside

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

MIN_TRANSPORT = 150.0   # a drop-off is at least this far from its pickup
EDGE = 30.0             # keep generated points this far from the map edge
PAD_CLEAR = 130.0       # ...and outside the charging pads (bays reach ~100 from a base)


def kind_of(name: Optional[str]) -> TaskKind:
    return KINDS.get(name or PICK, KINDS[PICK])


def _point(rng: random.Random, width: float, height: float,
           bases: Sequence[Tuple[float, float]], obstacles: Sequence[Rect] = ()) -> Tuple[float, float]:
    """A storage-area point: inside the map margin and outside every charging pad,
    so work never happens among parked, charging robots; with `obstacles` (shelves),
    at least SHELF_CLEAR from each one -- in the aisle, at the pick face."""
    while True:
        x, y = rng.uniform(EDGE, width - EDGE), rng.uniform(EDGE, height - EDGE)
        if all(math.hypot(x - bx, y - by) >= PAD_CLEAR for bx, by in bases) \
                and not inside(x, y, obstacles, SHELF_CLEAR):
            return x, y


def random_task(rng: random.Random, width: float = 1000.0, height: float = 600.0,
                bases: Sequence[Tuple[float, float]] = DEFAULT_BASES,
                obstacles: Sequence[Rect] = ()) -> dict:
    """One random task, drawn from the kind mix: keyword arguments for Allocator.add_task."""
    names = list(KINDS)
    kind = KINDS[rng.choices(names, weights=[KINDS[n].weight for n in names])[0]]
    x, y = _point(rng, width, height, bases, obstacles)
    drop = None
    if kind.two_point:
        while True:
            dx, dy = _point(rng, width, height, bases, obstacles)
            if math.hypot(dx - x, dy - y) >= MIN_TRANSPORT:
                drop = (dx, dy)
                break
    return dict(x=x, y=y, priority=rng.randint(1, 5),
                work_cost=rng.uniform(*kind.work_energy), kind=kind.name, drop=drop)
