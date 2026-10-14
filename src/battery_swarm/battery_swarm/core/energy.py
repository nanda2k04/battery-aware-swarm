import math
from typing import Sequence, Tuple

from .config import SwarmConfig

Point = Tuple[float, float]


def distance(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


class EnergyModel:
    """Nominal (estimated) energy cost of moving and working."""

    def __init__(self, cfg: SwarmConfig, bases: Sequence[Point]):
        self.cfg = cfg
        self.bases = list(bases)

    def travel(self, dist: float) -> float:
        return dist * self.cfg.energy_per_unit

    def nearest_base(self, x: float, y: float) -> Tuple[Point, float]:
        base = min(self.bases, key=lambda b: distance(x, y, b[0], b[1]))
        return base, distance(x, y, base[0], base[1])

    def return_energy(self, x: float, y: float) -> float:
        return self.travel(self.nearest_base(x, y)[1])

    def mission_energy(self, from_x: float, from_y: float,
                       task_x: float, task_y: float, work_cost: float) -> float:
        """Energy to go to the task, do it, and then reach the nearest base."""
        to_task = self.travel(distance(from_x, from_y, task_x, task_y))
        return to_task + work_cost + self.return_energy(task_x, task_y)

    def best_case_energy(self, task_x: float, task_y: float, work_cost: float) -> float:
        """Cheapest possible mission: starting from the closest base."""
        _, d = self.nearest_base(task_x, task_y)
        return self.travel(d) + work_cost + self.return_energy(task_x, task_y)

    def is_serviceable(self, task_x: float, task_y: float, work_cost: float) -> bool:
        """Could a fully charged robot ever do this task and keep the reserve?"""
        need = self.best_case_energy(task_x, task_y, work_cost)
        return self.cfg.battery_max - need >= self.cfg.reserve
