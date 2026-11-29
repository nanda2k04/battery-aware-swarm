import math
from statistics import NormalDist
from typing import Optional, Sequence, Tuple

from .config import SwarmConfig

Point = Tuple[float, float]

GOLDEN_ANGLE = 2.399963229728653
BAYS_PER_BASE = 20      # chargers around each base (any robot may use any free one)
BAY_SPACING = 24.0


def bay_point(base: Point, robot_id: int) -> Point:
    """Each robot has its own parking/charging bay around a base (a sunflower
    spiral), so robots never need to occupy the same spot to charge."""
    n = max(1, robot_id)
    r = BAY_SPACING * math.sqrt(n - 0.5)
    a = n * GOLDEN_ANGLE
    return base[0] + r * math.cos(a), base[1] + r * math.sin(a)


def distance(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


class EnergyModel:
    """Nominal (estimated) energy cost of moving and working."""

    def __init__(self, cfg: SwarmConfig, bases: Sequence[Point]):
        self.cfg = cfg
        self.bases = list(bases)
        # What the allocator believes about a robot's real drain multiplier:
        # fleet spread (uniform 1..1+variance) times a per-mission factor ~ N(1, noise).
        v, n = cfg.drain_variance, cfg.drain_noise
        self.drain_mean = 1.0 + v / 2.0
        var_fleet = v * v / 12.0
        self.drain_sd = math.sqrt(var_fleet + n * n * (var_fleet + self.drain_mean ** 2))
        eps = cfg.risk_epsilon
        self.z = NormalDist().inv_cdf(1.0 - min(eps, 0.5)) if eps > 0 else None

    # -- eligibility ------------------------------------------------------

    @property
    def chance_constrained(self) -> bool:
        return self.z is not None

    def planned_need(self, nominal: float, drain_mean: Optional[float] = None,
                     drain_sd: Optional[float] = None, mult: Optional[float] = None) -> float:
        """Battery to set aside for a mission whose nominal cost is `nominal`:
        expected use plus z standard deviations (so the margin grows with the
        mission), plus the docking allowance for congestion at the base.
        `mult` replaces mean + z*sd with a given (1 - eps) drain multiplier."""
        if mult is None:
            mu = self.drain_mean if drain_mean is None else drain_mean
            sd = self.drain_sd if drain_sd is None else drain_sd
            mult = mu + self.z * sd
        return (nominal + self.travel(self.cfg.dock_allowance)) * mult

    def affordable(self, battery: float, nominal: float,
                   drain_mean: Optional[float] = None, drain_sd: Optional[float] = None,
                   mult: Optional[float] = None) -> bool:
        """Allocator gate. Fixed rule: keep `reserve` % after the nominal cost.
        Chance rule: P(battery after the mission < safety_floor) <= risk_epsilon."""
        if not self.chance_constrained:
            return battery - nominal >= self.cfg.reserve
        return battery - self.planned_need(nominal, drain_mean, drain_sd, mult) >= self.cfg.safety_floor

    def travel(self, dist: float) -> float:
        return dist * self.cfg.energy_per_unit

    def nearest_base(self, x: float, y: float,
                     robot_id: Optional[int] = None) -> Tuple[Point, float]:
        """Nearest base. With a robot_id the returned point is that robot's own bay."""
        base = min(self.bases, key=lambda b: distance(x, y, b[0], b[1]))
        point = bay_point(base, robot_id) if robot_id is not None else base
        return point, distance(x, y, point[0], point[1])

    def return_energy(self, x: float, y: float, robot_id: Optional[int] = None) -> float:
        return self.travel(self.nearest_base(x, y, robot_id)[1])

    def carry_energy(self, task_x: float, task_y: float, drop: Optional[Point]) -> float:
        """Travel from pickup to drop-off while loaded (0 for single-point tasks)."""
        if drop is None:
            return 0.0
        return self.travel(distance(task_x, task_y, drop[0], drop[1])) * self.cfg.loaded_drain

    def mission_energy(self, from_x: float, from_y: float,
                       task_x: float, task_y: float, work_cost: float,
                       robot_id: Optional[int] = None, drop: Optional[Point] = None) -> float:
        """Energy to go to the task, do its work, carry the load to `drop` (transport
        tasks only, at the loaded rate), and then reach the nearest base."""
        end = drop if drop is not None else (task_x, task_y)
        to_task = self.travel(distance(from_x, from_y, task_x, task_y))
        return (to_task + work_cost + self.carry_energy(task_x, task_y, drop)
                + self.return_energy(end[0], end[1], robot_id))

    def best_case_energy(self, task_x: float, task_y: float, work_cost: float,
                         drop: Optional[Point] = None) -> float:
        """Cheapest possible mission: starting from the closest base."""
        _, d = self.nearest_base(task_x, task_y)
        end = drop if drop is not None else (task_x, task_y)
        return (self.travel(d) + work_cost + self.carry_energy(task_x, task_y, drop)
                + self.return_energy(end[0], end[1]))

    def is_serviceable(self, task_x: float, task_y: float, work_cost: float,
                       drop: Optional[Point] = None) -> bool:
        """Could a fully charged robot ever do this task and pass the allocator gate?"""
        need = self.best_case_energy(task_x, task_y, work_cost, drop)
        return self.affordable(self.cfg.battery_max, need)
