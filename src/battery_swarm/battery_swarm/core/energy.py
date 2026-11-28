"""Energy model: what a mission costs and whether a robot may take it. Pure logic, no ROS."""
import math
from statistics import NormalDist
from typing import Optional, Sequence, Tuple

from .config import SwarmConfig
from .layout import Point, make_layout


class EnergyModel:
    """Nominal (estimated) energy cost of moving and working."""

    def __init__(self, cfg: SwarmConfig, bases: Sequence[Point]):
        self.cfg = cfg
        # Where things are and how far apart they are by route (straight lines on the
        # open floor, along the aisles in the warehouse). Every travel cost uses dist().
        self.layout = make_layout(cfg, bases)
        self.bases = list(self.layout.bases)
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
                     drain_sd: Optional[float] = None) -> float:
        """Battery to set aside for a mission whose nominal cost is `nominal`:
        expected use plus z standard deviations (so the margin grows with the
        mission), plus the docking allowance for congestion at the chargers."""
        mu = self.drain_mean if drain_mean is None else drain_mean
        sd = self.drain_sd if drain_sd is None else drain_sd
        return (nominal + self.travel(self.cfg.dock_allowance)) * (mu + self.z * sd)

    def affordable(self, battery: float, nominal: float,
                   drain_mean: Optional[float] = None, drain_sd: Optional[float] = None) -> bool:
        """Allocator gate. Fixed rule: keep `reserve` % after the nominal cost.
        Chance rule: P(battery after the mission < safety_floor) <= risk_epsilon."""
        if not self.chance_constrained:
            return battery - nominal >= self.cfg.reserve
        return battery - self.planned_need(nominal, drain_mean, drain_sd) >= self.cfg.safety_floor

    def travel(self, dist: float) -> float:
        return dist * self.cfg.energy_per_unit

    def dist(self, ax: float, ay: float, bx: float, by: float) -> float:
        """Route length from a to b in this layout."""
        return self.layout.dist((ax, ay), (bx, by))

    def nearest_charger(self, x: float, y: float,
                        robot_id: Optional[int] = None) -> Tuple[Point, float]:
        """Nearest charger and the route length to it (warehouse: the nearest bay; open
        floor: the nearest base, or with a robot_id that robot's own bay there)."""
        return self.layout.nearest_bay(x, y, robot_id)

    def return_energy(self, x: float, y: float, robot_id: Optional[int] = None) -> float:
        """Energy to reach the nearest charger from (x, y)."""
        return self.travel(self.nearest_charger(x, y, robot_id)[1])

    def carry_energy(self, task_x: float, task_y: float, drop: Optional[Point]) -> float:
        """Travel from pickup to drop-off while loaded (0 for single-point tasks)."""
        if drop is None:
            return 0.0
        return self.travel(self.dist(task_x, task_y, drop[0], drop[1])) * self.cfg.loaded_drain

    def mission_energy(self, from_x: float, from_y: float,
                       task_x: float, task_y: float, work_cost: float,
                       robot_id: Optional[int] = None, drop: Optional[Point] = None) -> float:
        """Energy to go to the task, do its work, carry the load to `drop` (transport
        tasks only, at the loaded rate), and then reach the nearest charger."""
        end = drop if drop is not None else (task_x, task_y)
        to_task = self.travel(self.dist(from_x, from_y, task_x, task_y))
        return (to_task + work_cost + self.carry_energy(task_x, task_y, drop)
                + self.return_energy(end[0], end[1], robot_id))

    def best_case_energy(self, task_x: float, task_y: float, work_cost: float,
                         drop: Optional[Point] = None) -> float:
        """Cheapest possible mission: a fresh robot leaving the charger closest (by route)
        to the task, then back to the charger nearest to where the task ends."""
        d = self.layout.nearest_start(task_x, task_y)
        end = drop if drop is not None else (task_x, task_y)
        return (self.travel(d) + work_cost + self.carry_energy(task_x, task_y, drop)
                + self.return_energy(end[0], end[1]))

    def is_serviceable(self, task_x: float, task_y: float, work_cost: float,
                       drop: Optional[Point] = None) -> bool:
        """Could a fully charged robot ever do this task and pass the allocator gate?"""
        need = self.best_case_energy(task_x, task_y, work_cost, drop)
        return self.affordable(self.cfg.battery_max, need)
