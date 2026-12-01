"""Energy model: what a mission costs and whether a robot may take it. Pure logic, no ROS."""
import math
from statistics import NormalDist
from typing import Optional

from .config import SwarmConfig
from .layout import Point, Warehouse


TAPER_FROM = 80.0     # charge_taper: constant current up to this state of charge ...
TAPER_MIN = 0.2       # ... then the rate falls linearly to this share of it at full


def charge_rate(cfg: SwarmConfig, battery: float) -> float:
    """Battery % per second a charger adds at this state of charge."""
    if cfg.charge_taper <= 0 or battery <= TAPER_FROM:
        return cfg.charge_rate
    share = (cfg.battery_max - battery) / (cfg.battery_max - TAPER_FROM)
    return cfg.charge_rate * max(TAPER_MIN, share)


class EnergyModel:
    """Nominal (estimated) energy cost of moving and working."""

    def __init__(self, cfg: SwarmConfig):
        self.cfg = cfg
        # Where things are and how far apart they are by route (along the aisles).
        # Every travel cost uses dist().
        self.layout = Warehouse()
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
        mission), plus the docking allowance for congestion at the chargers."""
        if mult is None:                         # `mult`: a given (1 - eps) multiplier (conformal)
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

    def dist(self, ax: float, ay: float, bx: float, by: float) -> float:
        """Route length from a to b."""
        return self.layout.dist((ax, ay), (bx, by))

    def return_energy(self, x: float, y: float) -> float:
        """Energy to reach the nearest charger from (x, y)."""
        return self.travel(self.layout.nearest_bay(x, y)[1])

    def carry_energy(self, task_x: float, task_y: float, drop: Optional[Point]) -> float:
        """Travel from pickup to drop-off while loaded (0 for single-point tasks)."""
        if drop is None:
            return 0.0
        return self.travel(self.dist(task_x, task_y, drop[0], drop[1])) * self.cfg.loaded_drain

    def mission_energy(self, from_x: float, from_y: float,
                       task_x: float, task_y: float, work_cost: float,
                       drop: Optional[Point] = None) -> float:
        """Energy to go to the task, do its work, carry the load to `drop` (transport
        tasks only, at the loaded rate), and then reach the nearest charger."""
        end = drop if drop is not None else (task_x, task_y)
        to_task = self.travel(self.dist(from_x, from_y, task_x, task_y))
        return (to_task + work_cost + self.carry_energy(task_x, task_y, drop)
                + self.return_energy(end[0], end[1]))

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
