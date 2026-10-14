"""Single-robot physics + decision logic. No ROS imports so it is unit-testable.

State machine:  IDLE -> EXECUTING -> WORKING -> IDLE
                any -> RETURNING -> CHARGING -> IDLE
                any -> DEAD (stranded with an empty battery)
"""
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .config import SwarmConfig
from .energy import EnergyModel, Point, distance

IDLE = 'IDLE'
EXECUTING = 'EXECUTING'
WORKING = 'WORKING'
RETURNING = 'RETURNING'
CHARGING = 'CHARGING'
DEAD = 'DEAD'

AT_BASE_RADIUS = 1.0

# (kind, task_id, reason) with kind in {'completed', 'released'}
RobotEvent = Tuple[str, int, str]


@dataclass
class TaskSpec:
    id: int
    x: float
    y: float
    work_cost: float
    priority: int = 1


@dataclass
class RobotView:
    """What the allocator knows about a robot (its last broadcast)."""
    id: int
    x: float
    y: float
    battery: float
    state: str
    workload: int = 0
    current_task_id: int = -1

    @property
    def is_active(self) -> bool:
        return self.state != DEAD


class RobotModel:
    def __init__(self, robot_id: int, x: float, y: float, cfg: SwarmConfig,
                 bases: Sequence[Point], drain_factor: float = 1.0):
        self.id = robot_id
        self.x = x
        self.y = y
        self.cfg = cfg
        self.energy = EnergyModel(cfg, bases)
        self.drain_factor = drain_factor  # real drain / nominal estimate
        self.battery = cfg.battery_max
        self.state = IDLE
        self.task: Optional[TaskSpec] = None
        self.workload = 0
        self.work_left = 0.0
        self._base_target: Optional[Point] = None

    # -- public ---------------------------------------------------------

    def view(self) -> RobotView:
        return RobotView(self.id, self.x, self.y, round(self.battery, 2), self.state,
                         self.workload, self.task.id if self.task else -1)

    def set_battery(self, value: float) -> None:
        self.battery = max(0.0, min(self.cfg.battery_max, value))
        if self.state == DEAD and self.battery > 0:
            self.state = IDLE

    def assign(self, task: TaskSpec) -> List[RobotEvent]:
        """Take a task, unless this robot's own estimate says it can't finish it."""
        if self.state != IDLE:
            return [('released', task.id, 'busy')]
        need = self.energy.mission_energy(self.x, self.y, task.x, task.y,
                                          task.work_cost) * self.drain_factor
        if self.battery - need < self.cfg.safety_floor:
            return [('released', task.id, 'insufficient_battery')]
        self.task = task
        self.state = EXECUTING
        return []

    def step(self, dt: float) -> List[RobotEvent]:
        events: List[RobotEvent] = []
        if self.state == DEAD:
            return events
        if self.battery <= 0:
            return self._die(events)

        if self.state in (EXECUTING, WORKING):
            if self._must_abort():
                events.append(('released', self.task.id, 'low_battery'))
                self.task = None
                self._start_return()
            elif self.state == EXECUTING:
                if self._move(self.task.x, self.task.y, dt):
                    self.state = WORKING
                    self.work_left = self.cfg.work_duration
            else:
                self._work(dt, events)

        if self.state == RETURNING:
            if self._move(self._base_target[0], self._base_target[1], dt):
                self.state = CHARGING

        elif self.state == CHARGING:
            self._charge(dt)
            if self.battery >= self.cfg.resume_charge:
                self.state = IDLE

        elif self.state == IDLE:
            if self._at_base():
                self._charge(dt)
            elif self.battery < self.cfg.low_battery_return:
                self._start_return()

        if self.battery <= 0 and self.state not in (CHARGING,):
            self._die(events)
        return events

    # -- internals ------------------------------------------------------

    def _at_base(self) -> bool:
        return self.energy.nearest_base(self.x, self.y)[1] <= AT_BASE_RADIUS

    def _start_return(self) -> None:
        self._base_target, _ = self.energy.nearest_base(self.x, self.y)
        self.state = RETURNING

    def _die(self, events: List[RobotEvent]) -> List[RobotEvent]:
        self.battery = 0.0
        self.state = DEAD
        if self.task is not None:
            events.append(('released', self.task.id, 'battery_depleted'))
            self.task = None
        return events

    def _charge(self, dt: float) -> None:
        self.battery = min(self.cfg.battery_max, self.battery + self.cfg.charge_rate * dt)

    def _spend(self, nominal: float) -> None:
        self.battery = max(0.0, self.battery - nominal * self.drain_factor)

    def _move(self, tx: float, ty: float, dt: float) -> bool:
        d = distance(self.x, self.y, tx, ty)
        step = min(self.cfg.speed * dt, d)
        if d > 0:
            self.x += (tx - self.x) / d * step
            self.y += (ty - self.y) / d * step
        self._spend(self.energy.travel(step))
        return d - step <= 1e-9

    def _work(self, dt: float, events: List[RobotEvent]) -> None:
        slice_ = min(dt, self.work_left)
        self._spend(self.task.work_cost * slice_ / self.cfg.work_duration)
        self.work_left -= slice_
        if self.work_left <= 1e-9:
            events.append(('completed', self.task.id, ''))
            self.workload += 1
            self.task = None
            self.state = IDLE

    def _must_abort(self) -> bool:
        """Re-evaluate the cost of the *remaining* mission with our own drain."""
        t = self.task
        if self.state == EXECUTING:
            remaining = self.energy.mission_energy(self.x, self.y, t.x, t.y, t.work_cost)
        else:
            frac = self.work_left / self.cfg.work_duration
            remaining = t.work_cost * frac + self.energy.return_energy(t.x, t.y)
        return self.battery - remaining * self.drain_factor < self.cfg.safety_floor
