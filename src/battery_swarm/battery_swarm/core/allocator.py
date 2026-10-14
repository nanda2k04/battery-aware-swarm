"""Battery-aware auction. Pure logic, no ROS.

A robot only bids on a task if its battery covers: travel to the task +
the task's own work cost + travel from the task to the nearest base, while
still leaving `cfg.reserve` percent. Otherwise the task goes to whichever
robot can afford it (or waits for a charged one).
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .config import SwarmConfig
from .energy import EnergyModel, Point, distance
from .robot_model import IDLE, EXECUTING, RobotView

PENDING = 'Pending'
ASSIGNED = 'Assigned'
COMPLETED = 'Completed'
INFEASIBLE = 'Infeasible'

# (kind, robot_id, task_id, text)
AllocEvent = Tuple[str, int, int, str]


@dataclass
class TaskRecord:
    id: int
    x: float
    y: float
    priority: int
    work_cost: float
    status: str = PENDING
    assigned_to: int = -1
    est_energy: float = 0.0
    deferred: bool = False
    handoffs: int = 0
    refused: Dict[int, float] = field(default_factory=dict)  # robot_id -> battery when it gave this back


@dataclass
class Assignment:
    robot_id: int
    task: TaskRecord


class Allocator:
    def __init__(self, cfg: SwarmConfig, bases: Sequence[Point]):
        self.cfg = cfg
        self.energy = EnergyModel(cfg, bases)
        self.robots: Dict[int, RobotView] = {}
        self.tasks: Dict[int, TaskRecord] = {}
        self._next_id = 0
        self.handoff_count = 0

    # -- inputs ---------------------------------------------------------

    def add_task(self, x: float, y: float, priority: int, work_cost: float) -> TaskRecord:
        self._next_id += 1
        t = TaskRecord(self._next_id, x, y, priority, work_cost)
        t.est_energy = self.energy.best_case_energy(x, y, work_cost)
        self.tasks[t.id] = t
        return t

    def update_robot(self, view: RobotView) -> None:
        self.robots[view.id] = view

    def on_completed(self, robot_id: int, task_id: int) -> None:
        t = self.tasks.get(task_id)
        if t:
            t.status = COMPLETED

    def on_released(self, robot_id: int, task_id: int,
                    battery: Optional[float] = None) -> Optional[TaskRecord]:
        """A robot gave a task back. It returns to the pool as Pending, and that
        robot is not offered it again until it has charged up meaningfully."""
        t = self.tasks.get(task_id)
        r = self.robots.get(robot_id)
        if t is not None:
            if battery is None and r is not None:
                battery = r.battery
            t.refused[robot_id] = battery if battery is not None else 0.0
        if r and r.state in (IDLE, EXECUTING):
            r.state = 'RETURNING'  # don't re-bid it before its next broadcast
            r.current_task_id = -1
        if t and t.status != COMPLETED:
            t.status = PENDING
            t.assigned_to = -1
            t.deferred = False
            t.handoffs += 1
            self.handoff_count += 1
        return t

    # -- the auction ----------------------------------------------------

    def plan(self) -> Tuple[List[Assignment], List[AllocEvent]]:
        assignments: List[Assignment] = []
        events: List[AllocEvent] = []

        idle = [r for r in self.robots.values() if r.state == IDLE and r.current_task_id == -1]
        pending = sorted((t for t in self.tasks.values() if t.status == PENDING),
                         key=lambda t: (-t.priority, t.id))

        for task in pending:
            if not self.energy.is_serviceable(task.x, task.y, task.work_cost):
                task.status = INFEASIBLE
                events.append(('infeasible', -1, task.id,
                               f'Task {task.id} needs more energy than any robot can spare'))
                continue

            best: Optional[RobotView] = None
            best_cost = float('inf')
            best_need = 0.0
            for r in idle:
                gave_back_at = task.refused.get(r.id)
                if gave_back_at is not None and r.battery < gave_back_at + self.cfg.retry_gain:
                    continue  # this robot already found the task too expensive
                need = self.energy.mission_energy(r.x, r.y, task.x, task.y, task.work_cost)
                if r.battery - need < self.cfg.reserve:
                    continue  # too expensive for this robot's battery
                cost = (distance(r.x, r.y, task.x, task.y)
                        + need * self.cfg.energy_weight
                        + r.workload * self.cfg.workload_weight)
                if cost < best_cost:
                    best, best_cost, best_need = r, cost, need

            if best is None:
                if idle and not task.deferred:
                    task.deferred = True
                    events.append(('deferred', -1, task.id,
                                   f'Task {task.id} deferred: no idle robot has the battery for it'))
                continue

            idle.remove(best)
            best.state = EXECUTING
            best.current_task_id = task.id
            task.status = ASSIGNED
            task.assigned_to = best.id
            task.est_energy = best_need
            task.deferred = False
            assignments.append(Assignment(best.id, task))
            events.append(('assigned', best.id, task.id,
                           f'Task {task.id} -> robot {best.id} '
                           f'(cost {best_cost:.0f}, {best_need:.1f}% battery, has {best.battery:.0f}%)'))
        return assignments, events
