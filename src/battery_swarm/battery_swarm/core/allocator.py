"""Battery-aware auction. Pure logic, no ROS.

A robot only bids on a task if its battery covers: travel to the task +
the task's own work cost + travel from the task to the nearest base.
Default (chance-constrained) rule: the chance of ending that mission below
`cfg.safety_floor` must be at most `cfg.risk_epsilon`, given the allocator's
uncertainty about the robot's real drain -- so the margin grows with the
mission. With `risk_epsilon = 0` the legacy rule applies: keep `cfg.reserve` %.
Otherwise the task goes to whichever robot can afford it (or waits).
"""
from collections import deque
from dataclasses import asdict, dataclass, field
import json
import math
import os
import statistics
from typing import Deque, Dict, List, Optional, Sequence, Tuple

from .config import SwarmConfig
from .energy import EnergyModel, Point, distance
from .layout import SHELF_CLEAR, Rect, push_out
from .tasks import PAD_CLEAR
from .robot_model import IDLE, EXECUTING, WORKING, CARRYING, CHARGING, RETURNING, RobotView
from .tasks import kind_of

PENDING = 'Pending'
QUEUED = 'Queued'        # claimed by a busy robot as its next task
BLOCKED = 'Blocked'      # a relay leg waiting for the previous leg to deliver the load
ASSIGNED = 'Assigned'
COMPLETED = 'Completed'
INFEASIBLE = 'Infeasible'

MAX_TASKS = 5000         # finished tasks kept for the record (oldest pruned beyond this)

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
    kind: str = 'pick'
    dx: Optional[float] = None       # drop-off (transport)
    dy: Optional[float] = None
    work_time: float = 2.0
    relocated: int = 0               # times a robot set the load down part-way
    root: int = 0                    # the original job this record belongs to (own id if not a leg)
    leg: int = 1                     # relay legs of one transport: leg i of `legs`
    legs: int = 1
    next_leg: Optional[int] = None   # task id of the following relay leg

    @property
    def drop(self) -> Optional[Point]:
        return (self.dx, self.dy) if self.dx is not None else None


@dataclass
class DrainBelief:
    """What the allocator believes about one robot's real drain multiplier.
    A conjugate Normal-Normal update after every completed mission: the prior is
    the fleet spread, each observation is (battery used) / (nominal energy)."""
    mean: float
    var: float                       # uncertainty about this robot's own (fixed) factor
    n: int = 0
    fixed: bool = False              # set from outside (oracle baseline): never updated

    def observe(self, ratio: float, noise_var: float) -> None:
        if self.fixed:
            return
        prec = 1.0 / self.var + 1.0 / noise_var
        self.mean = (self.mean / self.var + ratio / noise_var) / prec
        self.var = 1.0 / prec
        self.n += 1


@dataclass
class Assignment:
    robot_id: int
    task: TaskRecord


class Allocator:
    def __init__(self, cfg: SwarmConfig, bases: Sequence[Point], obstacles: Sequence[Rect] = ()):
        self.cfg = cfg
        self.energy = EnergyModel(cfg, bases)
        self.obstacles = tuple(obstacles)        # shelves: relay points are kept out of them
        self.robots: Dict[int, RobotView] = {}
        self.tasks: Dict[int, TaskRecord] = {}
        self._next_id = 0
        self.handoff_count = 0
        self.jobs_completed = 0          # original tasks finished (a relayed transport counts once)
        self.beliefs: Dict[int, DrainBelief] = {}
        self._mission_start: Dict[int, Tuple[int, float, float, float]] = {}  # rid -> (task, battery, x, y)
        self.relay_count = 0             # transports split into relay legs
        # out-of-sample drain residuals, fleet-wide: observed ratio / that robot's mean beforehand
        # conformal needs ceil((n+1)(1-eps)) <= n, i.e. n >= 1/eps - 1: never cap the window below that
        need = math.ceil(1.0 / cfg.risk_epsilon) if cfg.risk_epsilon > 0 else 1
        self.residuals: Deque[float] = deque(maxlen=max(1, int(cfg.conformal_window), need))
        self._q: Optional[Tuple[int, Optional[float]]] = None   # (len, residual quantile) cache
        self.last_seen: Dict[int, float] = {}    # rid -> time of its last state report
        self._unconfirmed: Dict[int, float] = {} # task id -> since when its robot hasn't reported it

    # -- inputs ---------------------------------------------------------

    def add_task(self, x: float, y: float, priority: int, work_cost: float,
                 kind: str = 'pick', drop: Optional[Point] = None,
                 work_time: Optional[float] = None) -> TaskRecord:
        """Queue a task. `kind` sets its work time (unless given); a transport
        needs a `drop` point and a single-point kind ignores one."""
        k = kind_of(kind)
        if not k.two_point:
            drop = None
        elif drop is None:
            raise ValueError('a transport task needs a drop-off point')
        self._next_id += 1
        t = TaskRecord(self._next_id, x, y, priority, work_cost, kind=k.name,
                       dx=drop[0] if drop else None, dy=drop[1] if drop else None,
                       work_time=work_time if work_time is not None else k.work_time)
        t.est_energy = self.energy.best_case_energy(x, y, work_cost, t.drop)
        t.root = t.id
        self.tasks[t.id] = t
        return t

    def update_robot(self, view: RobotView, now: Optional[float] = None) -> None:
        if now is not None:
            self.last_seen[view.id] = now
        start = self._mission_start.get(view.id)
        if view.current_task_id != -1 and (start is None or start[0] != view.current_task_id):
            # a mission starts: remember where and with how much battery, to learn the drain
            self._mission_start[view.id] = (view.current_task_id, view.battery, view.x, view.y)
        self.robots[view.id] = view
        t = self.tasks.get(view.current_task_id)
        if t is not None and t.status == QUEUED and t.assigned_to == view.id:
            t.status = ASSIGNED                  # the robot has started its queued task

    def on_completed(self, robot_id: int, task_id: int) -> None:
        t = self.tasks.get(task_id)
        self._learn(robot_id, t)
        if t and t.status != COMPLETED:
            t.status = COMPLETED
            nxt = self.tasks.get(t.next_leg) if t.next_leg else None
            if nxt is not None:
                nxt.status = PENDING             # the load is at the relay point: next leg can go
            else:
                self.jobs_completed += 1

    # -- state file (survive an allocator restart) ----------------------------

    def save(self, path: str) -> None:
        """Tasks, learned drains and counters as JSON. Written to a temp file and renamed,
        so a crash mid-write never leaves a broken state file."""
        data = dict(next_id=self._next_id, jobs_completed=self.jobs_completed,
                    handoff_count=self.handoff_count, relay_count=self.relay_count,
                    tasks=[asdict(t) for t in self.tasks.values()],
                    beliefs={rid: asdict(b) for rid, b in self.beliefs.items()})
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(data, f)
        os.replace(tmp, path)

    def load(self, path: str) -> None:
        """Restore a saved state. Tasks that were with a robot come back as they were; the
        liveness check re-auctions any that no robot still reports."""
        with open(path) as f:
            data = json.load(f)
        self._next_id = data['next_id']
        self.jobs_completed, self.handoff_count = data['jobs_completed'], data['handoff_count']
        self.relay_count = data['relay_count']
        self.tasks = {d['id']: TaskRecord(**{**d, 'refused': {int(k): v for k, v in d['refused'].items()}})
                      for d in data['tasks']}
        self.beliefs = {int(k): DrainBelief(**v) for k, v in data['beliefs'].items()}

    # -- online drain learning ---------------------------------------------

    def belief(self, robot_id: int) -> DrainBelief:
        if robot_id not in self.beliefs:
            e = self.energy
            self.beliefs[robot_id] = DrainBelief(e.drain_mean, e.cfg.drain_variance ** 2 / 12.0)
        return self.beliefs[robot_id]

    def drain_estimate(self, robot_id: int) -> Tuple[Optional[float], Optional[float]]:
        """(mean, sd) of this robot's drain for the next mission, or (None, None) to use
        the fleet prior. The sd adds the per-mission noise to what we still don't know."""
        if self.cfg.learn_drain <= 0 and not self.belief(robot_id).fixed:
            return None, None
        b, eta = self.belief(robot_id), self.cfg.drain_noise
        return b.mean, math.sqrt(b.var + eta * eta * (b.var + b.mean * b.mean))

    def _learn(self, robot_id: int, t: Optional[TaskRecord]) -> None:
        start = self._mission_start.pop(robot_id, None)
        r = self.robots.get(robot_id)
        if t is None or r is None or start is None or start[0] != t.id or t.relocated:
            return
        _, b0, x0, y0 = start
        e = self.energy
        nominal = (e.travel(distance(x0, y0, t.x, t.y)) + t.work_cost
                   + e.carry_energy(t.x, t.y, t.drop))
        used = b0 - r.battery
        if nominal < 2.0 or used <= 0:           # too small to learn from (or it charged)
            return
        b = self.belief(robot_id)
        self.residuals.append((used / nominal) / self._mean_for(robot_id))   # before we learn from it
        self._q = None
        noise = (self.cfg.drain_noise * b.mean) ** 2 + 1e-4
        if self.cfg.drain_forget > 0 and not b.fixed:
            b.var += self.cfg.drain_forget       # the robot may have changed since: stay able to follow it
        b.observe(used / nominal, noise)

    def _mean_for(self, robot_id: int) -> float:
        """The drain mean the gate uses for this robot (learned, or the fleet prior)."""
        mu, _ = self.drain_estimate(robot_id)
        return self.energy.drain_mean if mu is None else mu

    def gate_multiplier(self, robot_id: int) -> Optional[float]:
        """(1 - eps) drain multiplier for this robot from observed residuals, or None to use
        the Gaussian rule with the assumed noise. Method 1 (conformal): robot mean x the
        ceil((n+1)(1-eps))-th smallest residual -- valid for any residual distribution
        (if residuals are exchangeable); None until there are enough of them. Method 2:
        robot mean x (mean + z*sd) of the residuals."""
        method, eps, n = self.cfg.risk_method, self.cfg.risk_epsilon, len(self.residuals)
        if method <= 0 or self.energy.z is None:
            return None
        if self._q is None or self._q[0] != n:      # recompute only when residuals changed
            q = None
            if method < 1.5:
                k = math.ceil((n + 1) * (1.0 - eps))
                if k <= n:
                    q = sorted(self.residuals)[k - 1]
            elif n >= 30:
                q = statistics.fmean(self.residuals) + self.energy.z * statistics.pstdev(self.residuals)
            self._q = (n, q)
        q = self._q[1]
        return None if q is None else self._mean_for(robot_id) * q

    # -- planned relays --------------------------------------------------

    def _relay_points(self, task: TaskRecord) -> Optional[List[Point]]:
        """Split a transport that no single robot may take into 2-4 equal legs, each of
        which passes the eligibility gate for a fully charged robot. Relay points are
        nudged out of charging pads. None if even 4 legs are not enough."""
        if self.cfg.relay_split <= 0 or task.drop is None:
            return None
        (x0, y0), (x1, y1) = (task.x, task.y), task.drop
        for n in range(2, 5):
            pts = [(x0, y0)]
            for i in range(1, n):
                f = i / n
                px_, py_ = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
                for bx, by in self.energy.bases:   # keep relay points out of the pads
                    d = distance(px_, py_, bx, by)
                    if d < PAD_CLEAR:
                        if d < 1e-6:                  # right on the base: step aside, across the route
                            L = distance(x0, y0, x1, y1) or 1.0
                            ux, uy = -(y1 - y0) / L, (x1 - x0) / L
                        else:
                            ux, uy = (px_ - bx) / d, (py_ - by) / d
                        px_, py_ = bx + ux * PAD_CLEAR, by + uy * PAD_CLEAR
                px_, py_ = push_out(px_, py_, self.obstacles, SHELF_CLEAR)
                pts.append((px_, py_))
            pts.append((x1, y1))
            if all(self.energy.is_serviceable(a[0], a[1], task.work_cost, b)
                   for a, b in zip(pts, pts[1:])):
                return pts[1:-1]
        return None

    def _split(self, task: TaskRecord, relays: List[Point]) -> None:
        """Turn `task` into leg 1 and append the remaining legs, each one BLOCKED
        until the previous leg has delivered the load to its relay point."""
        final_drop = task.drop
        stops = relays + [final_drop]
        legs = len(stops)
        task.dx, task.dy = stops[0]
        task.leg, task.legs = 1, legs
        task.est_energy = self.energy.best_case_energy(task.x, task.y, task.work_cost, task.drop)
        prev = task
        for i in range(1, legs):
            self._next_id += 1
            (sx, sy), (ex, ey) = stops[i - 1], stops[i]
            leg = TaskRecord(self._next_id, sx, sy, task.priority, task.work_cost, status=BLOCKED,
                             kind=task.kind, dx=ex, dy=ey, work_time=task.work_time,
                             root=task.root, leg=i + 1, legs=legs)
            leg.est_energy = self.energy.best_case_energy(sx, sy, task.work_cost, (ex, ey))
            self.tasks[leg.id] = leg
            prev.next_leg = leg.id
            prev = leg
        self.relay_count += 1

    def on_released(self, robot_id: int, task_id: int, battery: Optional[float] = None,
                    at: Optional[Point] = None) -> Optional[TaskRecord]:
        """A robot gave a task back. It returns to the pool as Pending, and that
        robot is not offered it again until it has charged up meaningfully.
        `at`: where the robot set a load down; the task now starts from there."""
        t = self.tasks.get(task_id)
        r = self.robots.get(robot_id)
        if t is not None and t.assigned_to not in (robot_id, -1):
            return t                             # stale: re-auctioned away from this robot already
        if t is not None and at is not None and t.status != COMPLETED:
            t.x, t.y = at
            t.relocated += 1
        if t is not None:
            if battery is None and r is not None:
                battery = r.battery
            t.refused[robot_id] = battery if battery is not None else 0.0
        if r and r.queued_task_id == task_id:
            r.queued_task_id = -1                # only the queued slot frees up
        elif r and r.state in (IDLE, EXECUTING):
            r.state = 'RETURNING'  # don't re-bid it before its next broadcast
            r.current_task_id = -1
        if t and t.status != COMPLETED:
            self._requeue(t)
        return t

    def _requeue(self, t: TaskRecord) -> None:
        """Put a task back up for auction (counts as a handoff)."""
        t.status = PENDING
        t.assigned_to = -1
        t.deferred = False
        t.handoffs += 1
        self.handoff_count += 1

    # -- liveness ---------------------------------------------------------

    def check_liveness(self, now: float) -> List[AllocEvent]:
        """Recover work from robots we can no longer trust to do it.
        A robot silent for `robot_timeout` is dropped (it rejoins on its next report)
        and its tasks are re-auctioned. A task whose robot hasn't reported it as
        current or next for `assign_timeout` (the assignment was lost) is re-auctioned.
        Only robots reported with `update_robot(view, now)` are watched."""
        events: List[AllocEvent] = []
        for rid, seen in list(self.last_seen.items()):
            if now - seen <= self.cfg.robot_timeout:
                continue
            del self.last_seen[rid]
            self.robots.pop(rid, None)
            self._mission_start.pop(rid, None)
            for t in self.tasks.values():
                if t.assigned_to == rid and t.status in (ASSIGNED, QUEUED):
                    self._requeue(t)
                    events.append(('handoff', rid, t.id, f'R{rid} stopped reporting: '
                                   f'{kind_of(t.kind).label} T{t.id} -> re-auction'))
        waiting: Dict[int, float] = {}
        for t in self.tasks.values():
            if t.status not in (ASSIGNED, QUEUED):
                continue
            r = self.robots.get(t.assigned_to)
            if r is not None and t.id in (r.current_task_id, r.queued_task_id):
                continue                         # the robot has it
            since = self._unconfirmed.get(t.id, now)
            if now - since > self.cfg.assign_timeout:
                rid = t.assigned_to
                if r is not None:                # retry guard: don't loop on a robot that never accepts
                    t.refused[rid] = r.battery
                self._requeue(t)
                events.append(('handoff', rid, t.id, f'R{rid} never confirmed '
                               f'{kind_of(t.kind).label} T{t.id} (assignment lost) -> re-auction'))
            else:
                waiting[t.id] = since
        self._unconfirmed = waiting
        return events

    # -- the auction ----------------------------------------------------

    def _queue_energy(self, end: Point, robot_id: int) -> float:
        """Limited chargers: standby battery a robot spends queueing at the base its mission
        ends next to -- robots charging there or heading there, beyond the free chargers,
        each holding a charger for one charge slot (low_battery_return -> resume_charge)."""
        c, k = self.cfg, int(self.cfg.bays_per_base)
        if k <= 0 or c.charger_aware <= 0 or c.idle_drain <= 0:
            return 0.0
        base = self.energy.nearest_base(*end)[0]
        busy = sum(1 for o in self.robots.values() if o.id != robot_id and (
            (o.state == CHARGING and distance(o.x, o.y, *base) <= PAD_CLEAR)
            or (o.state == RETURNING and self.energy.nearest_base(o.x, o.y)[0] == base)))
        slot = (c.resume_charge - c.low_battery_return) / c.charge_rate
        return c.idle_drain * max(0, busy - k + 1) * slot

    def _bid(self, r: RobotView, task: TaskRecord):
        """(cost, need) for robot r doing `task`, or None if r may not take it.
        An idle robot starts from where it is. A busy robot (queue_ahead) starts from
        where its current task ends, after `eta` seconds; its battery must cover the
        rest of the current task *and* this one."""
        gave_back_at = task.refused.get(r.id)
        if gave_back_at is not None and r.battery < gave_back_at + self.cfg.retry_gain:
            return None                          # this robot already found the task too expensive
        if r.current_task_id == -1:
            sx, sy, lead, ahead = r.x, r.y, 0.0, 0.0
        else:
            cur = self.tasks.get(r.current_task_id)
            if cur is None:
                return None
            sx, sy = cur.drop or (cur.x, cur.y)
            lead = r.eta * self.cfg.speed        # time until free, as distance at full speed
            ahead = max(0.0, (cur.est_energy - self.energy.return_energy(sx, sy, r.id))
                        * (1.0 - r.progress))
        need = self.energy.mission_energy(sx, sy, task.x, task.y, task.work_cost, r.id, task.drop)
        need += self._queue_energy(task.drop or (task.x, task.y), r.id)
        mu, sd = self.drain_estimate(r.id)
        if not self.energy.affordable(r.battery, ahead + need, mu, sd, self.gate_multiplier(r.id)):
            return None                          # too risky / expensive for this robot's battery
        cost = (lead + distance(sx, sy, task.x, task.y)
                + need * self.cfg.energy_weight + r.workload * self.cfg.workload_weight)
        return cost, need

    def plan(self) -> Tuple[List[Assignment], List[AllocEvent]]:
        assignments: List[Assignment] = []
        events: List[AllocEvent] = []
        if len(self.tasks) > MAX_TASKS:          # long runs: forget the oldest finished tasks
            old = [i for i, t in self.tasks.items() if t.status in (COMPLETED, INFEASIBLE)]
            for i in old[:len(self.tasks) - MAX_TASKS]:
                del self.tasks[i]

        idle = [r for r in self.robots.values() if r.state == IDLE and r.current_task_id == -1]
        busy = [] if self.cfg.queue_ahead <= 0 else [
            r for r in self.robots.values()
            if r.state in (EXECUTING, WORKING, CARRYING) and r.current_task_id != -1
            and r.queued_task_id == -1]
        pending = sorted((t for t in self.tasks.values() if t.status == PENDING),
                         key=lambda t: (-t.priority, t.id))

        for task in pending:
            if not self.energy.is_serviceable(task.x, task.y, task.work_cost, task.drop):
                relays = self._relay_points(task)
                if relays:
                    self._split(task, relays)
                    events.append(('relay', -1, task.id,
                                   f'{kind_of(task.kind).label} T{task.id} too long for one robot: '
                                   f'split into {len(relays) + 1} relay legs'))
                else:
                    task.status = INFEASIBLE
                    events.append(('infeasible', -1, task.id,
                                   f'{kind_of(task.kind).label} T{task.id} needs more energy than any robot can spare'))
                    continue

            best: Optional[RobotView] = None
            best_cost = float('inf')
            best_need = 0.0
            for r in idle + busy:
                b = self._bid(r, task)
                if b is not None and b[0] < best_cost:
                    best, (best_cost, best_need) = r, b

            label = kind_of(task.kind).label
            if best is None:
                if idle and not task.deferred:
                    task.deferred = True
                    events.append(('deferred', -1, task.id,
                                   f'{label} T{task.id} waiting: no idle robot has the battery for it'))
                continue

            task.assigned_to = best.id
            task.est_energy = best_need
            task.deferred = False
            assignments.append(Assignment(best.id, task))
            if best in idle:
                idle.remove(best)
                best.state = EXECUTING
                best.current_task_id = task.id
                task.status = ASSIGNED
                events.append(('assigned', best.id, task.id,
                               f'{label} T{task.id} -> R{best.id}: '
                               f'needs {best_need:.1f}%, has {best.battery:.0f}% (bid {best_cost:.0f})'))
            else:
                busy.remove(best)
                best.queued_task_id = task.id
                task.status = QUEUED
                events.append(('assigned', best.id, task.id,
                               f'{label} T{task.id} -> R{best.id} next, after T{best.current_task_id} '
                               f'(free in ~{best.eta:.0f}s; needs {best_need:.1f}%, bid {best_cost:.0f})'))
        return assignments, events
