"""Battery-aware auction. Pure logic, no ROS.

A robot only bids on a task if its battery covers: travel to the task +
the task's own work cost (+ the loaded carry for a transport) + travel from
where the task ends to the nearest charger. Every travel is a route length in
the warehouse (`layout.py`).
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
from typing import Deque, Dict, List, Optional, Tuple

from .config import SwarmConfig
from .energy import EnergyModel
from .layout import Point
from .robot_model import CARRYING, DEAD, EXECUTING, IDLE, RETURNING, WORKING, RobotView
from .tasks import TOOL_FOR, can_do, kind_of

PENDING = 'Pending'
QUEUED = 'Queued'        # claimed by a busy robot as its next task
BLOCKED = 'Blocked'      # a relay leg waiting for the previous leg to deliver the load
ASSIGNED = 'Assigned'
COMPLETED = 'Completed'
INFEASIBLE = 'Infeasible'

# A task we gave a robot that its broadcasts haven't listed for this many seconds is lost
# -- the message or the robot's report of it -- and is auctioned again.
LOST_AFTER = 3.0
MAX_TASKS = 5000         # finished tasks kept for the record (the oldest are pruned beyond this)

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
    def __init__(self, cfg: SwarmConfig):
        self.cfg = cfg
        self.energy = EnergyModel(cfg)
        self.robots: Dict[int, RobotView] = {}
        self.tasks: Dict[int, TaskRecord] = {}
        self._next_id = 0
        self.handoff_count = 0
        self.jobs_completed = 0          # original tasks finished (a relayed transport counts once)
        self.beliefs: Dict[int, DrainBelief] = {}
        self._mission_start: Dict[int, Tuple[int, float, float, float]] = {}  # rid -> (task, battery, x, y)
        self.relay_count = 0             # transports split into relay legs
        # robot -> {task: [missing from its broadcasts since, has it ever been listed]}
        self._given: Dict[int, Dict[int, list]] = {}
        # Conformal gate: fleet-wide out-of-sample drain residuals (observed ratio / that robot's
        # expected drain before learning from it). The window never drops below 1/eps samples.
        need = math.ceil(1.0 / cfg.risk_epsilon) if cfg.risk_epsilon > 0 else 1
        self.residuals: Deque[float] = deque(maxlen=max(1, int(cfg.conformal_window), need))
        self._q: Optional[Tuple[int, Optional[float]]] = None   # (len, residual quantile) cache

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
        snap = self.energy.layout.snap              # never inside a rack
        x, y = snap(x, y)
        if drop is not None:
            drop = snap(*drop)
        self._next_id += 1
        t = TaskRecord(self._next_id, x, y, priority, work_cost, kind=k.name,
                       dx=drop[0] if drop else None, dy=drop[1] if drop else None,
                       work_time=work_time if work_time is not None else k.work_time)
        t.est_energy = self.energy.best_case_energy(x, y, work_cost, t.drop)
        t.root = t.id
        self.tasks[t.id] = t
        return t

    def update_robot(self, view: RobotView, now: float = 0.0) -> None:
        """A robot's broadcast, received at `now` (seconds on any steady clock)."""
        start = self._mission_start.get(view.id)
        if view.current_task_id != -1 and (start is None or start[0] != view.current_task_id):
            # a mission starts: remember where and with how much battery, to learn the drain
            self._mission_start[view.id] = (view.current_task_id, view.battery, view.x, view.y)
        self.robots[view.id] = view
        t = self.tasks.get(view.current_task_id)
        if t is not None and t.status == QUEUED and t.assigned_to == view.id:
            t.status = ASSIGNED                  # the robot has started its queued task
        self._reconcile(view, now)

    def _reconcile(self, view: RobotView, now: float) -> None:
        """Compare what we gave this robot with what it says it has. Until a new assignment
        shows up, keep treating the robot as having it (its broadcast was sent before the
        assignment arrived; believing it handed the same robot several tasks). A task that
        stays missing is put back up for auction instead of waiting forever."""
        given = self._given.get(view.id, {})
        for tid, rec in list(given.items()):
            t = self.tasks[tid]
            if t.assigned_to != view.id or t.status not in (ASSIGNED, QUEUED):
                del given[tid]                   # finished, given back, or re-assigned
            elif tid in (view.current_task_id, view.queued_task_id):
                rec[0], rec[1] = None, True
            else:
                rec[0] = now if rec[0] is None else rec[0]
                if now - rec[0] > LOST_AFTER:
                    del given[tid]
                    t.status, t.assigned_to = PENDING, -1
                elif not rec[1]:
                    if t.status == QUEUED:
                        view.queued_task_id = tid
                    elif view.state == IDLE:
                        view.state, view.current_task_id = EXECUTING, tid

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

    def drop_robot(self, robot_id: int) -> Optional[RobotView]:
        """A robot stopped responding: count it as dead where it was last seen, and auction
        its tasks again (a load it was carrying starts from there). Returns its view."""
        r = self.robots.get(robot_id)
        self._given.pop(robot_id, None)
        self._mission_start.pop(robot_id, None)
        for t in self.tasks.values():
            if t.assigned_to == robot_id and t.status in (ASSIGNED, QUEUED):
                if r is not None and r.carrying and t.id == r.current_task_id:
                    t.x, t.y = self.energy.layout.snap(r.x, r.y)
                    t.relocated += 1
                t.status, t.assigned_to = PENDING, -1
        if r is not None:
            r.state, r.current_task_id, r.queued_task_id, r.carrying = DEAD, -1, -1, False
        return r

    # -- online drain learning ---------------------------------------------

    def belief(self, robot_id: int) -> DrainBelief:
        if robot_id not in self.beliefs:
            e = self.energy
            # prior = fleet spread (uniform); never exactly 0, or updates would divide by it
            self.beliefs[robot_id] = DrainBelief(e.drain_mean, max(1e-6, e.cfg.drain_variance ** 2 / 12.0))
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
        nominal = (e.travel(e.dist(x0, y0, t.x, t.y)) + t.work_cost
                   + e.carry_energy(t.x, t.y, t.drop))
        used = b0 - r.battery
        if nominal < 2.0 or used <= 0:           # too small to learn from (or it charged)
            return
        b = self.belief(robot_id)
        self._residual((used / nominal) / self._mean_for(robot_id))   # before we learn from it
        noise = (self.cfg.drain_noise * b.mean) ** 2 + 1e-4
        b.observe(used / nominal, noise)

    def _residual(self, value: float) -> None:
        self.residuals.append(value)
        self._q = None

    def _censored(self, robot_id: int, t: TaskRecord) -> None:
        """A mission given back for low battery never shows its full drain, and it is the
        expensive kind: leaving it out would make the gate look safer than it is. Its drain
        was at least what the battery could still cover at admission, so keep that bound."""
        start = self._mission_start.pop(robot_id, None)
        if start is None or start[0] != t.id:
            return
        _, b0, x0, y0 = start
        e = self.energy
        need = e.mission_energy(x0, y0, t.x, t.y, t.work_cost, t.drop) + e.travel(self.cfg.dock_allowance)
        if need > 0 and b0 > self.cfg.safety_floor:
            self._residual((b0 - self.cfg.safety_floor) / need / self._mean_for(robot_id))

    def _mean_for(self, robot_id: int) -> float:
        """The drain mean the gate uses for this robot (learned, or the fleet prior)."""
        mu, _ = self.drain_estimate(robot_id)
        return self.energy.drain_mean if mu is None else mu

    def gate_multiplier(self, robot_id: int) -> Optional[float]:
        """(1 - eps) drain multiplier from the residuals, or None for the Gaussian rule.
        Method 1 (conformal): robot mean x the ceil((n+1)(1-eps))-th smallest residual, valid
        for any residual distribution if residuals are exchangeable; None until there are
        enough. Method 2: robot mean x (mean + z*sd) of the residuals."""
        method, eps, n = self.cfg.risk_method, self.cfg.risk_epsilon, len(self.residuals)
        if method <= 0 or self.energy.z is None:
            return None
        if self._q is None or self._q[0] != n:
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

    # -- state file (survive an allocator restart) ----------------------------

    def save(self, path: str) -> None:
        """Tasks, learned drains, conformal residuals and counters as JSON. Written to a temp
        file and renamed, so a crash mid-write never leaves a broken state file."""
        data = dict(next_id=self._next_id, jobs_completed=self.jobs_completed,
                    handoff_count=self.handoff_count, relay_count=self.relay_count,
                    tasks=[asdict(t) for t in self.tasks.values()],
                    beliefs={rid: asdict(b) for rid, b in self.beliefs.items()},
                    residuals=list(self.residuals))
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(data, f)
        os.replace(tmp, path)

    def load(self, path: str) -> None:
        """Restore a saved state. Tasks that were with a robot come back as they were; the
        allocator re-auctions any that no robot reports (lost-assignment check)."""
        with open(path) as f:
            data = json.load(f)
        self._next_id = data['next_id']
        self.jobs_completed, self.handoff_count = data['jobs_completed'], data['handoff_count']
        self.relay_count = data['relay_count']
        self.tasks = {d['id']: TaskRecord(**{**d, 'refused': {int(k): v for k, v in d['refused'].items()}})
                      for d in data['tasks']}
        self.beliefs = {int(k): DrainBelief(**v) for k, v in data['beliefs'].items()}
        for v in data.get('residuals', []):
            self._residual(v)

    # -- planned relays --------------------------------------------------

    def _relay_points(self, task: TaskRecord) -> Optional[List[Point]]:
        """Split a transport that no single robot may take into 2-4 equal shares of its
        route, each of which passes the eligibility gate for a fully charged robot.
        None if 4 legs are not enough."""
        if self.cfg.relay_split <= 0 or task.drop is None:
            return None
        a, b = (task.x, task.y), task.drop
        for n in range(2, 5):
            pts = [a] + [self.energy.layout.relay_point(a, b, i / n) for i in range(1, n)] + [b]
            if all(self.energy.is_serviceable(a[0], a[1], task.work_cost, b)
                   for a, b in zip(pts, pts[1:])):
                return pts[1:-1]
        return None

    def _try_relay(self, task: TaskRecord, events: List[AllocEvent]) -> bool:
        """Split a transport into relay legs if that makes it possible."""
        relays = self._relay_points(task)
        if not relays:
            return False
        self._split(task, relays)
        events.append(('relay', -1, task.id, f'{kind_of(task.kind).label} T{task.id} too long for one '
                                             f'robot: split into {len(relays) + 1} relay legs'))
        return True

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
                    at: Optional[Point] = None, reason: str = '') -> Optional[TaskRecord]:
        """A robot gave a task back. It returns to the pool as Pending, and that
        robot is not offered it again until it has charged up meaningfully.
        `at`: where the robot set a load down; the task now starts from there.
        Ignored (None) if the task is no longer this robot's: it was re-auctioned."""
        t = self.tasks.get(task_id)
        if t is None or t.assigned_to != robot_id or t.status == COMPLETED:
            return None
        r = self.robots.get(robot_id)
        if reason in ('low_battery', 'battery_depleted'):
            self._censored(robot_id, t)          # before the task moves (set-down)
        if at is not None:
            t.x, t.y = at
            t.relocated += 1
        if battery is None and r is not None:
            battery = r.battery
        t.refused[robot_id] = battery if battery is not None else 0.0
        if r and r.queued_task_id == task_id:
            r.queued_task_id = -1                # only the queued slot frees up
        elif r and r.current_task_id == task_id:
            # it gave back what it was doing (refused, or aborted mid-task, even while
            # working or carrying): it is heading to charge, so don't offer it anything
            # before its next broadcast
            r.state = RETURNING
            r.current_task_id = -1
        t.status = PENDING
        t.assigned_to = -1
        t.deferred = False
        t.handoffs += 1
        self.handoff_count += 1
        return t

    # -- the auction ----------------------------------------------------

    def _can(self, r: RobotView, task: TaskRecord) -> bool:
        return can_do(r.id, task.kind, self.cfg.typed_fleet > 0)

    def _bid(self, r: RobotView, task: TaskRecord):
        """(cost, need) for robot r doing `task`, or None if r may not take it.
        An idle robot starts from where it is. A busy robot (queue_ahead) starts from
        where its current task ends, after `eta` seconds; its battery must cover the
        rest of the current task *and* this one."""
        if not self._can(r, task):
            return None                          # typed fleet: wrong tool for this kind of task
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
            ahead = max(0.0, (cur.est_energy - self.energy.return_energy(sx, sy))
                        * (1.0 - r.progress))
        need = self.energy.mission_energy(sx, sy, task.x, task.y, task.work_cost, task.drop)
        mu, sd = self.drain_estimate(r.id)
        if not self.energy.affordable(r.battery, ahead + need, mu, sd, self.gate_multiplier(r.id)):
            return None                          # too risky / expensive for this robot's battery
        cost = (lead + self.energy.dist(sx, sy, task.x, task.y)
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

        layout = self.energy.layout
        layout.set_blocked([(r.x, r.y) for r in self.robots.values() if r.state == DEAD])
        for task in pending:
            if layout.is_closed((task.x, task.y)) or (task.drop and layout.is_closed(task.drop)):
                if not task.deferred:
                    task.deferred = True
                    events.append(('deferred', -1, task.id, f'{kind_of(task.kind).label} T{task.id} waiting: '
                                                            'its aisle is closed by a dead robot'))
                continue
            if not self.energy.is_serviceable(task.x, task.y, task.work_cost, task.drop):
                if not self._try_relay(task, events):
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
                if any(r.battery >= self.cfg.battery_max - 1.0 and self._can(r, task) for r in idle) \
                        and task.legs == 1 \
                        and self._try_relay(task, events):
                    continue                     # a full robot can't: waiting won't help, splitting will
                capable = [r for r in idle if self._can(r, task)]
                if idle and not task.deferred:
                    task.deferred = True
                    why = ('no idle robot has the battery for it' if capable else
                           f'no idle robot has a {TOOL_FOR[kind_of(task.kind).name]}')
                    events.append(('deferred', -1, task.id, f'{label} T{task.id} waiting: {why}'))
                continue

            task.assigned_to = best.id
            task.est_energy = best_need
            task.deferred = False
            assignments.append(Assignment(best.id, task))
            self._given.setdefault(best.id, {})[task.id] = [None, False]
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
