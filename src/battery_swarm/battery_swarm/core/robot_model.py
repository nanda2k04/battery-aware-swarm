"""Single-robot physics + decision logic. No ROS imports so it is unit-testable.

State machine:  IDLE -> EXECUTING -> WORKING -> IDLE                    (pick, scan, restock)
                IDLE -> EXECUTING -> WORKING(load) -> CARRYING -> WORKING(unload) -> IDLE
                                                                         (transport)
                any -> RETURNING -> CHARGING -> IDLE
                any -> DEAD (stranded with an empty battery)

A robot that aborts while it holds a load sets the load down where it is; the
released task then starts from that point, so the next robot carries it on.
"""
from dataclasses import dataclass
import math
import random
from typing import Dict, List, Optional, Sequence, Tuple

from .config import SwarmConfig
from .energy import EnergyModel, charge_rate
from .layout import Point, distance
from .tasks import can_do

IDLE = 'IDLE'
EXECUTING = 'EXECUTING'
WORKING = 'WORKING'
CARRYING = 'CARRYING'
RETURNING = 'RETURNING'
CHARGING = 'CHARGING'
DEAD = 'DEAD'


# (kind, task_id, reason, set_down_at) with kind in {'completed', 'released'};
# set_down_at is where a load was left (released while carrying), else None.
RobotEvent = Tuple[str, int, str, Optional[Tuple[float, float]]]

STALL_WINDOW = 12      # recent moves examined for dithering
STALL_HOLD = 4.0       # simulated seconds to wait before trying again
BAY_TAKEN = 12.0       # a bay is taken if another robot's centre is this close to it
BAY_AVOID = 8.0        # seconds to avoid a bay we got stuck trying to reach
RETARGET_EVERY = 1.0   # seconds between re-picking a free bay while returning
WAIT_RADIUS = 32.0     # a taken charger: wait this far from it (clear of the robot charging there)
WAIT_RETARGET = 0.5    # while waiting, look for a free bay at least this often
STUCK_AFTER = 25.0     # no closer to our target for this long: treat the way ahead as blocked ...
STUCK_AHEAD = 30.0     # ... this far along our route ...
STUCK_FORGET = 60.0    # ... for this long
REACH_MARGIN = 3.0     # battery % to keep when judging whether a free bay can be reached
YIELD_AFTER = 2.0      # an idle, charged robot gives up its bay to one waiting this long beside it
NAV_GIVE_UP = 3        # external navigation: failures on a task point before giving the task back


@dataclass
class TaskSpec:
    id: int
    x: float
    y: float
    work_cost: float
    priority: int = 1
    kind: str = 'pick'
    dx: Optional[float] = None          # drop-off (transport tasks only)
    dy: Optional[float] = None
    work_time: Optional[float] = None   # None: SwarmConfig.work_duration

    @property
    def drop(self) -> Optional[Tuple[float, float]]:
        return (self.dx, self.dy) if self.dx is not None else None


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
    carrying: bool = False
    eta: float = 0.0          # simulated seconds until the current task is done
    progress: float = 0.0     # 0..1 through the current task
    task_kind: str = ''
    queued_task_id: int = -1  # task this robot will start next (claimed while busy)

    @property
    def is_active(self) -> bool:
        return self.state != DEAD


class RobotModel:
    def __init__(self, robot_id: int, x: float, y: float, cfg: SwarmConfig,
                 drain_factor: float = 1.0, rng: Optional[random.Random] = None):
        self.id = robot_id
        self.x = x
        self.y = y
        self.cfg = cfg
        self.energy = EnergyModel(cfg)
        self.drain_factor = drain_factor  # real drain / nominal estimate
        # Per-mission variation (payload, floor, temperature) that nobody knows in
        # advance: drawn when a task is accepted, it lasts until the next assignment.
        self._rng = rng or random.Random(robot_id)
        self.mission_drain = 1.0
        self.eco = False                            # ECO mode: slower, less driving energy (eco_mode)
        self._clock = 0.0                           # simulated time (fleet-wide drain factor)
        # External mode (a real robot, or Gazebo standing in for one): navigation (Nav2) drives
        # and the BMS reports the battery. _goto/_move only *request* `nav_goal` = (point, dock?);
        # the agent reports back with sync_pose / set_battery / nav_succeeded / nav_failed /
        # nav_feedback. Off by default: the built-in kinematic simulation.
        self.external = False
        self.nav_goal: Optional[Tuple[Point, bool]] = None
        self._nav_last: Optional[Point] = None
        self._nav_done: Optional[Point] = None
        self._nav_fails = 0
        self._nav_remaining: Optional[float] = None     # path length left to _nav_last (map units)
        self.nav_restart = False                    # stalled: the backend cancels and resends the goal
        self.battery = cfg.battery_max
        self.state = IDLE
        self.task: Optional[TaskSpec] = None
        self.workload = 0
        self.work_left = 0.0
        self._last_heading: Optional[float] = None  # for anti-jitter hysteresis
        self._trail: List[Point] = []               # recent positions, for stall detection
        self._hold = 0.0                            # seconds left to wait out a jam
        self.vx = 0.0   # map units per simulated second, broadcast so neighbours can extrapolate
        self.vy = 0.0
        self._bay_target: Optional[Point] = None
        own, d_own = self.energy.layout.nearest_bay(x, y)
        self.bay: Optional[Point] = own if d_own <= self.arrive_tol else None  # bay we are parked in
        self._retarget = 0.0                        # seconds until we re-pick a free bay
        self._blocked: Dict[Point, float] = {}      # bay -> seconds we avoid it (couldn't get in)
        self._idle_time = 0.0                       # idle away from a charger, unassigned
        self._progress = (None, 0.0, 0.0)           # (target, closest we got to it, seconds since)
        self._jams: Dict[Point, float] = {}         # places we got stuck -> seconds to keep avoiding them
        self._crowded = 0.0                         # seconds a robot has stood waiting for our bay
        self._seen: Sequence[Point] = ()            # neighbours at the previous step (who is standing still)
        self.phase = ''                             # WORKING: 'work', 'load' or 'unload'
        self.queued: Optional[TaskSpec] = None      # next task, claimed while busy
        self._eta0 = 0.0

    @property
    def _expected_drain(self) -> float:
        return self.drain_factor * self.cfg.detour_factor

    @property
    def min_separation(self) -> float:
        return 2.0 * self.cfg.robot_radius

    @property
    def arrive_tol(self) -> float:
        # Fallback: work from the edge of the target when another robot is parked on it.
        return self.min_separation + 1.0

    @property
    def dock_tol(self) -> float:
        # Normal arrival: a robot goes right onto its target / charging bay.
        return 2.0

    def _arrived(self, tx: float, ty: float, neighbors: Sequence[Point], exact: bool = False) -> bool:
        d = distance(self.x, self.y, tx, ty)
        if d <= self.dock_tol:
            return True
        if d <= self.arrive_tol and not exact:   # spot occupied: settle beside it
            return any(distance(ox, oy, tx, ty) <= self.arrive_tol for ox, oy in neighbors)
        return False

    # -- public ---------------------------------------------------------

    def view(self) -> RobotView:
        eta = self.eta()
        prog = 1.0 - eta / self._eta0 if self.task and self._eta0 > 0 else 0.0
        return RobotView(self.id, self.x, self.y, round(self.battery, 2), self.state,
                         self.workload, self.task.id if self.task else -1,
                         self.carrying, round(eta, 1), round(min(1.0, max(0.0, prog)), 3),
                         self.task.kind if self.task else '',
                         self.queued.id if self.queued else -1)

    @property
    def carrying(self) -> bool:
        return self.state == CARRYING or (self.state == WORKING and self.phase == 'unload')

    def eta(self) -> float:
        """Simulated seconds until the current task is finished (0 without a task)."""
        t = self.task
        if t is None:
            return 0.0
        v = self._speed
        stage = self._stage_time()
        dist = self.energy.dist
        carry = dist(t.x, t.y, *t.drop) / v if t.drop else 0.0
        if self.state == EXECUTING:
            return dist(self.x, self.y, t.x, t.y) / v + self._work_time() + carry
        if self.state == CARRYING:
            return dist(self.x, self.y, *t.drop) / v + stage
        if self.state == WORKING and self.phase == 'load':
            return self.work_left + carry + stage
        return self.work_left

    def set_battery(self, value: float) -> None:
        self.battery = max(0.0, min(self.cfg.battery_max, value))
        if self.state == DEAD and self.battery > 0:
            self.state = IDLE

    def recover(self, neighbors: Sequence[Point] = ()) -> bool:
        """A worker picked this dead robot up and put it in the closest free charger."""
        free = [b for b in self.energy.layout.bays if not self._taken(b, neighbors)]
        if self.state != DEAD or not free:
            return False
        self.bay = min(free, key=lambda b: distance(self.x, self.y, *b))
        self.x, self.y = self.bay
        self.state, self._bay_target, self._hold = CHARGING, None, 0.0
        return True

    def assign(self, task: TaskSpec) -> List[RobotEvent]:
        """Take a task, unless this robot's own estimate says it can't finish it.
        While busy, a robot may hold one task to start next (`queue_ahead`): it then
        checks it can afford the rest of its current task *and* the next one."""
        if self.energy.layout.is_closed((task.x, task.y)) or (task.drop and self.energy.layout.is_closed(task.drop)):
            return [('released', task.id, 'aisle_closed', None)]
        if not can_do(self.id, task.kind, self.cfg.typed_fleet > 0):
            return [('released', task.id, 'wrong_tool', None)]
        if self.state in (EXECUTING, WORKING, CARRYING) and self.cfg.queue_ahead > 0 \
                and self.queued is None and self.task is not None:
            end = self.task.drop or (self.task.x, self.task.y)
            need = (self._remaining(with_return=False)
                    + self.energy.mission_energy(end[0], end[1], task.x, task.y, task.work_cost, task.drop)) * self._expected_drain
            if self.battery - need < self.cfg.safety_floor:
                return [('released', task.id, 'insufficient_battery', None)]
            self.queued = task
            return []
        if self.state != IDLE:
            return [('released', task.id, 'busy', None)]
        need = (self.energy.mission_energy(self.x, self.y, task.x, task.y, task.work_cost, task.drop)) * self._expected_drain
        if self.battery - need < self.cfg.safety_floor:
            return [('released', task.id, 'insufficient_battery', None)]
        self.task = task
        self.bay = None
        self._bay_target = None
        self.state = EXECUTING
        self.eco = False
        self.phase = ''
        self._idle_time = 0.0
        self._eta0 = self.eta()
        # Hidden drain of this mission; nobody knows it in advance. A fresh factor every mission
        # (no draw when noise is off, so the random stream is unchanged), then the stress tests.
        c = self.cfg
        self.mission_drain = max(0.5, self._rng.gauss(1.0, c.drain_noise)) if c.drain_noise > 0 else 1.0
        if c.drain_spike_prob > 0 and self._rng.random() < c.drain_spike_prob:
            self.mission_drain *= 1.0 + c.drain_spike_size
        if c.drain_common_amp > 0:
            self.mission_drain *= 1.0 + c.drain_common_amp * math.sin(2.0 * math.pi * self._clock / c.drain_common_period)
        if c.drain_aging > 0:
            self.drain_factor *= 1.0 + c.drain_aging
        return []

    def step(self, dt: float, neighbors: Sequence[Point] = (), dead: Sequence[Point] = ()) -> List[RobotEvent]:
        """Advance dt simulated seconds. `neighbors` are the (estimated) current
        positions of every other robot; they are avoided while moving. `dead` are those
        of them that are out of action: their aisles are closed."""
        self._clock += dt
        self.nav_goal = None                    # requested again below if we still want to go somewhere
        events: List[RobotEvent] = []
        self.vx = self.vy = 0.0
        parking = self.state == IDLE and not self._at_charger()
        if self.state not in (EXECUTING, CARRYING, RETURNING) and not parking:
            self._last_heading = None
            self._trail.clear()
        if self.state == DEAD:
            return events
        if self.battery <= 0 and self.state != CHARGING:   # on a charger is not stranded
            return self._die(events)

        stalled = self._watch_for_jams(dt, neighbors)
        self.energy.layout.set_blocked([*dead, *self._jams])
        if stalled and self.external and self._nav_last is not None:
            # Nav2 retries its recoveries forever in a gridlock and never fails the goal:
            # count the stall as a failure and have the backend resend it around the jam.
            self.nav_restart = True
            events.extend(self.nav_failed(self._nav_last))
        if self.state in (EXECUTING, WORKING, CARRYING):
            t = self.task
            if self._cut_off():
                self._release('aisle_closed', events)
                self.state, self._idle_time = IDLE, 0.0
            elif self._must_abort():
                self._release('low_battery', events)
                self._start_return()
            elif self.state == EXECUTING:
                if self._goto(t.x, t.y, dt, neighbors):
                    self.state = WORKING
                    self.phase = 'load' if t.drop else 'work'
                    self.work_left = self._stage_time()
            elif self.state == CARRYING:
                if self._goto(t.dx, t.dy, dt, neighbors):
                    self.state = WORKING
                    self.phase = 'unload'
                    self.work_left = self._stage_time()
            else:
                self._work(dt, events)

        if self.state == RETURNING:
            if self._seek_bay(dt, neighbors):
                self.state = CHARGING
                self.eco = False

        elif self.state == CHARGING:
            self._charge(dt)
            if self.battery >= self.cfg.resume_charge:
                self.state = IDLE

        elif self.state == IDLE:
            if self._at_charger():
                if distance(self.x, self.y, *self.bay) > self.dock_tol:   # settle into the bay
                    self._move(self.bay[0], self.bay[1], dt, neighbors)
                self._charge(dt)
                self._yield_bay(dt, neighbors)
            elif self.battery < self.cfg.low_battery_return:
                self._start_return()
            else:
                # Nobody is giving us work at this charge level: top up instead of waiting.
                self._idle_time += dt
                if (self._idle_time >= self.cfg.idle_charge_after
                        and self.battery < self.cfg.resume_charge):
                    self._start_return()
                else:
                    # Never stand in a walkway: park in a free bay. Still IDLE, so the
                    # allocator can hand out work on the way.
                    self._seek_bay(dt, neighbors)

        if self.battery <= 0 and self.state != CHARGING:
            self._die(events)
        return events

    # -- internals ------------------------------------------------------

    def _at_charger(self) -> bool:
        return self.bay is not None and distance(self.x, self.y, *self.bay) <= self.arrive_tol

    def _start_return(self) -> None:
        self._idle_time = 0.0
        self._retarget = 0.0                    # pick a free bay on the next step
        self.state = RETURNING

    def _target(self) -> Optional[Point]:
        """Where we are driving to right now."""
        if self.state == EXECUTING:
            return self.task.x, self.task.y
        if self.state == CARRYING:
            return self.task.drop
        if self.state == RETURNING or (self.state == IDLE and not self._at_charger()):
            return self._bay_target
        return None

    def _cut_off(self) -> bool:
        """The task can't be finished: it leads into a closed aisle."""
        t, layout, here = self.task, self.energy.layout, (self.x, self.y)
        if self.state == EXECUTING:
            return not layout.reachable(here, (t.x, t.y)) or (t.drop is not None and layout.is_closed(t.drop))
        return self.state == CARRYING and not layout.reachable(here, t.drop)

    def _watch_for_jams(self, dt: float, neighbors: Sequence[Point]) -> bool:
        """Failsafe for anything that stops us without being a known dead robot: after a
        while without getting closer, avoid the spot just ahead on our route for a while.
        True when that just happened."""
        self._jams = {p: t - dt for p, t in self._jams.items() if t > dt}
        target = self._target()
        if target is None or (target == self._bay_target and self._taken(target, neighbors)):
            self._progress = (None, 0.0, 0.0)        # not driving, or waiting for a charger
            return False
        goal, best, since = self._progress
        d = self.energy.dist(self.x, self.y, *target)
        if target != goal or d < best - 10.0:
            self._progress = (target, d, 0.0)
        elif since + dt < STUCK_AFTER:
            self._progress = (goal, best, since + dt)
        else:
            ahead = self.energy.layout.point_along((self.x, self.y), target, min(1.0, STUCK_AHEAD / max(d, 1.0)))
            self._jams[ahead] = STUCK_FORGET
            self._progress = (None, 0.0, 0.0)
            return True
        return False

    def _seek_bay(self, dt: float, neighbors: Sequence[Point]) -> bool:
        """Drive to a free charging bay; True once parked in it (then `bay` is set)."""
        for b in list(self._blocked):
            self._blocked[b] -= dt
            if self._blocked[b] <= 0:
                del self._blocked[b]
        self._retarget -= dt
        if self._hold > 0 and self._bay_target is not None:
            self._blocked[self._bay_target] = BAY_AVOID   # walled in: try another bay
            self._retarget = 0.0
        if self._retarget <= 0 or self._bay_target is None:
            self._bay_target = self._free_bay(neighbors)
            self._retarget = RETARGET_EVERY
        tgt = self._bay_target
        if self._taken(tgt, neighbors) and distance(self.x, self.y, *tgt) <= WAIT_RADIUS:
            # Nothing free in reach: hold short of the taken bay (no motion, no energy),
            # keep looking, and its robot gives way once it is charged (_yield_bay).
            self._retarget = min(self._retarget, WAIT_RETARGET)
            return False
        if not self._goto(tgt[0], tgt[1], dt, neighbors, exact=True):
            return False
        self.bay = tgt
        return True

    def _yield_bay(self, dt: float, neighbors: Sequence[Point]) -> None:
        """Parked, charged and idle: free the bay for a robot standing still beside it
        that is not in a bay itself (it is waiting), and park somewhere else."""
        seen, self._seen = self._seen, list(neighbors)
        if self.battery < self.cfg.resume_charge:
            return
        waiting = any(
            distance(*n, *self.bay) <= WAIT_RADIUS + 2.0
            and any(distance(*n, *p) < 0.5 for p in seen)
            and all(distance(*n, *b) > BAY_TAKEN for b in self.energy.layout.bays)
            for n in neighbors)
        self._crowded = self._crowded + dt if waiting else 0.0
        if self._crowded >= YIELD_AFTER:
            self._crowded = 0.0
            self._blocked[self.bay] = BAY_AVOID
            self.bay = self._bay_target = None

    @staticmethod
    def _taken(bay: Point, neighbors: Sequence[Point]) -> bool:
        return any(distance(ox, oy, *bay) < BAY_TAKEN for ox, oy in neighbors)

    def _free_bay(self, neighbors: Sequence[Point]) -> Point:
        """Where to charge or park: the closest free bay (by route) the battery can reach.
        A bay is taken if a robot sits on it; bays we recently failed to get into are
        skipped. We keep our current bay while it stays free: re-picking every second sent
        low robots chasing bays across the floor. If no free bay is in reach we head for the
        nearest taken one and wait."""
        bays = self.energy.layout.bays
        d = {p: self.energy.dist(self.x, self.y, *p) for p in bays}
        per_unit = self.cfg.energy_per_unit * self._expected_drain * self.mission_drain
        limit = (self.battery - REACH_MARGIN) / per_unit if per_unit > 0 else float('inf')

        def ok(p):
            return p not in self._blocked and d[p] <= limit and not self._taken(p, neighbors)
        cur = self._bay_target
        if cur in d and ok(cur):
            return cur
        free = [p for p in bays if ok(p)]
        return min(free or bays, key=d.get)

    def _die(self, events: List[RobotEvent]) -> List[RobotEvent]:
        self.battery = 0.0
        self.state = DEAD
        if self.task is not None:
            self._release('battery_depleted', events)
        return events

    def _release(self, reason: str, events: List[RobotEvent]) -> None:
        """Give the task back. A load we are holding is set down right here."""
        at = (self.x, self.y) if self.carrying else None
        events.append(('released', self.task.id, reason, at))
        self.task = None
        self.phase = ''
        if self.queued is not None:              # can't do the next one either
            events.append(('released', self.queued.id, reason, None))
            self.queued = None

    def _work_time(self) -> float:
        t = self.task
        return t.work_time if t and t.work_time is not None else self.cfg.work_duration

    def _stage_time(self) -> float:
        """A transport splits its work time into loading and unloading."""
        return self._work_time() / (2.0 if self.task and self.task.drop else 1.0)

    def _stage_energy(self) -> float:
        return self.task.work_cost / (2.0 if self.task.drop else 1.0)

    def _charge(self, dt: float) -> None:
        if self.external:
            return                               # the charger charges; the BMS tells us how much
        self.battery = min(self.cfg.battery_max, self.battery + charge_rate(self.cfg, self.battery) * dt)

    # -- external navigation (Nav2) and energy (BMS) ------------------------

    def _request(self, goal: Point, dock: bool) -> bool:
        """Ask the navigation stack to take us to `goal` (docking if it is a charger bay);
        True once it has reported success for this very goal."""
        goal = (goal[0], goal[1])
        if goal != self._nav_last:               # a new goal: an old success doesn't count
            self._nav_last, self._nav_done, self._nav_fails, self._nav_remaining = goal, None, 0, None
        if self._nav_done == goal:
            return True
        self.nav_goal = (goal, dock)
        return False

    def sync_pose(self, x: float, y: float, vx: float = 0.0, vy: float = 0.0) -> None:
        """Where localization says we are (map frame, map units)."""
        self.x, self.y, self.vx, self.vy = x, y, vx, vy

    def nav_succeeded(self, goal: Point) -> None:
        self._nav_done = (goal[0], goal[1])

    def nav_feedback(self, goal: Point, remaining: float) -> None:
        """Path length still to drive to `goal` (map units), e.g. around a closed aisle:
        the abort check uses it instead of the route estimate when it is longer."""
        if (goal[0], goal[1]) == self._nav_last:
            self._nav_remaining = remaining

    def nav_failed(self, goal: Point) -> List[RobotEvent]:
        """Navigation or docking gave up on `goal`. A robot heading for a charger avoids that
        bay for a while and picks another; one on a task gives it back as unreachable after
        NAV_GIVE_UP failures."""
        events: List[RobotEvent] = []
        if (goal[0], goal[1]) != self._nav_last:
            return events                        # about an old goal
        self._nav_fails += 1
        if self.state in (RETURNING, IDLE) and self._nav_last == self._bay_target:
            self._blocked[self._nav_last] = BAY_AVOID
            self._bay_target, self._retarget, self._nav_fails = None, 0.0, 0
        elif self.state in (EXECUTING, CARRYING) and self.task is not None \
                and self._nav_fails >= NAV_GIVE_UP:
            self._nav_fails = 0
            self._release('unreachable', events)
            self.state, self._idle_time = IDLE, 0.0
        return events

    def _spend(self, nominal: float) -> None:
        if self.external:
            return                               # real energy use shows up in the BMS reading
        load = self.cfg.loaded_drain if self.state == CARRYING else 1.0
        self.battery = max(0.0, self.battery - nominal * self.drain_factor * self.mission_drain * load)

    def _goto(self, tx: float, ty: float, dt: float, neighbors: Sequence[Point],
              exact: bool = False) -> bool:
        """Drive to (tx, ty) along the aisles. The route is recomputed from where we are every
        step, so being pushed aside by another robot never leaves us on a stale path."""
        if self.external:
            return self._request((tx, ty), exact)
        if self._arrived(tx, ty, neighbors, exact):
            return True
        wps = self.energy.layout.route((self.x, self.y), (tx, ty))
        skip = max(2.5, 0.5 * self._speed * dt)     # round corners instead of stopping on them
        # Drop waypoints we are on, or already past (no farther from the next one than they
        # are): recomputing the route must never send us back to an approach point.
        while len(wps) > 1 and (distance(self.x, self.y, *wps[0]) <= skip
                                or distance(self.x, self.y, *wps[1]) <= distance(*wps[0], *wps[1])):
            wps = wps[1:]
        self._drive(wps[0][0], wps[0][1], dt, neighbors, (tx, ty))
        return self._arrived(tx, ty, neighbors, exact)

    def _move(self, tx: float, ty: float, dt: float, neighbors: Sequence[Point]) -> bool:
        """Straight to (tx, ty); True once there."""
        if self.external:
            return self._request((tx, ty), (tx, ty) in self.energy.layout.bays)
        if self._arrived(tx, ty, neighbors):
            return True
        self._drive(tx, ty, dt, neighbors, (tx, ty))
        return self._arrived(tx, ty, neighbors)

    def _drive(self, tx: float, ty: float, dt: float, neighbors: Sequence[Point], dest: Point) -> None:
        """Local planner: of 25 candidate headings, take the one that makes the best
        progress toward (tx, ty) without moving closer than the clearance to anyone.
        Sidestepping (and so circumnavigating a parked robot) falls out of this.
        `dest` is the final destination: a robot parked on it may be approached closer."""
        d = distance(self.x, self.y, tx, ty)
        if self._hold > 0:                      # waiting out a jam: no motion, no energy
            self._hold -= dt
            return

        ms, ar = self.min_separation, self.cfg.avoid_radius
        soft = ms * self.cfg.clearance_margin   # comfort margin around other robots
        goal = math.atan2(ty - self.y, tx - self.x)
        step = min(self._speed * dt, d)

        def crowd(nd: float) -> float:          # 0 far away .. 1 at contact
            return min(3.0, max(0.0, (ar - nd) / max(ar - ms, 1.0)))

        near = []
        for ox, oy in neighbors:
            nd0 = math.hypot(self.x - ox, self.y - oy)
            if nd0 >= ar + step:
                continue
            owner = distance(ox, oy, *dest) <= self.arrive_tol   # parked on our goal
            near.append((ox, oy, nd0, owner))

        solid = self.energy.layout.penetration          # racks: never move deeper into one
        rad = self.cfg.robot_radius
        inside = solid(self.x, self.y, rad)
        best = None
        for off in range(0, 181, 15):
            for sign in ((1,) if off in (0, 180) else (-1, 1)):
                deg = off * sign
                ang = goal + math.radians(deg)
                nx_, ny_ = self.x + math.cos(ang) * step, self.y + math.sin(ang) * step
                if solid(nx_, ny_, rad) > inside + 1e-9:
                    continue
                ok, pen = True, 0.0
                for ox, oy, nd0, owner in near:
                    nd = math.hypot(nx_ - ox, ny_ - oy)
                    if nd < (ms if owner else soft) and nd < nd0:
                        ok = False
                        break
                    if not owner:
                        pen += crowd(nd) - crowd(nd0)
                if not ok:
                    continue
                cost = -math.cos(math.radians(deg)) + 2.0 * pen + 0.002 * off \
                    + (0.01 if deg > 0 else 0.0)        # tie-break: keep to the right
                if self._last_heading is not None:      # don't flip-flop between headings
                    cost += 0.8 * (1.0 - math.cos(ang - self._last_heading))
                if best is None or cost < best[0]:
                    best = (cost, nx_, ny_)

        if best is None:                        # boxed in: wait for a gap
            self._last_heading = None
            return
        _, nx_, ny_ = best
        self._last_heading = math.atan2(ny_ - self.y, nx_ - self.x)

        # Stall detection: lots of path, little net progress => dithering in a pocket.
        self._trail.append((self.x, self.y))
        if len(self._trail) > STALL_WINDOW:
            self._trail.pop(0)
        if len(self._trail) == STALL_WINDOW:
            path = sum(distance(*self._trail[i], *self._trail[i + 1]) for i in range(STALL_WINDOW - 1))
            net = distance(*self._trail[0], *self._trail[-1])
            if path > 0 and net < 0.3 * path:
                self._trail.clear()
                self._hold = STALL_HOLD
                self._last_heading = None
                return
        moved = distance(self.x, self.y, nx_, ny_)
        self.vx, self.vy = (nx_ - self.x) / dt, (ny_ - self.y) / dt
        self.x, self.y = nx_, ny_
        self._spend(self.energy.travel(moved) * (self.cfg.eco_drain if self.eco else 1.0))

    def _work(self, dt: float, events: List[RobotEvent]) -> None:
        slice_ = min(dt, self.work_left)
        stage = self._stage_time()
        self._spend(self._stage_energy() * (slice_ / stage if stage > 0 else 1.0))
        self.work_left -= slice_
        if self.work_left <= 1e-9:
            if self.phase == 'load':             # loaded: now carry it to the drop-off
                self.state = CARRYING
                self.phase = ''
                return
            events.append(('completed', self.task.id, '', None))
            self.workload += 1
            self.task = None
            self.phase = ''
            self.state = IDLE
            if self.queued is not None:          # go straight on to the claimed task
                nxt, self.queued = self.queued, None
                events.extend(self.assign(nxt))

    def _must_abort(self) -> bool:
        """Re-evaluate the cost of the *remaining* mission with our own drain. With eco_mode,
        a robot that can't finish at normal speed first tries ECO (slower, less driving
        energy) and gives the task back only if even that would end below the floor."""
        c = self.cfg
        remaining = self._remaining()
        if self.eco:
            work = self._work_energy_left()
            remaining = work + (remaining - work) * c.eco_drain
        if self.battery - remaining * self._expected_drain >= c.safety_floor:
            return False
        if c.eco_mode <= 0 or self.eco or self.external:   # Nav2 sets its own speed: no ECO there
            return True
        work = self._work_energy_left()
        eco = work + (remaining - work) * c.eco_drain
        if self.battery - eco * self._expected_drain < c.safety_floor:
            return True
        self.eco = True                          # stays on until the next task or charger
        return False

    def _work_energy_left(self) -> float:
        """Nominal work (not driving) energy left in the current task."""
        t = self.task
        stage_e = self._stage_energy()
        if self.state == EXECUTING:
            return t.work_cost
        if self.state == CARRYING:
            return stage_e
        stage = self._stage_time()
        left = stage_e * self.work_left / stage if stage > 0 else 0.0
        return left + (stage_e if self.phase == 'load' else 0.0)

    @property
    def _speed(self) -> float:
        return self.cfg.speed * (self.cfg.eco_speed if self.eco else 1.0)

    def _remaining(self, with_return: bool = True) -> float:
        """Nominal energy left in the current task (optionally plus the trip home)."""
        t, e = self.task, self.energy
        end = t.drop or (t.x, t.y)
        stage_e = self._stage_energy()
        if self.state == EXECUTING:
            remaining = e.mission_energy(self.x, self.y, t.x, t.y, t.work_cost, t.drop)
        elif self.state == CARRYING:
            remaining = (e.travel(e.dist(self.x, self.y, *end)) * self.cfg.loaded_drain
                         + stage_e + e.return_energy(*end))
        else:
            stage = self._stage_time()
            left = stage_e * self.work_left / stage if stage > 0 else 0.0
            if self.phase == 'load':
                remaining = (left + stage_e + e.carry_energy(t.x, t.y, t.drop)
                             + e.return_energy(*end))
            else:
                remaining = left + e.return_energy(*end)
        if self.external and self._nav_remaining is not None and self.state in (EXECUTING, CARRYING):
            leg_end = (t.x, t.y) if self.state == EXECUTING else end   # the leg being driven now
            extra = max(0.0, self._nav_remaining - e.dist(self.x, self.y, *leg_end))
            remaining += e.travel(extra) * (self.cfg.loaded_drain if self.state == CARRYING else 1.0)
        return remaining if with_return else remaining - e.return_energy(*end)
