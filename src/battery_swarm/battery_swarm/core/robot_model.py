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
from typing import List, Optional, Sequence, Tuple

from .config import SwarmConfig
from .energy import BAYS_PER_BASE, GOLDEN_ANGLE, EnergyModel, Point, bay_point, distance
from .tasks import EDGE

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

STALL_WINDOW = 12   # recent moves examined for dithering
STALL_HOLD = 4.0    # simulated seconds to wait before trying again
PARK_R = 80.0       # limited chargers: queue/parking ring around a base, outside the inner chargers
CHARGER_ZONE = 50.0 # ...and nobody waits closer than this to a base centre (the chargers are inside)
NAV_GIVE_UP = 3     # external navigation: failures on a task point before giving the task back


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
                 bases: Sequence[Point], drain_factor: float = 1.0,
                 rng: Optional[random.Random] = None):
        self.id = robot_id
        self.x = x
        self.y = y
        self.cfg = cfg
        self.energy = EnergyModel(cfg, bases)
        self.drain_factor = drain_factor  # real drain / nominal estimate
        # Per-mission variation (payload, floor, temperature) that nobody knows in
        # advance: drawn when a task is accepted, it lasts until the next assignment.
        self._rng = rng or random.Random(robot_id)
        self.mission_drain = 1.0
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
        self._base_target: Optional[Point] = None
        own, d_own = self.energy.nearest_base(x, y, robot_id)
        self.bay: Optional[Point] = own if d_own <= self.arrive_tol else None  # bay we are parked in
        self._retarget = 0.0                        # seconds until we re-pick a free bay
        self._blocked: dict = {}                    # bay -> seconds we avoid it (couldn't get in)
        k = int(cfg.bays_per_base)                  # limited chargers: the k innermost bays per base
        self._chargers = [bay_point(b, i) for b in self.energy.bases for i in range(1, k + 1)] if k > 0 else None
        self._park: Optional[Point] = None          # charged idle robot leaving a charger
        self._charged = False
        self._clock = 0.0
        self._idle_time = 0.0                       # idle away from base, unassigned
        self.phase = ''                             # WORKING: 'work', 'load' or 'unload'
        self.queued: Optional[TaskSpec] = None      # next task, claimed while busy
        self._eta0 = 0.0
        # External navigation (Gazebo + Nav2): _move() only requests `nav_goal`; the pose
        # comes from sync_pose() and arrival from nav_succeeded().
        self.external_nav = False
        self.nav_goal: Optional[Point] = None
        self._nav_last: Optional[Point] = None
        self._nav_done: Optional[Point] = None
        self._nav_fails = 0                         # consecutive Nav2 failures on the current goal
        self._nav_remaining: Optional[float] = None # Nav2's path length left to the current goal (units)
        self._pose_known = False                    # first sync_pose snaps (no energy charged)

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

    def _arrived(self, tx: float, ty: float, neighbors: Sequence[Point]) -> bool:
        d = distance(self.x, self.y, tx, ty)
        if d <= self.dock_tol:
            return True
        if d <= self.arrive_tol:                 # spot occupied: settle beside it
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
        v = self.cfg.speed
        stage = self._stage_time()
        carry = distance(t.x, t.y, *t.drop) / v if t.drop else 0.0
        if self.state == EXECUTING:
            return distance(self.x, self.y, t.x, t.y) / v + self._work_time() + carry
        if self.state == CARRYING:
            return distance(self.x, self.y, *t.drop) / v + stage
        if self.state == WORKING and self.phase == 'load':
            return self.work_left + carry + stage
        return self.work_left

    def set_battery(self, value: float) -> None:
        self.battery = max(0.0, min(self.cfg.battery_max, value))
        if self.state == DEAD and self.battery > 0:
            self.state = IDLE

    def assign(self, task: TaskSpec) -> List[RobotEvent]:
        """Take a task, unless this robot's own estimate says it can't finish it.
        While busy, a robot may hold one task to start next (`queue_ahead`): it then
        checks it can afford the rest of its current task *and* the next one."""
        if self.state in (EXECUTING, WORKING, CARRYING) and self.cfg.queue_ahead > 0 \
                and self.queued is None and self.task is not None:
            end = self.task.drop or (self.task.x, self.task.y)
            need = (self._remaining(with_return=False)
                    + self.energy.mission_energy(end[0], end[1], task.x, task.y, task.work_cost,
                                                 self.id, task.drop)) * self._expected_drain
            if self.battery - need < self.cfg.safety_floor:
                return [('released', task.id, 'insufficient_battery', None)]
            self.queued = task
            return []
        if self.state != IDLE:
            return [('released', task.id, 'busy', None)]
        need = (self.energy.mission_energy(self.x, self.y, task.x, task.y, task.work_cost,
                                           self.id, task.drop)) * self._expected_drain
        if self.battery - need < self.cfg.safety_floor:
            return [('released', task.id, 'insufficient_battery', None)]
        self.task = task
        self.bay = None
        self._park = None                         # a task replaces any pending move to a parking spot
        self.state = EXECUTING
        self.phase = ''
        self._idle_time = 0.0
        self._eta0 = self.eta()
        # fresh factor every mission (no draw when noise is off, so the random stream is unchanged)
        self.mission_drain = max(0.5, self._rng.gauss(1.0, self.cfg.drain_noise)) if self.cfg.drain_noise > 0 else 1.0
        if self.cfg.drain_spike_prob > 0 and self._rng.random() < self.cfg.drain_spike_prob:
            self.mission_drain *= 1.0 + self.cfg.drain_spike_size   # rare heavy mission (slippery floor...)
        if self.cfg.drain_common_amp > 0:                           # fleet-wide, same for every robot now
            self.mission_drain *= 1.0 + self.cfg.drain_common_amp * math.sin(
                2.0 * math.pi * self._clock / self.cfg.drain_common_period)
        if self.cfg.drain_aging > 0:
            self.drain_factor *= 1.0 + self.cfg.drain_aging         # battery wear
        return []

    def step(self, dt: float, neighbors: Sequence[Point] = ()) -> List[RobotEvent]:
        """Advance dt simulated seconds. `neighbors` are the (estimated) current
        positions of every other robot; they are avoided while moving."""
        events: List[RobotEvent] = []
        self._clock += dt                       # simulated time (for the fleet-wide drain factor)
        self._charged = False                   # set by _charge(): no standby drain on a charger
        self.nav_goal = None                    # set again below if we still want to go somewhere
        if not self.external_nav:
            self.vx = self.vy = 0.0
        if self.state not in (EXECUTING, CARRYING, RETURNING):
            self._last_heading = None
            self._trail.clear()
        if self.state == DEAD:
            return events
        if self.battery <= 0 and self.state != CHARGING:   # on a charger is not stranded
            return self._die(events)

        if self.state in (EXECUTING, WORKING, CARRYING):
            t = self.task
            if self._must_abort():
                self._release('low_battery', events)
                self._start_return()
            elif self.state == EXECUTING:
                if self._move(t.x, t.y, dt, neighbors):
                    self.state = WORKING
                    self.phase = 'load' if t.drop else 'work'
                    self.work_left = self._stage_time()
            elif self.state == CARRYING:
                if self._move(t.dx, t.dy, dt, neighbors):
                    self.state = WORKING
                    self.phase = 'unload'
                    self.work_left = self._stage_time()
            else:
                self._work(dt, events)

        if self.state == RETURNING:
            for b in list(self._blocked):
                self._blocked[b] -= dt
                if self._blocked[b] <= 0:
                    del self._blocked[b]
            self._retarget -= dt
            if self._hold > 0 and self._base_target is not None:
                self._blocked[self._base_target] = 8.0    # walled in: try another bay
                self._retarget = 0.0
            if self._retarget <= 0:
                keep = (self.external_nav and self._base_target is not None
                        and self._base_target not in self._blocked
                        and not any(distance(ox, oy, *self._base_target) < 12.0 for ox, oy in neighbors))
                if not keep:                    # Nav2: don't flip between near-equal bays every second
                    new = self._free_bay(neighbors)
                    if self._base_target is None and new is not None:
                        self._trail.clear()     # leaving the queue: waiting there was not dithering
                    self._base_target = new
                self._retarget = 1.0
            target = self._base_target or self._queue_spot()   # no free charger: wait near the base
            if self._move(target[0], target[1], dt, neighbors) and self._base_target is not None:
                self.state = CHARGING
                self.bay = self._base_target

        elif self.state == CHARGING:
            self._charge(dt)
            if self.battery >= self.cfg.resume_charge:
                self.state = IDLE

        elif self.state == IDLE:
            if self._park is not None and self.battery >= self.cfg.low_battery_return:   # leaving a charger free
                if self._move(self._park[0], self._park[1], dt, neighbors):
                    self._park = None
            elif self._at_base() and self._is_charger(self.bay):
                if self.cfg.bays_per_base > 0 and self.battery >= self.cfg.resume_charge:
                    self.bay, self._park = None, self._park_point()
                    return events
                if distance(self.x, self.y, *self.bay) > self.dock_tol:   # settle into the bay
                    self._move(self.bay[0], self.bay[1], dt, neighbors)
                self._charge(dt)
            elif self._at_base():
                pass                                    # parked on a bay that has no charger
                if distance(self.x, self.y, *self.bay) > self.dock_tol:   # settle into the bay
                    self._move(self.bay[0], self.bay[1], dt, neighbors)
                self._charge(dt)
            elif self.battery < self.cfg.low_battery_return:
                self._start_return()
            else:
                # Nobody is giving us work at this charge level: top up instead of waiting.
                self._idle_time += dt
                if (self._idle_time >= self.cfg.idle_charge_after
                        and self.battery < self.cfg.resume_charge):
                    self._start_return()

        if self.cfg.idle_drain > 0 and not self._charged and (
                self.state == IDLE or (self.state == RETURNING and self._base_target is None)):
            self.battery = max(0.0, self.battery - self.cfg.idle_drain * dt)   # standby while waiting
        if self.battery <= 0 and self.state not in (CHARGING,):
            self._die(events)
        return events

    # -- internals ------------------------------------------------------

    def _at_base(self) -> bool:
        return self.bay is not None and distance(self.x, self.y, *self.bay) <= self.arrive_tol

    def _start_return(self) -> None:
        self._idle_time = 0.0
        self._base_target, _ = self.energy.nearest_base(self.x, self.y, self.id)
        self._retarget = 0.0                    # pick a free bay on the next step
        self.state = RETURNING

    def _free_bay(self, neighbors: Sequence[Point]) -> Optional[Point]:
        """Any free bay will do, like a real fleet's chargers: the free bay at the
        nearest base that is closest to us. A bay is taken if a robot sits on it;
        with limited chargers, the nearest free charger at any base, or None (queue).
        bays we recently failed to get into are skipped. Inner bays walled in by
        robots charging around them are thereby avoided."""
        if self._chargers is not None:
            base = self.energy.nearest_base(self.x, self.y)[0]
            free = [c for c in self._chargers if c not in self._blocked
                    and not any(distance(ox, oy, *c) < 12.0 for ox, oy in neighbors)
                    # another base's charger only if we can still reach it: else queue at ours
                    and (distance(*c, *base) < PARK_R or self.battery - self.energy.travel(
                        distance(self.x, self.y, *c)) * self._expected_drain >= self.cfg.safety_floor)]
            return min(free, key=lambda c: distance(self.x, self.y, *c)) if free else None
        base = min(self.energy.bases, key=lambda b: distance(self.x, self.y, b[0], b[1]))
        best, best_d = None, float('inf')
        for i in range(1, BAYS_PER_BASE + 1):
            p = bay_point(base, i)
            if p in self._blocked or any(distance(ox, oy, *p) < 12.0 for ox, oy in neighbors):
                continue
            d = distance(self.x, self.y, *p)
            if d < best_d:
                best, best_d = p, d
        return best or self.energy.nearest_base(self.x, self.y, self.id)[0]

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
        self._charged = True
        self.battery = min(self.cfg.battery_max, self.battery + self.cfg.charge_rate * dt)

    def _is_charger(self, bay: Optional[Point]) -> bool:
        """Every bay charges unless chargers are limited (`bays_per_base`)."""
        return self._chargers is None or (bay is not None and any(
            distance(*bay, *c) < 1.0 for c in self._chargers))

    def _queue_spot(self) -> Point:
        """Waiting for a charger: stay put if already near the base but clear of the chargers
        (no driving back and forth each time one frees), else go to our spot on the ring.
        Never wait among the chargers: a waiting robot there makes free chargers look taken."""
        if CHARGER_ZONE <= self.energy.nearest_base(self.x, self.y)[1] <= PARK_R + 10.0:
            return self.x, self.y
        return self._park_point()

    def _park_point(self) -> Point:
        """Our spot on the rim of the nearest pad: to queue for a charger or wait charged."""
        bx, by = self.energy.nearest_base(self.x, self.y)[0]
        a, m = self.id * GOLDEN_ANGLE, EDGE
        return (min(self.cfg.map_width - m, max(m, bx + PARK_R * math.cos(a))),     # stay inside the walls
                min(self.cfg.map_height - m, max(m, by + PARK_R * math.sin(a))))

    def nav_feedback(self, goal: Point, remaining: float) -> None:
        """External navigation: path length (map units) still to drive to `goal`, e.g. around
        a shelf. The abort check uses it instead of the straight line when it is longer."""
        if (goal[0], goal[1]) == self._nav_last:
            self._nav_remaining = remaining

    def nav_succeeded(self, goal: Point) -> None:
        """External navigation reached `goal`."""
        self._nav_done = (goal[0], goal[1])

    def sync_pose(self, x: float, y: float, vx: float = 0.0, vy: float = 0.0) -> None:
        """External navigation: take the real pose, and pay for the distance actually
        driven (detours, turns and being nudged included) while under way."""
        moved = distance(self.x, self.y, x, y)
        if self._pose_known and self.state in (EXECUTING, CARRYING, RETURNING, IDLE):
            self._spend(self.energy.travel(moved))
        self._pose_known = True                 # first pose (e.g. a restarted node) is a snap, not a drive
        self.x, self.y, self.vx, self.vy = x, y, vx, vy

    def nav_failed(self, goal: Point) -> List[RobotEvent]:
        """External navigation gave up on `goal` (no path, blocked). A returning robot
        avoids that bay for a while and picks another; a robot on a task gives it back
        as unreachable after NAV_GIVE_UP failures (e.g. a point inside a shelf)."""
        events: List[RobotEvent] = []
        if (goal[0], goal[1]) != self._nav_last:
            return events                       # about an old goal
        self._nav_fails += 1
        if self.state == RETURNING:
            self._blocked[self._nav_last] = 8.0
            self._retarget, self._nav_fails = 0.0, 0
        elif self.state in (EXECUTING, CARRYING) and self.task is not None \
                and self._nav_fails >= NAV_GIVE_UP:
            self._nav_fails = 0
            self._release('unreachable', events)
            self.state = IDLE
        return events

    def _spend(self, nominal: float) -> None:
        load = self.cfg.loaded_drain if self.state == CARRYING else 1.0
        self.battery = max(0.0, self.battery - nominal * self.drain_factor * self.mission_drain * load)

    def _move(self, tx: float, ty: float, dt: float, neighbors: Sequence[Point]) -> bool:
        """Local planner: of 25 candidate headings, take the one that makes the best
        progress toward (tx, ty) without moving closer than the clearance to anyone.
        Sidestepping (and so circumnavigating a parked robot) falls out of this.
        With external navigation it only requests the goal; Nav2 drives and says when it's there."""
        if self.external_nav:
            goal = (tx, ty)
            if goal != self._nav_last:          # a new goal: an old success doesn't count
                self._nav_last, self._nav_done, self._nav_fails, self._nav_remaining = goal, None, 0, None
            if self._nav_done == goal:
                return True                     # there: nothing to request
            self.nav_goal = goal
            return False
        d = distance(self.x, self.y, tx, ty)
        if self._arrived(tx, ty, neighbors):
            return True
        if self._hold > 0:                      # waiting out a jam: no motion, no energy
            self._hold -= dt
            return False

        ms, ar = self.min_separation, self.cfg.avoid_radius
        soft = ms * self.cfg.clearance_margin   # comfort margin around other robots
        goal = math.atan2(ty - self.y, tx - self.x)
        step = min(self.cfg.speed * dt, d)

        def crowd(nd: float) -> float:          # 0 far away .. 1 at contact
            return min(3.0, max(0.0, (ar - nd) / max(ar - ms, 1.0)))

        near = []
        for ox, oy in neighbors:
            nd0 = math.hypot(self.x - ox, self.y - oy)
            if nd0 >= ar + step:
                continue
            owner = distance(ox, oy, tx, ty) <= self.arrive_tol   # parked on our goal
            near.append((ox, oy, nd0, owner))

        best = None
        for off in range(0, 181, 15):
            for sign in ((1,) if off in (0, 180) else (-1, 1)):
                deg = off * sign
                ang = goal + math.radians(deg)
                nx_, ny_ = self.x + math.cos(ang) * step, self.y + math.sin(ang) * step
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
            return False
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
                return False
        moved = distance(self.x, self.y, nx_, ny_)
        self.vx, self.vy = (nx_ - self.x) / dt, (ny_ - self.y) / dt
        self.x, self.y = nx_, ny_
        self._spend(self.energy.travel(moved))
        return self._arrived(tx, ty, neighbors)

    def _work(self, dt: float, events: List[RobotEvent]) -> None:
        slice_ = min(dt, self.work_left)
        self._spend(self._stage_energy() * slice_ / self._stage_time())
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
        """Re-evaluate the cost of the *remaining* mission with our own drain."""
        return self.battery - self._remaining() * self._expected_drain < self.cfg.safety_floor

    def _remaining(self, with_return: bool = True) -> float:
        """Nominal energy left in the current task (optionally plus the trip home)."""
        t, e = self.task, self.energy
        end = t.drop or (t.x, t.y)
        stage_e = self._stage_energy()
        if self.state == EXECUTING:
            remaining = e.mission_energy(self.x, self.y, t.x, t.y, t.work_cost, self.id, t.drop)
        elif self.state == CARRYING:
            remaining = (e.travel(distance(self.x, self.y, *end)) * self.cfg.loaded_drain
                         + stage_e + e.return_energy(*end, self.id))
        else:
            left = stage_e * self.work_left / self._stage_time()
            if self.phase == 'load':
                remaining = (left + stage_e + e.carry_energy(t.x, t.y, t.drop)
                             + e.return_energy(*end, self.id))
            else:
                remaining = left + e.return_energy(*end, self.id)
        if self.external_nav and self._nav_remaining is not None and self.state in (EXECUTING, CARRYING):
            leg_end = (t.x, t.y) if self.state == EXECUTING else end   # the leg Nav2 is driving now
            extra = max(0.0, self._nav_remaining - distance(self.x, self.y, *leg_end))
            remaining += e.travel(extra) * (self.cfg.loaded_drain if self.state == CARRYING else 1.0)
        return remaining if with_return else remaining - e.return_energy(*end, self.id)
