import math
import random

from battery_swarm.core.allocator import Allocator, ASSIGNED, COMPLETED, DrainBelief, INFEASIBLE, LOST_AFTER, PENDING
from battery_swarm.core import layout as WL
from battery_swarm.core.broadcast import Broadcaster
from battery_swarm.core.config import SwarmConfig
from battery_swarm.core.energy import EnergyModel
from battery_swarm.core.robot_model import (
    RobotModel, RobotView, TaskSpec, IDLE, EXECUTING, WORKING, CARRYING, RETURNING, CHARGING, DEAD)
from battery_swarm.core.tasks import KINDS, PICK, TRANSPORT, SCAN, RESTOCK


def spec_of(t):
    """What the allocator sends a robot (mirrors the TaskAssignment message)."""
    return TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time)

CFG = SwarmConfig()
W = WL.Warehouse()


def run(robot, seconds, dt=0.1):
    events = []
    for _ in range(int(seconds / dt)):
        events += robot.step(dt)
    return events


# --- energy --------------------------------------------------------------

def test_mission_energy_includes_return_trip():
    em = EnergyModel(CFG)
    # along the middle cross-aisle: 200 to the task, then back to the charger at (335, 254)
    need = em.mission_energy(100, 300, 300, 300, work_cost=4.0)
    assert abs(need - (200 * 0.03 + 4.0 + math.hypot(35, 46) * 0.03)) < 1e-9


def test_unserviceable_task_detected():
    em = EnergyModel(CFG)
    assert em.is_serviceable(300, 300, 5.0)
    assert not em.is_serviceable(300, 300, 90.0)  # work alone blows the budget


# --- single robot --------------------------------------------------------

def test_robot_completes_affordable_task():
    r = RobotModel(1, 100, 300, CFG)
    assert r.assign(TaskSpec(1, 200, 300, 4.0)) == []
    ev = run(r, 20)
    assert ('completed', 1, '', None) in ev
    assert r.workload == 1 and r.state in (IDLE, RETURNING)


def test_robot_refuses_task_it_cannot_afford():
    r = RobotModel(1, 100, 300, CFG)
    r.set_battery(8.0)
    ev = r.assign(TaskSpec(1, 400, 300, 4.0))
    assert ev == [('released', 1, 'insufficient_battery', None)]
    assert r.state == IDLE and r.task is None


def test_robot_aborts_midway_and_returns_to_charge():
    r = RobotModel(1, 100, 300, CFG)
    r.assign(TaskSpec(7, 400, 100, 4.0))
    run(r, 2)
    r.set_battery(6.0)               # battery suddenly low mid-task
    ev = r.step(0.1)
    assert ev == [('released', 7, 'low_battery', None)]
    assert r.state == RETURNING
    run(r, 30)
    assert r.state in (CHARGING, IDLE)
    assert r.battery > 6.0


def test_robot_recharges_and_rejoins_pool():
    r = RobotModel(1, 100, 300, CFG)
    r.set_battery(10.0)
    r.state = CHARGING
    run(r, 20)
    assert r.state == IDLE and r.battery >= CFG.resume_charge


def test_idle_low_battery_robot_heads_home():
    r = RobotModel(1, 300, 200, CFG)
    r.set_battery(30.0)
    r.step(0.1)
    assert r.state == RETURNING


def test_stranded_robot_dies():
    r = RobotModel(1, 300, 200, CFG)
    r.set_battery(0.2)
    r.state = RETURNING
    run(r, 5)
    assert r.state == DEAD


# --- allocator -----------------------------------------------------------

def _alloc_with(robots):
    a = Allocator(CFG)
    for rv in robots:
        a.update_robot(rv)
    return a


def test_low_battery_robot_is_skipped_for_farther_charged_one():
    near = RobotModel(1, 110, 300, CFG); near.set_battery(25.0)
    far = RobotModel(2, 500, 300, CFG)
    a = _alloc_with([near.view(), far.view()])
    a.add_task(300, 300, 1, 4.0)
    assignments, _ = a.plan()
    assert [x.robot_id for x in assignments] == [2]


def test_task_deferred_when_nobody_has_battery():
    a = _alloc_with([RobotModel(1, 100, 300, CFG).view()])
    a.robots[1].battery = 22.0
    t = a.add_task(300, 300, 1, 4.0)
    assignments, events = a.plan()
    assert assignments == [] and t.status == PENDING and t.deferred
    assert events[0][0] == 'deferred'


def test_unserviceable_task_marked_infeasible():
    a = _alloc_with([RobotModel(1, 100, 300, CFG).view()])
    t = a.add_task(300, 300, 1, 95.0)
    a.plan()
    assert t.status == INFEASIBLE


def test_released_task_is_reassigned_to_other_robot():
    r1 = RobotModel(1, 100, 300, CFG)
    r2 = RobotModel(2, 500, 300, CFG)
    a = _alloc_with([r1.view(), r2.view()])
    t = a.add_task(150, 300, 1, 4.0)
    first, _ = a.plan()
    assert first[0].robot_id == 1
    a.on_released(1, t.id)
    assert t.status == PENDING and a.handoff_count == 1
    second, _ = a.plan()
    assert second[0].robot_id == 2 and t.status == ASSIGNED


def test_robot_that_refused_is_not_offered_same_task_again():
    r1 = RobotModel(1, 100, 300, CFG, drain_factor=4.0)
    r1.set_battery(60.0)
    a = _alloc_with([r1.view()])
    t = a.add_task(400, 300, 1, 4.0)
    for _ in range(5):
        for asg in a.plan()[0]:
            for _k, tid, _r, _at in r1.assign(TaskSpec(t.id, t.x, t.y, t.work_cost)):
                a.on_released(1, tid, r1.battery)
        a.update_robot(r1.view())
    assert a.handoff_count == 1          # not a refuse/re-offer loop
    r1.set_battery(100.0)                # fully charged: eligible again
    a.update_robot(r1.view())
    assert a.plan()[0][0].robot_id == 1


# --- headless swarm ------------------------------------------------------

def simulate(n_robots=18, seconds=400, seed=3, dt=0.1, cfg=None, on_step=None):
    CFG = cfg or globals()['CFG']
    rng = random.Random(seed)
    robots = {}
    alloc = Allocator(CFG)
    layout = alloc.energy.layout
    for i in range(1, n_robots + 1):
        bx, by = layout.start_bay(i - 1)
        robots[i] = RobotModel(i, bx, by, CFG,
                               drain_factor=1 + rng.uniform(0, CFG.drain_variance))
    stats = {'released': 0, 'completed': 0, 'dead': 0, 'min_gap': float('inf')}
    for step in range(int(seconds / dt)):
        if step % 5 == 0 and rng.random() < 0.6:
            alloc.add_task(**layout.random_task(rng))
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            for kind, tid, _, at in robots[a.robot_id].assign(spec_of(a.task)):
                alloc.on_released(a.robot_id, tid, robots[a.robot_id].battery, at); stats['released'] += 1
        dead = [(o.x, o.y) for o in robots.values() if o.state == DEAD]
        for r in robots.values():
            others = [(o.x, o.y) for o in robots.values() if o is not r]
            for kind, tid, reason, at in r.step(dt, others, dead):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid); stats['completed'] += 1
                else:
                    alloc.on_released(r.id, tid, r.battery, at); stats['released'] += 1
        if on_step:
            on_step(robots)
        if step % 5 == 0:
            rs = list(robots.values())
            for i in range(len(rs)):
                for j in range(i + 1, len(rs)):
                    stats['min_gap'] = min(stats['min_gap'], math.hypot(rs[i].x - rs[j].x, rs[i].y - rs[j].y))
    stats['dead'] = sum(r.state == DEAD for r in robots.values())
    return stats, alloc


def test_swarm_of_18_completes_work_without_losing_robots():
    stats, alloc = simulate()
    assert stats['completed'] > 50
    assert stats['dead'] == 0
    done = [t for t in alloc.tasks.values() if t.status == COMPLETED]
    assert len(done) == stats['completed']


def test_low_battery_handoff_happens_and_task_still_gets_done():
    # Handoff mechanism under the original conditions: legacy fixed-reserve gate (optimistic
    # enough that robots really do give tasks back), no mission noise, no idle top-up.
    harsh = SwarmConfig(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5,
                        risk_epsilon=0.0, drain_noise=0.0, idle_charge_after=1e9)
    stats, alloc = simulate(seed=1, seconds=300, cfg=harsh)
    handed_off_and_done = [t for t in alloc.tasks.values()
                           if t.handoffs > 0 and t.status == COMPLETED]
    assert alloc.handoff_count > 0
    assert handed_off_and_done, 'a task given back by one robot was finished by another'
    assert stats['dead'] == 0


# --- collision avoidance ---------------------------------------------------

def test_bays_are_far_enough_apart():
    pts = W.bays
    gap = min(math.dist(pts[i], pts[j]) for i in range(len(pts)) for j in range(i + 1, len(pts)))
    assert gap >= 2 * CFG.robot_radius + 8


def _two_robot_crossing(start_a, goal_a, start_b, goal_b, seconds=40):
    a = RobotModel(1, *start_a, CFG); b = RobotModel(2, *start_b, CFG)
    a.task = TaskSpec(1, *goal_a, 1.0); a.state = EXECUTING
    b.task = TaskSpec(2, *goal_b, 1.0); b.state = EXECUTING
    gap = float('inf')
    for _ in range(int(seconds / 0.1)):
        a.step(0.1, [(b.x, b.y)]); b.step(0.1, [(a.x, a.y)])
        gap = min(gap, math.hypot(a.x - b.x, a.y - b.y))
    return a, b, gap


def test_head_on_robots_pass_each_other_without_overlap():
    a, b, gap = _two_robot_crossing((100, 300), (700, 300), (700, 300), (100, 300))
    assert gap >= 2 * CFG.robot_radius - 1e-6
    assert a.workload == 1 and b.workload == 1      # both still finished

def test_crossing_paths_do_not_overlap():
    _, _, gap = _two_robot_crossing((100, 270), (700, 330), (100, 330), (700, 270))
    assert gap >= 2 * CFG.robot_radius - 1e-6


def test_task_on_top_of_parked_robot_is_still_reachable():
    parked = RobotModel(2, 400, 300, CFG)
    r = RobotModel(1, 100, 300, CFG)
    r.assign(TaskSpec(1, 400, 300, 3.0))
    for _ in range(600):
        r.step(0.1, [(parked.x, parked.y)])
    assert r.workload == 1


def test_swarm_never_overlaps():
    stats, _ = simulate(seconds=300, seed=2)
    assert stats['min_gap'] >= 2 * CFG.robot_radius - 1e-6


# --- exact positions ---------------------------------------------------------

def test_robot_works_exactly_on_the_task_point_when_unobstructed():
    r = RobotModel(1, *W.bays[-1], CFG, drain_factor=1.0)
    r.assign(TaskSpec(1, 400.0, 100.0, 5.0, 3))
    for _ in range(3000):
        r.step(0.1, [])
        if r.state == WORKING:
            break
    assert r.state == WORKING
    assert math.hypot(r.x - 400.0, r.y - 100.0) <= 2.0


def test_charging_robot_sits_exactly_in_a_bay():
    r = RobotModel(7, 500.0, 120.0, CFG, drain_factor=1.0)
    r.battery = 20.0
    for _ in range(4000):
        r.step(0.1, [])
        if r.state == CHARGING:
            break
    bays = W.bays
    assert r.state == CHARGING
    assert min(math.hypot(r.x - bx, r.y - by) for bx, by in bays) <= 2.0


# --- chance-constrained eligibility ------------------------------------------

def test_chance_margin_grows_with_the_mission():
    em = EnergyModel(CFG)                 # risk_epsilon = 0.01 by default
    legacy = EnergyModel(SwarmConfig(risk_epsilon=0.0))
    # short mission: fixed 20 % reserve refuses a 26 % robot, the risk rule accepts it
    assert not legacy.affordable(26.0, 10.0)
    assert em.affordable(26.0, 10.0)
    # long mission: fixed reserve accepts a 75 % robot, the risk rule wants more margin
    assert legacy.affordable(75.0, 50.0)
    assert not em.affordable(75.0, 50.0)


def test_smaller_risk_means_bigger_margin():
    needs = [EnergyModel(SwarmConfig(risk_epsilon=e)).planned_need(20.0)
             for e in (0.2, 0.05, 0.01, 0.001)]
    assert needs == sorted(needs) and needs[0] > 20.0


def test_zero_risk_epsilon_is_the_legacy_fixed_reserve():
    em = EnergyModel(SwarmConfig(risk_epsilon=0.0))
    assert not em.chance_constrained
    assert em.affordable(40.0, 20.0) and not em.affordable(39.9, 20.0)


def test_robot_on_charger_with_empty_battery_charges_instead_of_dying():
    r = RobotModel(1, *W.bays[0], CFG)
    r.state, r.battery = CHARGING, 0.0
    r.step(0.1)
    assert r.state == CHARGING and r.battery > 0


def test_mission_noise_changes_real_drain_but_not_the_plan():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.2), rng=random.Random(5))
    assert r.assign(TaskSpec(1, 200, 300, 4.0)) == []
    assert r.mission_drain != 1.0
    quiet = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0))
    quiet.assign(TaskSpec(1, 200, 300, 4.0))
    assert quiet.mission_drain == 1.0


def test_risk_rule_cuts_handoffs_without_losing_throughput_under_harsh_drain():
    harsh = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)
    fixed = [simulate(seed=s, seconds=300, cfg=SwarmConfig(**harsh, risk_epsilon=0.0)) for s in (1, 2)]
    risky = [simulate(seed=s, seconds=300, cfg=SwarmConfig(**harsh)) for s in (1, 2)]
    ho = lambda runs: sum(a.handoff_count for _, a in runs)
    done = lambda runs: sum(st['completed'] for st, _ in runs)
    assert ho(risky) < ho(fixed) / 3
    assert done(risky) >= done(fixed)


# --- task kinds and transport ------------------------------------------------

def _transport(tid=1, pickup=(300.0, 300.0), drop=(600.0, 300.0), work=4.0):
    return TaskSpec(tid, *pickup, work, 3, TRANSPORT, *drop, KINDS[TRANSPORT].work_time)


def test_transport_mission_energy_includes_loaded_leg_and_return_from_dropoff():
    em = EnergyModel(SwarmConfig(loaded_drain=1.3))
    need = em.mission_energy(100, 300, 300, 300, 4.0, drop=(600, 300))
    # 200 to pickup + 4 work + 300 loaded (x1.3) + drop-off to the charger at (555, 254)
    assert abs(need - (200 * 0.03 + 4.0 + 300 * 0.03 * 1.3 + math.hypot(45, 46) * 0.03)) < 1e-9


def test_transport_goes_load_carry_unload_and_ends_at_dropoff():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0))
    assert r.assign(_transport()) == []
    seen, ev = [], []
    for _ in range(600):
        ev += r.step(0.1)
        if not seen or seen[-1] != (r.state, r.phase):
            seen.append((r.state, r.phase))
        if ev:
            break
    assert ev == [('completed', 1, '', None)]
    assert seen[:4] == [(EXECUTING, ''), (WORKING, 'load'), (CARRYING, ''), (WORKING, 'unload')]
    assert math.hypot(r.x - 600, r.y - 300) <= 2.0 + CFG.speed * 0.1     # (one step on: it is off to park)


def test_carrying_a_load_drains_more_than_driving_empty():
    cfg = SwarmConfig(drain_noise=0.0, loaded_drain=1.5)
    empty, loaded = RobotModel(1, 100, 100, cfg), RobotModel(2, 100, 100, cfg)
    empty.task = TaskSpec(1, 500, 100, 1.0); empty.state = EXECUTING
    loaded.task = _transport(2, (100, 100), (500, 100)); loaded.state = CARRYING
    for _ in range(50):                         # 5 s at 40 units/s: both still driving
        empty.step(0.1); loaded.step(0.1)
    used_e, used_l = 100 - empty.battery, 100 - loaded.battery
    assert abs(used_l / used_e - 1.5) < 1e-6


def test_abort_while_carrying_sets_the_load_down_and_next_robot_carries_on():
    cfg = SwarmConfig(drain_noise=0.0)
    r1 = RobotModel(1, 300, 300, cfg)
    r1.task = _transport(5); r1.state = CARRYING
    for _ in range(30):
        r1.step(0.1)
    r1.set_battery(6.0)
    ev = r1.step(0.1)
    assert len(ev) == 1 and ev[0][:3] == ('released', 5, 'low_battery')
    x, y = ev[0][3]
    assert 300 < x < 600 and abs(y - 300) < 30         # dropped part-way along the route
    a = Allocator(cfg)
    t = a.add_task(300, 300, 3, 4.0, kind=TRANSPORT, drop=(600, 300))
    t.status, t.assigned_to = ASSIGNED, 1
    a.on_released(1, t.id, 6.0, at=(x, y))
    assert (t.x, t.y) == (x, y) and t.relocated == 1 and t.status == PENDING
    r2 = RobotModel(2, 500, 300, cfg)
    a.update_robot(r2.view())
    (asg,), _ = a.plan()
    assert asg.robot_id == 2 and r2.assign(spec_of(t)) == []
    ev = []
    for _ in range(600):
        ev += r2.step(0.1)
        if ev:
            break
    assert ev == [('completed', t.id, '', None)]


def test_task_kinds_tie_robots_up_for_different_times():
    etas = {}
    for k in (PICK, SCAN, RESTOCK):
        r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0))
        r.assign(TaskSpec(1, 300, 300, 2.0, 1, k, work_time=KINDS[k].work_time))
        etas[k] = r.eta()
    assert etas[PICK] < etas[SCAN] < etas[RESTOCK]
    assert abs(etas[RESTOCK] - (200 / CFG.speed + KINDS[RESTOCK].work_time)) < 1e-9


def test_eta_counts_down_and_progress_reaches_one():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0))
    r.assign(_transport())
    first = r.view()
    assert first.progress == 0.0 and first.eta > 0 and first.task_kind == TRANSPORT
    last = first
    for _ in range(80):
        r.step(0.1)
        v = r.view()
        assert v.eta <= last.eta + 1e-6
        last = v
    assert 0 < last.progress < 1 and last.carrying in (True, False)


def test_transport_without_dropoff_is_rejected_and_single_point_ignores_one():
    a = Allocator(CFG)
    try:
        a.add_task(100, 100, 1, 3.0, kind=TRANSPORT)
        raise AssertionError('expected ValueError')
    except ValueError:
        pass
    t = a.add_task(100, 100, 1, 3.0, kind=SCAN, drop=(500, 500))
    assert t.drop is None and t.work_time == KINDS[SCAN].work_time


# --- busy robots claim their next task (finish-time bidding) -------------------

def _busy_robot(cfg, rid=1):
    """Robot rid, nearly done with a pick at (600, 100)."""
    r = RobotModel(rid, 590, 100, cfg)
    assert r.assign(TaskSpec(90, 600, 100, 2.0, 1, PICK, work_time=3.0)) == []
    while r.state != WORKING:
        r.step(0.1)
    return r


def test_nearly_free_robot_next_door_beats_a_far_idle_robot():
    cfg = SwarmConfig(drain_noise=0.0)
    near = _busy_robot(cfg, 1)
    far = RobotModel(2, *W.bays[0], cfg)        # idle at a far charger
    a = Allocator(cfg)
    cur = a.add_task(600, 100, 1, 2.0, kind=PICK); cur.id = 90; a.tasks = {90: cur}
    cur.status, cur.assigned_to = ASSIGNED, 1
    a.update_robot(near.view()); a.update_robot(far.view())
    t = a.add_task(640, 100, 3, 2.0, kind=PICK)
    (asg,), events = a.plan()
    assert asg.robot_id == 1 and t.status == 'Queued' and 'next, after T90' in events[0][3]
    assert near.assign(spec_of(t)) == [] and near.queued.id == t.id
    ev = []
    for _ in range(100):                        # finishes T90, then starts T(t) straight away
        ev += near.step(0.1)
        if near.task and near.task.id == t.id:
            break
    assert ('completed', 90, '', None) in ev and near.state in (EXECUTING, WORKING)
    a.update_robot(near.view())
    assert t.status == ASSIGNED


def test_queue_ahead_off_only_uses_idle_robots():
    cfg = SwarmConfig(drain_noise=0.0, queue_ahead=0.0)
    near = _busy_robot(cfg, 1)
    far = RobotModel(2, *W.bays[0], cfg)
    a = Allocator(cfg)
    cur = a.add_task(600, 100, 1, 2.0); cur.id = 90; a.tasks = {90: cur}; cur.status = ASSIGNED
    a.update_robot(near.view()); a.update_robot(far.view())
    a.add_task(640, 100, 3, 2.0)
    (asg,), _ = a.plan()
    assert asg.robot_id == 2


def test_queued_task_needs_battery_for_both_missions():
    cfg = SwarmConfig(drain_noise=0.0)
    r = _busy_robot(cfg, 1)
    r.set_battery(22.0)                       # enough to finish the current pick, not two more trips
    far_task = TaskSpec(7, 950, 560, 3.0, 2, PICK, work_time=3.0)
    assert r.assign(far_task) == [('released', 7, 'insufficient_battery', None)]
    assert r.queued is None


def test_aborting_current_task_also_releases_the_queued_one():
    cfg = SwarmConfig(drain_noise=0.0)
    r = _busy_robot(cfg, 1)
    assert r.assign(TaskSpec(8, 650, 100, 2.0, 2, PICK, work_time=3.0)) == []
    r.set_battery(5.5)
    ev = r.step(0.1)
    assert [e[:2] for e in ev] == [('released', 90), ('released', 8)]
    assert r.queued is None and r.state == RETURNING


# --- planned relays for transports too long for one robot ---------------------

DEMANDING = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)


def test_overlong_transport_is_split_into_serviceable_relay_legs():
    cfg = SwarmConfig(**DEMANDING)
    a = Allocator(cfg)
    t = a.add_task(100, 560, 3, 3.0, kind=TRANSPORT, drop=(918, 180))
    assert not a.energy.is_serviceable(t.x, t.y, 3.0, t.drop)    # too long for one robot
    _, events = a.plan()
    assert events[0][0] == 'relay' and a.relay_count == 1
    legs = sorted((x for x in a.tasks.values() if x.root == t.id), key=lambda x: x.leg)
    assert len(legs) == t.legs >= 2 and legs[-1].drop == (918, 180)
    for prev, nxt in zip(legs, legs[1:]):
        assert prev.next_leg == nxt.id and prev.drop == (nxt.x, nxt.y)   # load handed on at each relay
        assert nxt.status == 'Blocked'
    for leg in legs:
        assert a.energy.is_serviceable(leg.x, leg.y, leg.work_cost, leg.drop)


def test_relay_legs_unblock_in_order_and_the_job_counts_once():
    a = Allocator(SwarmConfig(**DEMANDING))
    t = a.add_task(100, 560, 3, 3.0, kind=TRANSPORT, drop=(918, 180))
    a.plan()
    legs = sorted((x for x in a.tasks.values() if x.root == t.id), key=lambda x: x.leg)
    for i, leg in enumerate(legs):
        a.on_completed(1, leg.id)
        if i + 1 < len(legs):
            assert legs[i + 1].status == PENDING and a.jobs_completed == 0
    assert a.jobs_completed == 1


def test_relay_split_off_leaves_overlong_transport_infeasible():
    a = Allocator(SwarmConfig(**DEMANDING, relay_split=0.0))
    t = a.add_task(100, 560, 3, 3.0, kind=TRANSPORT, drop=(918, 180))
    _, events = a.plan()
    assert t.status == INFEASIBLE and events[0][0] == 'infeasible'


# --- online drain learning ---------------------------------------------------

def _learning_run(drain, missions=8, seed=0):
    """Run one robot with a known real drain through several missions, letting the
    allocator watch its broadcasts and completions. Returns the allocator."""
    cfg = SwarmConfig(drain_noise=0.0)
    r = RobotModel(1, *W.bays[-1], cfg, drain_factor=drain)
    a = Allocator(cfg)
    rng = random.Random(seed)
    for _ in range(missions):
        a.add_task(rng.uniform(660, 950), rng.uniform(60, 100), 3, 3.0, kind=PICK)
        r.set_battery(100.0)
        a.update_robot(r.view())
        for asg in a.plan()[0]:
            assert r.assign(spec_of(asg.task)) == []
        for _ in range(800):
            a.update_robot(r.view())
            ev = r.step(0.1)
            for kind, tid, *_ in ev:
                if kind == 'completed':
                    a.on_completed(1, tid)
            if ev:
                break
        a.update_robot(r.view())
    return a


def test_allocator_learns_a_hungry_robot_and_an_efficient_one():
    hungry, efficient = _learning_run(1.30).belief(1), _learning_run(1.0).belief(1)
    assert hungry.n == efficient.n == 8
    assert hungry.mean > 1.25 and efficient.mean < 1.10       # moved from the 1.15 prior
    assert hungry.var < 0.3 ** 2 / 12                          # and became more certain


def test_learned_drain_changes_the_gate_per_robot():
    a = _learning_run(1.0)
    mu, sd = a.drain_estimate(1)
    prior = a.energy.planned_need(30.0)
    assert a.energy.planned_need(30.0, mu, sd) < prior         # a known-efficient robot needs less margin


def test_learning_off_uses_the_fleet_prior():
    a = Allocator(SwarmConfig(learn_drain=0.0))
    assert a.drain_estimate(3) == (None, None)


# --- the warehouse floor ------------------------------------------------------



def _samples(poly, step=2.0):
    for p, q in zip(poly, poly[1:]):
        n = max(1, int(math.hypot(q[0] - p[0], q[1] - p[1]) / step))
        for i in range(n + 1):
            yield p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n


def _random_spot(rng, w):
    return w.snap(rng.uniform(0, 1000), rng.uniform(0, 600))


def test_warehouse_routes_stay_out_of_racks_and_follow_one_way_aisles():
    w, rng = W, random.Random(7)
    for _ in range(400):
        a, b = _random_spot(rng, w), _random_spot(rng, w)
        poly = [a] + w.route(a, b)
        assert poly[-1] == b
        assert abs(w.dist(a, b) - sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(poly, poly[1:]))) < 1.5
        for x, y in _samples(poly):
            assert w.penetration(x, y, 12.0) == 0.0, (a, b, (x, y))     # a robot body fits everywhere
        for p, q in zip(poly, poly[1:]):                                   # inside a rack block ...
            for y0, y1 in (WL.BLOCK_A, WL.BLOCK_B):
                if y0 < p[1] < y1 and y0 < q[1] < y1 and abs(q[1] - p[1]) > 1:
                    d = WL.AISLE_DIR[w._aisle(p[0])]                       # ... only in the aisle's direction
                    assert (q[1] - p[1]) * d >= -WL.REVERSE, (a, b, p, q)  # (or just back up)


def test_warehouse_route_around_a_rack_uses_the_one_way_loop():
    w = WL.Warehouse()
    a, b = (82.0, 200.0), (148.0, 200.0)       # either side of rack row 1: aisle 1 runs south, aisle 2 north
    pts = w.route(a, b)
    assert pts[0][1] > a[1]                     # leaves going south, not north
    assert w.dist(a, b) > 150                   # out the south end, across, up the next aisle (straight: 66)
    r = RobotModel(1, *a, CFG, drain_factor=1.0)
    r.assign(TaskSpec(1, b[0], b[1], 1.0))
    done = False
    for _ in range(400):
        done = done or any(k == 'completed' for k, *_ in r.step(0.1))
        assert w.penetration(r.x, r.y, CFG.robot_radius) < 1e-6
    assert done


def test_hand_placed_points_are_moved_out_of_racks():
    w = WL.Warehouse()
    assert w.snap(115.0, 200.0) == (82.0, 200.0)        # rack 1 centre -> its left face
    assert w.snap(126.0, 200.0) == (148.0, 200.0)       # nearer the right face
    assert w.snap(500.0, 550.0) == (500.0, 550.0)       # docks are open space
    a = Allocator(CFG)
    t = a.add_task(115.0, 200.0, 1, 2.0)
    assert w.penetration(t.x, t.y, CFG.robot_radius) == 0.0


def test_warehouse_tasks_appear_where_that_work_happens():
    w, rng = W, random.Random(3)
    blk = lambda y: 'A' if WL.BLOCK_A[0] <= y <= WL.BLOCK_A[1] else 'B' if WL.BLOCK_B[0] <= y <= WL.BLOCK_B[1] else None
    zone = lambda p: next((z for z, r in WL.ZONE_RECT.items()
                           if z in ('receiving', 'packing', 'shipping') and r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3]), None)
    seen = set()
    for _ in range(500):
        kw = w.random_task(rng)
        p = (kw['x'], kw['y'])
        assert w.penetration(*p, CFG.robot_radius) == 0.0
        if kw['kind'] in (PICK, RESTOCK):
            assert blk(p[1]) == 'B' and kw['drop'] is None
        elif kw['kind'] == SCAN:
            assert blk(p[1]) in ('A', 'B')
        else:
            route = (zone(p) or 'shelf' + blk(p[1]), zone(kw['drop']) or 'shelf' + blk(kw['drop'][1]))
            assert route in {('receiving', 'shelfA'), ('receiving', 'shelfB'), ('shelfB', 'packing'),
                             ('packing', 'shipping')}, route
            seen.add(route)
    assert len(seen) == 4


def test_warehouse_swarm_works_without_deaths_or_touching_racks():
    w = WL.Warehouse()
    worst = [0.0]

    shared = [0]

    def check(robots):
        for r in robots.values():
            worst[0] = max(worst[0], w.penetration(r.x, r.y, CFG.robot_radius))
        on_bay = [r.bay for r in robots.values() if r.state == CHARGING or (r.state == IDLE and r._at_charger())]
        shared[0] += len(on_bay) - len(set(on_bay))          # one robot per charger
    stats, alloc = simulate(seconds=300, seed=1, cfg=CFG, on_step=check)
    assert stats['dead'] == 0
    assert stats['completed'] > 150
    assert worst[0] < 1e-6
    assert shared[0] == 0
    rows = sorted({round(b[1]) for b in w.bays})        # back wall, middle and front charger rows
    assert len(rows) == 3 and len(w.bays) >= 20
    assert all(w.penetration(*b, CFG.robot_radius) == 0.0 for b in w.bays)


def test_idle_robot_away_from_a_charger_tops_up_after_two_seconds():
    # Opportunity charging: standing idle in an aisle below resume_charge wastes the robot;
    # after idle_charge_after (2 s) it goes to top up instead (was 10 s: ~8 % of fleet time idle).
    r = RobotModel(1, 500.0, 380.0, CFG, drain_factor=1.0)
    r.set_battery(60.0)
    run(r, 1.5)
    assert r.state == IDLE
    run(r, 1.0)
    assert r.state == RETURNING


def test_a_taken_charger_is_never_shared():
    w = WL.Warehouse()
    bay = w.bays[0]                                  # a rack-end charger in the middle cross-aisle
    parked = RobotModel(1, *bay, CFG)          # sits in it, charging
    assert parked._at_charger()
    r = RobotModel(2, bay[0] + 70.0, bay[1] + 30.0, CFG, drain_factor=1.0)
    r.set_battery(20.0)
    r._start_return()
    closest = float('inf')
    for _ in range(300):
        r.step(0.1, [(parked.x, parked.y)])
        closest = min(closest, math.hypot(r.x - bay[0], r.y - bay[1]))
        if r.state == CHARGING:
            break
    assert closest > 26.0                            # never squeezed in beside the charging robot
    assert r.state == CHARGING and r.bay != bay      # charged at another, free bay instead


# --- regressions from the code review ---------------------------------------

def test_distance_cache_tells_apart_points_either_side_of_an_aisle_end():
    w = WL.Warehouse()             # own cache
    bay, a1, a2 = (500.0, 30.0), (170.0, 119.6), (170.0, 120.3)   # back cross-aisle vs inside aisle 2
    w.dist(a1, bay)                                                # fills the cache first
    fresh = WL.Warehouse()
    assert abs(w.dist(a2, bay) - fresh._length(fresh._path(a2, bay))) < 1.5


def test_best_case_start_respects_one_way_aisles():
    w = WL.Warehouse()
    em = EnergyModel(CFG)
    task = (82.0, 150.0)                                           # in aisle 1 (southbound)
    start = min(w.dist(b, task) for b in w.bays)                   # from a charger *to* the task
    assert abs(w.nearest_start(*task) - start) < 1e-9
    assert em.best_case_energy(*task, 2.0) >= em.travel(start) + 2.0


def test_zero_drain_variance_does_not_crash_learning():
    a = Allocator(SwarmConfig(drain_variance=0.0))
    a.belief(1).observe(1.1, 0.01)                                 # used to divide by zero
    assert a.belief(1).n == 1


def test_give_back_while_carrying_frees_the_robot_in_the_allocator_view():
    a = Allocator(SwarmConfig())
    t = a.add_task(300, 300, 3, 2.0, kind=TRANSPORT, drop=(600, 300))
    a.update_robot(RobotView(1, 400, 300, 30.0, CARRYING, current_task_id=t.id, carrying=True))
    t.status, t.assigned_to = ASSIGNED, 1
    a.on_released(1, t.id, 30.0, at=(400, 300))
    assert a.robots[1].current_task_id == -1 and a.robots[1].state == RETURNING
    assert all(asg.robot_id != 1 for asg in a.plan()[0])           # nothing queued on a leaving robot


def test_warehouse_relay_points_are_never_inside_an_aisle_or_on_a_charger():
    w, rng = W, random.Random(11)
    for _ in range(300):
        a, b = _random_spot(rng, w), _random_spot(rng, w)
        for f in (0.25, 0.5, 0.75):
            p = w.relay_point(a, b, f)
            assert w._level(*p)[0] in (0, 2, 4)                    # a cross-aisle, not a one-way aisle
            assert all(math.hypot(p[0] - x, p[1] - y) >= 26 for x, y in w.bays)


def test_zero_work_time_task_completes_without_dividing_by_zero():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0))
    r.assign(TaskSpec(1, 110, 300, 1.0, work_time=0.0))
    assert any(k == 'completed' for k, *_ in run(r, 3.0))


# --- idle robots, taken chargers and lost assignments (seen live: a jammed aisle) --------

def _drive_all(robots, seconds, dt=0.1):
    for _ in range(int(seconds / dt)):
        for r in robots:
            r.step(dt, [(o.x, o.y) for o in robots if o is not r], [(o.x, o.y) for o in robots if o.state == DEAD])


def _robot(rid, x, y, battery):
    r = RobotModel(rid, x, y, CFG)
    r.set_battery(battery)
    return r


def test_idle_robots_leave_the_aisle_and_let_a_carrier_through():
    w = WL.Warehouse()
    r4, r16 = _robot(4, 834.0, 204.0, 84.0), _robot(16, 812.0, 218.0, 90.0)   # sealed the aisle
    carrier = _robot(2, 818.0, 290.0, 100.0)
    carrier.assign(TaskSpec(1, 818.0, 290.0, 1.0, kind=TRANSPORT, dx=808.0, dy=179.0, work_time=1.0))
    _drive_all([r4, r16, carrier], 0.5)
    assert r4.state == r16.state == IDLE              # on the way to park: still assignable
    _drive_all([r4, r16, carrier], 60)
    assert carrier.workload == 1                      # got through and delivered
    assert all(r.bay in w.bays and r._at_charger() for r in (r4, r16))


def test_low_robot_goes_to_a_free_charger_instead_of_waiting_at_a_taken_one():
    back = [b for b in WL.Warehouse().bays if b[1] == WL.BAY_Y]
    taken = [_robot(i, *b, 100.0) for i, b in enumerate(back[-4:], 20)]        # R7 R12 R1 R3
    r10 = RobotModel(10, 662.0, 56.6, CFG, drain_factor=1.17)
    r10.set_battery(12.0)
    r10._start_return()
    for _ in range(150):
        r10.step(0.1, [(o.x, o.y) for o in taken])
    assert r10.bay in back[:-4]                       # the open bay 182 away, not R3's
    assert r10.battery > 12.0


def test_charged_idle_robot_gives_up_its_bay_to_one_that_can_reach_no_other():
    bay = WL.Warehouse().bays[0]
    parked = _robot(1, *bay, 100.0)
    low = _robot(2, bay[0] - 45.0, bay[1] + 5.0, 4.0)  # enough for this bay only
    low._start_return()
    _drive_all([parked, low], 20)
    assert low.bay == bay and low.battery > 4.0
    assert parked.state == IDLE and parked.bay not in (None, bay)


def test_outdated_broadcast_does_not_get_a_robot_a_second_task():
    a = Allocator(CFG)
    a.update_robot(_robot(1, 500.0, 290.0, 100.0).view())
    first = a.add_task(390.0, 400.0, 3, 1.0)
    assert [x.task.id for x in a.plan()[0]] == [first.id]
    a.update_robot(_robot(1, 500.0, 290.0, 100.0).view())   # sent before the task reached it
    assert a.robots[1].current_task_id == first.id


def test_transport_no_full_robot_can_take_is_split_instead_of_waiting_forever():
    a = Allocator(CFG)
    a.beliefs[1] = DrainBelief(1.2, 1e-4, 10)
    a.update_robot(_robot(1, *WL.Warehouse().bays[7], 100.0).view())       # full, but far from the pickup
    t = a.add_task(113.0, 567.0, 1, 2.6, kind=TRANSPORT, drop=(918.0, 200.0))   # seen live as T204
    a.plan()
    assert t.legs > 1
    assert a.plan()[0][0].task.root == t.id                                # and its first leg goes out


def test_task_a_robot_never_received_is_auctioned_again():
    a = Allocator(CFG)
    t = a.add_task(390.0, 400.0, 3, 1.0)
    idle = _robot(1, 500.0, 290.0, 100.0)
    a.update_robot(idle.view())
    a.plan()                                           # the assignment message is lost
    a.update_robot(idle.view(), now=10.0)
    a.update_robot(idle.view(), now=10.0 + LOST_AFTER)
    assert t.status == ASSIGNED                        # not given up on too early
    a.update_robot(idle.view(), now=10.1 + LOST_AFTER)
    assert t.status == PENDING and t.assigned_to == -1
    assert [x.task.id for x in a.plan()[0]] == [t.id]


def test_late_give_back_does_not_take_the_task_from_its_new_robot():
    a = Allocator(CFG)
    t = a.add_task(390.0, 400.0, 3, 1.0)
    t.status, t.assigned_to = ASSIGNED, 2              # re-auctioned to robot 2 meanwhile
    assert a.on_released(1, t.id, 30.0) is None
    assert t.status == ASSIGNED and t.assigned_to == 2 and a.handoff_count == 0


def test_silent_robot_is_dropped_and_its_load_carried_on_from_where_it_was():
    a = Allocator(CFG)
    t = a.add_task(300, 300, 3, 2.0, kind=TRANSPORT, drop=(600, 300))
    nxt = a.add_task(700, 300, 3, 2.0)
    a.update_robot(RobotView(1, 400, 300, 60.0, CARRYING, current_task_id=t.id, carrying=True, queued_task_id=nxt.id))
    t.status, nxt.status, t.assigned_to, nxt.assigned_to = ASSIGNED, 'Queued', 1, 1
    a.drop_robot(1)
    assert a.robots[1].state == DEAD and t.status == nxt.status == PENDING
    assert (t.x, t.y) == (400, 300)


def test_floor_plan_sent_to_the_dashboard_has_what_the_page_draws():
    d = W.describe()
    assert set(d) == {'zones', 'racks', 'stations', 'blocks', 'aisles'}
    assert [(b['x'], b['y']) for s in d['stations'] for b in s['bays']] == W.bays


# --- message traffic ---------------------------------------------------------

def test_moving_robots_broadcast_often_still_ones_rarely_and_changes_at_once():
    def sent(view, moving, seconds=10.0):
        b = Broadcaster()
        return sum(b.due(i * 0.05, view, moving) for i in range(int(seconds / 0.05)))
    parked = RobotView(1, 0, 0, 90.0, IDLE)
    driving = RobotView(1, 0, 0, 90.0, EXECUTING, current_task_id=4)
    assert sent(parked, False) == 20                   # 2 Hz
    assert sent(driving, True) == 200                  # 20 Hz
    b = Broadcaster()
    assert b.due(0.0, parked, False) and not b.due(0.05, parked, False)
    assert b.due(0.10, driving, False)            # got a task
    assert b.due(0.15, driving, True)             # started moving
    assert b.due(0.20, driving, False)            # stopped


# --- a worker collects a dead robot --------------------------------------------

def test_picked_up_robot_charges_in_a_free_bay_and_works_again():
    r = _robot(1, 856.0, 235.0, 0.0)
    r.step(0.1)
    assert r.state == DEAD
    nearest = min(W.bays, key=lambda b: math.dist(b, (r.x, r.y)))
    assert r.recover([nearest]) and r.bay in W.bays and r.bay != nearest    # that one is taken
    assert (r.x, r.y) == r.bay and r.state == CHARGING
    run(r, 20)
    assert r.state == IDLE and r.assign(TaskSpec(1, 850.0, 300.0, 1.0)) == []
    assert not r.recover()                             # only dead robots are collected


def test_robot_nudged_just_past_its_target_backs_up_instead_of_looping_round():
    target = (82.0, 180.0)                             # in a southbound aisle
    assert W.dist((82.0, 190.0), target) == 10.0
    assert W.dist((82.0, 180.0 + WL.REVERSE - 1), target) == WL.REVERSE - 1
    assert W.dist((82.0, 238.0), (82.0, 130.0)) > 300  # further back is still one-way


# --- failsafe: an aisle sealed by robots that are out of action -------------------

def _sealed_aisle():
    """Seen live: R7 and R10 dead side by side, four robots shut in behind them."""
    dead = [_robot(7, 633.0, 368.0, 0.0), _robot(10, 606.0, 366.0, 0.0)]
    inside = [_robot(11, 584.0, 391.0, 63.0), _robot(13, 618.0, 399.0, 35.0),
              _robot(14, 636.0, 428.0, 60.0), _robot(18, 589.0, 425.0, 60.0)]
    inside[0].assign(TaskSpec(406, 258.0, 390.0, 2.0))                   # wants out past the dead ones
    inside[1]._start_return()
    inside[2].assign(TaskSpec(407, 632.0, 366.0, 2.0))                   # its task is in this aisle
    inside[3].assign(TaskSpec(382, 589.0, 425.0, 1.0, kind=TRANSPORT, dx=412.0, dy=180.0, work_time=1.0))
    return dead, inside


def test_robots_shut_in_by_dead_ones_drive_out_and_work_goes_round_the_closed_aisle():
    dead, inside = _sealed_aisle()
    _drive_all(dead + inside, 60)
    aisle = lambda r: 340 < r.y < 440 and 570 < r.x < 650
    assert not any(aisle(r) for r in inside)                             # all got out, backwards
    assert all(r.state != DEAD for r in inside)
    r11, _, r14, r18 = inside
    assert r11.workload == 1 and r18.workload == 1                       # finished by another way
    assert r14.workload == 0 and r14.task is None                        # given back: can't be reached


def test_no_task_is_handed_out_in_a_closed_aisle_until_it_reopens():
    a = Allocator(CFG)
    for r in (_robot(7, 633.0, 368.0, 0.0), _robot(10, 606.0, 366.0, 0.0)):
        r.step(0.1)
        a.update_robot(r.view())
    a.update_robot(_robot(1, 500.0, 470.0, 100.0).view())
    shut, other = a.add_task(632.0, 405.0, 5, 1.0), a.add_task(412.0, 400.0, 1, 1.0)
    assert [x.task.id for x in a.plan()[0]] == [other.id] and shut.status == PENDING and shut.deferred
    for rid in (7, 10):                                                  # collected
        a.update_robot(RobotView(rid, *W.bays[rid], 5.0, CHARGING))
    a.update_robot(_robot(2, 500.0, 470.0, 100.0).view())
    assert shut.id in [x.task.id for x in a.plan()[0]]


def test_routes_avoid_a_closed_aisle_and_use_it_again_when_reopened():
    w = WL.Warehouse()
    a, b = (610.0, 480.0), (610.0, 300.0)
    direct = w.dist(a, b)
    w.set_blocked([(606.0, 366.0)])
    assert w.dist(a, b) > direct and not any(abs(x - 610) < 40 and 340 < y < 440 for x, y in w.route(a, b))
    assert not w.reachable(a, (632.0, 400.0)) and w.reachable((600.0, 430.0), (632.0, 400.0))
    w.set_blocked([])
    assert w.dist(a, b) == direct


def test_robot_that_cannot_move_gives_up_on_the_way_ahead():
    wall = [(590.0, 400.0), (612.0, 400.0), (634.0, 400.0)]               # not known to be dead
    r = _robot(1, 610.0, 470.0, 100.0)
    r.assign(TaskSpec(1, 610.0, 300.0, 1.0))                             # straight through this aisle
    for _ in range(900):
        r.step(0.1, wall)
    assert r.workload == 1                                               # took another aisle


# --- conformal risk gate (ported) and drain stress models -------------------------

def _fill_residuals(a, values):
    for v in values:
        a.residuals.append(v)


def test_conformal_multiplier_is_the_conformal_quantile_of_residuals():
    a = Allocator(SwarmConfig(risk_method=1.0, risk_epsilon=0.01, learn_drain=0.0))
    _fill_residuals(a, [1.0 + i / 1000 for i in range(199)])
    k = math.ceil((199 + 1) * (1 - 0.01))
    assert abs(a.gate_multiplier(1) - a.energy.drain_mean * (1.0 + (k - 1) / 1000)) < 1e-9


def test_conformal_falls_back_to_gaussian_until_it_has_enough_residuals():
    a = Allocator(SwarmConfig(risk_method=1.0, risk_epsilon=0.01))
    _fill_residuals(a, [1.0] * 98)
    assert a.gate_multiplier(1) is None
    a.residuals.append(1.0)
    assert a.gate_multiplier(1) is not None


def test_default_gaussian_gate_ignores_residuals():
    a = Allocator(SwarmConfig())
    _fill_residuals(a, [1.0] * 500)
    assert a.gate_multiplier(1) is None


def test_conformal_window_is_big_enough_for_small_epsilon():
    assert Allocator(SwarmConfig(risk_method=1.0, risk_epsilon=0.001)).residuals.maxlen >= 1000


def test_learning_records_an_out_of_sample_residual():
    a = _learning_run(1.15, missions=3)
    assert len(a.residuals) == 3 and all(0.5 < r < 2.0 for r in a.residuals)


def test_low_battery_give_back_is_kept_as_a_censored_residual():
    a = Allocator(SwarmConfig(risk_method=1.0))
    r = RobotModel(1, *W.bays[-1], CFG)
    a.update_robot(r.view())
    t = a.add_task(800, 80, 3, 3.0, kind=PICK)
    a.plan()
    r.assign(spec_of(t)); r.step(0.1)
    a.update_robot(r.view())                                   # mission starts
    a.on_released(1, t.id, 30.0, reason='low_battery')
    assert len(a.residuals) == 1 and a.residuals[0] > 1.0      # at least what the gate allowed


def _violation_rate(method, rng, train=2000, test=20000, p=0.05, size=0.5, eps=0.01):
    def draw():
        f = max(0.5, rng.gauss(1.0, 0.1))
        return f * (1 + size) if rng.random() < p else f
    a = Allocator(SwarmConfig(risk_method=method, risk_epsilon=eps, learn_drain=0.0,
                              drain_variance=0.0, drain_noise=0.1, conformal_window=train))
    _fill_residuals(a, [draw() for _ in range(train)])
    m = a.gate_multiplier(1)
    if m is None:
        m = a.energy.drain_mean + a.energy.z * a.energy.drain_sd
    return sum(draw() > m for _ in range(test)) / test


def test_conformal_keeps_its_promise_under_rare_spikes_and_gaussian_does_not():
    rng = random.Random(7)
    assert _violation_rate(1.0, rng) <= 0.015
    assert _violation_rate(2.0, rng) > 0.025
    assert _violation_rate(0.0, rng) > 0.025


def test_drain_spike_scales_the_hidden_mission_drain_and_never_compounds():
    r = RobotModel(1, *W.bays[-1], SwarmConfig(drain_noise=0.0, drain_spike_prob=1.0, drain_spike_size=0.5))
    for tid in (1, 2, 3):
        assert r.assign(TaskSpec(tid, 800, 80, 2.0, 1, PICK)) == []
        r.task, r.state = None, 'IDLE'
    assert abs(r.mission_drain - 1.5) < 1e-9


def test_stress_models_are_off_by_default_and_keep_the_random_stream():
    a = RobotModel(1, *W.bays[-1], SwarmConfig())
    b = RobotModel(1, *W.bays[-1], SwarmConfig(drain_spike_prob=0.0, drain_aging=0.0, drain_common_amp=0.0))
    a.assign(TaskSpec(1, 800, 80, 2.0, 1, PICK)); b.assign(TaskSpec(1, 800, 80, 2.0, 1, PICK))
    assert a.mission_drain == b.mission_drain and a.drain_factor == b.drain_factor


def test_battery_aging_and_fleet_wide_drain_factor():
    cfg = SwarmConfig(drain_noise=0.0, drain_aging=0.01, drain_common_amp=0.2, drain_common_period=40.0)
    r = RobotModel(1, *W.bays[-1], cfg, drain_factor=1.0)
    for _ in range(100):
        r.step(0.1)                                             # 10 s: a quarter period, the peak
    r.assign(TaskSpec(1, 800, 80, 2.0, 1, PICK))
    assert abs(r.drain_factor - 1.01) < 1e-9 and abs(r.mission_drain - 1.2) < 1e-6


# --- engineering: launch overrides, task pruning, allocator state file (ported) ----

def test_launch_overrides_parse_known_fields_and_reject_typos():
    from battery_swarm.ros_params import parse_overrides
    assert parse_overrides('risk_method=1, drain_spike_prob=0.05') == {'risk_method': 1.0, 'drain_spike_prob': 0.05}
    assert parse_overrides('') == {}
    try:
        parse_overrides('risk_methd=1')
        assert False, 'typo accepted'
    except ValueError:
        pass


def test_finished_tasks_are_pruned_so_memory_stays_bounded():
    a = Allocator(CFG)
    for _ in range(6000):
        a.add_task(800, 80, 1, 2.0).status = COMPLETED
    open_task = a.add_task(800, 80, 1, 2.0)
    a.plan()
    assert len(a.tasks) <= 5001 and open_task.id in a.tasks


def test_allocator_state_round_trips_through_a_file(tmp_path):
    a = _learning_run(1.3, missions=4)
    t = a.add_task(400, 560, 2, 3.0, kind=TRANSPORT, drop=(800, 560))
    path = str(tmp_path / 'alloc.json')
    a.save(path)
    b = Allocator(SwarmConfig(drain_noise=0.0))
    b.load(path)
    assert b.tasks[t.id].drop == (800, 560) and b.tasks[t.id].kind == TRANSPORT
    assert abs(b.belief(1).mean - a.belief(1).mean) < 1e-12 and b.belief(1).n == a.belief(1).n
    assert list(b.residuals) == list(a.residuals)
    assert b.add_task(810, 80, 1, 1.0).id == t.id + 1


# --- external navigation + energy (real robot or Gazebo: Nav2 drives, the BMS reports) ----

def _ext_robot(x=None, y=None):
    x, y = (x, y) if x is not None else W.bays[-1]
    r = RobotModel(1, x, y, SwarmConfig(drain_noise=0.0), drain_factor=1.0)
    r.external = True
    return r


def test_external_robot_requests_a_route_goal_and_moves_nothing_itself():
    r = _ext_robot()
    x0, y0, b0 = r.x, r.y, r.battery
    assert r.assign(TaskSpec(1, 800, 80, 2.0, 1, PICK)) == []
    r.step(0.1)
    assert r.nav_goal == ((800, 80), False) and (r.x, r.y) == (x0, y0) and r.battery == b0


def test_external_robot_arrives_only_when_navigation_reports_success():
    r = _ext_robot()
    r.assign(TaskSpec(1, 800, 80, 2.0, 1, PICK))
    r.step(0.1)
    r.sync_pose(799.5, 80.5)
    r.step(0.1)
    assert r.state == EXECUTING
    r.nav_succeeded((800, 80))
    r.step(0.1)
    assert r.state == WORKING and r.nav_goal is None


def test_external_robot_takes_its_battery_from_the_bms_only():
    r = _ext_robot()
    r.assign(TaskSpec(1, 800, 80, 5.0, 1, PICK))
    r.step(0.1); r.nav_succeeded((800, 80)); r.step(0.1)       # working now
    b = r.battery
    for _ in range(10):
        r.step(0.1)
    assert r.battery == b                                       # no internal spending
    r.set_battery(61.0)
    assert r.battery == 61.0


def test_external_robot_asks_to_dock_at_a_charger_bay():
    r = _ext_robot(800, 80)
    r.set_battery(20.0)
    for _ in range(3):
        r.step(0.1)
    goal, dock = r.nav_goal
    assert r.state == RETURNING and dock and goal in W.bays


def test_failed_docking_makes_a_returning_robot_try_another_bay():
    r = _ext_robot(800, 80)
    r.set_battery(20.0)
    for _ in range(3):
        r.step(0.1)
    first = r.nav_goal[0]
    assert r.nav_failed(first) == []
    r.step(0.1)
    assert r.nav_goal is not None and r.nav_goal[0] != first


def test_unreachable_task_is_given_back_after_repeated_navigation_failures():
    r = _ext_robot()
    r.assign(TaskSpec(4, 800, 80, 2.0, 1, PICK))
    r.step(0.1)
    goal = r.nav_goal[0]
    assert r.nav_failed(goal) == [] and r.nav_failed(goal) == []
    assert r.nav_failed(goal) == [('released', 4, 'unreachable', None)] and r.state == IDLE


def test_nav2_remaining_path_feeds_the_abort_check():
    r = _ext_robot()
    r.set_battery(40.0)
    r.assign(TaskSpec(5, 800, 80, 0.5, 1, PICK))
    r.step(0.1)
    assert r.state == EXECUTING
    r.nav_feedback(r.nav_goal[0], 3000.0)                       # a huge detour
    ev = r.step(0.1)
    assert ev and ev[0][:3] == ('released', 5, 'low_battery')


# --- realism options: typed fleet, charge taper, ECO mode ---------------------

from battery_swarm.core.energy import charge_rate  # noqa: E402
from battery_swarm.core.tasks import TOOL_FOR, can_do, robot_tool  # noqa: E402

TYPED = SwarmConfig(typed_fleet=1.0)


def test_typed_fleet_mix_and_untyped_robots_do_everything():
    assert [robot_tool(i, True) for i in range(1, 7)] == ['gripper', 'fork', 'gripper', 'fork', 'gripper', 'vision']
    assert robot_tool(7, True) == 'gripper' and robot_tool(6, False) == ''
    assert all(can_do(i, k, False) for i in range(1, 7) for k in KINDS)
    assert can_do(6, SCAN, True) and not can_do(1, SCAN, True) and can_do(2, TRANSPORT, True)


def test_typed_fleet_scan_goes_to_the_vision_robot_even_if_farther():
    near = RobotModel(1, 110, 300, TYPED)        # gripper, next to the task
    far = RobotModel(6, 600, 300, TYPED)         # vision, far away
    a = Allocator(TYPED)
    for r in (near, far):
        a.update_robot(r.view())
    a.add_task(300, 300, 1, 3.0, kind=SCAN)
    assignments, _ = a.plan()
    assert [x.robot_id for x in assignments] == [6]


def test_typed_fleet_task_waits_for_a_robot_with_the_right_tool():
    a = Allocator(TYPED)
    a.update_robot(RobotModel(1, 110, 300, TYPED).view())   # gripper only
    t = a.add_task(300, 300, 1, 3.0, kind=SCAN)
    assignments, events = a.plan()
    assert assignments == [] and t.status == PENDING
    assert any(e[0] == 'deferred' and 'vision' in e[3] for e in events)


def test_robot_refuses_a_task_its_tool_cannot_do():
    r = RobotModel(1, 100, 300, TYPED)           # gripper
    assert r.assign(TaskSpec(1, 300, 300, 3.0, kind=SCAN)) == [('released', 1, 'wrong_tool', None)]
    assert r.state == IDLE


def test_charge_taper_slows_charging_above_80_percent():
    c = SwarmConfig(charge_taper=1.0)
    assert charge_rate(c, 50.0) == c.charge_rate == charge_rate(CFG, 95.0)
    assert abs(charge_rate(c, 90.0) - 0.5 * c.charge_rate) < 1e-9
    assert abs(charge_rate(c, 100.0) - 0.2 * c.charge_rate) < 1e-9

    def time_to_full(cfg):
        r = RobotModel(1, *W.bays[0], cfg)
        r.set_battery(80.0)
        t = 0.0
        while r.battery < 99.9 and t < 100:
            r.step(0.1); t += 0.1
        return t
    assert time_to_full(c) > 2 * time_to_full(CFG)


def _tight_robot(cfg):
    """A robot 2 s into a task whose battery is just short of finishing at normal speed
    but enough at ECO speed."""
    r = RobotModel(1, 100, 300, cfg)
    r.assign(TaskSpec(7, 400, 100, 4.0))
    run(r, 2)
    rem, work = r._remaining(), r._work_energy_left()
    cruise = rem * r._expected_drain
    eco = (work + (rem - work) * cfg.eco_drain) * r._expected_drain
    r.set_battery(cfg.safety_floor + (cruise + eco) / 2)
    return r


def test_eco_mode_finishes_a_task_that_would_otherwise_be_given_back():
    off = _tight_robot(CFG)
    assert off.step(0.1) == [('released', 7, 'low_battery', None)]

    eco_cfg = SwarmConfig(eco_mode=1.0)
    r = _tight_robot(eco_cfg)
    assert r.step(0.1) == [] and r.eco
    assert r._speed == eco_cfg.speed * eco_cfg.eco_speed
    ev = run(r, 60)
    assert ('completed', 7, '', None) in ev and r.state != DEAD
    assert not any(e[0] == 'released' for e in ev)


def test_eco_mode_still_gives_back_when_even_eco_cannot_finish():
    r = RobotModel(1, 100, 300, SwarmConfig(eco_mode=1.0))
    r.assign(TaskSpec(7, 400, 100, 4.0))
    run(r, 2)
    r.set_battery(6.0)
    assert r.step(0.1) == [('released', 7, 'low_battery', None)] and not r.eco


def test_eco_mode_is_off_for_external_navigation():
    r = RobotModel(1, 100, 300, SwarmConfig(eco_mode=1.0))
    r.external = True
    r.assign(TaskSpec(7, 400, 100, 4.0))
    rem, work = r._remaining(), r._work_energy_left()
    r.set_battery(5.0 + (rem + work + (rem - work) * 0.75) / 2 * r._expected_drain)
    assert r.step(0.1)[0][:3] == ('released', 7, 'low_battery') and not r.eco


def test_swarm_with_typed_fleet_taper_and_eco_runs_cleanly():
    cfg = SwarmConfig(typed_fleet=1.0, charge_taper=1.0, eco_mode=1.0)
    stats, alloc = simulate(seconds=300, cfg=cfg)
    assert stats['completed'] > 50 and stats['dead'] == 0
    done = [t for t in alloc.tasks.values() if t.status == COMPLETED]
    assert done and all(robot_tool(t.assigned_to, True) == TOOL_FOR[t.kind] for t in done)


def test_external_robot_stuck_in_a_gridlock_resends_then_gives_the_task_back():
    # Nav2 can retry its recoveries forever without failing the goal: no progress for
    # STUCK_AFTER counts as a navigation failure (goal resent), NAV_GIVE_UP of them -> give back.
    from battery_swarm.core.robot_model import NAV_GIVE_UP, STUCK_AFTER
    r = _ext_robot()
    r.assign(TaskSpec(4, 800, 80, 2.0, 1, PICK))
    events, restarts = [], 0
    for _ in range(int((NAV_GIVE_UP * STUCK_AFTER + 5) / 0.1)):
        events += r.step(0.1)                    # navigation never moves the robot
        if r.nav_restart:
            restarts += 1
            r.nav_restart = False                # the backend cancels and resends
    assert restarts == NAV_GIVE_UP
    assert ('released', 4, 'unreachable', None) in events and r.state != EXECUTING

