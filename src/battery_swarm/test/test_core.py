import math
import random

from battery_swarm.core.allocator import Allocator, PENDING, ASSIGNED, COMPLETED, INFEASIBLE
from battery_swarm.core.config import SwarmConfig, DEFAULT_BASES
from battery_swarm.core.energy import EnergyModel, bay_point
from battery_swarm.core.robot_model import (
    RobotModel, TaskSpec, IDLE, EXECUTING, WORKING, CARRYING, RETURNING, CHARGING, DEAD)
from battery_swarm.core.tasks import KINDS, PICK, TRANSPORT, SCAN, RESTOCK, random_task


def spec_of(t):
    """What the allocator sends a robot (mirrors the TaskAssignment message)."""
    return TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time)

CFG = SwarmConfig()
BASES = DEFAULT_BASES


def run(robot, seconds, dt=0.1):
    events = []
    for _ in range(int(seconds / dt)):
        events += robot.step(dt)
    return events


# --- energy --------------------------------------------------------------

def test_mission_energy_includes_return_trip():
    em = EnergyModel(CFG, BASES)
    # robot sits on base (100,300); task 200 units away; nearest base to task is (100,300)? no -> (500,300) is 300 away
    need = em.mission_energy(100, 300, 300, 300, work_cost=4.0)
    assert abs(need - (200 * 0.03 + 4.0 + 200 * 0.03)) < 1e-9


def test_unserviceable_task_detected():
    em = EnergyModel(CFG, BASES)
    assert em.is_serviceable(300, 300, 5.0)
    assert not em.is_serviceable(300, 300, 90.0)  # work alone blows the budget


# --- single robot --------------------------------------------------------

def test_robot_completes_affordable_task():
    r = RobotModel(1, 100, 300, CFG, BASES)
    assert r.assign(TaskSpec(1, 200, 300, 4.0)) == []
    ev = run(r, 20)
    assert ('completed', 1, '', None) in ev
    assert r.workload == 1 and r.state in (IDLE, RETURNING)


def test_robot_refuses_task_it_cannot_afford():
    r = RobotModel(1, 100, 300, CFG, BASES)
    r.set_battery(8.0)
    ev = r.assign(TaskSpec(1, 400, 300, 4.0))
    assert ev == [('released', 1, 'insufficient_battery', None)]
    assert r.state == IDLE and r.task is None


def test_robot_aborts_midway_and_returns_to_charge():
    r = RobotModel(1, 100, 300, CFG, BASES)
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
    r = RobotModel(1, 100, 300, CFG, BASES)
    r.set_battery(10.0)
    r.state = CHARGING
    run(r, 20)
    assert r.state == IDLE and r.battery >= CFG.resume_charge


def test_idle_low_battery_robot_heads_home():
    r = RobotModel(1, 300, 200, CFG, BASES)
    r.set_battery(30.0)
    r.step(0.1)
    assert r.state == RETURNING


def test_stranded_robot_dies():
    r = RobotModel(1, 300, 200, CFG, BASES)
    r.set_battery(0.2)
    r.state = RETURNING
    r._base_target = (500, 300)
    run(r, 5)
    assert r.state == DEAD


# --- allocator -----------------------------------------------------------

def _alloc_with(robots):
    a = Allocator(CFG, BASES)
    for rv in robots:
        a.update_robot(rv)
    return a


def test_low_battery_robot_is_skipped_for_farther_charged_one():
    near = RobotModel(1, 110, 300, CFG, BASES); near.set_battery(25.0)
    far = RobotModel(2, 500, 300, CFG, BASES)
    a = _alloc_with([near.view(), far.view()])
    a.add_task(300, 300, 1, 4.0)
    assignments, _ = a.plan()
    assert [x.robot_id for x in assignments] == [2]


def test_task_deferred_when_nobody_has_battery():
    a = _alloc_with([RobotModel(1, 100, 300, CFG, BASES).view()])
    a.robots[1].battery = 22.0
    t = a.add_task(300, 300, 1, 4.0)
    assignments, events = a.plan()
    assert assignments == [] and t.status == PENDING and t.deferred
    assert events[0][0] == 'deferred'


def test_unserviceable_task_marked_infeasible():
    a = _alloc_with([RobotModel(1, 100, 300, CFG, BASES).view()])
    t = a.add_task(300, 300, 1, 95.0)
    a.plan()
    assert t.status == INFEASIBLE


def test_released_task_is_reassigned_to_other_robot():
    r1 = RobotModel(1, 100, 300, CFG, BASES)
    r2 = RobotModel(2, 500, 300, CFG, BASES)
    a = _alloc_with([r1.view(), r2.view()])
    t = a.add_task(150, 300, 1, 4.0)
    first, _ = a.plan()
    assert first[0].robot_id == 1
    a.on_released(1, t.id)
    assert t.status == PENDING and a.handoff_count == 1
    second, _ = a.plan()
    assert second[0].robot_id == 2 and t.status == ASSIGNED


def test_robot_that_refused_is_not_offered_same_task_again():
    r1 = RobotModel(1, 100, 300, CFG, BASES, drain_factor=4.0)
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

def simulate(n_robots=18, seconds=400, seed=3, dt=0.1, cfg=None):
    CFG = cfg or globals()['CFG']
    rng = random.Random(seed)
    robots = {}
    for i in range(1, n_robots + 1):
        bx, by = bay_point(BASES[(i - 1) % len(BASES)], i)
        robots[i] = RobotModel(i, bx, by, CFG, BASES,
                               drain_factor=1 + rng.uniform(0, CFG.drain_variance))
    alloc = Allocator(CFG, BASES)
    stats = {'released': 0, 'completed': 0, 'dead': 0, 'min_gap': float('inf')}
    for step in range(int(seconds / dt)):
        if step % 5 == 0 and rng.random() < 0.6:
            alloc.add_task(**random_task(rng))
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            for kind, tid, _, at in robots[a.robot_id].assign(spec_of(a.task)):
                alloc.on_released(a.robot_id, tid, robots[a.robot_id].battery, at); stats['released'] += 1
        for r in robots.values():
            others = [(o.x, o.y) for o in robots.values() if o is not r]
            for kind, tid, reason, at in r.step(dt, others):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid); stats['completed'] += 1
                else:
                    alloc.on_released(r.id, tid, r.battery, at); stats['released'] += 1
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

def test_bays_are_far_enough_apart_for_every_robot_id():
    pts = [bay_point((500, 300), i) for i in range(1, 41)]
    gap = min(math.dist(pts[i], pts[j]) for i in range(len(pts)) for j in range(i + 1, len(pts)))
    assert gap >= 2 * CFG.robot_radius + 8


def _two_robot_crossing(start_a, goal_a, start_b, goal_b, seconds=40):
    a = RobotModel(1, *start_a, CFG, BASES); b = RobotModel(2, *start_b, CFG, BASES)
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
    _, _, gap = _two_robot_crossing((100, 100), (700, 500), (100, 500), (700, 100))
    assert gap >= 2 * CFG.robot_radius - 1e-6


def test_task_on_top_of_parked_robot_is_still_reachable():
    parked = RobotModel(2, 400, 300, CFG, BASES)
    r = RobotModel(1, 100, 300, CFG, BASES)
    r.assign(TaskSpec(1, 400, 300, 3.0))
    for _ in range(600):
        r.step(0.1, [(parked.x, parked.y)])
    assert r.workload == 1


def test_swarm_never_overlaps():
    stats, _ = simulate(seconds=300, seed=2)
    assert stats['min_gap'] >= 2 * CFG.robot_radius - 1e-6


# --- exact positions ---------------------------------------------------------

def test_robot_works_exactly_on_the_task_point_when_unobstructed():
    r = RobotModel(1, *bay_point(BASES[0], 1), CFG, BASES, drain_factor=1.0)
    r.assign(TaskSpec(1, 400.0, 100.0, 5.0, 3))
    for _ in range(3000):
        r.step(0.1, [])
        if r.state == WORKING:
            break
    assert r.state == WORKING
    assert math.hypot(r.x - 400.0, r.y - 100.0) <= 2.0


def test_charging_robot_sits_exactly_in_a_bay():
    r = RobotModel(7, 500.0, 120.0, CFG, BASES, drain_factor=1.0)
    r.battery = 20.0
    for _ in range(4000):
        r.step(0.1, [])
        if r.state == CHARGING:
            break
    bays = [bay_point(BASES[1], i) for i in range(1, 21)]
    assert r.state == CHARGING
    assert min(math.hypot(r.x - bx, r.y - by) for bx, by in bays) <= 2.0


def test_robot_whose_inner_bay_is_walled_in_docks_at_a_free_bay():
    """Regression: inner spiral bays are enclosed by robots charging in the outer ones
    (bays are 34 apart; passing between two parked robots needs 52). A returning robot
    used to circle the pad until its battery ran out."""
    parked = [bay_point(BASES[1], i) for i in range(4, 16)]          # outer ring occupied
    r = RobotModel(3, 600.0, 160.0, SwarmConfig(drain_noise=0.0), BASES, drain_factor=1.0)
    r.battery = 25.0
    r._start_return()
    for _ in range(600):
        r.step(0.1, parked)
        if r.state == CHARGING:
            break
    assert r.state == CHARGING and r.battery > 15.0                   # got in, without a long detour
    assert all(math.hypot(r.x - px, r.y - py) >= 2 * CFG.robot_radius - 1e-6 for px, py in parked)


# --- chance-constrained eligibility ------------------------------------------

def test_chance_margin_grows_with_the_mission():
    em = EnergyModel(CFG, BASES)                 # risk_epsilon = 0.01 by default
    legacy = EnergyModel(SwarmConfig(risk_epsilon=0.0), BASES)
    # short mission: fixed 20 % reserve refuses a 26 % robot, the risk rule accepts it
    assert not legacy.affordable(26.0, 10.0)
    assert em.affordable(26.0, 10.0)
    # long mission: fixed reserve accepts a 75 % robot, the risk rule wants more margin
    assert legacy.affordable(75.0, 50.0)
    assert not em.affordable(75.0, 50.0)


def test_smaller_risk_means_bigger_margin():
    needs = [EnergyModel(SwarmConfig(risk_epsilon=e), BASES).planned_need(20.0)
             for e in (0.2, 0.05, 0.01, 0.001)]
    assert needs == sorted(needs) and needs[0] > 20.0


def test_zero_risk_epsilon_is_the_legacy_fixed_reserve():
    em = EnergyModel(SwarmConfig(risk_epsilon=0.0), BASES)
    assert not em.chance_constrained
    assert em.affordable(40.0, 20.0) and not em.affordable(39.9, 20.0)


def test_robot_on_charger_with_empty_battery_charges_instead_of_dying():
    r = RobotModel(1, *bay_point(BASES[0], 1), CFG, BASES)
    r.state, r.battery = CHARGING, 0.0
    r.step(0.1)
    assert r.state == CHARGING and r.battery > 0


def test_idle_robot_away_from_base_tops_up_when_nobody_uses_it():
    r = RobotModel(1, 300, 120, CFG, BASES)
    r.set_battery(60.0)                          # above low_battery_return, below resume_charge
    run(r, CFG.idle_charge_after - 1)
    assert r.state == IDLE
    run(r, 2)
    assert r.state == RETURNING


def test_mission_noise_changes_real_drain_but_not_the_plan():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.2), BASES, rng=random.Random(5))
    assert r.assign(TaskSpec(1, 200, 300, 4.0)) == []
    assert r.mission_drain != 1.0
    quiet = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0), BASES)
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
    em = EnergyModel(SwarmConfig(loaded_drain=1.3), BASES)
    need = em.mission_energy(100, 300, 300, 300, 4.0, drop=(600, 300))
    # 200 to pickup + 4 work + 300 loaded (x1.3) + 100 from drop-off to base (500,300)
    assert abs(need - (200 * 0.03 + 4.0 + 300 * 0.03 * 1.3 + 100 * 0.03)) < 1e-9


def test_transport_goes_load_carry_unload_and_ends_at_dropoff():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0), BASES)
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
    assert math.hypot(r.x - 600, r.y - 300) <= 2.0


def test_carrying_a_load_drains_more_than_driving_empty():
    cfg = SwarmConfig(drain_noise=0.0, loaded_drain=1.5)
    empty, loaded = RobotModel(1, 100, 100, cfg, BASES), RobotModel(2, 100, 100, cfg, BASES)
    empty.task = TaskSpec(1, 500, 100, 1.0); empty.state = EXECUTING
    loaded.task = _transport(2, (100, 100), (500, 100)); loaded.state = CARRYING
    for _ in range(50):                         # 5 s at 40 units/s: both still driving
        empty.step(0.1); loaded.step(0.1)
    used_e, used_l = 100 - empty.battery, 100 - loaded.battery
    assert abs(used_l / used_e - 1.5) < 1e-6


def test_abort_while_carrying_sets_the_load_down_and_next_robot_carries_on():
    cfg = SwarmConfig(drain_noise=0.0)
    r1 = RobotModel(1, 300, 300, cfg, BASES)
    r1.task = _transport(5); r1.state = CARRYING
    for _ in range(30):
        r1.step(0.1)
    r1.set_battery(6.0)
    ev = r1.step(0.1)
    assert len(ev) == 1 and ev[0][:3] == ('released', 5, 'low_battery')
    x, y = ev[0][3]
    assert 300 < x < 600 and abs(y - 300) < 30         # dropped part-way along the route
    a = Allocator(cfg, BASES)
    t = a.add_task(300, 300, 3, 4.0, kind=TRANSPORT, drop=(600, 300))
    t.status, t.assigned_to = ASSIGNED, 1
    a.on_released(1, t.id, 6.0, at=(x, y))
    assert (t.x, t.y) == (x, y) and t.relocated == 1 and t.status == PENDING
    r2 = RobotModel(2, 500, 300, cfg, BASES)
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
        r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0), BASES)
        r.assign(TaskSpec(1, 300, 300, 2.0, 1, k, work_time=KINDS[k].work_time))
        etas[k] = r.eta()
    assert etas[PICK] < etas[SCAN] < etas[RESTOCK]
    assert abs(etas[RESTOCK] - (200 / CFG.speed + KINDS[RESTOCK].work_time)) < 1e-9


def test_eta_counts_down_and_progress_reaches_one():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0), BASES)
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


def test_random_tasks_follow_the_kind_rules():
    rng = random.Random(4)
    seen = set()
    for _ in range(300):
        kw = random_task(rng)
        seen.add(kw['kind'])
        lo, hi = KINDS[kw['kind']].work_energy
        assert lo <= kw['work_cost'] <= hi
        pts = [(kw['x'], kw['y'])] + ([kw['drop']] if kw['drop'] else [])
        assert all(math.dist(p, b) >= 130 for p in pts for b in BASES)   # never inside a charging pad
        if kw['kind'] == TRANSPORT:
            assert math.hypot(kw['drop'][0] - kw['x'], kw['drop'][1] - kw['y']) >= 150
        else:
            assert kw['drop'] is None
    assert seen == set(KINDS)


def test_transport_without_dropoff_is_rejected_and_single_point_ignores_one():
    a = Allocator(CFG, BASES)
    try:
        a.add_task(100, 100, 1, 3.0, kind=TRANSPORT)
        assert False, 'expected ValueError'
    except ValueError:
        pass
    t = a.add_task(100, 100, 1, 3.0, kind=SCAN, drop=(500, 500))
    assert t.drop is None and t.work_time == KINDS[SCAN].work_time


# --- busy robots claim their next task (finish-time bidding) -------------------

def _busy_robot(cfg, rid=1):
    """Robot rid, nearly done with a pick at (600, 120)."""
    r = RobotModel(rid, 590, 120, cfg, BASES)
    assert r.assign(TaskSpec(90, 600, 120, 2.0, 1, PICK, work_time=3.0)) == []
    while r.state != WORKING:
        r.step(0.1)
    return r


def test_nearly_free_robot_next_door_beats_a_far_idle_robot():
    cfg = SwarmConfig(drain_noise=0.0)
    near = _busy_robot(cfg, 1)
    far = RobotModel(2, *bay_point(BASES[0], 2), cfg, BASES)        # idle at base 1, ~520 away
    a = Allocator(cfg, BASES)
    cur = a.add_task(600, 120, 1, 2.0, kind=PICK); cur.id = 90; a.tasks = {90: cur}
    cur.status, cur.assigned_to = ASSIGNED, 1
    a.update_robot(near.view()); a.update_robot(far.view())
    t = a.add_task(640, 160, 3, 2.0, kind=PICK)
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
    far = RobotModel(2, *bay_point(BASES[0], 2), cfg, BASES)
    a = Allocator(cfg, BASES)
    cur = a.add_task(600, 120, 1, 2.0); cur.id = 90; a.tasks = {90: cur}; cur.status = ASSIGNED
    a.update_robot(near.view()); a.update_robot(far.view())
    a.add_task(640, 160, 3, 2.0)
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
    assert r.assign(TaskSpec(8, 650, 150, 2.0, 2, PICK, work_time=3.0)) == []
    r.set_battery(5.5)
    ev = r.step(0.1)
    assert [e[:2] for e in ev] == [('released', 90), ('released', 8)]
    assert r.queued is None and r.state == RETURNING


# --- planned relays for transports too long for one robot ---------------------

DEMANDING = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)


def test_overlong_transport_is_split_into_serviceable_relay_legs():
    cfg = SwarmConfig(**DEMANDING)
    a = Allocator(cfg, BASES)
    t = a.add_task(300, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))
    assert not a.energy.is_serviceable(300, 120, 3.0, (900, 480))    # too long for one robot
    _, events = a.plan()
    assert events[0][0] == 'relay' and a.relay_count == 1
    legs = sorted((x for x in a.tasks.values() if x.root == t.id), key=lambda x: x.leg)
    assert len(legs) == t.legs >= 2 and legs[-1].drop == (900, 480)
    for prev, nxt in zip(legs, legs[1:]):
        assert prev.next_leg == nxt.id and prev.drop == (nxt.x, nxt.y)   # load handed on at each relay
        assert nxt.status == 'Blocked'
    for leg in legs:
        assert a.energy.is_serviceable(leg.x, leg.y, leg.work_cost, leg.drop)
        assert all(math.dist(leg.drop, b) >= 130 - 1e-6 for b in BASES)   # relay points off the pads


def test_relay_legs_unblock_in_order_and_the_job_counts_once():
    a = Allocator(SwarmConfig(**DEMANDING), BASES)
    t = a.add_task(300, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))
    a.plan()
    legs = sorted((x for x in a.tasks.values() if x.root == t.id), key=lambda x: x.leg)
    for i, leg in enumerate(legs):
        a.on_completed(1, leg.id)
        if i + 1 < len(legs):
            assert legs[i + 1].status == PENDING and a.jobs_completed == 0
    assert a.jobs_completed == 1


def test_relay_point_on_a_base_centre_is_pushed_off_the_pad():
    a = Allocator(SwarmConfig(**DEMANDING), BASES)
    t = a.add_task(100, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))   # midpoint = base 2 centre
    for p in a._relay_points(t):
        assert all(math.dist(p, b) >= 130 - 1e-6 for b in BASES)


def test_relay_split_off_leaves_overlong_transport_infeasible():
    a = Allocator(SwarmConfig(**DEMANDING, relay_split=0.0), BASES)
    t = a.add_task(300, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))
    _, events = a.plan()
    assert t.status == INFEASIBLE and events[0][0] == 'infeasible'


# --- online drain learning ---------------------------------------------------

def _learning_run(drain, missions=8, seed=0):
    """Run one robot with a known real drain through several missions, letting the
    allocator watch its broadcasts and completions. Returns the allocator."""
    cfg = SwarmConfig(drain_noise=0.0)
    r = RobotModel(1, *bay_point(BASES[1], 1), cfg, BASES, drain_factor=drain)
    a = Allocator(cfg, BASES)
    rng = random.Random(seed)
    for _ in range(missions):
        t = a.add_task(rng.uniform(560, 900), rng.uniform(60, 160), 3, 3.0, kind=PICK)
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
    a = Allocator(SwarmConfig(learn_drain=0.0), BASES)
    assert a.drain_estimate(3) == (None, None)


# --- liveness: lost assignments and silent robots --------------------------------

def test_lost_assignment_is_reauctioned_after_grace_period():
    r1 = RobotModel(1, 100, 300, CFG, BASES)
    a = Allocator(CFG, BASES)
    a.update_robot(r1.view(), now=0.0)
    t = a.add_task(300, 200, 1, 3.0)
    (asg,), _ = a.plan()
    assert asg.robot_id == 1 and t.status == ASSIGNED
    # the TaskAssignment never arrives: the robot keeps reporting IDLE with no task
    for step in range(1, 11):
        now = step * 0.2
        a.update_robot(r1.view(), now=now)
        a.check_liveness(now)
    assert t.status == ASSIGNED                       # still inside the grace period at 2.0 s
    a.update_robot(r1.view(), now=2.4)
    events = a.check_liveness(2.4)
    assert t.status == PENDING and t.assigned_to == -1 and a.handoff_count == 1
    assert events and events[0][0] == 'handoff' and events[0][2] == t.id
    assert t.refused.get(1) is not None              # retry guard: no win/lose loop on a deaf robot
    assert a.plan()[0] == []                          # R1 isn't re-offered it until it gains battery


def test_confirmed_assignment_is_not_reauctioned():
    r1 = RobotModel(1, 100, 300, CFG, BASES)
    a = Allocator(CFG, BASES)
    a.update_robot(r1.view(), now=0.0)
    t = a.add_task(300, 200, 1, 3.0)
    a.plan()
    assert r1.assign(spec_of(t)) == []                # the message arrives
    for step in range(1, 30):
        r1.step(0.1)
        a.update_robot(r1.view(), now=step * 0.2)
        assert a.check_liveness(step * 0.2) == []
    assert t.status == ASSIGNED and t.assigned_to == 1


def test_silent_robot_is_dropped_and_its_task_reauctioned():
    r1 = RobotModel(1, 100, 300, CFG, BASES)
    r2 = RobotModel(2, 500, 300, CFG, BASES)
    a = Allocator(CFG, BASES)
    a.update_robot(r1.view(), now=0.0); a.update_robot(r2.view(), now=0.0)
    t = a.add_task(150, 300, 1, 4.0)
    (asg,), _ = a.plan()
    assert asg.robot_id == 1
    r1.assign(spec_of(t)); r1.step(0.1)
    a.update_robot(r1.view(), now=0.1)
    # robot 1's process dies: only robot 2 keeps reporting
    for step in range(1, 20):
        now = 0.1 + step * 0.2
        a.update_robot(r2.view(), now=now)
        a.check_liveness(now)
    assert 1 not in a.robots and t.status == PENDING and a.handoff_count == 1
    (again,), _ = a.plan()
    assert again.robot_id == 2
    t2 = a.add_task(160, 300, 1, 4.0)                 # a silent robot never wins new work
    a.plan()
    assert t2.assigned_to != 1


def test_robot_that_reports_again_rejoins_the_pool():
    a = Allocator(CFG, BASES)
    r1 = RobotModel(1, 100, 300, CFG, BASES)
    a.update_robot(r1.view(), now=0.0)
    a.check_liveness(10.0)
    assert 1 not in a.robots
    a.update_robot(r1.view(), now=10.1)
    assert 1 in a.robots


def test_late_release_from_dropped_robot_does_not_undo_reauction():
    r1 = RobotModel(1, 100, 300, CFG, BASES)
    r2 = RobotModel(2, 500, 300, CFG, BASES)
    a = Allocator(CFG, BASES)
    a.update_robot(r1.view(), now=0.0); a.update_robot(r2.view(), now=0.0)
    t = a.add_task(150, 300, 1, 4.0)
    a.plan()
    r1.assign(spec_of(t)); r1.step(0.1)
    a.update_robot(r1.view(), now=0.1)
    a.update_robot(r2.view(), now=3.5)
    a.check_liveness(3.5)                             # R1 stalled: dropped, task re-auctioned
    (asg,), _ = a.plan()
    assert asg.robot_id == 2 and t.assigned_to == 2
    handoffs = a.handoff_count
    a.on_released(1, t.id, 30.0)                      # R1 wakes up and gives back its old copy
    assert t.status == ASSIGNED and t.assigned_to == 2 and a.handoff_count == handoffs


# --- conformal risk gate and heavy-tailed drain --------------------------------

def _fill_residuals(a, values):
    for v in values:
        a.residuals.append(v)


def test_conformal_multiplier_is_the_conformal_quantile_of_residuals():
    cfg = SwarmConfig(risk_method=1.0, risk_epsilon=0.01, learn_drain=0.0)
    a = Allocator(cfg, BASES)
    _fill_residuals(a, [1.0 + i / 1000 for i in range(199)])     # 1.000 .. 1.198
    k = math.ceil((199 + 1) * (1 - 0.01))                        # 198th smallest
    assert abs(a.gate_multiplier(1) - a.energy.drain_mean * (1.0 + (k - 1) / 1000)) < 1e-9


def test_conformal_falls_back_to_gaussian_until_it_has_enough_residuals():
    a = Allocator(SwarmConfig(risk_method=1.0, risk_epsilon=0.01), BASES)
    _fill_residuals(a, [1.0] * 98)                               # needs >= 99 at eps 0.01
    assert a.gate_multiplier(1) is None
    a.residuals.append(1.0)
    assert a.gate_multiplier(1) is not None


def test_gaussian_method_ignores_residuals():
    a = Allocator(SwarmConfig(risk_method=0.0), BASES)
    _fill_residuals(a, [1.0] * 500)
    assert a.gate_multiplier(1) is None


def test_learning_records_an_out_of_sample_residual():
    a = _learning_run(1.15, missions=3)
    assert len(a.residuals) == 3 and all(0.5 < r < 2.0 for r in a.residuals)


def test_drain_spike_scales_the_hidden_mission_drain():
    cfg = SwarmConfig(drain_noise=0.0, drain_spike_prob=1.0, drain_spike_size=0.5)
    r = RobotModel(1, 100, 300, cfg, BASES)
    assert r.assign(TaskSpec(1, 300, 300, 2.0, 1, PICK)) == []
    assert abs(r.mission_drain - 1.5) < 1e-9


def test_spikes_off_keeps_the_random_stream_unchanged():
    a = RobotModel(1, 100, 300, SwarmConfig(), BASES)
    b = RobotModel(1, 100, 300, SwarmConfig(drain_spike_prob=0.0), BASES)
    a.assign(TaskSpec(1, 300, 300, 2.0, 1, PICK)); b.assign(TaskSpec(1, 300, 300, 2.0, 1, PICK))
    assert a.mission_drain == b.mission_drain


def _violation_rate(method, rng, train=2000, test=20000, p=0.05, size=0.5, eps=0.01):
    """Residuals are mission-drain factors with rare spikes; how often does a fresh
    mission's factor exceed what the gate budgeted?"""
    def draw():
        f = max(0.5, rng.gauss(1.0, 0.1))
        return f * (1 + size) if rng.random() < p else f
    cfg = SwarmConfig(risk_method=method, risk_epsilon=eps, learn_drain=0.0,
                      drain_variance=0.0, drain_noise=0.1, conformal_window=train)
    a = Allocator(cfg, BASES)
    _fill_residuals(a, [draw() for _ in range(train)])
    m = a.gate_multiplier(1)
    if m is None:                                                # Gaussian with the assumed noise
        m = a.energy.drain_mean + a.energy.z * a.energy.drain_sd
    return sum(draw() > m for _ in range(test)) / test


def test_conformal_keeps_its_promise_under_rare_spikes_and_gaussian_does_not():
    rng = random.Random(7)
    assert _violation_rate(1.0, rng) <= 0.015                    # conformal: about eps
    assert _violation_rate(2.0, rng) > 0.025                     # Gaussian fit to the same data
    assert _violation_rate(0.0, rng) > 0.025                     # Gaussian with assumed noise


# --- warehouse layout and Nav2-driven (external) motion -------------------------

from battery_swarm.core.layout import WAREHOUSE_SHELVES, SHELF_CLEAR, inside


def test_task_points_stay_clear_of_shelves():
    rng = random.Random(3)
    for _ in range(400):
        kw = random_task(rng, obstacles=WAREHOUSE_SHELVES)
        pts = [(kw['x'], kw['y'])] + ([kw['drop']] if kw['drop'] else [])
        assert not any(inside(x, y, WAREHOUSE_SHELVES, SHELF_CLEAR) for x, y in pts)


def test_relay_points_are_pushed_out_of_shelves():
    a = Allocator(SwarmConfig(**DEMANDING), BASES, obstacles=WAREHOUSE_SHELVES)
    x0, y0, x1, y1 = WAREHOUSE_SHELVES[1]                       # the middle segment of the top row
    row = (y0 + y1) / 2                                         # straight route runs through it
    t = a.add_task(x0 - 30, row, 1, 4.0, kind=TRANSPORT, drop=(x1 + 30, row))
    a.update_robot(RobotModel(1, *bay_point(BASES[0], 1), SwarmConfig(**DEMANDING), BASES).view())
    a.plan()
    legs = [r for r in a.tasks.values() if r.root == t.id]
    assert len(legs) > 1
    for leg in legs:
        assert not inside(leg.x, leg.y, WAREHOUSE_SHELVES, SHELF_CLEAR / 2)


def _nav_robot():
    r = RobotModel(1, 300, 300, SwarmConfig(drain_noise=0.0), BASES, drain_factor=1.0)
    r.external_nav = True
    return r


def test_external_nav_requests_a_goal_and_does_not_move_itself():
    r = _nav_robot()
    assert r.assign(TaskSpec(1, 600, 300, 2.0, 1, PICK)) == []
    b0 = r.battery
    r.step(0.1)
    assert r.nav_goal == (600, 300) and (r.x, r.y) == (300, 300) and r.battery == b0


def test_external_nav_charges_energy_for_the_path_actually_driven():
    r = _nav_robot()
    r.sync_pose(300, 300)                                       # the node always syncs before stepping
    r.assign(TaskSpec(1, 600, 300, 2.0, 1, PICK))
    r.step(0.1)
    b0 = r.battery
    r.sync_pose(340, 330)                                       # Nav2 drove 50 units (a detour)
    assert abs((b0 - r.battery) - 50 * CFG.energy_per_unit) < 1e-9


def test_external_nav_arrives_only_when_nav2_reports_success():
    r = _nav_robot()
    r.assign(TaskSpec(1, 600, 300, 2.0, 1, PICK))
    r.step(0.1)
    r.sync_pose(599, 301)
    r.step(0.1)
    assert r.state == EXECUTING                                 # close, but Nav2 hasn't said so
    r.nav_succeeded((600, 300))
    r.step(0.1)
    assert r.state == WORKING and r.nav_goal is None            # working: no navigation request


def test_external_nav_returning_robot_requests_a_bay():
    r = _nav_robot()
    r.set_battery(20.0)
    r.step(0.1)                                                 # idle, low -> heads home
    r.step(0.1)                                                 # ...and asks for a bay
    assert r.state == RETURNING and r.nav_goal is not None
    assert min(math.hypot(r.nav_goal[0] - bx, r.nav_goal[1] - by) for bx, by in BASES) < 110


# --- Gazebo support files -------------------------------------------------------

def test_gazebo_coordinates_round_trip_and_flip_y():
    from battery_swarm.gazebo_sim import to_map, to_world
    X, Y = to_world(100, 50)                       # near the top of the dashboard map
    assert abs(X - 2.5) < 1e-9 and abs(Y - 13.75) < 1e-9      # ...is high Y in Gazebo
    assert all(abs(a - b) < 1e-9 for a, b in zip(to_map(X, Y), (100, 50)))


def test_gazebo_run_files_are_valid_for_ros(tmp_path):
    import yaml
    from battery_swarm.gazebo_sim import MAP_RES, S, write_run_files
    paths = write_run_files(str(tmp_path), 2)
    for p in paths['nav2'] + [paths['bridge']]:
        text = open(p).read()
        assert '&id' not in text and '*id' not in text            # ROS rejects YAML aliases
        yaml.safe_load(text)
    raw = open(tmp_path / 'warehouse.pgm', 'rb').read().split(b'\n', 3)
    cols, rows = map(int, raw[1].split())
    cell = lambda x, y: raw[3][int((y * S) / MAP_RES) * cols + int((x * S) / MAP_RES)]   # map units
    x0, y0, x1, y1 = WAREHOUSE_SHELVES[0]
    assert cell((x0 + x1) / 2, (y0 + y1) / 2) == 0                # shelf: occupied
    assert cell(500, 300) == 254                                  # base: free
    assert 'robot_2' in open(paths['world']).read()


# --- Nav2 backend robustness (review fixes) ---------------------------------------

def test_first_pose_sync_snaps_without_charging():
    r = _nav_robot()                                            # model believes (300, 300)
    b0 = r.battery
    r.sync_pose(700, 100)                                       # Gazebo says it is elsewhere
    assert (r.x, r.y) == (700, 100) and r.battery == b0


def test_unreachable_bay_is_blocked_and_another_is_chosen():
    r = _nav_robot()
    r.sync_pose(300, 300)
    r.set_battery(20.0)
    r.step(0.1); r.step(0.1)
    first = r.nav_goal
    assert r.state == RETURNING and first is not None
    assert r.nav_failed(first) == []                            # Nav2 couldn't get in
    r.step(0.1)
    assert r.nav_goal is not None and r.nav_goal != first


def test_unreachable_task_is_given_back_after_repeated_failures():
    r = _nav_robot()
    r.sync_pose(300, 300)
    r.assign(TaskSpec(4, 600, 300, 2.0, 1, PICK))
    r.step(0.1)
    goal = r.nav_goal
    assert r.nav_failed(goal) == [] and r.nav_failed(goal) == []
    ev = r.nav_failed(goal)
    assert ev == [('released', 4, 'unreachable', None)] and r.state == IDLE and r.task is None


def test_returning_robot_keeps_its_bay_while_it_stays_free():
    r = _nav_robot()
    r.sync_pose(300, 300)
    r.set_battery(20.0)
    r.step(0.1); r.step(0.1)
    first = r.nav_goal
    for _ in range(30):                                         # several 1 s retargets
        r.step(0.1)
        r.sync_pose(r.x + 1, r.y)                               # creeping along: nearest bay may change
    assert r.nav_goal == first


# --- ponytail review fixes ----------------------------------------------------------

def test_abort_check_uses_nav2_path_length_around_a_shelf():
    r = _nav_robot()
    r.sync_pose(180, 110)                                       # aisle between two shelf rows
    r.set_battery(22.0)                                         # enough for the straight-line mission
    assert r.assign(TaskSpec(5, 180, 40, 0.5, 1, PICK)) == []   # straight line: easily affordable
    r.step(0.1)
    assert r.state == EXECUTING
    r.nav_feedback(r.nav_goal, 330.0)                           # Nav2: 330 units around the shelf end
    ev = r.step(0.1)
    assert ev and ev[0][:3] == ('released', 5, 'low_battery')


def test_conformal_window_is_big_enough_for_small_epsilon():
    a = Allocator(SwarmConfig(risk_method=1.0, risk_epsilon=0.001), BASES)
    assert a.residuals.maxlen >= 1000                           # needs >= 999 samples at eps 0.001


def test_spikes_do_not_compound_without_mission_noise():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0, drain_spike_prob=1.0, drain_spike_size=0.5), BASES)
    for tid in (1, 2, 3):
        assert r.assign(TaskSpec(tid, 300, 300, 2.0, 1, PICK)) == []
        r.task, r.state = None, IDLE
    assert abs(r.mission_drain - 1.5) < 1e-9


# --- limited chargers with a queue (C3) -------------------------------------------

LIMITED = dict(bays_per_base=2.0, idle_drain=0.05, drain_noise=0.0)


def _chargers(k=2):
    return [bay_point(b, i) for b in BASES for i in range(1, k + 1)]


def test_returning_robot_queues_when_every_charger_is_taken_then_charges():
    cfg = SwarmConfig(**LIMITED)
    r = RobotModel(1, 300, 300, cfg, BASES)
    r.set_battery(30.0)
    busy = _chargers()                                          # someone on every charger
    for _ in range(200):
        r.step(0.1, busy)
    assert r.state == RETURNING and r.bay is None               # waiting, not charging
    free = busy[1:]                                             # one charger frees up
    for _ in range(300):
        r.step(0.1, free)
        if r.state == CHARGING:
            break
    assert r.state == CHARGING and r.bay == busy[0]


def test_queueing_robot_pays_standby_drain():
    cfg = SwarmConfig(**LIMITED)
    r = RobotModel(1, *bay_point(BASES[1], 9), cfg, BASES)     # near base 2, all chargers taken
    r.set_battery(30.0)
    r.step(0.1, _chargers())
    b0 = r.battery
    for _ in range(100):
        r.step(0.1, _chargers())
    assert b0 - r.battery > 0.4                                 # ~10 s x 0.05 %/s (plus a little driving)


def test_charged_idle_robot_leaves_the_charger_when_chargers_are_limited():
    cfg = SwarmConfig(**LIMITED)
    r = RobotModel(1, *bay_point(BASES[0], 1), cfg, BASES)     # parked on a charger, full battery
    assert r.bay is not None
    for _ in range(100):
        r.step(0.1)
    assert r.bay is None and r.state == IDLE
    assert min(math.hypot(r.x - c[0], r.y - c[1]) for c in _chargers()) > 50


def test_robot_on_a_bay_that_is_not_a_charger_does_not_charge():
    cfg = SwarmConfig(**LIMITED)
    r = RobotModel(1, *bay_point(BASES[0], 9), cfg, BASES)     # bay 9: not one of the 2 chargers
    r.set_battery(60.0)
    for _ in range(20):
        r.step(0.1)
    assert r.battery <= 60.0


def test_charger_aware_gate_budgets_the_queue_at_the_end_base():
    busy = [RobotModel(10 + i, *c, SwarmConfig(**LIMITED), BASES) for i, c in enumerate(_chargers())]
    for b in busy:
        b.state = CHARGING
    def need(aware):
        cfg = SwarmConfig(**LIMITED, charger_aware=aware)
        a = Allocator(cfg, BASES)
        a.update_robot(RobotModel(1, 300, 300, cfg, BASES).view())
        for b in busy:
            a.update_robot(b.view())
        t = a.add_task(450, 300, 1, 3.0)
        return a._bid(a.robots[1], t)[1]
    assert need(1.0) > need(0.0)                                # waiting for a charger costs standby energy


def test_unlimited_chargers_keep_the_old_behaviour():
    r = RobotModel(1, *bay_point(BASES[0], 1), SwarmConfig(drain_noise=0.0), BASES)
    for _ in range(50):
        r.step(0.1)
    assert r.bay is not None                                    # stays parked and charging as before


# --- drifting and correlated drain (C5) ------------------------------------------

def test_forgetting_keeps_the_drain_belief_able_to_track_a_change():
    def belief_after(forget):
        a = Allocator(SwarmConfig(drain_forget=forget), BASES)
        b = a.belief(1)
        for ratio in [1.0] * 30 + [1.4] * 10:                   # the robot's battery wears out
            if forget > 0:
                b.var += forget
            b.observe(ratio, 0.01)
        return b.mean
    assert belief_after(0.01) > belief_after(0.0) + 0.1         # forgetting follows the new drain


def test_allocator_applies_forgetting_when_it_learns():
    a = _learning_run(1.15, missions=3)
    plain = a.belief(1).var
    cfg = SwarmConfig(drain_noise=0.0, drain_forget=0.01)
    a2 = Allocator(cfg, BASES)
    r = RobotModel(1, *bay_point(BASES[1], 1), cfg, BASES, drain_factor=1.15)
    rng = random.Random(0)
    for _ in range(3):
        t = a2.add_task(rng.uniform(560, 900), rng.uniform(60, 160), 3, 3.0, kind=PICK)
        r.set_battery(100.0); a2.update_robot(r.view())
        for asg in a2.plan()[0]:
            r.assign(spec_of(asg.task))
        for _ in range(800):
            a2.update_robot(r.view()); ev = r.step(0.1)
            for kind, tid, *_ in ev:
                if kind == 'completed':
                    a2.on_completed(1, tid)
            if ev:
                break
        a2.update_robot(r.view())
    assert a2.belief(1).var > plain                             # stays less certain: can follow drift


def test_battery_aging_makes_each_mission_hungrier():
    r = RobotModel(1, 100, 300, SwarmConfig(drain_noise=0.0, drain_aging=0.01), BASES, drain_factor=1.0)
    for tid in (1, 2, 3):
        r.assign(TaskSpec(tid, 300, 300, 2.0, 1, PICK)); r.task, r.state = None, IDLE
    assert abs(r.drain_factor - 1.01 ** 3) < 1e-9


def test_common_drain_factor_is_shared_and_varies_over_time():
    cfg = SwarmConfig(drain_noise=0.0, drain_common_amp=0.2, drain_common_period=40.0)
    a, b = RobotModel(1, 100, 300, cfg, BASES), RobotModel(2, 500, 300, cfg, BASES)
    for r in (a, b):
        for _ in range(100):                                    # 10 s = a quarter period: peak
            r.step(0.1)
        r.assign(TaskSpec(r.id, 300, 300, 2.0, 1, PICK))
    assert abs(a.mission_drain - 1.2) < 1e-6 and abs(b.mission_drain - 1.2) < 1e-6


# --- engineering: launch overrides, task pruning, allocator state file -----------

def test_launch_overrides_parse_known_fields_and_reject_typos():
    from battery_swarm.ros_params import parse_overrides
    assert parse_overrides('risk_method=1, bays_per_base=2') == {'risk_method': 1.0, 'bays_per_base': 2.0}
    assert parse_overrides('') == {}
    try:
        parse_overrides('risk_methd=1')
        assert False, 'typo accepted'
    except ValueError:
        pass


def test_finished_tasks_are_pruned_so_memory_stays_bounded():
    a = Allocator(CFG, BASES)
    for _ in range(6000):
        a.add_task(300, 300, 1, 2.0).status = COMPLETED
    open_task = a.add_task(300, 300, 1, 2.0)
    a.plan()
    assert len(a.tasks) <= 5001 and open_task.id in a.tasks


def test_allocator_state_round_trips_through_a_file(tmp_path):
    a = _learning_run(1.3, missions=4)
    t = a.add_task(400, 200, 2, 3.0, kind=TRANSPORT, drop=(700, 200))
    path = tmp_path / 'alloc.json'
    a.save(str(path))
    b = Allocator(SwarmConfig(drain_noise=0.0), BASES)
    b.load(str(path))
    assert b.tasks[t.id].drop == (700, 200) and b.tasks[t.id].kind == TRANSPORT
    assert abs(b.belief(1).mean - a.belief(1).mean) < 1e-12 and b.belief(1).n == a.belief(1).n
    assert b.add_task(1, 1, 1, 1.0).id == t.id + 1               # ids continue, never reused


def test_low_robot_queues_at_its_base_instead_of_crossing_the_map_to_a_free_charger():
    cfg = SwarmConfig(**LIMITED)
    r = RobotModel(1, 470, 270, cfg, BASES, drain_factor=1.2)   # next to base 2, battery low
    r.set_battery(9.0)
    taken = [c for c in _chargers() if math.hypot(c[0] - 500, c[1] - 300) < 80]   # base 2 full
    taken += [c for c in _chargers() if c[0] > 700]                                # base 3 full
    r.step(0.1, taken); r.step(0.1, taken)
    assert r.state == RETURNING and r._base_target is None       # queue here: base 1 is too far


def test_task_cancels_a_pending_move_to_a_parking_spot():
    cfg = SwarmConfig(**LIMITED)
    r = RobotModel(1, *bay_point(BASES[2], 1), cfg, BASES)     # on a charger at base 3, full
    r.step(0.1)
    assert r._park is not None                                  # leaving for the ring
    assert r.assign(TaskSpec(7, 300, 100, 2.0, 1, PICK)) == []
    assert r._park is None                                      # after the task: no trip back to base 3
