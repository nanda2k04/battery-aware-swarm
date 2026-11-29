import math
import random

from battery_swarm.core.allocator import Allocator, ASSIGNED, COMPLETED, DrainBelief, INFEASIBLE, LOST_AFTER, PENDING
from battery_swarm.core.config import SwarmConfig, DEFAULT_BASES
from battery_swarm.core.energy import EnergyModel
from battery_swarm.core.layout import OpenFloor, bay_point
from battery_swarm.core.robot_model import (
    RobotModel, RobotView, TaskSpec, IDLE, EXECUTING, WORKING, CARRYING, RETURNING, CHARGING, DEAD)
from battery_swarm.core.tasks import KINDS, PICK, TRANSPORT, SCAN, RESTOCK


def spec_of(t):
    """What the allocator sends a robot (mirrors the TaskAssignment message)."""
    return TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time)

def OpenCfg(**kw):
    """The original open-floor layout: every test below was written for it (straight-line
    distances, three round pads). Warehouse-layout tests are at the end of the file."""
    return SwarmConfig(**{'warehouse_layout': 0.0, 'idle_charge_after': 10.0, **kw})


CFG = OpenCfg()
BASES = DEFAULT_BASES
OPEN = OpenFloor(BASES)                  # open-floor task generator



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
    r._bay_target = (500, 300)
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

def simulate(n_robots=18, seconds=400, seed=3, dt=0.1, cfg=None, on_step=None):
    CFG = cfg or globals()['CFG']
    rng = random.Random(seed)
    robots = {}
    alloc = Allocator(CFG, BASES)
    layout = alloc.energy.layout             # open floor: bay i at base i % 3, as before
    for i in range(1, n_robots + 1):
        bx, by = layout.start_bay(i - 1)
        robots[i] = RobotModel(i, bx, by, CFG, BASES,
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
        for r in robots.values():
            others = [(o.x, o.y) for o in robots.values() if o is not r]
            for kind, tid, reason, at in r.step(dt, others):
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
    harsh = OpenCfg(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5,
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
    r = RobotModel(3, 600.0, 160.0, OpenCfg(drain_noise=0.0), BASES, drain_factor=1.0)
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
    legacy = EnergyModel(OpenCfg(risk_epsilon=0.0), BASES)
    # short mission: fixed 20 % reserve refuses a 26 % robot, the risk rule accepts it
    assert not legacy.affordable(26.0, 10.0)
    assert em.affordable(26.0, 10.0)
    # long mission: fixed reserve accepts a 75 % robot, the risk rule wants more margin
    assert legacy.affordable(75.0, 50.0)
    assert not em.affordable(75.0, 50.0)


def test_smaller_risk_means_bigger_margin():
    needs = [EnergyModel(OpenCfg(risk_epsilon=e), BASES).planned_need(20.0)
             for e in (0.2, 0.05, 0.01, 0.001)]
    assert needs == sorted(needs) and needs[0] > 20.0


def test_zero_risk_epsilon_is_the_legacy_fixed_reserve():
    em = EnergyModel(OpenCfg(risk_epsilon=0.0), BASES)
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
    r = RobotModel(1, 100, 300, OpenCfg(drain_noise=0.2), BASES, rng=random.Random(5))
    assert r.assign(TaskSpec(1, 200, 300, 4.0)) == []
    assert r.mission_drain != 1.0
    quiet = RobotModel(1, 100, 300, OpenCfg(drain_noise=0.0), BASES)
    quiet.assign(TaskSpec(1, 200, 300, 4.0))
    assert quiet.mission_drain == 1.0


def test_risk_rule_cuts_handoffs_without_losing_throughput_under_harsh_drain():
    harsh = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)
    fixed = [simulate(seed=s, seconds=300, cfg=OpenCfg(**harsh, risk_epsilon=0.0)) for s in (1, 2)]
    risky = [simulate(seed=s, seconds=300, cfg=OpenCfg(**harsh)) for s in (1, 2)]
    ho = lambda runs: sum(a.handoff_count for _, a in runs)
    done = lambda runs: sum(st['completed'] for st, _ in runs)
    assert ho(risky) < ho(fixed) / 3
    assert done(risky) >= done(fixed)


# --- task kinds and transport ------------------------------------------------

def _transport(tid=1, pickup=(300.0, 300.0), drop=(600.0, 300.0), work=4.0):
    return TaskSpec(tid, *pickup, work, 3, TRANSPORT, *drop, KINDS[TRANSPORT].work_time)


def test_transport_mission_energy_includes_loaded_leg_and_return_from_dropoff():
    em = EnergyModel(OpenCfg(loaded_drain=1.3), BASES)
    need = em.mission_energy(100, 300, 300, 300, 4.0, drop=(600, 300))
    # 200 to pickup + 4 work + 300 loaded (x1.3) + 100 from drop-off to base (500,300)
    assert abs(need - (200 * 0.03 + 4.0 + 300 * 0.03 * 1.3 + 100 * 0.03)) < 1e-9


def test_transport_goes_load_carry_unload_and_ends_at_dropoff():
    r = RobotModel(1, 100, 300, OpenCfg(drain_noise=0.0), BASES)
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
    cfg = OpenCfg(drain_noise=0.0, loaded_drain=1.5)
    empty, loaded = RobotModel(1, 100, 100, cfg, BASES), RobotModel(2, 100, 100, cfg, BASES)
    empty.task = TaskSpec(1, 500, 100, 1.0); empty.state = EXECUTING
    loaded.task = _transport(2, (100, 100), (500, 100)); loaded.state = CARRYING
    for _ in range(50):                         # 5 s at 40 units/s: both still driving
        empty.step(0.1); loaded.step(0.1)
    used_e, used_l = 100 - empty.battery, 100 - loaded.battery
    assert abs(used_l / used_e - 1.5) < 1e-6


def test_abort_while_carrying_sets_the_load_down_and_next_robot_carries_on():
    cfg = OpenCfg(drain_noise=0.0)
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
        r = RobotModel(1, 100, 300, OpenCfg(drain_noise=0.0), BASES)
        r.assign(TaskSpec(1, 300, 300, 2.0, 1, k, work_time=KINDS[k].work_time))
        etas[k] = r.eta()
    assert etas[PICK] < etas[SCAN] < etas[RESTOCK]
    assert abs(etas[RESTOCK] - (200 / CFG.speed + KINDS[RESTOCK].work_time)) < 1e-9


def test_eta_counts_down_and_progress_reaches_one():
    r = RobotModel(1, 100, 300, OpenCfg(drain_noise=0.0), BASES)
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
        kw = OPEN.random_task(rng)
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
        raise AssertionError('expected ValueError')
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
    cfg = OpenCfg(drain_noise=0.0)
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
    cfg = OpenCfg(drain_noise=0.0, queue_ahead=0.0)
    near = _busy_robot(cfg, 1)
    far = RobotModel(2, *bay_point(BASES[0], 2), cfg, BASES)
    a = Allocator(cfg, BASES)
    cur = a.add_task(600, 120, 1, 2.0); cur.id = 90; a.tasks = {90: cur}; cur.status = ASSIGNED
    a.update_robot(near.view()); a.update_robot(far.view())
    a.add_task(640, 160, 3, 2.0)
    (asg,), _ = a.plan()
    assert asg.robot_id == 2


def test_queued_task_needs_battery_for_both_missions():
    cfg = OpenCfg(drain_noise=0.0)
    r = _busy_robot(cfg, 1)
    r.set_battery(22.0)                       # enough to finish the current pick, not two more trips
    far_task = TaskSpec(7, 950, 560, 3.0, 2, PICK, work_time=3.0)
    assert r.assign(far_task) == [('released', 7, 'insufficient_battery', None)]
    assert r.queued is None


def test_aborting_current_task_also_releases_the_queued_one():
    cfg = OpenCfg(drain_noise=0.0)
    r = _busy_robot(cfg, 1)
    assert r.assign(TaskSpec(8, 650, 150, 2.0, 2, PICK, work_time=3.0)) == []
    r.set_battery(5.5)
    ev = r.step(0.1)
    assert [e[:2] for e in ev] == [('released', 90), ('released', 8)]
    assert r.queued is None and r.state == RETURNING


# --- planned relays for transports too long for one robot ---------------------

DEMANDING = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)


def test_overlong_transport_is_split_into_serviceable_relay_legs():
    cfg = OpenCfg(**DEMANDING)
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
    a = Allocator(OpenCfg(**DEMANDING), BASES)
    t = a.add_task(300, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))
    a.plan()
    legs = sorted((x for x in a.tasks.values() if x.root == t.id), key=lambda x: x.leg)
    for i, leg in enumerate(legs):
        a.on_completed(1, leg.id)
        if i + 1 < len(legs):
            assert legs[i + 1].status == PENDING and a.jobs_completed == 0
    assert a.jobs_completed == 1


def test_relay_point_on_a_base_centre_is_pushed_off_the_pad():
    a = Allocator(OpenCfg(**DEMANDING), BASES)
    t = a.add_task(100, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))   # midpoint = base 2 centre
    for p in a._relay_points(t):
        assert all(math.dist(p, b) >= 130 - 1e-6 for b in BASES)


def test_relay_split_off_leaves_overlong_transport_infeasible():
    a = Allocator(OpenCfg(**DEMANDING, relay_split=0.0), BASES)
    t = a.add_task(300, 120, 3, 3.0, kind=TRANSPORT, drop=(900, 480))
    _, events = a.plan()
    assert t.status == INFEASIBLE and events[0][0] == 'infeasible'


# --- online drain learning ---------------------------------------------------

def _learning_run(drain, missions=8, seed=0):
    """Run one robot with a known real drain through several missions, letting the
    allocator watch its broadcasts and completions. Returns the allocator."""
    cfg = OpenCfg(drain_noise=0.0)
    r = RobotModel(1, *bay_point(BASES[1], 1), cfg, BASES, drain_factor=drain)
    a = Allocator(cfg, BASES)
    rng = random.Random(seed)
    for _ in range(missions):
        a.add_task(rng.uniform(560, 900), rng.uniform(60, 160), 3, 3.0, kind=PICK)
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
    a = Allocator(OpenCfg(learn_drain=0.0), BASES)
    assert a.drain_estimate(3) == (None, None)


# --- structured warehouse layout ------------------------------------------

from battery_swarm.core import layout as WL

WH = SwarmConfig(warehouse_layout=1.0)


def _samples(poly, step=2.0):
    for p, q in zip(poly, poly[1:]):
        n = max(1, int(math.hypot(q[0] - p[0], q[1] - p[1]) / step))
        for i in range(n + 1):
            yield p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n


def _random_spot(rng, w):
    return w.snap(rng.uniform(0, 1000), rng.uniform(0, 600))


def test_warehouse_routes_stay_out_of_racks_and_follow_one_way_aisles():
    w, rng = WL.Warehouse(), random.Random(7)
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
                    assert (q[1] - p[1]) * d > 0, (a, b, p, q)


def test_warehouse_route_around_a_rack_uses_the_one_way_loop():
    w = WL.Warehouse()
    a, b = (82.0, 200.0), (148.0, 200.0)       # either side of rack row 1: aisle 1 runs south, aisle 2 north
    pts = w.route(a, b)
    assert pts[0][1] > a[1]                     # leaves going south, not north
    assert w.dist(a, b) > 150                   # out the south end, across, up the next aisle (straight: 66)
    r = RobotModel(1, *a, WH, BASES, drain_factor=1.0)
    r.assign(TaskSpec(1, b[0], b[1], 1.0))
    done = False
    for _ in range(400):
        done = done or any(k == 'completed' for k, *_ in r.step(0.1))
        assert w.penetration(r.x, r.y, WH.robot_radius) < 1e-6
    assert done


def test_hand_placed_points_are_moved_out_of_racks():
    w = WL.Warehouse()
    assert w.snap(115.0, 200.0) == (82.0, 200.0)        # rack 1 centre -> its left face
    assert w.snap(126.0, 200.0) == (148.0, 200.0)       # nearer the right face
    assert w.snap(500.0, 550.0) == (500.0, 550.0)       # docks are open floor
    a = Allocator(WH, BASES)
    t = a.add_task(115.0, 200.0, 1, 2.0)
    assert w.penetration(t.x, t.y, WH.robot_radius) == 0.0


def test_warehouse_tasks_appear_where_that_work_happens():
    w, rng = WL.Warehouse(), random.Random(3)
    blk = lambda y: 'A' if WL.BLOCK_A[0] <= y <= WL.BLOCK_A[1] else 'B' if WL.BLOCK_B[0] <= y <= WL.BLOCK_B[1] else None
    zone = lambda p: next((z for z, r in WL.ZONE_RECT.items()
                           if z in ('receiving', 'packing', 'shipping') and r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3]), None)
    seen = set()
    for _ in range(500):
        kw = w.random_task(rng)
        p = (kw['x'], kw['y'])
        assert w.penetration(*p, WH.robot_radius) == 0.0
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
            worst[0] = max(worst[0], w.penetration(r.x, r.y, WH.robot_radius))
        on_bay = [r.bay for r in robots.values() if r.state == CHARGING or (r.state == IDLE and r._at_charger())]
        shared[0] += len(on_bay) - len(set(on_bay))          # one robot per charger
    stats, alloc = simulate(seconds=300, seed=1, cfg=WH, on_step=check)
    assert stats['dead'] == 0
    assert stats['completed'] > 150
    assert worst[0] < 1e-6
    assert shared[0] == 0
    rows = sorted({round(b[1]) for b in w.bays})        # back wall, middle and front charger rows
    assert len(rows) == 3 and len(w.bays) >= 20
    assert all(w.penetration(*b, WH.robot_radius) == 0.0 for b in w.bays)


def test_idle_robot_away_from_a_charger_tops_up_after_two_seconds():
    # Opportunity charging: standing idle in an aisle below resume_charge wastes the robot;
    # after idle_charge_after (2 s) it goes to top up instead (was 10 s: ~8 % of fleet time idle).
    r = RobotModel(1, 500.0, 380.0, WH, BASES, drain_factor=1.0)
    r.set_battery(60.0)
    run(r, 1.5)
    assert r.state == IDLE
    run(r, 1.0)
    assert r.state == RETURNING


def test_a_taken_charger_is_never_shared():
    w = WL.Warehouse()
    bay = w.bays[0]                                  # a rack-end charger in the middle cross-aisle
    parked = RobotModel(1, *bay, WH, BASES)          # sits in it, charging
    assert parked._at_charger()
    r = RobotModel(2, bay[0] + 70.0, bay[1] + 30.0, WH, BASES, drain_factor=1.0)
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
    w = WL.Warehouse()
    bay, a1, a2 = (500.0, 30.0), (170.0, 119.6), (170.0, 120.3)   # back cross-aisle vs inside aisle 2
    w.dist(a1, bay)                                                # fills the cache first
    fresh = WL.Warehouse()
    assert abs(w.dist(a2, bay) - fresh._length(fresh._path(a2, bay))) < 1.5


def test_best_case_start_respects_one_way_aisles():
    w = WL.Warehouse()
    em = EnergyModel(WH, BASES)
    task = (82.0, 150.0)                                           # in aisle 1 (southbound)
    start = min(w.dist(b, task) for b in w.bays)                   # from a charger *to* the task
    assert abs(w.nearest_start(*task) - start) < 1e-9
    assert em.best_case_energy(*task, 2.0) >= em.travel(start) + 2.0


def test_zero_drain_variance_does_not_crash_learning():
    a = Allocator(OpenCfg(drain_variance=0.0), BASES)
    a.belief(1).observe(1.1, 0.01)                                 # used to divide by zero
    assert a.belief(1).n == 1


def test_give_back_while_carrying_frees_the_robot_in_the_allocator_view():
    a = Allocator(OpenCfg(), BASES)
    t = a.add_task(300, 300, 3, 2.0, kind=TRANSPORT, drop=(600, 300))
    a.update_robot(RobotView(1, 400, 300, 30.0, CARRYING, current_task_id=t.id, carrying=True))
    t.status, t.assigned_to = ASSIGNED, 1
    a.on_released(1, t.id, 30.0, at=(400, 300))
    assert a.robots[1].current_task_id == -1 and a.robots[1].state == RETURNING
    assert all(asg.robot_id != 1 for asg in a.plan()[0])           # nothing queued on a leaving robot


def test_warehouse_relay_points_are_never_inside_an_aisle_or_on_a_charger():
    w, rng = WL.Warehouse(), random.Random(11)
    for _ in range(300):
        a, b = _random_spot(rng, w), _random_spot(rng, w)
        for f in (0.25, 0.5, 0.75):
            p = w.relay_point(a, b, f)
            assert w._level(*p)[0] in (0, 2, 4)                    # a cross-aisle, not a one-way aisle
            assert all(math.hypot(p[0] - x, p[1] - y) >= 26 for x, y in w.bays)


def test_zero_work_time_task_completes_without_dividing_by_zero():
    r = RobotModel(1, 100, 300, OpenCfg(drain_noise=0.0), BASES)
    r.assign(TaskSpec(1, 110, 300, 1.0, work_time=0.0))
    assert any(k == 'completed' for k, *_ in run(r, 3.0))


# --- idle robots, taken chargers and lost assignments (seen live: a jammed aisle) --------

def _drive_all(robots, seconds, dt=0.1):
    for _ in range(int(seconds / dt)):
        for r in robots:
            r.step(dt, [(o.x, o.y) for o in robots if o is not r])


def _robot(rid, x, y, battery):
    r = RobotModel(rid, x, y, WH, BASES)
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
    r10 = RobotModel(10, 662.0, 56.6, WH, BASES, drain_factor=1.17)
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
    a = Allocator(WH, BASES)
    a.update_robot(_robot(1, 500.0, 290.0, 100.0).view())
    first = a.add_task(390.0, 400.0, 3, 1.0)
    assert [x.task.id for x in a.plan()[0]] == [first.id]
    a.update_robot(_robot(1, 500.0, 290.0, 100.0).view())   # sent before the task reached it
    assert a.robots[1].current_task_id == first.id


def test_transport_no_full_robot_can_take_is_split_instead_of_waiting_forever():
    a = Allocator(WH, BASES)
    a.beliefs[1] = DrainBelief(1.2, 1e-4, 10)
    a.update_robot(_robot(1, *WL.Warehouse().bays[7], 100.0).view())       # full, but far from the pickup
    t = a.add_task(113.0, 567.0, 1, 2.6, kind=TRANSPORT, drop=(918.0, 200.0))   # seen live as T204
    a.plan()
    assert t.legs > 1
    assert a.plan()[0][0].task.root == t.id                                # and its first leg goes out


def test_task_a_robot_never_received_is_auctioned_again():
    a = Allocator(WH, BASES)
    t = a.add_task(390.0, 400.0, 3, 1.0)
    idle = _robot(1, 500.0, 290.0, 100.0)
    a.update_robot(idle.view())
    a.plan()                                           # the assignment message is lost
    for _ in range(LOST_AFTER + 1):
        a.update_robot(idle.view())
    assert t.status == PENDING and t.assigned_to == -1
    assert [x.task.id for x in a.plan()[0]] == [t.id]
