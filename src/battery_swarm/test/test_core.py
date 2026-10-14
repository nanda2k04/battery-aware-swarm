import random

from battery_swarm.core.allocator import Allocator, PENDING, ASSIGNED, COMPLETED, INFEASIBLE
from battery_swarm.core.config import SwarmConfig, DEFAULT_BASES
from battery_swarm.core.energy import EnergyModel
from battery_swarm.core.robot_model import (
    RobotModel, TaskSpec, IDLE, EXECUTING, WORKING, RETURNING, CHARGING, DEAD)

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
    assert ('completed', 1, '') in ev
    assert r.workload == 1 and r.state in (IDLE, RETURNING)


def test_robot_refuses_task_it_cannot_afford():
    r = RobotModel(1, 100, 300, CFG, BASES)
    r.set_battery(8.0)
    ev = r.assign(TaskSpec(1, 400, 300, 4.0))
    assert ev == [('released', 1, 'insufficient_battery')]
    assert r.state == IDLE and r.task is None


def test_robot_aborts_midway_and_returns_to_charge():
    r = RobotModel(1, 100, 300, CFG, BASES)
    r.assign(TaskSpec(7, 400, 100, 4.0))
    run(r, 2)
    r.set_battery(6.0)               # battery suddenly low mid-task
    ev = r.step(0.1)
    assert ev == [('released', 7, 'low_battery')]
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
            for _k, tid, _r in r1.assign(TaskSpec(t.id, t.x, t.y, t.work_cost)):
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
        bx, by = BASES[(i - 1) % len(BASES)]
        robots[i] = RobotModel(i, bx + rng.uniform(-30, 30), by + rng.uniform(-30, 30), CFG, BASES,
                               drain_factor=1 + rng.uniform(0, CFG.drain_variance))
    alloc = Allocator(CFG, BASES)
    specs = {}
    stats = {'released': 0, 'completed': 0, 'dead': 0}
    for step in range(int(seconds / dt)):
        if step % 5 == 0 and rng.random() < 0.6:
            t = alloc.add_task(rng.uniform(30, 970), rng.uniform(30, 570),
                               rng.randint(1, 5), rng.uniform(2, 8))
            specs[t.id] = TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority)
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            for kind, tid, _ in robots[a.robot_id].assign(specs[a.task.id]):
                alloc.on_released(a.robot_id, tid, robots[a.robot_id].battery); stats['released'] += 1
        for r in robots.values():
            for kind, tid, reason in r.step(dt):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid); stats['completed'] += 1
                else:
                    alloc.on_released(r.id, tid, r.battery); stats['released'] += 1
    stats['dead'] = sum(r.state == DEAD for r in robots.values())
    return stats, alloc


def test_swarm_of_18_completes_work_without_losing_robots():
    stats, alloc = simulate()
    assert stats['completed'] > 50
    assert stats['dead'] == 0
    done = [t for t in alloc.tasks.values() if t.status == COMPLETED]
    assert len(done) == stats['completed']


def test_low_battery_handoff_happens_and_task_still_gets_done():
    harsh = SwarmConfig(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)
    stats, alloc = simulate(seed=1, seconds=300, cfg=harsh)
    handed_off_and_done = [t for t in alloc.tasks.values()
                           if t.handoffs > 0 and t.status == COMPLETED]
    assert alloc.handoff_count > 0
    assert handed_off_and_done, 'a task given back by one robot was finished by another'
    assert stats['dead'] == 0
