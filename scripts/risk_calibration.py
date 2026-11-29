#!/usr/bin/env python3
"""Does the risk gate keep its promise? (headless, no ROS)

The allocator admits a robot only if P(battery after the mission < safety floor) <= epsilon.
For each epsilon this runs the swarm and measures, over all missions robots accepted, the
fraction that ended badly: a mid-task give-back for low battery, or a dead robot. That is an
upper bound on the real violation rate, because robots abort *before* reaching the floor.
Missions that robots refused up front (robot-side check) are reported separately.
Run: PYTHONPATH=src/battery_swarm python3 scripts/risk_calibration.py [seeds]
"""
import multiprocessing
import random
import sys

from battery_swarm.core.allocator import Allocator
from battery_swarm.core.config import SwarmConfig
from battery_swarm.core.layout import Warehouse
from battery_swarm.core.robot_model import RobotModel, TaskSpec, DEAD

FLOOR = Warehouse()
PROFILES = {'default': dict(),
            'demanding': dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)}
EPSILONS = (0.2, 0.1, 0.05, 0.01, 0.001)


def run(cfg, seed, seconds=400, n=18, dt=0.1, rate=1.2):
    rng = random.Random(seed)
    robots = {i: RobotModel(i, *FLOOR.start_bay(i - 1), cfg,
                            drain_factor=1 + rng.uniform(0, cfg.drain_variance),
                            rng=random.Random(seed * 1000 + i)) for i in range(1, n + 1)}
    alloc = Allocator(cfg)
    accepted = refused = bad = 0
    for step in range(int(seconds / dt)):
        if step % 5 == 0 and rng.random() < rate * 0.5:
            alloc.add_task(**FLOOR.random_task(rng))
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            t = a.task
            ev = robots[a.robot_id].assign(
                TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time))
            if ev:
                refused += 1
            else:
                accepted += 1
            for _, tid, _, at in ev:
                alloc.on_released(a.robot_id, tid, robots[a.robot_id].battery, at)
        dead = [(o.x, o.y) for o in robots.values() if o.state == DEAD]
        for r in robots.values():
            for kind, tid, reason, at in r.step(dt, [(o.x, o.y) for o in robots.values() if o is not r], dead):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid)
                    continue
                if reason in ('low_battery', 'battery_depleted') and alloc.tasks[tid].status != 'Queued':
                    bad += 1
                alloc.on_released(r.id, tid, r.battery, at)
    return accepted, refused, bad, sum(r.state == DEAD for r in robots.values())


def _job(args):
    profile, eps, seed = args
    return run(SwarmConfig(**PROFILES[profile], risk_epsilon=eps), seed)


def main(seeds):
    jobs = [(p, e, s) for p in PROFILES for e in EPSILONS for s in seeds]
    with multiprocessing.Pool() as pool:
        results = dict(zip(jobs, pool.map(_job, jobs, chunksize=1)))
    print(f'warehouse floor, 18 robots, 400 s, saturated load, seeds={len(seeds)}')
    print(f'{"profile":10} {"epsilon":>8} {"accepted":>9} {"bad end %":>10} {"refused %":>10} {"lost":>5}')
    for p in PROFILES:
        for e in EPSILONS:
            acc, ref, bad, dead = (sum(v) for v in zip(*(results[p, e, s] for s in seeds)))
            print(f'{p:10} {e:8.3f} {acc:9d} {100 * bad / max(acc, 1):9.2f}% '
                  f'{100 * ref / max(acc + ref, 1):9.2f}% {dead / len(seeds):5.1f}')


if __name__ == '__main__':
    main(range(1, 1 + (int(sys.argv[1]) if len(sys.argv) > 1 else 3)))
