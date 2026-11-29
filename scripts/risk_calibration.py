#!/usr/bin/env python3
"""Does the risk gate keep its promise? (headless, no ROS)

The allocator admits a robot only if P(battery after the mission < safety floor) <= epsilon.
For each drain profile, gate method and epsilon this runs the swarm on the warehouse floor
and reports, over missions admitted to idle robots:

  mean p %  : the direct test of the promise. The simulator knows each robot's true drain
              distribution (hidden factor x per-mission noise x rare spikes), so for every
              admission we compute the exact probability p that the mission ends below the
              floor: P(battery - (nominal + docking allowance) x real multiplier < floor).
              The gate promises p <= epsilon; mean p is the expected violation rate.
  over %    : share of admissions that promised too much (p > 1.1 x epsilon).
  bad end % : what actually happened -- a mid-task give-back for low battery or a dead robot,
              over all accepted missions (robots abort before the floor: an upper bound).
  refused % : missions the robot turned down up front with its own drain estimate.

Gate methods: gauss = mean + z*sd with the assumed noise (default); conformal = distribution-free
quantile of observed residuals (given-back missions count as censored residuals); gauss-fit =
Gaussian fitted to the same residuals. Profiles: default, demanding, and the same with 5 % of
missions draining x1.5 (a heavy tail the Gaussian does not expect).
Run: PYTHONPATH=src/battery_swarm python3 scripts/risk_calibration.py [seeds]
"""
import multiprocessing
import random
import sys
from statistics import NormalDist

from battery_swarm.core.allocator import Allocator
from battery_swarm.core.config import SwarmConfig
from battery_swarm.core.layout import Warehouse
from battery_swarm.core.robot_model import IDLE, RobotModel, TaskSpec, DEAD

FLOOR = Warehouse()
DEMANDING = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)
SPIKES = dict(drain_spike_prob=0.05, drain_spike_size=0.5)
PROFILES = {'default': dict(), 'demanding': DEMANDING,
            'spiky': SPIKES, 'spiky-dem': dict(DEMANDING, **SPIKES)}
METHODS = {'gauss': 0.0, 'conformal': 1.0, 'gauss-fit': 2.0}
EPSILONS = (0.05, 0.01)
WARMUP = 100.0                      # s: residual windows fill up; same for every method
PHI = NormalDist()


def p_below_floor(cfg, drain_factor, threshold):
    """Exact P(drain_factor x M > threshold), M = N(1, noise) times (1 + spike) with
    probability spike_prob (the 0.5 clamp only matters far below and is ignored)."""
    x, sd = threshold / drain_factor, max(cfg.drain_noise, 1e-9)
    tail = lambda v: 1.0 - PHI.cdf((v - 1.0) / sd)
    p = cfg.drain_spike_prob
    return (1 - p) * tail(x) + p * tail(x / (1.0 + cfg.drain_spike_size))


def run(cfg, seed, seconds=500, n=18, dt=0.1, rate=1.2):
    rng = random.Random(seed)
    robots = {i: RobotModel(i, *FLOOR.start_bay(i - 1), cfg,
                            drain_factor=1 + rng.uniform(0, cfg.drain_variance),
                            rng=random.Random(seed * 1000 + i)) for i in range(1, n + 1)}
    alloc = Allocator(cfg)
    dock = alloc.energy.travel(cfg.dock_allowance)
    accepted = refused = bad = 0
    probs = []
    for step in range(int(seconds / dt)):
        counted = step * dt >= WARMUP
        if step % 5 == 0 and rng.random() < rate * 0.5:
            alloc.add_task(**FLOOR.random_task(rng))
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            t, r = a.task, robots[a.robot_id]
            idle, battery0 = r.state == IDLE, r.battery
            ev = r.assign(TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time))
            if counted:
                if idle:
                    probs.append(p_below_floor(cfg, r.drain_factor,
                                               (battery0 - cfg.safety_floor) / (t.est_energy + dock)))
                if ev:
                    refused += 1
                else:
                    accepted += 1
            for _, tid, reason, at in ev:
                alloc.on_released(a.robot_id, tid, r.battery, at, reason)
        dead = [(o.x, o.y) for o in robots.values() if o.state == DEAD]
        for r in robots.values():
            for kind, tid, reason, at in r.step(dt, [(o.x, o.y) for o in robots.values() if o is not r], dead):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid)
                    continue
                if counted and reason in ('low_battery', 'battery_depleted') \
                        and alloc.tasks[tid].status != 'Queued':
                    bad += 1
                alloc.on_released(r.id, tid, r.battery, at, reason)
    return accepted, refused, bad, sum(r.state == DEAD for r in robots.values()), probs


def _job(args):
    profile, method, eps, seed = args
    return run(SwarmConfig(**PROFILES[profile], risk_epsilon=eps, risk_method=METHODS[method]), seed)


def main(seeds):
    jobs = [(p, m, e, s) for p in PROFILES for m in METHODS for e in EPSILONS for s in seeds]
    with multiprocessing.Pool() as pool:
        results = dict(zip(jobs, pool.map(_job, jobs, chunksize=1)))
    print(f'warehouse floor, 18 robots, 500 s (100 s warm-up), saturated load, seeds={len(seeds)}')
    print(f'{"profile":10} {"method":10} {"eps":>5} {"admitted":>9} {"mean p %":>9} {"over %":>7} '
          f'{"bad end %":>10} {"refused %":>10} {"lost":>5}')
    for p in PROFILES:
        for m in METHODS:
            for e in EPSILONS:
                rs = [results[p, m, e, s] for s in seeds]
                acc, ref, bad, dead = (sum(r[i] for r in rs) for i in range(4))
                probs = [x for r in rs for x in r[4]]
                n = max(len(probs), 1)
                print(f'{p:10} {m:10} {e:5.2f} {len(probs):9d} {100 * sum(probs) / n:8.3f}% '
                      f'{100 * sum(x > 1.1 * e for x in probs) / n:6.2f}% '
                      f'{100 * bad / max(acc, 1):9.2f}% {100 * ref / max(acc + ref, 1):9.2f}% '
                      f'{dead / len(seeds):5.1f}', flush=True)


if __name__ == '__main__':
    main(range(1, 1 + (int(sys.argv[1]) if len(sys.argv) > 1 else 5)))
