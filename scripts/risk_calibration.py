#!/usr/bin/env python3
"""Does the risk gate keep its promise? (headless, no ROS)

The allocator admits a robot only if P(battery after the mission < safety floor) <= epsilon.
For each drain profile, gate method and epsilon this runs the swarm and reports, over missions
admitted to idle robots after a warm-up:

  mean p %  : the direct test of the promise. The simulator knows each robot's true drain
              distribution (its hidden factor x the per-mission noise and spikes), so for every
              admission we compute the exact probability p that the mission ends below the safety
              floor: P(battery - (nominal + docking allowance) x real multiplier < floor).
              The gate promises p <= epsilon for every admission; mean p is the expected
              violation rate of the admitted missions.
  over %    : share of admissions that promised too much (p > 1.1 x epsilon).
  max p %   : the worst single admission.
  bad end % : what actually happened -- a mid-task give-back for low battery, or a dead robot
              (robots abort *before* reaching the floor, so this is the operational cost).
  refused % : missions the robot turned down up front with its own drain estimate.

Gate methods: gauss = mean + z*sd with the assumed noise (default); conformal = distribution-free
quantile of observed residuals; gauss-fit = Gaussian fitted to the same residuals.
Profiles: default; spiky = 5 % of missions drain x1.5 (heavy tail the Gaussian doesn't expect);
spiky-dem = spiky with demanding energy settings (more admissions close to the limit).
Run: PYTHONPATH=src/battery_swarm python3 scripts/risk_calibration.py [seeds]
"""
import random
import sys
from statistics import NormalDist

from battery_swarm.core.allocator import Allocator
from battery_swarm.core.config import SwarmConfig, DEFAULT_BASES as BASES
from battery_swarm.core.energy import bay_point
from battery_swarm.core.robot_model import RobotModel, TaskSpec, DEAD, IDLE
from battery_swarm.core.tasks import random_task

DEMANDING = dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5)
PROFILES = {'default': dict(),
            'spiky': dict(drain_spike_prob=0.05, drain_spike_size=0.5),
            'spiky-dem': dict(DEMANDING, drain_spike_prob=0.05, drain_spike_size=0.5)}
METHODS = {'gauss': 0.0, 'conformal': 1.0, 'gauss-fit': 2.0}
EPSILONS = (0.1, 0.05, 0.01)
WARMUP = 100.0                      # s: residual windows fill up; same for every method
PHI = NormalDist()


def p_below_floor(cfg, drain_factor, threshold):
    """Exact P(drain_factor x M > threshold), M = per-mission factor N(1, noise), times
    (1 + spike) with probability spike_prob (ignores the 0.5 clamp, which only matters far below)."""
    x, sd = threshold / drain_factor, max(cfg.drain_noise, 1e-9)
    tail = lambda v: 1.0 - PHI.cdf((v - 1.0) / sd)
    p = cfg.drain_spike_prob
    return (1 - p) * tail(x) + p * tail(x / (1.0 + cfg.drain_spike_size))


def run(cfg, seed, seconds=500, n=18, dt=0.1, rate=1.2):
    rng = random.Random(seed)
    robots = {i: RobotModel(i, *bay_point(BASES[(i - 1) % 3], i), cfg, BASES,
                            drain_factor=1 + rng.uniform(0, cfg.drain_variance),
                            rng=random.Random(seed * 1000 + i)) for i in range(1, n + 1)}
    alloc = Allocator(cfg, BASES)
    dock = alloc.energy.travel(cfg.dock_allowance)
    accepted = refused = bad = 0
    probs = []
    for step in range(int(seconds / dt)):
        counted = step * dt >= WARMUP
        if step % 5 == 0 and rng.random() < rate * 0.5:
            alloc.add_task(**random_task(rng))
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            t, r = a.task, robots[a.robot_id]
            idle, battery0 = r.state == IDLE, r.battery
            ev = r.assign(TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time))
            if counted and idle:
                probs.append(p_below_floor(cfg, r.drain_factor,
                                           (battery0 - cfg.safety_floor) / (t.est_energy + dock)))
                if ev:
                    refused += 1
                else:
                    accepted += 1
            for _, tid, _, at in ev:
                alloc.on_released(a.robot_id, tid, r.battery, at)
        for r in robots.values():
            for kind, tid, reason, at in r.step(dt, [(o.x, o.y) for o in robots.values() if o is not r]):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid)
                    continue
                if counted and reason in ('low_battery', 'battery_depleted') \
                        and alloc.tasks[tid].status != 'Queued':
                    bad += 1
                alloc.on_released(r.id, tid, r.battery, at)
    return accepted, refused, bad, sum(r.state == DEAD for r in robots.values()), probs


def main(seeds):
    print(f'{"profile":10} {"method":10} {"eps":>5} {"admitted":>9} {"mean p %":>9} {"over %":>7} '
          f'{"max p %":>8} {"bad end %":>10} {"refused %":>10} {"lost":>5}')
    for pname, pk in PROFILES.items():
        for mname, m in METHODS.items():
            for eps in EPSILONS:
                acc = ref = bad = dead = 0
                probs = []
                for s in seeds:
                    a, r_, b, d, ps = run(SwarmConfig(**pk, risk_epsilon=eps, risk_method=m), s)
                    acc, ref, bad, dead = acc + a, ref + r_, bad + b, dead + d
                    probs += ps
                n = max(len(probs), 1)
                over = sum(p > 1.1 * eps for p in probs)
                print(f'{pname:10} {mname:10} {eps:5.2f} {len(probs):9d} {100 * sum(probs) / n:8.3f}% '
                      f'{100 * over / n:6.2f}% {100 * max(probs, default=0):7.2f}% '
                      f'{100 * bad / max(acc, 1):9.2f}% {100 * ref / max(acc + ref, 1):9.2f}% '
                      f'{dead / len(seeds):5.1f}', flush=True)


if __name__ == '__main__':
    main(range(1, 1 + (int(sys.argv[1]) if len(sys.argv) > 1 else 5)))
