#!/usr/bin/env python3
"""Compare allocation policies on the headless swarm (no ROS needed).

Policies (an ablation):
  battery-unaware      : nearest idle robot wins, no energy gate, robots never refuse/abort
  fixed 20%            : battery-aware, legacy fixed reserve gate, idle robots only, no relays
                         (the Open-RMF-style baseline: deterministic drain + recharge threshold)
  risk                 : chance-constrained gate, P(mission ends below safety_floor) <= 0.01
  risk +relay          : ... transports too long for one robot are split into relay legs
  risk +relay +queue   : ... and busy robots may claim one next task (finish-time bids)
  risk ... +learn      : ... and each robot's drain is learned online and used in the gate = default
  oracle               : the default, but the allocator is told every robot's true drain (upper bound)
  ... +conformal       : the default, but the gate's margin is the conformal quantile of observed
                         drain residuals (distribution-free) instead of the Gaussian
  fixed 20% +relay +queue : the legacy gate given the same extras (isolates the gate itself)

Loads:
  saturated : a task every ~0.83 s (1.2/s): more work than the fleet can do -> measures capacity
  normal    : 0.5 tasks/s, like the live system -> measures responsiveness (service time)

Same tasks, robots, drain factors and noise for every policy (same seeds). Reports means over
seeds +- 95% CI: jobs completed, robots lost, handoffs, charging trips, and service time
(task created -> finished, simulated seconds; tasks created in the first 50 s are a warm-up
and excluded) as mean and 90th percentile. "d done vs fixed" is the paired per-seed
difference in jobs completed against the fixed 20% baseline.
Run: PYTHONPATH=src/battery_swarm python3 scripts/compare_policies.py [seeds] [profile,profile...]
"""
import math, random, statistics, sys
from battery_swarm.core.config import SwarmConfig, DEFAULT_BASES as BASES
from battery_swarm.core.energy import bay_point
from battery_swarm.core.robot_model import RobotModel, TaskSpec, DEAD, CHARGING, RETURNING
from battery_swarm.core.allocator import Allocator, DrainBelief
from battery_swarm.core.tasks import random_task

PROFILES = {
    'default': dict(),
    'demanding': dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5),
    'spiky-dem': dict(energy_per_unit=0.06, charge_rate=2.0, drain_variance=0.5,
                      drain_spike_prob=0.05, drain_spike_size=0.5),   # rare x1.5 missions (heavy tail)
    'chargers': dict(bays_per_base=2.0, idle_drain=0.05),            # 6 chargers for 18 robots, standby drain
    'drift': dict(drain_aging=0.002, drain_common_amp=0.15, drain_common_period=200.0),  # wear + hot spells
}
LOADS = {'saturated': 1.2, 'normal': 0.5}          # tasks per simulated second
OFF = dict(queue_ahead=0.0, relay_split=0.0, learn_drain=0.0)
FULL = dict(risk_epsilon=0.01, queue_ahead=1.0, relay_split=1.0, learn_drain=1.0)
POLICIES = {
    'battery-unaware': dict(reserve=-1e6, safety_floor=-1e6, energy_weight=0.0,
                            workload_weight=0.0, risk_epsilon=0.0, **OFF),
    'fixed 20%': dict(risk_epsilon=0.0, **OFF),
    'risk': dict(risk_epsilon=0.01, **OFF),
    'risk +relay': dict(risk_epsilon=0.01, queue_ahead=0.0, relay_split=1.0, learn_drain=0.0),
    'risk +relay +queue': dict(risk_epsilon=0.01, queue_ahead=1.0, relay_split=1.0, learn_drain=0.0),
    'risk +relay +queue +learn': FULL,
    'oracle': dict(FULL, oracle=True),
    'risk +relay +queue +learn +conformal': dict(FULL, risk_method=1.0),
    'risk +relay +queue +learn -charger-aware': dict(FULL, charger_aware=0.0),   # same as full w/o chargers
    'risk +relay +queue +learn +forget': dict(FULL, drain_forget=0.003),
    'fixed 20% +relay +queue': dict(risk_epsilon=0.0, queue_ahead=1.0, relay_split=1.0, learn_drain=0.0),
}
WARMUP = 50.0


def run(cfg, seed, rate=1.2, seconds=400, n=18, dt=0.1, oracle=False):
    rng = random.Random(seed)
    robots = {i: RobotModel(i, *bay_point(BASES[(i - 1) % 3], i), cfg, BASES,
                            drain_factor=1 + rng.uniform(0, cfg.drain_variance),
                            rng=random.Random(seed * 1000 + i))
              for i in range(1, n + 1)}
    alloc, specs = Allocator(cfg, BASES), {}
    if oracle:                                   # the allocator is told each robot's true drain
        for i, r in robots.items():
            alloc.beliefs[i] = DrainBelief(r.drain_factor, 1e-9, fixed=True)
    dist = {i: 0.0 for i in robots}
    trips = 0
    prev = {i: robots[i].state for i in robots}
    done = 0
    created, service = {}, []
    for step in range(int(seconds / dt)):
        if step % 5 == 0 and rng.random() < rate * 0.5:     # a draw every 0.5 s
            t = alloc.add_task(**random_task(rng))
            specs[t.id] = t
            created[t.id] = step * dt
        for r in robots.values():
            alloc.update_robot(r.view())
        for a in alloc.plan()[0]:
            t = a.task
            spec = TaskSpec(t.id, t.x, t.y, t.work_cost, t.priority, t.kind, t.dx, t.dy, t.work_time)
            for _, tid, _, at in robots[a.robot_id].assign(spec):
                alloc.on_released(a.robot_id, tid, robots[a.robot_id].battery, at)
        for r in robots.values():
            x0, y0 = r.x, r.y
            for kind, tid, _, at in r.step(dt, [(o.x, o.y) for o in robots.values() if o is not r]):
                if kind == 'completed':
                    alloc.on_completed(r.id, tid)
                    t = alloc.tasks[tid]
                    if t.next_leg is None and created[t.root] >= WARMUP:   # whole job done
                        service.append(step * dt - created[t.root])
                else:
                    alloc.on_released(r.id, tid, r.battery, at)
            dist[r.id] += math.hypot(r.x - x0, r.y - y0)
            if r.state in (RETURNING, CHARGING) and prev[r.id] not in (RETURNING, CHARGING):
                trips += 1
            prev[r.id] = r.state
    done = alloc.jobs_completed
    return dict(done=done, relays=alloc.relay_count, dead=sum(r.state == DEAD for r in robots.values()),
                handoffs=alloc.handoff_count,
                trips=trips, sd=statistics.pstdev(dist.values()),
                service=statistics.mean(service) if service else float('nan'),
                p90=statistics.quantiles(service, n=10)[-1] if len(service) > 10 else float('nan'))


T95 = {4: 2.776, 9: 2.262, 19: 2.093, 29: 2.045}     # t(0.975, n-1) for the usual seed counts


def ci(xs):
    """mean and 95% confidence half-width over seeds"""
    xs = [x for x in xs if x == x]
    if len(xs) < 2:
        return (xs[0] if xs else float('nan')), 0.0
    return statistics.mean(xs), T95.get(len(xs) - 1, 2.0) * statistics.stdev(xs) / len(xs) ** 0.5


def main(seeds=range(1, 11), only=None):
    print(f'seeds={len(seeds)}; values are mean +- 95% CI over seeds')
    print(f'{"load":9} {"profile":9} {"policy":38} {"done":>11} {"d done vs fixed":>16} {"lost":>9} '
          f'{"handoffs":>12} {"relays":>6} {"service s":>10} {"p90 s":>7}')
    for lname, rate in LOADS.items():
        for pname, pk in ((k, v) for k, v in PROFILES.items() if not only or k in only):
            base = None
            for name, ok in POLICIES.items():
                ok = dict(ok); oracle = ok.pop('oracle', False)
                rs = [run(SwarmConfig(**{**pk, **ok}), s, rate, oracle=oracle) for s in seeds]
                if name == 'fixed 20%':
                    base = rs
                d = ci([a['done'] - b['done'] for a, b in zip(rs, base)]) if base else (float('nan'), 0)
                f = lambda k: '%.1f+-%.1f' % ci([r[k] for r in rs])
                print(f'{lname:9} {pname:9} {name:38} {f("done"):>11} {"%+.1f+-%.1f" % d:>16} {f("dead"):>9} '
                      f'{f("handoffs"):>12} {ci([r["relays"] for r in rs])[0]:6.1f} '
                      f'{ci([r["service"] for r in rs])[0]:10.1f} {ci([r["p90"] for r in rs])[0]:7.1f}', flush=True)


if __name__ == '__main__':
    # optional 2nd argument: comma-separated profiles to run, e.g. chargers,drift
    main(range(1, 1 + (int(sys.argv[1]) if len(sys.argv) > 1 else 10)),
         sys.argv[2].split(',') if len(sys.argv) > 2 else None)
