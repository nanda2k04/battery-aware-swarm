#!/usr/bin/env python3
"""What do the realism options cost or buy? (headless, no ROS)

Options (SwarmConfig, all off by default): typed_fleet (robots carry one tool, tasks need one),
charge_taper (charging slows above 80 %), eco_mode (a robot about to give a task back for low
battery slows down to save driving energy if that lets it finish). Each is compared with the
default system on the same seeds:

  jobs, handoffs, lost, service s : compare_policies.run (400 s, 18 robots), saturated and normal load
  bad end %, mean p %             : risk_calibration.run (500 s, saturated, eps 0.01, Gaussian gate):
                                    the risk gate's promise (mean p) and what actually happened

Run: PYTHONPATH=src/battery_swarm python3 scripts/realism_options.py [seeds]
"""
import multiprocessing
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import compare_policies as cp      # noqa: E402
import risk_calibration as rc      # noqa: E402
from battery_swarm.core.config import SwarmConfig  # noqa: E402

ARMS = {'default': {}, '+typed': dict(typed_fleet=1.0), '+taper': dict(charge_taper=1.0),
        '+eco': dict(eco_mode=1.0), 'all three': dict(typed_fleet=1.0, charge_taper=1.0, eco_mode=1.0)}
PROFILES = {'default': {}, 'spiky-dem': rc.PROFILES['spiky-dem']}
LOADS = {'saturated': 1.2, 'normal': 0.5}


def _flow(args):
    arm, prof, load, seed = args
    return cp.run(SwarmConfig(**PROFILES[prof], **ARMS[arm]), seed, LOADS[load])


def _gate(args):
    arm, prof, seed = args
    return rc.run(SwarmConfig(**PROFILES[prof], **ARMS[arm], risk_epsilon=0.01), seed)


def main(seeds):
    flow = [(a, p, l, s) for a in ARMS for p in PROFILES for l in LOADS for s in seeds]
    gate = [(a, p, s) for a in ARMS for p in PROFILES for s in seeds]
    with multiprocessing.Pool() as pool:
        f = dict(zip(flow, pool.map(_flow, flow, chunksize=1)))
        g = dict(zip(gate, pool.map(_gate, gate, chunksize=1)))
    print(f'18 robots, warehouse floor, {len(seeds)} seeds, mean +- 95% CI')
    for p in PROFILES:
        print(f'\nprofile {p}')
        print(f'{"arm":10} {"jobs sat":>14} {"handoffs sat":>13} {"jobs norm":>14} {"service s":>10} '
              f'{"lost":>5} {"bad end %":>10} {"mean p %":>9}')
        for a in ARMS:
            sat = [f[a, p, 'saturated', s] for s in seeds]
            nor = [f[a, p, 'normal', s] for s in seeds]
            js, ci_s = cp.ci([r['done'] for r in sat])
            jn, ci_n = cp.ci([r['done'] for r in nor])
            ho = statistics.mean(r['handoffs'] for r in sat)
            svc = statistics.mean(r['service'] for r in nor)
            lost = statistics.mean(r['dead'] for r in sat + nor)
            rs = [g[a, p, s] for s in seeds]
            acc, bad = sum(r[0] for r in rs), sum(r[2] for r in rs)
            probs = [x for r in rs for x in r[4]]
            print(f'{a:10} {js:7.1f} +-{ci_s:4.1f} {ho:13.1f} {jn:7.1f} +-{ci_n:4.1f} {svc:10.1f} '
                  f'{lost:5.1f} {100 * bad / max(acc, 1):9.2f}% {100 * sum(probs) / max(len(probs), 1):8.3f}%',
                  flush=True)


if __name__ == '__main__':
    main(range(1, 1 + (int(sys.argv[1]) if len(sys.argv) > 1 else 5)))
