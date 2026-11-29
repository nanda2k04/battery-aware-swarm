#!/usr/bin/env python3
"""Compare policies in Gazebo + Nav2 (headless). Needs the workspace built and sourced.

For each policy and run: start swarm_gazebo.launch.py (gui:=false) with that policy's
SwarmConfig overrides, wait for the dashboard, warm up, then measure over a window:
jobs completed, handoffs (give-backs), robots dead, mean battery. Tears the whole
launch (Gazebo, Nav2, nodes) down before the next run. Gazebo runs are not seeded, so
repeat runs differ; report the spread.

Run:  python3 scripts/gazebo_experiment.py [runs] [measure_minutes]
"""
import json
import os
import signal
import statistics
import subprocess
import sys
import time
import urllib.request

PORT = 8095
ROBOTS = 6
WARMUP = 90.0          # s: Nav2 up, residual window filling (conformal at eps 0.05 needs >= 19)
POLICIES = {           # eps 0.05: both gates are active within the warm-up with 6 robots
    'gaussian':  'risk_epsilon=0.05,risk_method=0',
    'conformal': 'risk_epsilon=0.05,risk_method=1',
}


def state():
    with urllib.request.urlopen(f'http://localhost:{PORT}/api/state', timeout=3) as r:
        return json.load(r)


def snapshot():
    d = state()
    s = d['stats']
    return dict(done=s['completed'], handoffs=s['handoffs'],
                dead=sum(r['state'] == 'DEAD' for r in d['robots']),
                battery=statistics.fmean(r['battery'] for r in d['robots']) if d['robots'] else 0.0,
                robots=len(d['robots']))


def run(params, minutes):
    proc = subprocess.Popen(
        ['ros2', 'launch', 'battery_swarm', 'swarm_gazebo.launch.py', 'gui:=false',
         f'robots:={ROBOTS}', f'port:={PORT}', f'swarm_params:={params}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        deadline = time.time() + 60
        while True:                                   # dashboard and all robots reporting
            try:
                if snapshot()['robots'] == ROBOTS:
                    break
            except (OSError, KeyError):               # dashboard not up, or no swarm state yet
                pass
            if time.time() > deadline:
                raise RuntimeError('swarm did not come up')
            time.sleep(2)
        time.sleep(WARMUP)
        a = snapshot()
        time.sleep(minutes * 60)
        b = snapshot()
        return dict(done=b['done'] - a['done'], handoffs=b['handoffs'] - a['handoffs'],
                    dead=b['dead'], battery=b['battery'])
    finally:
        os.killpg(proc.pid, signal.SIGTERM)           # whole launch: Gazebo, Nav2, our nodes
        try:
            proc.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        subprocess.run(['pkill', '-KILL', '-f', 'gz sim'], check=False)   # gz server can outlive its parent
        time.sleep(5)


def main(runs, minutes):
    print(f'{ROBOTS} robots, Gazebo + Nav2 headless, {WARMUP:.0f} s warm-up, '
          f'{minutes} min measured, {runs} runs per policy')
    print(f'{"policy":10} {"run":>3} {"jobs":>5} {"handoffs":>8} {"dead":>4} {"battery %":>9}')
    for name, params in POLICIES.items():
        rows = []
        for k in range(1, runs + 1):
            r = run(params, minutes)
            rows.append(r)
            print(f'{name:10} {k:3d} {r["done"]:5d} {r["handoffs"]:8d} {r["dead"]:4d} {r["battery"]:9.1f}', flush=True)
        jobs = [r['done'] for r in rows]
        print(f'{name:10} {"avg":>3} {statistics.fmean(jobs):5.1f} '
              f'{statistics.fmean(r["handoffs"] for r in rows):8.1f} '
              f'{statistics.fmean(r["dead"] for r in rows):4.1f}', flush=True)


if __name__ == '__main__':
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 2, float(sys.argv[2]) if len(sys.argv) > 2 else 5.0)
