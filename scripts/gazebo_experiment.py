#!/usr/bin/env python3
"""Compare risk gates on the real-robot Gazebo stack (headless). Workspace built and sourced.

For each policy and run: start battery_swarm_gazebo/sim.launch.py (gui:=false, 6 robots, each
with ros2_control, EKF, AMCL, Nav2 and docking) with the policy's SwarmConfig overrides, wait
until every robot reports, warm up, then measure over a window: jobs completed, handoffs
(give-backs), robots dead, mean battery. Tears the whole launch down before the next run.
Gazebo runs are not seeded, so repeat runs differ; report the spread.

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

PORT, ROBOTS = 8095, 6
WARMUP = 120.0         # s: stacks up, residual window filling (conformal at eps 0.05 needs >= 19)
SPIKES = 'drain_spike_prob=0.05,drain_spike_size=0.5'   # the heavy tail where the gates differ
POLICIES = {'gaussian': f'risk_epsilon=0.05,risk_method=0,{SPIKES}',
            'conformal': f'risk_epsilon=0.05,risk_method=1,{SPIKES}'}
ENV = dict(os.environ, RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
           CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>'
                          '<MaxAutoParticipantIndex>500</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>')


def snapshot():
    with urllib.request.urlopen(f'http://localhost:{PORT}/api/state', timeout=3) as r:
        d = json.load(r)
    s = d['stats']
    return dict(done=s['completed'], handoffs=s['handoffs'], robots=len(d['robots']),
                dead=sum(r['state'] == 'DEAD' for r in d['robots']),
                battery=statistics.fmean(r['battery'] for r in d['robots']) if d['robots'] else 0.0)


def run(params, minutes):
    proc = subprocess.Popen(['ros2', 'launch', 'battery_swarm_gazebo', 'sim.launch.py', 'gui:=false',
                             f'robots:={ROBOTS}', f'port:={PORT}', f'swarm_params:={params}'],
                            env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        deadline = time.time() + 240
        while True:                                   # dashboard up and every robot reporting
            try:
                if snapshot()['robots'] == ROBOTS:
                    break
            except (OSError, KeyError, ValueError):
                pass
            if time.time() > deadline:
                raise RuntimeError('fleet did not come up')
            time.sleep(3)
        time.sleep(WARMUP)
        a = snapshot()
        time.sleep(minutes * 60)
        b = snapshot()
        return dict(done=b['done'] - a['done'], handoffs=b['handoffs'] - a['handoffs'],
                    dead=b['dead'], battery=b['battery'])
    finally:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        subprocess.run(['pkill', '-KILL', '-f', 'gz sim'], check=False)   # gz server can outlive its parent
        time.sleep(8)


def main(runs, minutes):
    print(f'{ROBOTS} robots, Gazebo + ros2_control + EKF + AMCL + Nav2 + docking, headless; '
          f'{WARMUP:.0f} s warm-up, {minutes} min measured, {runs} runs per policy; {SPIKES}')
    print(f'{"policy":10} {"run":>3} {"jobs":>5} {"handoffs":>8} {"dead":>4} {"battery %":>9}', flush=True)
    for name, params in POLICIES.items():
        rows = []
        for k in range(1, runs + 1):
            r = run(params, minutes)
            rows.append(r)
            print(f'{name:10} {k:3d} {r["done"]:5d} {r["handoffs"]:8d} {r["dead"]:4d} {r["battery"]:9.1f}', flush=True)
        print(f'{name:10} {"avg":>3} {statistics.fmean(r["done"] for r in rows):5.1f} '
              f'{statistics.fmean(r["handoffs"] for r in rows):8.1f} '
              f'{statistics.fmean(r["dead"] for r in rows):4.1f}', flush=True)


if __name__ == '__main__':
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 2, float(sys.argv[2]) if len(sys.argv) > 2 else 5.0)
