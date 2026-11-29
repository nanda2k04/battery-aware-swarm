# CLAUDE.md — Battery-Aware Robot Swarm (ROS 2)

Read this first. It is the briefing for any Claude Code session working in this repo.
For the full deep-dive read `docs/STUDY_GUIDE.md` (the source of truth for explanations).

## What this project is

A simulated swarm of **18 robots** (configurable 15–20) on a 1000×600 map, built as real
**ROS 2** nodes (Humble in Docker; also runs natively on Jazzy, which the Gazebo + Nav2 mode needs). Tasks have an energy cost. Before a robot gets a task the system
checks it can pay for *travel to task + the task's work + trip to the nearest charging
base* while keeping a reserve. If a robot would run out, it **gives the task back, goes to
charge, and the task is re-auctioned** to a robot that can finish it. A small dashboard runs
at `http://localhost:8080`.

Origin: this repo is a fork of `27AkioAsakura/ros-swarm-mission-control`, but **everything
was rebuilt from scratch** — nothing of the original code or its zip files remains. Do not
look for it. The owner's fork is `git@github.com:harishankarn04/ros-swarm-mission-control.git`.

## Repo map

```
src/swarm_interfaces/           ROS msgs/srv (C++/CMake package that generates Python)
src/battery_swarm/battery_swarm/
    core/                       PURE PYTHON, no rclpy imports — the decision logic
        config.py               SwarmConfig dataclass (all tunables) + DEFAULT_BASES
        tasks.py                task KINDS (pick/transport/scan/restock), random_task()
        energy.py               EnergyModel: travel, mission_energy (+ loaded carry leg), risk gate
        robot_model.py          RobotModel state machine, assign() (+ queue one), step(dt), abort
        allocator.py            Allocator: plan() auction, finish-time bids, relays, drain learning
    ros_params.py               exposes SwarmConfig fields as ROS parameters
    robot_node.py               wraps RobotModel (one process per robot)
    allocator_node.py           wraps Allocator; services; auto task generation
    dashboard_node.py           stdlib HTTP server + ROS client; JSON API
    web/index.html              single-file dashboard (vanilla JS, canvas)
src/battery_swarm/launch/swarm.launch.py
src/battery_swarm/test/test_core.py   89 tests (no ROS needed; CI: .github/workflows/tests.yml)
scripts/smoke_test.py, smoke.sh       end-to-end handoff test (Docker default; native: ROS_DISTRO=jazzy WS=$PWD scripts/smoke.sh)
scripts/gazebo_experiment.py          Gazebo + Nav2 policy comparison, headless (gaussian vs conformal, ~30 min)
scripts/compare_policies.py            ablation, 2 loads x 5 profiles, 95% CIs (headless); 2nd arg filters profiles
scripts/risk_calibration.py           does the risk gate keep its promise? (headless, ~5 min)
scripts/separation_check.py           closest approach between robots on the live system
docs/                           ALL documentation lives here
    STUDY_GUIDE.md              detailed explanation for studying/presenting (source of truth)
    REFERENCES.md               the 10 papers the project builds on (verified) + other sources
    RELATED_WORK.md, GAPS_AND_FUTURE_WORK.md, PAPER_NOVELTY_AND_GAZEBO_PLAN.md
                                literature survey, gaps, and the proposed paper scope + Gazebo plan
    presentation/               24-slide deck (.pptx, speaker notes) + build_deck.js that generates it
    paper/                      IEEE-format paper (.tex + .pdf), cites the same 10 papers (PDF not rebuilt since; no LaTeX here)
    results/                    raw outputs of compare_policies.py and risk_calibration.py
Dockerfile, docker-compose.yml, docker/entrypoint.sh
```

## Commands

```bash
# Gazebo Harmonic + full Nav2 per robot, warehouse with shelves (native ROS 2 Jazzy, needs navigation2,
# ros_gz). Dashboard on :8080. 6 robots run at real-time factor ~1.0 on 24 threads / 16 GB.
source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
ros2 launch battery_swarm swarm_gazebo.launch.py robots:=6 gui:=true     # gui:=false = headless
python3 scripts/smoke_test.py 6          # live handoff check against the Gazebo swarm (min robots = 6)
python3 scripts/gazebo_experiment.py 2 5  # gaussian vs conformal in Gazebo: 2 runs each, 5 min measured
# Any launch: same SwarmConfig values for every node, and an allocator state file that survives restarts
ros2 launch battery_swarm swarm.launch.py swarm_params:='risk_method=1,bays_per_base=2,idle_drain=0.05' state_file:=/tmp/alloc.json

# Run everything (swarm + dashboard). Needs Docker running. Dashboard: http://localhost:8080
docker compose up --build
ROBOTS=20 SIM_SPEED=5 docker compose up      # fleet size / sim speed

# Unit + headless-swarm tests — NO ROS needed, runs in ~2 s on any machine
python3 -m venv .venv && .venv/bin/pip install pytest
PYTHONPATH=src/battery_swarm .venv/bin/python -m pytest src/battery_swarm/test -q

# Closest approach between robots on the running swarm (run while `up` is active)
docker compose exec swarm bash -c 'source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; python3 /ws/scripts/separation_check.py 45'

# End-to-end test on real ROS 2 (forces a robot's battery low, expects another robot to finish)
docker compose run --rm --entrypoint /entrypoint.sh swarm /ws/scripts/smoke.sh   # prints PASS/FAIL

# Rebuild the image after editing src/
docker compose build
```

macOS has no native ROS 2 — use Docker there. On Ubuntu 24.04 everything (incl. Gazebo + Nav2) runs natively on Jazzy.
The Docker daemon must be running (Docker Desktop on macOS, the docker service on Linux). The
image is `ros:humble-ros-base` (multi-arch; developed on ARM64 Apple Silicon). Works on Linux too.

## How it works (compressed)

- **Robots are type-agnostic** (any robot can do any task, like identical warehouse drive units);
  **tasks have kinds** (`core/tasks.py`): Pick 3 s / 1.5–3 %, Transport pickup→drop-off
  (2 s load + 2 s unload, 2–4 %, travel while loaded ×`loaded_drain` 1.35 from the MiR250
  datasheet), Inventory scan 8 s / 2–4 %, Restock 15 s / 6–10 %; mix 40/35/15/10. Generated
  points stay ≥130 from base centres (out of the charging pads). Live rate 0.5 tasks/sim-s
  (≈2/3 of fleet capacity).
- `mission_energy = travel(robot→pickup) + work + loaded travel(pickup→drop) + travel(end→base)`;
  `travel(d) = d × 0.03 %`.
- **Allocator** (every 0.2 s). Eligibility is **chance-constrained**
  (default): `battery − (mission + travel(dock_allowance 100)) × (μ + z(ε)·σ) ≥ 5 %`, i.e.
  P(mission ends below the safety floor) ≤ `risk_epsilon` (0.01, z ≈ 2.33). μ, σ = allocator's
  belief about real drain (fleet spread 1.0–1.3× and per-mission noise) → μ 1.15, σ ≈ 0.144,
  multiplier ≈ 1.49. The margin **grows with mission length** (short tasks need less spare
  battery than the old rule, long ones more). `risk_epsilon = 0` → legacy rule
  `battery − mission ≥ 20 %` reserve. Logic: `EnergyModel.affordable/planned_need`.
  Bid = `distance + 5·energy% + 10·workload`; lowest wins; priority-desc order.
  Unaffordable-for-everyone → `deferred`; a transport no full robot may carry is **split into
  2–4 relay legs** (`_relay_points`, legs BLOCKED until the previous delivers; counts as one job);
  otherwise `Infeasible`.
- **Finish-time bids (`queue_ahead`):** a busy robot may claim ONE next task (status `Queued`);
  its bid starts from where the current task ends, `+ eta × speed`, and the gate covers the rest
  of the current task + the new one. On abort the queued task is released too.
- **Online drain learning (`learn_drain`):** after each completed mission the allocator divides
  battery used by nominal energy and does a Normal–Normal update per robot (`DrainBelief`); the
  gate then uses that robot's mean/sd instead of the fleet prior. The robot's true drain is
  broadcast for display only (`RobotState.true_drain`); the allocator never reads it.
- **Robot** re-costs with its **own hidden drain factor (1.0–1.3×)**, refuses an assignment
  it can't afford, and every tick aborts if `battery − remaining×drain < 5 %` safety floor.
  Each accepted task also draws a hidden **per-mission drain factor** ~ N(1, `drain_noise` 0.1)
  (payload/terrain) that nobody knows in advance — this is the uncertainty the risk rule covers.
- States: `IDLE → EXECUTING → WORKING → IDLE`; transport: `EXECUTING → WORKING(load) → CARRYING →
  WORKING(unload)`; a robot that aborts while holding a load **sets it down where it is** and the
  task restarts from there (progress kept); `RETURNING → CHARGING → IDLE` (rejoins at 80 %);
  `DEAD` if stranded (never while `CHARGING`). Idle robots under 35 % go charge; an idle robot
  away from base for `idle_charge_after` (10 s) below 80 % also goes to top up.
- **Retry guard:** a task remembers the battery at which a robot gave it back; that robot
  is skipped until it gains 10 %. Without this, refusals loop forever (this was a real bug,
  12,000+ handoffs in a stress run; regression test exists).
- **Liveness** (`Allocator.check_liveness`, every tick, wall clock): a robot silent for
  `robot_timeout` (3 s) is dropped and its tasks re-auctioned (it rejoins on its next report);
  a task its robot hasn't reported as current/next for `assign_timeout` (2 s) is re-auctioned
  (lost `/task_assignment`). Only robots reported via `update_robot(view, now)` are watched, so
  the headless scripts are unaffected. Live check: `kill -9` of a working robot → task re-auctioned.
- ROS interface: topics `/robot_states /task_assignment /task_completed /task_released
  /swarm_state /swarm_events /set_battery /sim_speed(latched)`; services `add_task`,
  `set_auto_gen`. Full table in `docs/STUDY_GUIDE.md` §8.

## Conventions and gotchas

- **Keep `core/` free of ROS imports.** Logic changes go in `core/` with a test in
  `test/test_core.py`; nodes stay thin. This is the project's main design rule.
- Units: battery is percent, distances are map units, time is *simulated* seconds
  (`/sim_speed` scales the robots' `dt`; the allocator scales auto task generation).
- All tunables are fields of `SwarmConfig` and automatically become ROS parameters on
  `robot_node` and `allocator_node`; both nodes must receive the **same** values
  (the launch file passes `base_xy`; other params use the shared defaults).
- Changing a `.msg`/`.srv` requires `docker compose build` (rosidl regenerates).
- Default settings produce very few handoffs (the risk rule rarely approves a mission a robot
  then refuses). To see/test them: set `risk_epsilon=0` (legacy gate) and raise
  `energy_per_unit`/`drain_variance`, or force a battery from the dashboard
  (select a working robot → force battery 8 % → apply) or `POST /api/battery`.
- Avoid `ros2 launch` background jobs in non-interactive bash: SIGINT is ignored; use
  `kill -TERM` (see `scripts/smoke.sh`).
- Don't add `__pycache__`/`build`/`install`/`log` to git (already in `.gitignore`).
- **Collision avoidance** lives in `RobotModel._move` (core, testable): candidate-heading
  local planner using neighbours' broadcast pos+velocity (dead-reckoned in `robot_node`),
  hard clearance of `clearance_margin × 2 × robot_radius`, stall detection (hold 4 s),
  20 **docking bays** per base (`energy.bay_point`, sunflower spiral). A returning robot docks at
  the **nearest free bay** (`_free_bay`, re-picked every 1 s and when stuck) — inner spiral bays get
  walled in by robots charging around them (bays 34 apart, passing needs 52); docking at a fixed
  own bay made robots circle the pad until dead (fixed; regression test). Energy is charged for
  distance actually moved. `detour_factor` (1.25) pads the robot-side energy check.
  Verify on live ROS with `scripts/separation_check.py` (with exact docking expect closest ≈ 17–20,
  near-contacts only between robots docking into neighbouring bays).
- **Exact arrival:** robots go onto the task point / bay (`dock_tol` 2); only settle
  beside it (`arrive_tol` 27) if another robot is parked there. Dashboard draws each base pad
  and its bays. Policy comparison: `scripts/compare_policies.py` (unaware vs aware, same seeds).
- **Papers:** synopsis + Advaith & Tiwari ICC 2024 (B-HTA); mapping and honest differences
  (central allocator not peer bidding, no Nav2, no zones) are in STUDY_GUIDE §14b. The full,
  verified reference list is `docs/REFERENCES.md` — keep it to these 10 papers unless asked.
- **Gazebo/Nav2 backend** (`launch/swarm_gazebo.launch.py`, `gazebo_sim.py`, `robot_node` param
  `backend:=nav2`): Gazebo world generated at launch (25 x 15 m, 1 unit = 2.5 cm, `core/layout.py`
  shelves with 1.4 m aisles, pads + bays), cylinder robots with VelocityControl + ground-truth
  OdometryPublisher + GPU lidar; one shared map_server, and per robot a full Nav2 stack as separate
  processes (planner NavFn, controller Regulated Pure Pursuit, behaviours, BT navigator, lifecycle
  manager) -- not composed, because composed nodes don't pass params to the nested costmaps.
  `RobotModel.external_nav`: `_move()` only sets `nav_goal`; `robot_node` sends NavigateToPose,
  `nav_succeeded()` on success, `sync_pose()` charges battery for the distance actually driven.
  All nodes use_sim_time; dashboard speed locked. Gotchas: ROS params YAML must not contain YAML
  aliases (gazebo_sim uses a no-alias dumper); physics step 10 ms keeps /clock cheap for Python nodes.
  Robustness (from code review): Nav2 ABORTED -> `RobotModel.nav_failed()`: a returning robot blocks
  that bay 8 s and picks another; a task point that fails 3 times is given back as `unreachable`.
  First `sync_pose` snaps (a restarted node isn't charged for the jump). A returning robot keeps its
  bay while it stays free (no flip-flopping goals). Goals are re-sent on any change; a goal cancelled
  while Nav2 was still accepting it is cancelled on arrival (goal generation counter). Step dt comes
  from the sim clock; liveness uses the node clock (pausing Gazebo doesn't drop every robot).
  Dashboard/API task points inside a shelf are pushed into the aisle.
  Verified live (6 robots): RTF 0.9995-0.9999 headless and with GUI, smoke test PASS, kill -9 crash
  test PASS, shelf-placed task moved to the aisle and completed, no Nav2 aborts.
- **Conformal risk gate** (`risk_method` 1; 2 = Gaussian fitted to residuals; 0 default Gaussian):
  fleet-wide window of out-of-sample drain residuals; margin = robot mean x conformal (1-eps)
  quantile. `drain_spike_prob/size` adds rare heavy missions (heavy tail) to the simulator.
  `risk_calibration.py` reports the exact per-admission violation probability (mean, max, share > eps).
  Results (`docs/results/calibration_conformal.txt`, eps 0.01): conformal holds under heavy-tailed drain
  (spiky 0.12 %, spiky+demanding 0.62 %) where Gaussian fails (1.24 %, 3.22 %) and a Gaussian fitted to
  the same residuals fails too (0.67 % with 24 % of admissions over eps; 1.71 %). Caveats to state:
  coverage is marginal over the fleet (17.6 % of single admissions over eps in spiky+demanding, mostly
  robots whose drain is not learned yet); residuals come only from completed missions (aborted/dead
  ones are censored, biasing the tail low); the gate shapes which missions are admitted, so residuals
  are not strictly exchangeable.
- **Limited chargers** (`bays_per_base` K > 0; default 0 = every bay charges, unchanged): the K
  innermost bays per base charge; a returning robot takes the nearest free charger at any base or
  queues on the pad rim (`PARK_R` 125, clamped inside the map); a charged idle robot leaves its
  charger for a rim spot. `idle_drain` = standby %/s while queueing/parked. Allocator
  `_queue_energy` (`charger_aware`, default on when K > 0): (robots charging/returning at the
  mission's end base - K + 1) x one charge slot x idle_drain is added to the mission need.
- **Drift / correlated drain**: `drain_forget` adds variance to a robot's drain belief before each
  update (tracks a changing drain); simulator `drain_aging` (wear per mission) and
  `drain_common_amp/period` (fleet-wide sinusoidal factor, same for all robots at time t).
- **Engineering**: launch arg `swarm_params` (parse_overrides: unknown keys rejected) gives every
  node the same SwarmConfig values; `state_file` (allocator JSON, atomic write every 5 s, restored on
  start; unconfirmed tasks re-auctioned by liveness); finished tasks pruned beyond 5000 (`MAX_TASKS`);
  Nav2 `distance_remaining` feedback feeds the robot's abort check (path around shelves, not straight
  line); liveness uses sim time with use_sim_time, else a monotonic clock.
- Not implemented (stated limitations): obstacles/aisles and global planning only in the Gazebo
  backend (kinematic sim is open floor), non-linear battery, decentralised bidding, Docker image
  for the Gazebo mode (native Jazzy only), real hardware. Dashboard dev: the page is baked into the image — rebuild after editing `web/`.

## Dashboard / HTTP API (served by `dashboard_node`)

```
GET  /               page          GET  /api/state   snapshot (ts, robots, tasks, bases+bays,
                                   stats, last 60 events, 120 s history, task kinds, limits)
POST /api/task       {"x","y","priority","kind"?,"dx"?,"dy"?,"work_cost"?}  (transport needs dx,dy)
POST /api/battery    {"robot_id","battery"}      POST /api/autogen {"enabled"}
POST /api/speed      {"speed"}   (0.1–20)
```
UI design rules (researched; sources in `docs/REFERENCES.md`): one
meaning per visual channel — robot **state = body hue + glyph** (▶ driving, ● working, ■ carrying,
↩ returning, ⚡ charging, ✕ dead; idle = hollow), **battery = ring length** (neutral ≥35 %, amber
<35, red <20), **task kind = shape** (● pick, ◆→□ transport, ▲ scan, ✚ restock), **status =
fill** (outline waiting, filled assigned/next, dashed relay leg), red only for real problems.
Canvas is DPR-scaled with halo labels; routes only for selected/active work. Robots are drawn
with **snapshot interpolation** (`/swarm_state` 10 Hz with timestamp `ts`, page polls 100 ms and
renders 250 ms behind) — earlier stutter came from 5 Hz data vs 300 ms polls. KPI tiles with
sparklines + context, live/stale/disconnected pill, attention-sorted robots table (with learned
vs true drain), open-first tasks table, event log with timestamps/severity/filter chips,
add-task form with "place on map". For UI work without rebuilding the image, serve
`web/index.html` locally and proxy `/api/*` to :8080.

## Common tasks — how to do them

**Explain the project / write study material:** read `docs/STUDY_GUIDE.md` fully, then the
files in this order: `core/config.py` → `core/energy.py` → `core/robot_model.py` →
`core/allocator.py` → `test/test_core.py` → nodes → launch. Quote real numbers from the code.
Worked example used everywhere: robot (100,300), task (400,100), work 5 % →
10.82 + 5.00 + 6.71 = **22.52 %**; a 90 % robot is eligible, a 35 % robot is not.

**Make or edit a presentation:** the deck is `docs/presentation/Battery_Swarm_Presentation.pptx` (24 slides:
title, problem, papers, paper→ours table, added/simplified, architecture, task kinds, life of a
task, energy cost, risk gate chart, state machine, handoff, allocator, three extensions, collision
avoidance, two bugs, ROS interface, dashboard tour, verified, ablation chart, calibration, conformal, Gazebo + chargers, limits).
It is generated by `docs/presentation/build_deck.js` (pptxgenjs).
```bash
cd docs/presentation && npm i pptxgenjs@3.12.0 react@18.3.1 react-dom@18.3.1 react-icons@5.3.0 sharp
PPTX_SKILL_DIR=<path to Claude pptx skill, optional> NODE_PATH=$PWD/node_modules node build_deck.js
```
Edit slide text in that script rather than hand-editing the .pptx. A different audience
(e.g. non-technical, 5-minute) means re-cutting the same facts, not inventing new ones.
Do not claim results the repo doesn't back (see "Verified" below).

**Add a feature:** put logic in `core/` + test → wire in the node → expose in
`dashboard_node.py`/`web/index.html` if user-visible → `docker compose build` → run
`pytest` and `smoke.sh`.

## Verified facts (safe to cite)

Raw outputs: `docs/results/ablation.txt`, `docs/results/calibration.txt` (re-run the scripts to refresh).

- 89 tests pass (energy, task kinds/transport/set-down, robot, allocator, risk gate, finish-time
  queueing, relays, drain learning, free-bay docking, collision avoidance, liveness, conformal gate + spiky drain, warehouse layout, Nav2-driven motion,
  Gazebo run files, limited chargers + queue, drift/correlated drain, launch overrides, state file,
  task pruning, Nav2 path-length abort, headless 18-robot swarm).
- **Risk gate keeps its promise** (`risk_calibration.py`, 5 seeds x 400 s): share of accepted
  missions ending in a low-battery give-back or death stays near or below ε for ε ≤ 0.05
  (default: 0.50 % at ε 0.01, 0.25 % at 0.001; demanding: 0.26 % at 0.01, 0 % at 0.001) and is
  ~1 % at loose ε 0.1-0.2. Robot-side refusals fall from ~26 % (ε 0.2) to ≤ 0.5 % (ε ≤ 0.01).
- **Ablation** (`compare_policies.py`, 10 seeds x 400 s, 18 robots, mean ± 95 % CI, paired vs fixed 20 %):
  - Saturated (1.2 tasks/s), default drain: fixed 294 jobs / 22 handoffs → risk gate 304 (+10 ± 5)
    / 3 → + finish-time queueing 375 (**+81 ± 4, +27 %**), p90 service 75 → 62 s. Fixed 20 % given
    the same queueing: 340 jobs but 198 handoffs.
  - Saturated, demanding drain: fixed 263 / 211 handoffs → risk gate 284 (+21 ± 8) / 0.6,
    p90 service 93 → 65 s.
  - Drain learning matches the oracle (allocator told true drains): 374 vs 368 jobs; it cuts
    handoffs ~35 % at saturation (9.2 → 5.9) but does not change throughput significantly.
  - Planned relays are a **trade-off**: they serve long transports the gate would mark infeasible,
    but cost capacity — demanding drain, normal load: full system 158 jobs vs fixed 165 (−7 ± 4),
    while fixed needs 237 handoffs/run (unplanned relays via set-down). Saturated demanding:
    risk+relay 250 vs risk 284.
  - Normal load (0.5 tasks/s), default drain: all battery-aware policies keep up (~190 jobs);
    differences are within noise.
  - Battery-unaware loses 10/18 robots (default, saturated) and 18/18 (demanding).
- Free-bay docking fix: robot deaths in 10 demanding runs 10 → 2 (inner spiral bays were walled in).
- Smoke test PASS after every change (latest: native smoke.sh PASS; Gazebo R3 gave back T7, R1 completed it).
- **Conformal + new profiles** (10 seeds x 400 s, saturated; `docs/results/ablation_conformal.txt`,
  `ablation_chargers.txt`, `ablation_drift.txt`): the full system with the conformal gate is the best policy
  in every saturated profile -- default 387.3 vs 373.8 jobs (Gaussian), handoffs 1.5 vs 5.9; limited
  chargers 360.8 vs 343.5, lost 0.6 vs 0.4 (both ~1), handoffs 1.2 vs 3.5; drift 386.5 vs 374.8, handoffs
  0.9 vs 5.7. Trade-off: under demanding drain at normal load conformal completes fewer jobs (148.8 vs
  158.1). The charger-aware term is a small, non-significant gain (343.5 vs 337.4 jobs). `drain_forget`
  did NOT help under drift (handoffs 26 vs 5.7) -- report as a negative result.
- **Limited chargers**: robots lost per saturated run with 6 chargers for 18 robots fell from about 5.6
  to about 0.5 after three queue fixes (reachability check for other bases, a task cancels a pending park
  move, nobody waits inside the charger zone). Not zero: say "rare", not "none".
- **Gazebo comparison** (`docs/results/gazebo_experiment.txt`, 6 robots, eps 0.05, 2 runs each, 5 min):
  conformal 42.5 vs Gaussian 36.5 jobs, 0.5 vs 1.0 handoffs, no deaths. Only 2 runs: indicative.
- Live ROS 2 separation after free-bay docking: closest 20.4 units at 3× (contact 26), 3 of ~91k
  pair-samples below 26 in 60 s. (Earlier: 19.9 at 3×, 17.5 at 10×; 24.5 before exact docking.)
  Say "avoids collisions", not "guarantees no contact".
- Live system keeps pace with generation (0.5 tasks/sim-s ≈ 90 jobs/min wall at 3×), backlog bounded.
  Earlier capacity measurement (identical 2 s tasks): ≈ 2.8 tasks/s at 3×, ≈ 5/s at 10×.
- Dashboard motion: `/swarm_state` 10 Hz, snapshots uniform 0.1 s / 12 units at 3×.
- **Not** verified / don't claim: real hardware, a significant Gazebo result (2 runs only), >20 robots, multi-day runs, that ε is a
  guarantee (it is a per-mission model probability, normal approximation).

## Git

Remote `origin` should be `git@github.com:harishankarn04/ros-swarm-mission-control.git`.
If this project came from a zip (no `.git`), run `git init` and set the remote yourself;
if it was cloned from the owner's fork it is already correct. Do not commit/push unless asked.
