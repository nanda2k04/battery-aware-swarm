# CLAUDE.md — Battery-Aware Robot Swarm (ROS 2)

Read this first. It is the briefing for any Claude Code session working in this repo.
For the full deep-dive read `docs/STUDY_GUIDE.md` (the source of truth for explanations).

## What this project is

A simulated swarm of **18 robots** (configurable 15–20) on a 1000×600 map, built as real
**ROS 2 Humble** nodes. Tasks have an energy cost. Before a robot gets a task the system
checks it can pay for *travel to task + the task's work + trip to the nearest
charger* while keeping a reserve. If a robot would run out, it **gives the task back, goes to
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
        config.py               SwarmConfig dataclass (all tunables)
        tasks.py                task KINDS (pick/transport/scan/restock), draw_kind(), task_args()
        layout.py               Warehouse: the floor (docks, one-way rack aisles, chargers), routes,
                                distances, task spawning by zone, snap, penetration, describe
        broadcast.py            when a robot broadcasts: 20 Hz moving, 2 Hz still, changes at once
        energy.py               EnergyModel: travel, mission_energy (+ loaded carry leg), risk gate
        robot_model.py          RobotModel state machine, assign() (+ queue one), step(dt), abort
        allocator.py            Allocator: plan() auction, finish-time bids, relays, drain learning
    ros_params.py               exposes SwarmConfig fields as ROS parameters
    robot_node.py               wraps RobotModel (one process per robot)
    allocator_node.py           wraps Allocator; services; auto task generation
    dashboard_node.py           stdlib HTTP server + ROS client; JSON API
    web/index.html              single-file dashboard (vanilla JS, canvas)
src/battery_swarm/launch/swarm.launch.py
src/battery_swarm/test/test_core.py   74 tests (no ROS needed)
scripts/smoke_test.py, smoke.sh       end-to-end handoff test (needs the Docker image)
scripts/compare_policies.py            ablation, 2 loads x 2 drain profiles, 95% CIs (headless, ~2 min on 8 cores)
scripts/risk_calibration.py           does the risk gate keep its promise? (headless, ~1.5 min)
scripts/separation_check.py           closest approach between robots on the live system
docs/                           ALL documentation lives here
    STUDY_GUIDE.md              detailed explanation for studying/presenting (source of truth)
    REFERENCES.md               the 7 papers the project builds on (verified) + other sources
    presentation/               23-slide deck (.pptx, speaker notes) + build_deck.js that generates it
    overview/                   5-page project overview for the team (.tex + .pdf): why, novelty, comparison
    paper/                      IEEE-format paper (.tex + .pdf), cites the same 7 papers
    results/                    raw outputs of compare_policies.py and risk_calibration.py
Dockerfile, docker-compose.yml, docker/entrypoint.sh
```

## Integrated branch (conformal gate + real-robot Gazebo stack)

Read `docs/ARCHITECTURE.md` first. In short:
- **`core/`:** adds the conformal gate (`risk_method` 1, Gaussian-fit 2; censored residuals from
  low-battery give-backs), drain stress tests (`drain_spike_*`, `drain_aging`, `drain_common_*`),
  external mode (`RobotModel.external`: `nav_goal`, `nav_succeeded/failed/feedback`, `sync_pose`;
  no internal spend/charge), `Allocator.save/load`, and pruning beyond `MAX_TASKS`.
- **`battery_swarm/`:** `frames.py` (layout ↔ map calibration, docks `bay_<k>`) and `nav2_backend.py`
  (`robot_node` `backend:=nav2`: TF pose, `BatteryState`, `NavigateThroughPoses` along the layout
  route, `DockRobot`/`UndockRobot`).
- **`src/battery_swarm_gazebo/`:** simulation only. `world.py` generates the world, map, docks,
  controller/EKF/Nav2 params and bridge; `amr.urdf.xacro`; `bms.py`; `dock_detector.py`; `sim.launch.py`.
- **Gotchas found while bringing it up:**
  - Fast DDS dropped lifecycle replies, so use Cyclone with `MaxAutoParticipantIndex` raised (the launch sets both).
  - Jazzy `diff_drive_controller` prefixes frames with its namespace: `tf_frame_prefix_enable: false`.
  - The docking executable is `opennav_docking`.
  - A stop-circle collision monitor freezes a robot parked nose-in at a charger, so it uses `FootprintApproach`.
  - AMCL is too coarse for charging contacts, so docking uses `detected_dock_pose`.
  - Use one TF tree per robot.
  - 8 ms physics keeps `/clock` cheap for the Python nodes.
  - The spawner may log "Failed to activate" when the controller is already active; that's harmless.
- **Realism options** (from the soms191005 WMS fork; all off by default, seeded runs identical to before):
  - `typed_fleet`: tools by id (`tasks.FLEET_MIX`) and the tool each kind needs (`TOOL_FOR`); the allocator skips robots with the wrong tool, and robots refuse with `wrong_tool`. The dashboard shows each robot's tool letter.
  - `charge_taper`: `energy.charge_rate`, shared by `RobotModel` and the Gazebo BMS.
  - `eco_mode`: in `RobotModel._must_abort`, a robot that can't finish slows down (`eco_speed`, `eco_drain`) before giving back. Robot-side only, and off for Nav2 robots.
  - Results: `scripts/realism_options.py` → `docs/results/realism_options.txt` (ECO: fewer give-backs, same jobs; taper: more bad ends; typed: about 4 % fewer jobs).
  - `SWARM_PARAMS=typed_fleet=1,... scripts/smoke.sh` runs the live smoke test with options.
- **Nav2 gridlock (fixed):** Nav2 never fails a goal in a gridlock, so in Nav2 mode a 25 s stall (`_watch_for_jams`) counts as a navigation failure. `nav_restart` makes the backend resend the goal around the jam, and 3 stalls give the task back as `unreachable` (see ARCHITECTURE.md).
- **Checks:**
  - `python3 scripts/smoke_test.py 6` against the Gazebo fleet: PASS (after the gridlock fix, with taper + ECO). The 10-minute run never froze, but stalls are frequent under CPU saturation; the BMS and dock-detector emulators use about 250 % CPU
  - `scripts/gazebo_experiment.py`: Gaussian vs conformal with spikes
  - `scripts/risk_calibration.py`: the warehouse fair test, `docs/results/calibration_conformal.txt`

## Commands

```bash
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

macOS has no native ROS 2 — always use Docker for anything touching `rclpy`/`ros2`.
The Docker daemon must be running (Docker Desktop on macOS, the docker service on Linux). The
image is `ros:humble-ros-base` (multi-arch; developed on ARM64 Apple Silicon). Works on Linux too.

## How it works (compressed)

- **Floor (`core/layout.py`).** U-shaped warehouse on 1000×600:
  back cross-aisle with 8 charger bays on the back wall (y 30), reserve rack block (y 120–240),
  middle cross-aisle (100 tall) with 8 chargers at the rack ends (y 254), forward-pick block
  (y 340–440), front cross-aisle with 8 chargers at the rack ends (y 454), docks receiving /
  packing / shipping (y 525–595). 24 bays, **one robot per bay**. Robots take the nearest free bay their battery can reach and
  keep it while it stays free (`_free_bay`); only if none is in reach do they wait 32 short of a
  taken one (`WAIT_RADIUS`), whose robot gives way once charged (`_yield_bay`). **Idle robots never
  stand in a walkway:** they drive to a free bay (`_seek_bay`) and stay assignable on the way.
  8 rack rows per block (30 wide), 9 aisles 80 wide,
  **one-way, alternating** (`AISLE_DIR`; two-way jammed at the ends and stranded robots); reversing ≤60 is allowed (`REVERSE`). Routes =
  polylines through aisle ends with 20-unit approach points (`Warehouse.route/_walk`, both overall
  directions tried, cached `dist`). **All travel costs use `EnergyModel.dist` = route length.**
  Racks are solid in the local planner (`penetration`). Robots recompute the route every step
  (`RobotModel._goto`) and drop waypoints they are past. Tasks by zone (`Warehouse.random_task`);
  hand-placed points `snap` out of racks. Dashboard gets the plan + per-robot routes from
  `dashboard_node` (`/api/state` keys `layout`, `stations`, robot `path`/`next_path`, task `path`/`home`).
  (An earlier open-floor version with 3 round pads was removed; last in commit `4cfa0c3`.)

- **Robots are type-agnostic** (any robot can do any task, like identical warehouse drive units);
  **tasks have kinds** (`core/tasks.py`): Pick 3 s / 1.5–3 %, Transport pickup→drop-off
  (2 s load + 2 s unload, 2–4 %, travel while loaded ×`loaded_drain` 1.35 from the MiR250
  datasheet), Inventory scan 8 s / 2–4 %, Restock 15 s / 6–10 %; mix 40/35/15/10. Live rate 0.65 tasks/sim-s (`auto_gen_rate`,
  ≈85 % of the warehouse fleet's capacity; was 0.5 before the chargers moved next to the work).
- `mission_energy = travel(robot→pickup) + work + loaded travel(pickup→drop) + travel(end→charger)`;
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
  away from base for `idle_charge_after` (2 s) below 80 % also goes to top up.
- **Lost assignments (`Allocator._reconcile`):** a robot given a task counts as having it until its
  broadcasts confirm it (an outdated "idle" broadcast used to get it several tasks); a task its
  broadcasts don't list for `LOST_AFTER` (3 s) is auctioned again. A transport that
  even a full idle robot can't take is split into relay legs (`_try_relay`).
  A robot silent for 5 s is counted as dead and its work re-auctioned (`drop_robot`, `ROBOT_TIMEOUT` in
  `allocator_node`); a give-back from a robot that no longer owns the task is ignored.
- **Dead robot:** 4 s pop-up + event kind `pickup`; a worker collects it and presses *Picked up* in its table row
  (`/robot_pickup` → `RobotModel.recover`: closest free charger). Until then it is an obstacle.
- **Blocked aisle failsafe:** a dead robot closes its aisle (`Warehouse.set_blocked/closed`): routes go
  round it, no task is handed out in it, robots in it drive out (reversing if need be), robots heading
  into it give their task back (`aisle_closed`). A robot silent for 5 s counts as dead where it was last
  seen (stays listed until picked up). Anything else: no closer to the target for 25 s → treat the way
  ahead as blocked for 60 s (`_watch_for_jams`). Closed aisles are tinted red on the map.
- **Retry guard:** a task remembers the battery at which a robot gave it back; that robot
  is skipped until it gains 10 %. Without this, refusals loop forever (this was a real bug,
  12,000+ handoffs in a stress run; regression test exists).
- ROS interface: topics `/robot_states /task_assignment /task_completed /task_released
  /swarm_state /swarm_events /set_battery /robot_pickup /sim_speed(latched)`; services `add_task`,
  `set_auto_gen`. Full table in `docs/STUDY_GUIDE.md` §8.

## Conventions and gotchas

- **Floor geometry lives in `core/layout.py`.** Shared numbers are named constants or `SwarmConfig`
  fields; sim-speed limits are `config.clamp_speed`.
- **Testing:** one good targeted test; re-run only what failed. Simulations under 3 minutes.
- **Keep `core/` free of ROS imports.** Logic changes go in `core/` with a test in
  `test/test_core.py`; nodes stay thin. This is the project's main design rule.
- Units: battery is percent, distances are map units, time is *simulated* seconds
  (`/sim_speed` scales the robots' `dt`; the allocator scales auto task generation).
- All tunables are fields of `SwarmConfig` and automatically become ROS parameters on
  `robot_node` and `allocator_node`; both nodes must receive the **same** values
  (the launch file uses the shared defaults).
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
  Energy is charged for distance actually moved. `detour_factor` (1.25) pads the robot-side energy check.
  Verify on live ROS with `scripts/separation_check.py` (with exact docking expect closest ≈ 17–20,
  near-contacts only between robots docking into neighbouring bays).
- **Exact arrival:** robots go onto the task point / bay (`dock_tol` 2); only settle
  beside it (`arrive_tol` 27) if another robot is parked there. Dashboard draws the floor plan
  (stations + bays, racks, aisles). Policy comparison: `scripts/compare_policies.py` (same seeds).
- **Papers:** synopsis + Advaith & Tiwari ICC 2024 (B-HTA); mapping and honest differences
  (central allocator not peer bidding, no Nav2) are in STUDY_GUIDE §14b. The full,
  verified reference list is `docs/REFERENCES.md` — keep it to these 7 papers unless asked.
- Not implemented (stated limitations): outer walls as obstacles, a general path planner (routes
  are layout-specific), Gazebo physics, charger queues, non-linear battery, decentralised bidding,
  persistence. Dashboard dev: the page is baked into the image — rebuild after editing `web/`.

## Dashboard / HTTP API (served by `dashboard_node`)

```
GET  /               page          GET  /api/state   snapshot (ts, robots, tasks, stations, layout,
                                   stats, last 60 events, 120 s history, task kinds, limits)
POST /api/task       {"x","y","priority","kind"?,"dx"?,"dy"?,"work_cost"?}  (transport needs dx,dy)
POST /api/battery    {"robot_id","battery"}      POST /api/pickup {"robot_id"}      POST /api/autogen {"enabled"}
POST /api/speed      {"speed"}   (0.1–20)
```
UI design rules (researched; sources in `docs/REFERENCES.md`): one
meaning per visual channel — robot **state = body hue + glyph** (▶ driving, ● working, ■ carrying,
↩ returning, ⚡ charging, ✕ dead; idle = hollow), **battery = ring length** (neutral ≥35 %, amber
<35, red <20), **task kind = shape** (● pick, ◆→□ transport, ▲ scan, ✚ restock), **status =
fill** (outline waiting, filled assigned/next, dashed relay leg), red only for real problems.
Canvas is DPR-scaled with halo labels; map **zoom/pan** (`zoom` 1–4, view origin `vx,vy`; pinch,
⌘/Ctrl+scroll, ± buttons, double-click; drag pans; plain scroll shows a hint instead of hijacking the
page). Shapes are in map units (grow with zoom), text/line widths use `px()` (constant on screen);
robot marker outer edge = `robot_radius` 13; routes only for selected/active work. Robots are drawn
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
13.88 + 5.00 + 2.12 = **21.00 %** (route 462.7); a 90 % robot is eligible, a 35 % robot is not.

**Make or edit a presentation:** the deck is `docs/presentation/Battery_Swarm_Presentation.pptx` (23 slides:
title, problem, papers, paper→ours table, added/simplified, architecture, warehouse floor, task kinds, life of a
task, energy cost, risk gate chart, state machine, handoff, allocator, three extensions, collision
avoidance, two bugs, ROS interface, dashboard tour, verified, ablation chart, calibration, limits).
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

- 74 tests pass (closed aisles / crashed and stuck robots; message traffic; dead-robot pickup; late give-backs / silent robots; idle parking / charger choice / lost assignments; code-review regressions; one robot per charger; opportunity charging; warehouse routing/one-way/snap/zones/swarm; energy, task kinds/transport/set-down, robot, allocator, risk gate, finish-time
  queueing, relays, drain learning, collision avoidance, headless 18-robot swarm).
- **Risk gate calibration** (`risk_calibration.py`, warehouse, 3 seeds × 400 s, saturated): share of
  accepted missions ending in a low-battery give-back or death (an upper bound). At ε = 0.01: default
  0.63 % (kept), demanding 1.41 % (slightly above, 13 of 922). Was 1.8 / 2.2 % until robots could
  reverse in an aisle: with robots ignoring each other it was 0.04 %, and 85 % of bad ends followed a
  one-step jump in the remaining route. Refusals 40 → 0.3 % from ε 0.2 to 0.001.
- **Ablation** (`compare_policies.py`, warehouse, 5 seeds × 400 s, 18 robots, ± 95 % CI, paired vs fixed 20 %):
  - Saturated, default drain: fixed 253 jobs / 51 handoffs → risk gate 261 (+8 ± 12, noise) / 3.6 →
    + finish-time 355 (**+36 % over the gate**) / 12. Fixed with the same extras: 311 / 321 handoffs.
  - Saturated, demanding: fixed 226 / 186 → risk gate **292 (+66 ± 11)** / 2.8, lost 0.6 → 0 robots.
  - Drain learning and the oracle: no measurable gain (344, 344 vs 355).
  - Relays cost capacity: full system 264 vs gate alone 292 (saturated demanding); equal at normal load.
  - Battery-unaware loses 16.0/18 robots (default) and 17.6/18 (demanding).
- **Message traffic** (live, 3×, mains power): 20 Hz from all → 20 Hz moving / 2 Hz still: 360 → 207
  messages/s, CPU 346 → 207 %, closest approach 16.1 → 18.0 units (13 vs 8 of ~69k samples below 26).
- Smoke test PASS after every change (latest, warehouse: R11 gave back T22, R6 completed it; 18 robots seen).
- **Warehouse layout** (headless, 18 robots, 400 s): normal load 0.5 tasks/s keeps up (175–185 jobs,
  0 deaths, backlog 11–26 at the end); saturated 1.2 tasks/s ~297 jobs vs ~369 on the open floor,
  more relays (15–29) and give-backs (12–15). Robots never overlap a rack (0 of ~57k samples), stopped
  5.6 % of travel time. Live ROS 60 s: 90 jobs/min wall, 0 deaths, 0 rack contact in 5,130 samples.
- **Idle robots** (warehouse, headless, 3 seeds × 600 s): at 0.5 tasks/s robots were idle 16.8 % of the
  time, mostly standing in aisles with too little battery for any waiting task (median 48 % vs 86 %
  needed by the cheapest waiting task) for the 10 s before topping up. Topping up after 2 s: idle
  8.5 %, jobs 229 → 234, backlog 38 → 32; no change at saturation (381 jobs), no deaths. Tried and
  rejected (worse throughput): charge to 95 %, idle robots bid before busy ones (idle 5 % but
  fewer jobs), relay split at 80 %, reserving a charging robot for an unaffordable task. Fleet time
  at saturation: ~65 % working, ~31 % charging or driving to a charger (the capacity ceiling:
  chargers sit ~500 units from the docks). Live ROS 90 s: 85 jobs/min, open tasks steady ~8, idle
  ~9 % (6 % at a charger with ~1 task waiting = spare capacity at this rate).
- **Charger placement** (warehouse, headless, 5 seeds × 600 s, same seeds): all 24 bays on the back
  wall → robots drive to chargers 14–17 % of the time; 380 jobs at 1.2 tasks/s, backlog 33 at 0.5.
  Middle + front rack-end chargers + 8 back (current): driving to chargers ~5 %, **430 jobs (+13 %)**,
  backlog 12 at 0.5, 0 deaths, 0 rack contact; relays almost vanish (0.4/run vs 21). Rejected: a
  16-bay hub in the middle cross-aisle (gridlock in the aisle feeding it, 6 deaths/5 runs), front-only
  (deaths under saturation). At 0.65 tasks/s: 324 jobs, backlog ~21, idle 13 %. Live ROS 90 s at
  0.65: 120 jobs/min wall (was 85–90), open tasks 4–21, 0 deaths, robots driving to chargers 6 % (was 16 %).
- **One robot per charger** (5 seeds × 600 s): before, 4–5 % of charging robots shared a bay (charging
  beside a taken one); after, 0 % at 0.65 and 1.2 tasks/s, same jobs (1608 vs 1619; 2148 vs 2150),
  0 deaths, robots waiting for a charger ~0.3 % of the time. Live 90 s: 0 of 1,401 charger samples shared.
- **Aisle jam (fixed).** Seen live after ~10 min on an overloaded CPU: two idle robots parked in a
  one-way aisle and one dead in its mouth blocked it for good (981 give-backs), one robot waited at a
  full robot's bay, one task was assigned to a robot that never had it. After the fixes, live: no
  idle/returning robot stood off a bay longer than 0.5 s (90 s); with generation off every task was
  finished and 18/18 robots parked within 39 s; 0 deaths, 0 shared bays. With one robot killed and one
  process crashed in aisles: both aisles closed, 0 s of other robots in them over 60 s, 94 jobs done,
  reopened on pickup. 12 saturated 300 s runs: 0 robots lost. These are short checks: the
  "0 deaths" figures above are from runs of ≤10 min. 50-min headless runs *before* this fix lost 3
  robots in 12 runs (all while returning); not repeated since. Rerouting added since.
- Live, killing one robot's process: its task was with another robot within 6 s.
- **CPU (8-core M1, 18 robots):** ~440 % on mains power, ~700 % with Low Power Mode, where robots waited
  for a core 53 % of the time and updates slipped to 16 Hz; same at 1×/3×/5× because ~6,500 robot-to-robot
  messages/s dominate, not driving logic. Judge motion on mains power.
- The page reloads itself when the server serves a different page (`build` hash in `/api/state`):
  a tab left open across a rebuild once drew the new rack-end chargers as giant open-floor pad circles.
- Live ROS 2 separation after free-bay docking: closest 20.4 units at 3× (contact 26), 3 of ~91k
  pair-samples below 26 in 60 s. (Earlier: 19.9 at 3×, 17.5 at 10×; 24.5 before exact docking.)
  (Measured before the warehouse floor.) Say "avoids collisions", not "guarantees no contact".
- Live system keeps pace with generation (0.65 tasks/sim-s ≈ 120 jobs/min wall at 3×), backlog bounded.
  Earlier capacity measurement (identical 2 s tasks): ≈ 2.8 tasks/s at 3×, ≈ 5/s at 10×.
- Dashboard motion: `/swarm_state` 10 Hz, snapshots uniform 0.1 s / 12 units at 3×.
- **Not** verified / don't claim: real hardware, Gazebo, >20 robots, multi-day runs, that ε is a
  guarantee (it is a per-mission model probability, normal approximation).

## Git

Remote `origin` should be `git@github.com:harishankarn04/ros-swarm-mission-control.git`.
If this project came from a zip (no `.git`), run `git init` and set the remote yourself;
if it was cloned from the owner's fork it is already correct. Do not commit/push unless asked.
