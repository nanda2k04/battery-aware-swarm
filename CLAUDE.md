# CLAUDE.md — Battery-Aware Robot Swarm (ROS 2)

Read this first. It is the briefing for any Claude Code session working in this repo.
For the full deep-dive read `docs/STUDY_GUIDE.md` (the source of truth for explanations).

## What this project is

A simulated swarm of **18 robots** (configurable 15–20) on a 1000×600 map, built as real
**ROS 2 Humble** nodes. Tasks have an energy cost. Before a robot gets a task the system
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
        energy.py               EnergyModel: travel, nearest_base, mission_energy, is_serviceable
        robot_model.py          RobotModel state machine, assign(), step(dt), _must_abort()
        allocator.py            Allocator: add_task, plan() auction, on_released(), retry exclusion
    ros_params.py               exposes SwarmConfig fields as ROS parameters
    robot_node.py               wraps RobotModel (one process per robot)
    allocator_node.py           wraps Allocator; services; auto task generation
    dashboard_node.py           stdlib HTTP server + ROS client; JSON API
    web/index.html              single-file dashboard (vanilla JS, canvas)
src/battery_swarm/launch/swarm.launch.py
src/battery_swarm/test/test_core.py   15 tests (no ROS needed)
scripts/smoke_test.py, smoke.sh       end-to-end handoff test (needs the Docker image)
docs/STUDY_GUIDE.md             detailed explanation for studying/presenting
docs/Battery_Swarm_Presentation.pptx  13-slide deck with speaker notes
docs/deck/build_deck.js         script that regenerates the deck
Dockerfile, docker-compose.yml, docker/entrypoint.sh
```

## Commands

```bash
# Run everything (swarm + dashboard). Needs Docker Desktop running.
docker compose up --build
open http://localhost:8080
ROBOTS=20 SIM_SPEED=5 docker compose up      # fleet size / sim speed

# Unit + headless-swarm tests — NO ROS needed, runs in ~2 s on any machine
python3 -m venv .venv && .venv/bin/pip install pytest
PYTHONPATH=src/battery_swarm .venv/bin/python -m pytest src/battery_swarm/test -q

# End-to-end test on real ROS 2 (forces a robot's battery low, expects another robot to finish)
docker compose run --rm --entrypoint /entrypoint.sh swarm /ws/scripts/smoke.sh   # prints PASS/FAIL

# Rebuild the image after editing src/
docker compose build
```

macOS has no native ROS 2 — always use Docker for anything touching `rclpy`/`ros2`.
Docker daemon may need starting (`open -a Docker`). The image is `ros:humble-ros-base`
(ARM64 on Apple Silicon).

## How it works (compressed)

- `mission_energy = travel(robot→task) + task.work_cost + travel(task→nearest base)`;
  `travel(d) = d × 0.03 %`.
- **Allocator** (every 0.2 s): idle robots only; eligible iff `battery − mission ≥ 20 %`
  reserve; bid = `distance + 5·energy% + 10·workload`; lowest wins; priority-desc order.
  Unaffordable-for-everyone → `deferred`; unaffordable-even-for-a-full-robot → `Infeasible`.
- **Robot** re-costs with its **own hidden drain factor (1.0–1.3×)**, refuses an assignment
  it can't afford, and every tick aborts if `battery − remaining×drain < 5 %` safety floor.
- States: `IDLE → EXECUTING → WORKING → IDLE`; `RETURNING → CHARGING → IDLE` (rejoins at 80 %);
  `DEAD` if stranded. Idle robots under 35 % go charge.
- **Retry guard:** a task remembers the battery at which a robot gave it back; that robot
  is skipped until it gains 10 %. Without this, refusals loop forever (this was a real bug,
  12,000+ handoffs in a stress run; regression test exists).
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
- Default settings produce few handoffs (the 20 % reserve is conservative). To see/test
  them: raise `energy_per_unit`/`drain_variance`, or force a battery from the dashboard
  (select a working robot → force battery 8 % → apply) or `POST /api/battery`.
- Avoid `ros2 launch` background jobs in non-interactive bash: SIGINT is ignored; use
  `kill -TERM` (see `scripts/smoke.sh`).
- Don't add `__pycache__`/`build`/`install`/`log` to git (already in `.gitignore`).
- Not implemented (stated limitations): physics/collisions/Gazebo, charger capacity,
  non-linear battery, decentralised bidding, persistence.

## Dashboard / HTTP API (served by `dashboard_node`)

```
GET  /               page          GET  /api/state   snapshot + last 60 events
POST /api/task       {"x","y","priority","work_cost"}
POST /api/battery    {"robot_id","battery"}      POST /api/autogen {"enabled"}
POST /api/speed      {"speed"}   (0.1–20)
```
UI: map (click a robot to select; ID labels, state rings), selected-robot panel, robots and
tasks tables, event log, speed buttons, add-task form, auto-tasks toggle, force battery.

## Common tasks — how to do them

**Explain the project / write study material:** read `docs/STUDY_GUIDE.md` fully, then the
files in this order: `core/config.py` → `core/energy.py` → `core/robot_model.py` →
`core/allocator.py` → `test/test_core.py` → nodes → launch. Quote real numbers from the code.
Worked example used everywhere: robot (100,300), task (400,100), work 5 % →
10.82 + 5.00 + 6.71 = **22.52 %**; a 90 % robot is eligible, a 35 % robot is not.

**Make or edit a presentation:** the existing deck is `docs/Battery_Swarm_Presentation.pptx`
(13 slides: title, problem, architecture, life of a task, energy cost, state machine,
handoff, allocator, bug story, ROS interface, dashboard tour, verification, limits).
It is generated by `docs/deck/build_deck.js` (pptxgenjs).
```bash
cd docs/deck && npm i pptxgenjs@3.12.0 react@18.3.1 react-dom@18.3.1 react-icons@5.3.0 sharp
PPTX_SKILL_DIR=<path to Claude pptx skill, optional> NODE_PATH=$PWD/node_modules node build_deck.js
```
Edit slide text in that script rather than hand-editing the .pptx. A different audience
(e.g. non-technical, 5-minute) means re-cutting the same facts, not inventing new ones.
Do not claim results the repo doesn't back (see "Verified" below).

**Add a feature:** put logic in `core/` + test → wire in the node → expose in
`dashboard_node.py`/`web/index.html` if user-visible → `docker compose build` → run
`pytest` and `smoke.sh`.

## Verified facts (safe to cite)

- 15 tests pass (energy, robot, allocator, headless 18-robot swarm incl. handoff-then-complete).
- Real-ROS end-to-end smoke test passed 3/3: a forced-low robot gave back its task and a
  different robot completed it; 18 robot nodes seen.
- Throughput measured in Docker: ≈ 2.6 completed tasks/s at 3× sim speed, ≈ 5/s at 10×.
- Default 18-robot, 400 s headless run: 0 robots lost.
- **Not** verified / don't claim: behaviour on real hardware, Gazebo, >20 robots, multi-day runs.

## Git

Remote `origin` should be `git@github.com:harishankarn04/ros-swarm-mission-control.git`.
If this project came from a zip (no `.git`), run `git init` and set the remote yourself;
if it was cloned from the owner's fork it is already correct. Do not commit/push unless asked.
