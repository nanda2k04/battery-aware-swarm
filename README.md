# Battery-aware robot swarm (ROS 2)

An 18-robot warehouse swarm (configurable, 15–20) built as real ROS 2 nodes. Robots are
identical; tasks are not — **pick**, **transport** (pickup → drop-off, carrying a load costs more),
**inventory scan** and **restock**, each with its own duration and energy.

The default floor is a **structured warehouse**: receiving, packing and shipping docks along one
wall, reserve and forward-pick rack blocks with one-way aisles, and chargers placed next to the
work (at the rack ends by the docks and mid-floor, plus a row on the back wall). Tasks appear where that work happens, and robots drive along the aisles (racks are
solid).

Before a robot takes a task the whole mission is costed: travel to the task + its work + the
loaded carry + the trip back to a charger. A robot is admitted only if the modelled chance it ends that
mission below a 5 % safety floor is at most 1 % (**risk-bounded gate**), using a drain estimate
the allocator **learns online for each robot**. A robot that discovers mid-task that it won't make
it gives the task back (setting down any load it carries) and the task is re-auctioned. Busy robots
can claim their next task by **finish time**, and transports too long for any one robot are split
into **planned relay legs**.

## Layout

| Path                                          | What                                                                               |
| --------------------------------------------- | ---------------------------------------------------------------------------------- |
| `src/swarm_interfaces`                      | ROS 2 messages/services                                                            |
| `src/battery_swarm/battery_swarm/core`      | Pure-Python logic (energy model, robot state machine, allocator) — no ROS imports |
| `src/battery_swarm/battery_swarm/*_node.py` | `robot_node` (one per robot), `allocator_node`, `dashboard_node`             |
| `src/battery_swarm/test`                    | Unit tests + headless 18-robot scenarios                                           |
| `scripts/smoke_test.py`                     | End-to-end handoff check against a running swarm                                   |
| `scripts/compare_policies.py`               | Headless ablation (2 loads × 2 drain profiles, 95 % CIs)                          |
| `scripts/risk_calibration.py`               | Checks whether the risk gate keeps its promise (bad ends vs ε)                   |
| `CLAUDE.md`                                 | Briefing for Claude Code sessions (architecture, commands, gotchas)                |
| `docs/overview/` | Short project overview (PDF): why, what it fixes, what is new, limits |
| `docs/STUDY_GUIDE.md`                       | Detailed explanation of the design, maths, ROS interface and dashboard             |
| `docs/REFERENCES.md`                        | The 7 papers the project builds on                                                 |
| `docs/presentation/`                        | Presentation deck (23 slides, speaker notes) and the script that builds it         |
| `docs/paper/`                               | IEEE-format paper (.tex + .pdf)                                                    |
| `docs/results/`                             | Raw results of the policy comparison and risk calibration |

## Run in Gazebo as real robots (native ROS 2 Jazzy, Ubuntu 24.04)

6 robots, each with the stack a real AMR runs: `ros2_control` wheels, EKF, AMCL, Nav2 (planner,
controller, collision monitor, docking) and a BMS, in a Gazebo warehouse generated from the layout.
The robot agent is the same code that would run on hardware. Needs `ros-jazzy-navigation2`,
`ros-jazzy-gz-ros2-control`, `ros-jazzy-robot-localization` and `ros-jazzy-rmw-cyclonedds-cpp`.

```bash
source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
ros2 launch battery_swarm_gazebo sim.launch.py robots:=6 gui:=true
```

The dashboard is at http://localhost:8080. Add `swarm_params:='risk_method=1'` for the conformal risk
gate (any `SwarmConfig` field works, for every node at once) and `state_file:=/tmp/alloc.json` so the
allocator survives a restart. Architecture and measurements: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Run (Docker, works on macOS and Linux)

This is all you need to run the project. Make sure Docker is running (Docker Desktop on macOS;
the Docker service on Linux), then:

```bash
docker compose up --build        # build the image if needed, then start the swarm + dashboard
```

Then go to http://localhost:8080 in a browser (the dashboard is served on port **8080**).

Stop it with `Ctrl+C`, or `docker compose down` if it runs in the background (`up -d`).

**On Linux:** install Docker Engine with the Compose plugin, so `docker compose` (with a space)
works. To run Docker without `sudo`, add yourself to the `docker` group
(`sudo usermod -aG docker $USER`, then log out and back in). Port 8080 must be free. The ROS 2
base image exists for both x86-64 and ARM, and Docker picks the right one automatically.

- **First run:** `--build` builds the image from scratch (downloads the ROS 2 base image and
  compiles the packages), so it takes a few minutes. After that it starts automatically.
- **Later runs:** keep using the same command. Docker reuses every build step whose inputs
  haven't changed, so if nothing changed it skips straight to starting (a few seconds). If you
  edited anything under `src/` (code, messages, dashboard page), it redoes only the compile step.
- `docker compose build` on its own only builds the image; it does not start anything.
  `docker compose up` without `--build` starts the last image you built (it won't pick up edits).

Change the fleet size with `ROBOTS=20 docker compose up`, and the simulation speed
with `SIM_SPEED=5` (also switchable live from the dashboard: 1x / 3x / 5x; 3x is the default and plenty).

In the dashboard, click a robot or task on the map (or a table row) to select it. Zoom the map
with the − / + buttons, a pinch, ⌘/Ctrl + scroll or a double-click (100–400 %), and drag to move
around when zoomed in. Robot state is
shown by colour + glyph, battery by the ring around each robot, task kind by shape (● pick,
◆→□ transport, ▲ scan, ✚ restock); the legend under the map explains all of it. The side panel
shows the robot's task, progress, ETA, the task it has claimed next, and its learned vs true
drain, and you can force its battery low to trigger a handoff. Add tasks of any kind with the
form under the map ("Place on map" to click the location).

## Optional checks (not needed to run the project)

**End-to-end handoff test (`smoke.sh`).** A one-off automated check on real ROS 2 nodes, used
to prove the main behaviour works. It starts its own copy of the swarm in a temporary container
(no dashboard), waits until a robot is working, forces that robot's battery to 8 %, and passes
only if that robot gives its task back *and a different robot* then completes it. It prints
`PASS` or `FAIL`, and `--rm` deletes the container afterwards. Run it with the normal swarm
stopped, after building at least once:

```bash
docker compose run --rm --entrypoint /entrypoint.sh swarm /ws/scripts/smoke.sh
```

(`run` starts a separate container instead of the normal one; `--entrypoint` and the script path
make it run the test instead of the usual launch.)

**Unit tests.** For development only: they check the decision logic in plain Python (no ROS or
Docker needed) and are not part of running the project.

```bash
python3 -m venv .venv && .venv/bin/pip install pytest
PYTHONPATH=src/battery_swarm .venv/bin/python -m pytest src/battery_swarm/test
```

## How the cost works

- `mission_energy = travel(robot→pickup) + work + 1.35·travel(pickup→drop-off) + travel(end→charger)`,
  where every travel is the **route length** along the aisles
- Allocator: robot is eligible only if the chance of finishing the mission (incl. the
  trip back) below the 5% safety floor is at most `risk_epsilon` (1%), given its uncertainty
  about each robot's real drain — so longer missions need more spare battery. Set
  `risk_epsilon=0` for the old fixed rule `battery − mission_energy ≥ 20%`.
  Among eligible robots the lowest `distance + 5·energy + 10·workload` wins.
- Robot: re-checks its remaining mission every tick with its *own* (unknown to
  the allocator) drain rate; aborts below a 5% safety floor.
- A robot that gave a task back isn't re-offered it until it has gained 10% battery.
- A robot that dies raises a short pop-up; the worker collects it and presses **Picked up** in its row.
- Idle robots park in a free charger, never in a walkway; under 35% (or 2 s idle below 80%) they go charge;
  they rejoin the pool at 80%.
- Busy robots may claim one next task; their bid starts where the current task ends, after its ETA.
- A transport too long for any one robot is split into 2–4 relay legs, each within the risk gate.
- Robots steer around each other (decentralised, from broadcast position + velocity) and dock at
  the nearest free charger in reach, one robot per charger.

All numbers live in `core/config.py` and are exposed as ROS parameters.
