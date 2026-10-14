# Battery-aware robot swarm (ROS 2)

An 18-robot swarm (configurable, 15–20) that allocates tasks by **energy cost**.
Before a robot takes a task, the mission is costed: travel to the task + the
task's own work cost + travel from the task to the nearest charging base. If the
battery can't cover that and still keep a reserve, the robot doesn't bid and the
task goes to a robot that can afford it. A robot that discovers mid-task that it
won't make it gives the task back, returns to a base to charge, and the task is
re-auctioned.

## Layout

| Path | What |
|---|---|
| `src/swarm_interfaces` | ROS 2 messages/services |
| `src/battery_swarm/battery_swarm/core` | Pure-Python logic (energy model, robot state machine, allocator) — no ROS imports |
| `src/battery_swarm/battery_swarm/*_node.py` | `robot_node` (one per robot), `allocator_node`, `dashboard_node` |
| `src/battery_swarm/test` | Unit tests + headless 18-robot scenarios |
| `scripts/smoke_test.py` | End-to-end handoff check against a running swarm |
| `CLAUDE.md` | Briefing for Claude Code sessions (architecture, commands, gotchas) |
| `docs/STUDY_GUIDE.md` | Detailed explanation of the design, maths, ROS interface and dashboard |
| `docs/Battery_Swarm_Presentation.pptx` | Presentation deck (13 slides, speaker notes) |

## Run (Docker, works on macOS)

```bash
docker compose up --build        # swarm + dashboard
open http://localhost:8080
```

Change the fleet size with `ROBOTS=20 docker compose up`, and the simulation speed
with `SIM_SPEED=5` (also switchable live from the dashboard: 1x / 3x / 5x / 10x).

In the dashboard, click a robot on the map (or its row in the table) to select it;
the side panel shows its state, battery, nearest base and current task, and you can
force its battery low to trigger a handoff.

End-to-end handoff test (forces a robot's battery low, expects another robot to finish its task):

```bash
docker compose run --rm --entrypoint /entrypoint.sh swarm /ws/scripts/smoke.sh
```

## Unit tests (no ROS needed)

```bash
python3 -m venv .venv && .venv/bin/pip install pytest
PYTHONPATH=src/battery_swarm .venv/bin/python -m pytest src/battery_swarm/test
```

## How the cost works

- `mission_energy = travel(robot→task) + work_cost + travel(task→nearest base)`
- Allocator: robot is eligible only if `battery − mission_energy ≥ reserve` (20%);
  among eligible robots the lowest `distance + 5·energy + 10·workload` wins.
- Robot: re-checks its remaining mission every tick with its *own* (unknown to
  the allocator) drain rate; aborts below a 5% safety floor.
- A robot that gave a task back isn't re-offered it until it has gained 10% battery.
- Idle robots under 35% go charge; they rejoin the pool at 80%.

All numbers live in `core/config.py` and are exposed as ROS parameters.
