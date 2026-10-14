# Battery-Aware Robot Swarm — Study Guide

A deep, self-contained explanation of what this project is, how every part works, and
how to talk about it. Read top to bottom once; use the Q&A (section 14) to rehearse.

---

## 1. The one-paragraph version

We simulate a swarm of **18 robots** (configurable 15–20) that do tasks on a 2D map.
Every task has an **energy cost**. Before a robot is given a task, the system computes
whether the robot's battery can pay for *travelling to the task, doing it, and getting
back to a charger* — and still keep a safety reserve. If not, that robot is skipped and
a robot with enough charge gets the task. If a robot discovers mid-task that it won't
make it, it **gives the task back, drives to a charging base, and the task is
re-auctioned** to another robot. Everything runs as separate **ROS 2 nodes** that
talk over topics and services, with a small web dashboard on `localhost:8080`.

The objective, in the words of the project brief: *a battery-aware swarm where a robot
that would die before finishing a task hands it to a robot that can complete it.*

---

## 2. Background you need (ROS 2 in five minutes)

| Concept               | Meaning                                                                  | In this project                                                              |
| --------------------- | ------------------------------------------------------------------------ | ---------------------------------------------------------------------------- |
| **Node**        | A separate process that does one job                                     | `robot_node` (×18), `allocator_node`, `dashboard_node`                |
| **Topic**       | A named, typed publish/subscribe channel (many-to-many, fire-and-forget) | `/robot_states`, `/task_assignment`, `/swarm_state` …                 |
| **Message**     | The data structure sent over a topic (`.msg` file)                     | `RobotState`, `TaskAssignment`, `TaskReleased` …                      |
| **Service**     | Request → response call (one-to-one)                                    | `add_task`, `set_auto_gen`                                               |
| **Parameter**   | A named setting of a node, set at launch                                 | `robot_id`, `energy_per_unit`, `reserve` …                            |
| **Launch file** | A Python script that starts many nodes with parameters                   | `swarm.launch.py`                                                          |
| **Package**     | A buildable unit; built with `colcon`                                  | `swarm_interfaces`, `battery_swarm`                                      |
| **QoS**         | Delivery guarantees of a topic                                           | `/sim_speed` uses *transient-local* so late joiners get the latest value |

**Why ROS 2 here?** It gives a realistic distributed structure: robots are independent
processes that never share memory — they only exchange messages, exactly like real
robots would over a network. The allocator can only know what robots *broadcast*.

**Why Docker?** ROS 2 has no official macOS binary. The image `ros:humble-ros-base`
(Humble, ARM64 on Apple Silicon) gives a working ROS install; `docker compose up` builds
and runs everything.

---

## 3. Architecture

```
                    /robot_states   (RobotState, 5 Hz each)
        ┌──────────────────────────────────────────────┐
        │                                              ▼
┌───────────────┐   /task_assignment (TaskAssignment)  ┌──────────────────┐   /swarm_state, /swarm_events   ┌─────────────────┐
│ robot_node ×18│ ◄─────────────────────────────────── │ allocator_node   │ ───────────────────────────────►│ dashboard_node  │──► browser
│  (one process │   /task_completed, /task_released     │  (the auctioneer)│ ◄───── add_task, set_auto_gen ──│  HTTP :8080     │    localhost:8080
│   per robot)  │ ───────────────────────────────────► │                  │                                 │                 │
└───────────────┘                                       └──────────────────┘                                 └─────────────────┘
        ▲                          /set_battery  (BatteryOverride), /sim_speed (Float64) ◄──────────────────────────┘
        └─────────────────────────────────────────────────────────────────────────────────────────────────────────────
```

Three layers, deliberately separated:

1. **`core/`** — pure Python, **no ROS imports**. Energy model, robot state machine,
   allocator. Unit-testable on a laptop without ROS.
2. **Nodes** (`robot_node.py`, `allocator_node.py`, `dashboard_node.py`) — thin ROS
   wrappers: convert ROS messages ↔ core objects, run timers, publish.
3. **Interfaces** (`swarm_interfaces`) — message/service definitions.

This split is the main design decision: the *decision logic* is testable in
milliseconds, and the ROS layer only does plumbing.

---

## 4. The life of one task (end to end)

1. **Created.** From the dashboard form, from auto-generation, or via the `add_task`
   service. The allocator stores a `TaskRecord` with status `Pending`, a position, a
   priority (1–5) and a *work cost* (battery % the task itself consumes).
2. **Auction.** Every 0.2 s the allocator walks pending tasks (highest priority first).
   For each, it asks every **idle** robot "what would this mission cost *you*?" using the
   robot's last broadcast position and battery. Robots that can't afford it are skipped.
   The cheapest eligible robot wins.
3. **Assignment.** Allocator publishes `TaskAssignment{robot_id, task_id, x, y, work_cost}`.
   Task becomes `Assigned`.
4. **Robot-side check.** The addressed robot re-costs the mission with *its own* drain
   rate. If it can't afford it, it refuses immediately (`TaskReleased`, reason
   `insufficient_battery`).
5. **Execution.** Robot drives to the task (`EXECUTING`), works for 2 s (`WORKING`),
   spending battery the whole time.
6. **Mid-task re-check.** Every tick the robot re-evaluates the cost of the *remaining*
   mission. If its battery would drop below the 5 % safety floor, it aborts:
   publishes `TaskReleased` (reason `low_battery`) and goes to the nearest base.
7. **Completion.** Reaching the task and finishing work → `TaskCompleted`; the allocator
   marks it `Completed`.
8. **Handoff.** A released task returns to `Pending`, the refusing robot is excluded
   until it has charged, and the next auction hands it to someone else.

---

## 5. The energy model (the heart of the project)

All energy numbers are **battery percent**; distances are **map units** (map is 1000 × 600).

### Constants (`core/config.py`, all overridable as ROS parameters)

| Name                   | Default | Meaning                                                                   |
| ---------------------- | ------- | ------------------------------------------------------------------------- |
| `battery_max`        | 100     | Full battery                                                              |
| `energy_per_unit`    | 0.03    | % consumed per map unit travelled (800 units ≈ 24 %)                     |
| `reserve`            | 20      | Allocator: % that must *remain* after a mission                         |
| `safety_floor`       | 5       | Robot: aborts if a mission would end below this                           |
| `low_battery_return` | 35      | Idle robot under this goes to charge                                      |
| `resume_charge`      | 80      | Charging robot rejoins the pool at this level                             |
| `speed`              | 40      | Map units per simulated second                                            |
| `charge_rate`        | 5       | % per simulated second while at a base                                    |
| `work_duration`      | 2       | Seconds to perform a task                                                 |
| `drain_variance`     | 0.3     | A robot's real drain is 1.0 … 1.3 × the estimate                        |
| `energy_weight`      | 5       | Bid cost per battery % a mission uses                                     |
| `workload_weight`    | 10      | Bid cost per task a robot already completed                               |
| `retry_gain`         | 10      | Battery % a refusing robot must gain before being offered that task again |

### Mission energy

```
mission_energy = travel(robot → task) + task.work_cost + travel(task → nearest base)
travel(d)      = d × energy_per_unit
```

The return trip is the key idea. A robot that can *reach* a task but not get home is
exactly the robot we don't want to send.

### Worked example (reproduce this on the whiteboard)

Robot at (100, 300), task at (400, 100), work cost 5 %. Bases at (100,300), (500,300), (900,300).

| Step                    | Calculation                                             | Energy            |
| ----------------------- | ------------------------------------------------------- | ----------------- |
| Travel to task          | √(300² + 200²) = 360.6 units × 0.03                 | 10.82 %           |
| Do the task             | given                                                   | 5.00 %            |
| Task → nearest base    | nearest is (500,300): √(100² + 200²) = 223.6 × 0.03 | 6.71 %            |
| **Mission total** |                                                         | **22.52 %** |

- Robot at **90 %**: 90 − 22.52 = 67.5 ≥ 20 → **eligible**.
- Robot at **35 %**: 35 − 22.52 = 12.5 < 20 → **not eligible**, even though it is nearest.

Bid for the 90 % robot (workload 0): `360.6 + 22.52 × 5 + 0 × 10 = 473.2`. Lower wins.

### "Serviceable" tasks

A task is **`Infeasible`** if even a *full* robot starting at the best base couldn't do
it while keeping the reserve (e.g., a work cost of 95 %). It is marked and left alone
rather than retried forever.

### Two different margins — why?

- **Allocator reserve (20 %)** uses the *nominal* estimate. It is a margin against the
  allocator not knowing each robot's true consumption.
- **Robot safety floor (5 %)** uses the robot's *own* drain. It is the last line of
  defence.

This is why you see handoffs: the allocator is optimistic, the robot is precise.

---

## 6. The robot state machine (`core/robot_model.py`)

```
            assigned             arrived             done
   IDLE ───────────► EXECUTING ───────────► WORKING ───────► IDLE
    ▲  │                 │                     │
    │  │ battery<35%     │ remaining mission    │ remaining mission
    │  ▼                 ▼ unaffordable         ▼ unaffordable
    │ RETURNING ◄────────┴─────────────────────┘     (task released)
    │     │ arrived at base
    │     ▼
    └─ CHARGING (+5 %/s, rejoins IDLE at ≥ 80 %)

   any state with battery = 0 away from a base ──► DEAD
```

| State         | What the robot is doing                                                                  | Eligible for tasks? |
| ------------- | ---------------------------------------------------------------------------------------- | ------------------- |
| `IDLE`      | Waiting. At a base it keeps charging to 100 %. Away from base, below 35 % it heads home. | Yes                 |
| `EXECUTING` | Driving to its task                                                                      | No                  |
| `WORKING`   | Performing the task (2 s)                                                                | No                  |
| `RETURNING` | Driving to the nearest base                                                              | No                  |
| `CHARGING`  | At a base, gaining battery                                                               | No (until ≥ 80 %)  |
| `DEAD`      | Stranded with an empty battery                                                           | No                  |

**Per-tick abort check** (the "calculates the cost of the next task" requirement):

```
remaining = mission_energy(current position → task → nearest base)    # while EXECUTING
          = work_left_fraction × work_cost + return(task → base)      # while WORKING
abort if  battery − remaining × drain_factor < safety_floor (5 %)
```

`drain_factor` is the robot's own real consumption multiplier (1.0 – 1.3,
seeded from its ID, hidden from the allocator).

**Why abort is safe:** by the triangle inequality, going from the *current* position to
the nearest base is never more expensive than going via the task, so a robot that
aborts when the *via-task* budget is exhausted can still reach a base.

---

## 7. The allocator (`core/allocator.py`)

A **market-based auction**, run every 0.2 s:

```
idle = robots in state IDLE with no current task
for task in pending, sorted by (priority desc, id asc):
    if not serviceable(task):            mark Infeasible; continue
    for robot in idle:
        if robot previously gave this task back and hasn't gained 10 % battery: skip
        need = mission_energy(robot → task)
        if robot.battery − need < reserve:  skip          # too expensive
        cost = distance + need × 5 + robot.workload × 10
    winner = lowest cost
    assign; remove winner from idle (one task per robot per round)
    if nobody eligible but idle robots exist: log "deferred" once
```

Properties worth stating:

- **Greedy per task**, priority-ordered — simple, fast, and explainable. Not globally
  optimal (an assignment problem solver would be), but it's O(tasks × robots).
- **Workload term** spreads work so the same robots don't do everything.
- **Local bookkeeping:** after assigning, the allocator marks that robot busy in its own
  view immediately, so it isn't double-booked before the robot's next 5 Hz broadcast.

### The retry-loop bug (good story for questions)

First version: a robot refused a task (its own drain made it too expensive) → the
allocator saw it `IDLE` again on the next broadcast → re-offered the *same* task →
refused again… In a harsh-settings simulation this produced **12,000+ handoffs**.

Fix: each task remembers `refused[robot_id] = battery at refusal`. That robot is
skipped for that task until its battery is `retry_gain` (10 %) higher. A regression test
covers it (`test_robot_that_refused_is_not_offered_same_task_again`).

---

## 8. ROS interface reference

### Topics

| Topic                | Type                 | Publisher → Subscriber                        | Rate / when                         |
| -------------------- | -------------------- | ---------------------------------------------- | ----------------------------------- |
| `/robot_states`    | `RobotState`       | each robot → allocator                        | 5 Hz                                |
| `/task_assignment` | `TaskAssignment`   | allocator → robots (filtered by `robot_id`) | on assignment                       |
| `/task_completed`  | `TaskCompleted`    | robot → allocator                             | on finish                           |
| `/task_released`   | `TaskReleased`     | robot → allocator                             | on refusal/abort (reason + battery) |
| `/swarm_state`     | `SwarmState`       | allocator → dashboard                         | 5 Hz                                |
| `/swarm_events`    | `SwarmEvent`       | allocator → dashboard                         | on auction/deferral/handoff         |
| `/set_battery`     | `BatteryOverride`  | dashboard → robots                            | on demand (demo/test)               |
| `/sim_speed`       | `std_msgs/Float64` | dashboard → robots, allocator                 | latched (transient-local)           |

### Services

| Service          | Type                                                                | Purpose                               |
| ---------------- | ------------------------------------------------------------------- | ------------------------------------- |
| `add_task`     | `swarm_interfaces/AddTask` (x, y, priority, work_cost → task_id) | create a task                         |
| `set_auto_gen` | `std_srvs/SetBool`                                                | turn automatic task generation on/off |

### Key messages

- `RobotState`: `id, x, y, battery, state, workload, current_task_id, is_active`
- `Task`: `id, x, y, priority, work_cost, est_energy, status, assigned_to`
- `TaskReleased`: `robot_id, task_id, reason, battery`
  — `reason` ∈ `insufficient_battery`, `low_battery`, `battery_depleted`, `busy`
- `SwarmState`: robots[], tasks[], bases[], fleet_size, active_tasks, completed_count,
  handoff_count, avg_battery, auto_gen, sim_speed

### Useful commands inside the container

```bash
docker compose exec swarm bash
source /opt/ros/humble/setup.bash && source /ws/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic echo /task_released
ros2 topic hz /robot_states
ros2 service call /set_auto_gen std_srvs/srv/SetBool "{data: false}"
```

---

## 9. File-by-file walkthrough

```
src/
├── swarm_interfaces/              # message + service definitions (C++/CMake package, generates Python)
│   └── msg/*.msg, srv/AddTask.srv
└── battery_swarm/                 # the Python package
    ├── battery_swarm/
    │   ├── core/                  # ← no ROS imports; this is the "brain"
    │   │   ├── config.py          #    SwarmConfig dataclass + default base positions
    │   │   ├── energy.py          #    EnergyModel: travel, nearest_base, mission_energy, is_serviceable
    │   │   ├── robot_model.py     #    RobotModel state machine, assign(), step(dt), abort logic
    │   │   └── allocator.py       #    Allocator: add_task, plan() auction, on_released(), retry exclusion
    │   ├── ros_params.py          #    declares SwarmConfig fields as ROS parameters
    │   ├── robot_node.py          #    wraps RobotModel; sub: assignment, set_battery, sim_speed
    │   ├── allocator_node.py      #    wraps Allocator; services; auto task generation; state publisher
    │   ├── dashboard_node.py      #    HTTP server (stdlib) + ROS subscriptions/clients
    │   └── web/index.html         #    the single-page dashboard
    ├── launch/swarm.launch.py     # starts allocator + dashboard + N robots, spread around the bases
    └── test/test_core.py          # 15 tests
scripts/smoke_test.py, smoke.sh    # end-to-end handoff check on the live ROS system
Dockerfile, docker-compose.yml, docker/entrypoint.sh
```

### Reading order for deep study

1. `core/config.py` → `core/energy.py` (10 minutes; all the maths)
2. `core/robot_model.py` (state machine, `_must_abort`)
3. `core/allocator.py` (`plan()`, `on_released()`)
4. `test/test_core.py` (the tests double as executable documentation)
5. `robot_node.py`, `allocator_node.py` (how the core is wired to ROS)
6. `launch/swarm.launch.py`

---

## 10. The dashboard (localhost:8080) — every feature

Served by `dashboard_node`: a plain Python HTTP server in the ROS node, no web framework.
The page polls `/api/state` every 300 ms.

### Header

| Item                             | Meaning                                                                                                                          |
| -------------------------------- | -------------------------------------------------------------------------------------------------------------------------------- |
| **robots**                 | Fleet size (robots that have broadcast)                                                                                          |
| **avg battery**            | Mean battery across the fleet                                                                                                    |
| **open tasks**             | Tasks not yet completed (pending + assigned + infeasible)                                                                        |
| **completed**              | Total tasks finished                                                                                                             |
| **handoffs**               | Times a robot gave a task back and it was re-auctioned                                                                           |
| **sim speed 1x/3x/5x/10x** | Simulation time multiplier (highlighted = current). Robots move, drain and charge faster, and auto-generated tasks arrive faster |
| **auto tasks**             | Toggle automatic random task generation                                                                                          |

### Map

- **Robots:** circles numbered with their ID. Fill colour = battery (green > 50 %, amber
  25–50 %, red < 25 %). **Ring** colour = state (blue working, yellow returning/charging,
  green idle, red dead).
- **Select a robot:** click it (or its row in the table). It gets a white halo, a label
  `R7 62%`, and its path line to its task is highlighted. Click again or press **Esc**
  to deselect. Hovering shows a tooltip.
- **Bases:** blue squares labelled `BASE n` (charging stations).
- **Tasks:** dots labelled `T<id>`; size = priority; **green** = assigned,
  **orange** = waiting, **red** = infeasible.
- **Dashed lines:** robot → its current task.

### Selected-robot panel

State, battery, position, **nearest base and distance**, tasks completed, and its
current task (position, estimated battery cost, work cost).
**Force battery %** + *apply to selected* sets that robot's battery — the easiest way to
demo a handoff: select a robot that is `EXECUTING`, set 8 %, apply.

### Robots table

One row per robot: ID badge (ring colour = state), state, battery % with bar, current
task, completed count. Click a row to select.

### Tasks table

Per task: ID, status, priority, estimated mission cost %, assigned robot.

### Event log

`assigned` (with the cost breakdown), `deferred` (no idle robot had the battery),
`handoff` (who gave it back and why), `infeasible`.

### Add task

x, y, priority (1–5), work % → *add task*.

### Dashboard HTTP API (useful for scripting)

```
GET  /api/state
POST /api/task     {"x":300,"y":200,"priority":5,"work_cost":5}
POST /api/battery  {"robot_id":7,"battery":8}
POST /api/autogen  {"enabled":false}
POST /api/speed    {"speed":10}
```

---

## 11. Simulation speed

`/sim_speed` is a latched `Float64`. Each robot advances **simulated** time as
`dt = 0.1 s × speed` per 0.1 s wall-clock tick, split into ≤ 0.1 s sub-steps so physics
stays accurate. The allocator multiplies the auto-generation probability by the same
factor so the load scales with the speed. Default is 3× (`SIM_SPEED` env /
`sim_speed:=` launch argument). Measured: ≈ 2.6 completed tasks/s at 3×, ≈ 5/s at 10×.

---

## 12. Testing — what is proven and how

| Layer                   | Tests                                                                                                                                                     |
| ----------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Energy                  | return trip included; unserviceable task detected                                                                                                         |
| Robot                   | completes affordable task; refuses unaffordable; aborts mid-task and returns; recharges and rejoins; idle-low goes home; stranded dies                    |
| Allocator               | skips low battery for farther charged robot; defers when nobody has battery; flags infeasible; reassigns released task; no refuse/re-offer loop           |
| Swarm (headless)        | 18 robots, 400 s: >50 tasks done, 0 robots lost; harsh settings: handoffs occur **and** the handed-off task is completed by another robot           |
| End-to-end (real ROS 2) | `scripts/smoke.sh`: force one working robot's battery to 8 %, require (a) it gives the task back and (b) a *different* robot completes it. Passed 3/3 |

Run: `PYTHONPATH=src/battery_swarm python -m pytest src/battery_swarm/test` (no ROS needed).

---

## 13. Limitations and honest caveats

- **Simulation, not physics.** Robots are points moving in straight lines; no collisions,
  obstacles, wheel dynamics, or Gazebo.
- **At default settings handoffs are rare** because the 20 % reserve is conservative.
  They appear under higher drain or when you force a battery.
- **Greedy auction**, not globally optimal.
- **Unlimited charger capacity** — any number of robots can charge at a base at once.
- **Energy model is linear** in distance; real batteries are non-linear (load, payload, temperature).
- **Allocator is a single point of failure** (centralised auctioneer). A fully
  decentralised version would have robots bid peer-to-peer.
- **No persistence**: restart = fresh state.

### Natural extensions

Charger queues/capacity; non-linear battery model; decentralised bidding; Gazebo/Nav2
integration; replay & metrics export; task deadlines.

---

## 14. Likely questions and short answers

**Why does a robot refuse a task the allocator already approved?**
The allocator uses a nominal estimate; each robot knows its own true drain. Two-level
checking is cheap and safe.

**What stops two robots taking the same task?**
Only the allocator assigns; it marks the winner busy immediately and tasks have a single
`assigned_to`. Robots ignore assignments not addressed to them.

**What if a robot runs out of battery away from a base?**
It goes `DEAD`, drops its task (`battery_depleted`), and the task is re-auctioned. The
reserve and safety floor make this rare; tests assert 0 deaths in normal runs.

**How is this "battery-aware" vs. plain nearest-robot?**
Plain nearest-robot ignores energy; it will happily send a 20 % robot on a 25 % mission.
Here the *return-to-base* energy is part of eligibility, and the robot re-checks it
continuously.

**Why a custom ROS 2 package and not Nav2/Gazebo?**
The research question is the allocation and energy-aware decision logic. Moving that
logic onto a physics simulator is a replaceable layer.

**How would you scale to 100 robots?**
The auction is O(tasks × idle robots) every 0.2 s — fine to several hundred. Beyond that:
spatial indexing, per-region auctioneers, or decentralised bidding.

**What is the retry-loop bug?**
Section 7. Show it as an example of a test scenario finding a real defect.

---

## 15. Glossary

**Auction** — allocation by collecting costs ("bids") and choosing the lowest.
**Bid / cost** — the allocator's score for a robot–task pair; lower is better.
**Handoff** — a task given back by one robot and completed by another.
**Reserve** — battery % that must remain after a mission (allocator side, 20 %).
**Safety floor** — minimum battery % a robot lets itself end a mission at (5 %).
**Mission energy** — travel + work + return-to-base energy.
**Serviceable** — could be done by a full robot from the best base within the reserve.
**Transient-local QoS** — a topic keeps its last message for subscribers that join later.
**Drain factor** — a robot's real energy use ÷ the nominal estimate.
