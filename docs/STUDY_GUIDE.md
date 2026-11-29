# Battery-Aware Robot Swarm — Study Guide

A deep, self-contained explanation of what this project is, how every part works, and
how to talk about it. Read top to bottom once; use the Q&A (section 14) to rehearse.

---

## 1. The one-paragraph version

We simulate a swarm of **18 identical robots** (configurable 15–20) on a 2D warehouse map that
do four kinds of task — pick, transport (pickup → drop-off), inventory scan and restock — each
with its own duration and **energy cost**. Before a robot is given a task, the system computes
whether the robot's battery can pay for *travelling to the task, doing it, and getting
back to a charger* — and still keep a safety reserve. If not, that robot is skipped and
a robot with enough charge gets the task. If a robot discovers mid-task that it won't
make it, it **gives the task back, drives to a charger, and the task is
re-auctioned** to another robot (a load it was carrying is set down and carried on from there).
Admission is **risk-bounded**: a robot may take a task only if the chance it ends the mission
below a 5 % floor is at most 1 %, using a drain estimate the system **learns per robot**. Busy
robots can claim their next task early, and transports too long for one robot are split into
planned relay legs. Everything runs as separate **ROS 2 nodes** that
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
                    /robot_states   (RobotState, 2–20 Hz)  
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
   publishes `TaskReleased` (reason `low_battery`) and goes to a free charger.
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
| `reserve`            | 20      | Legacy allocator rule (only when `risk_epsilon` = 0): % that must *remain* after a mission |
| `safety_floor`       | 5       | Robot: aborts if a mission would end below this                           |
| `low_battery_return` | 35      | Idle robot under this goes to charge                                      |
| `resume_charge`      | 80      | Charging robot rejoins the pool at this level                             |
| `speed`              | 40      | Map units per simulated second                                            |
| `charge_rate`        | 5       | % per simulated second while charging                                     |
| `work_duration`      | 2       | Seconds to perform a task                                                 |
| `drain_variance`     | 0.3     | A robot's real drain is 1.0 … 1.3 × the estimate                        |
| `energy_weight`      | 5       | Bid cost per battery % a mission uses                                     |
| `workload_weight`    | 10      | Bid cost per task a robot already completed                               |
| `retry_gain`         | 10      | Battery % a refusing robot must gain before being offered that task again |
| `risk_epsilon`       | 0.01    | Allocator: accepted chance that a mission ends below the safety floor (0 = legacy 20 % rule) |
| `drain_noise`        | 0.1     | Per-mission random drain change (std-dev of a ×1.0 factor): payload, floor, temperature |
| `dock_allowance`     | 100     | Map units of manoeuvring the risk rule budgets for getting into a busy charger |
| `idle_charge_after`  | 2       | Seconds idle away from a charger (below 80 %) before a robot goes to top up (was 10; see §7c) |

### Mission energy

```
mission_energy = travel(robot → task) + task.work_cost + travel(task → nearest charger)
travel(d)      = d × energy_per_unit
```

The return trip is the key idea. A robot that can *reach* a task but not get home is
exactly the robot we don't want to send.

### Worked example (reproduce this on the whiteboard)

Robot at (100, 300) in the middle cross-aisle, task at (400, 100) in the back one, work cost 5 %.
The route runs along the middle cross-aisle and up the northbound aisle at x = 390.

| Step                    | Calculation                                             | Energy            |
| ----------------------- | ------------------------------------------------------- | ----------------- |
| Travel to task          | route of 462.7 units × 0.03                          | 13.88 %           |
| Do the task             | given                                                   | 5.00 %            |
| Task → nearest charger | back row at (410, 30): √(10² + 70²) = 70.7 × 0.03   | 2.12 %            |
| **Mission total** |                                                         | **21.00 %** |

Default (risk) rule — planned need = (21.00 + 100 × 0.03 docking) × 1.485 = **35.7 %**:

- Robot at **90 %**: 90 − 35.7 = 54.3 ≥ 5 → **eligible**.
- Robot at **35 %**: 35 − 35.7 < 5 → **not eligible**, even though it is nearest.

Legacy rule (`risk_epsilon = 0`): 90 − 21.0 = 69.0 ≥ 20 eligible; 35 − 21.0 = 14.0 < 20 not.

Bid for the 90 % robot (workload 0): `462.7 + 21.00 × 5 + 0 × 10 = 567.7`. Lower wins.

### "Serviceable" tasks

A task is **`Infeasible`** if even a *full* robot starting at the best charger couldn't do
it while keeping the reserve (e.g., a work cost of 95 %). It is marked and left alone
rather than retried forever.

### The risk-based gate (chance-constrained eligibility) — the default

**Problem with a fixed 20 % reserve.** It gives every mission the same margin, but the
uncertainty is not the same: if the drain estimate is 10 % off, that is 0.3 % of battery on
a 100-unit trip and 3 % on a 1000-unit trip. So the fixed reserve is too cautious for short
tasks near a charger (it turns away robots that could safely do them) and can be too thin for
long ones (they get approved, then aborted mid-way → handoffs).

**What the allocator does instead** (`EnergyModel.affordable` / `planned_need`). It treats a
robot's real drain multiplier as a random quantity it only knows statistically:

- fleet spread: uniform 1.0 … 1.3 → mean 1.15, variance 0.3²/12
- per-mission noise (`drain_noise` 0.1): each accepted task draws a hidden ×N(1, 0.1)
  factor (payload, floor, temperature) that neither the allocator nor the robot knows
- combined: μ = 1.15, σ ≈ 0.144

A robot is eligible iff **P(battery left after the mission < 5 %) ≤ ε** (`risk_epsilon` 0.01).
With a normal approximation that is

```
battery − (mission + travel(dock_allowance)) × (μ + z·σ) ≥ safety_floor      z = Φ⁻¹(1 − ε) ≈ 2.33
                                         multiplier μ + zσ ≈ 1.485
```

Because the margin is *proportional* to the mission, short missions need less spare battery
than under the old rule and long missions need more. Example: a 10 % mission — old rule needs
30 %, risk rule needs (10 + 3) × 1.485 + 5 ≈ 24 %; a 50 % mission — old rule needs 70 %,
risk rule ≈ 84 %. ε is a dial: smaller ε = more cautious.

**Docking allowance.** Testing showed robots coming back with little spare charge could die
*at the charger*, weaving past parked robots. The risk rule therefore budgets
`dock_allowance` (100 units) of manoeuvring; the old 20 % reserve had been absorbing this by accident.

**Idle top-up.** A stricter gate means a robot at, say, 50 % may never be
offered anything, yet it is above the 35 % return threshold. So an idle robot away from a charger
for 2 s below 80 % goes to charge (opportunity charging). (A robot reaching its charger at exactly 0 % now charges
instead of being marked DEAD.)

### Two different margins — why?

- **Allocator gate (risk rule, ε = 1 %)** uses a *statistical* estimate. It is a margin against the
  allocator not knowing each robot's true consumption.
- **Robot safety floor (5 %)** uses the robot's *own* drain. It is the last line of
  defence.

This is why you see handoffs: the allocator is optimistic, the robot is precise.

---

## 5b. Task kinds — robots are identical, tasks are not (`core/tasks.py`)

**Design choice.** Robots are **type-agnostic**: any robot can do any task. That matches most
warehouse fleets, which run identical drive units in a zone (Amazon drive units, Geek+, AutoStore,
MiR/OTTO fleets; an Omron fleet-manager patent says warehouse systems "tend to use a fleet of
homogeneous mobile robots"), and it matches the multi-agent pickup-and-delivery papers. Robot
*types* would add a second constraint (capability) that blurs the battery story: a refusal
could then mean "no energy" or "no capability". Robots still differ in what matters here: battery,
hidden drain, position, and when they will next be free. Sources: `docs/REFERENCES.md`.

What differs is the **task**:

| Kind | Where | Work time | Work energy | Share | Why it is different |
|---|---|---|---|---|---|
| Pick | one shelf point | 3 s | 1.5–3 % | 40 % | quick, frequent |
| Transport | pickup → drop-off (≥150 apart) | 2 s load + 2 s unload | 2–4 % + loaded travel | 35 % | two places; carrying costs ×1.35 |
| Inventory scan | one point | 8 s | 2–4 % | 15 % | ties a robot up for long, little energy per second |
| Restock | one point | 15 s | 6–10 % | 10 % | longest and most expensive |

- `loaded_drain` 1.35 comes from the MiR250 datasheet: 13 h at max payload vs 17.5 h empty on
  the same battery ≈ 1.35× average power. Restock : pick ≈ 5 : 1 (published Kiva-model ratio 6 : 1).
- Tasks appear where that work happens (§5c). Live generation is 0.65 tasks
  per simulated second — about 85 % of the warehouse fleet's measured capacity, so robots are
  rarely idle and the backlog stays bounded (it was 0.5 before the chargers moved closer to the work).
- **Transport energy:** `mission = travel(robot→pickup) + work + 1.35·travel(pickup→drop) +
  travel(drop→nearest charger)`. The risk gate covers the whole thing, so a long loaded trip
  automatically needs a bigger margin.

---

## 5c. The warehouse floor (`core/layout.py`)

The floor is a structured warehouse. It
follows the standard flow *receiving → put-away → storage → picking → packing → shipping* in a
**U shape** (all docks on one wall), the shape guides recommend for small sites
(sources in `REFERENCES.md`, "Warehouse layout").

```
 y=0                 [ Back chargers: 8 bays ]                      back cross-aisle
 y=120  | ↓ |#| ↑ |#| ↓ |#| ↑ |#| ↓ |#| ↑ |#| ↓ |#| ↑ |#| ↓ |   RESERVE STORAGE (8 rack rows)
 y=240         c       c       c   ...   (8 chargers at the rack ends)   middle cross-aisle
 y=340  | ↓ |#| ↑ |#| ↓ |#| ↑ |#| ↓ |#| ↑ |#| ↓ |#| ↑ |#| ↓ |   FORWARD PICK (8 rack rows)
 y=440         c       c       c   ...   (8 chargers at the rack ends)   front cross-aisle
 y=525  [ Receiving ]      [ Packing ]       [ Shipping ]           docks (south wall)
```

- **Racks** (`#`) are 30 wide, **aisles** 80 wide (three robot widths: a robot can pass one
  working at a rack face). Racks are **solid**: the local planner never moves a robot deeper into
  one (`Warehouse.penetration`).
- **One-way aisles**, alternating south/north (as in Kiva-style robot warehouses; a robot may reverse up to 60 units). The first
  version had two-way aisles: robots met head-on at the aisle ends, crawled, and two ran out of
  battery in a doorway, which then blocked a third. One-way aisles removed that (no deaths).
- **Routes.** The floor is a ladder of open areas (cross-aisles, aisles). A route is a polyline
  through the aisle ends, with an approach point 20 units outside each end so robots enter
  straight. `Warehouse.route(a, b)` tries every aisle in both overall directions (no graph search,
  ~15 µs), so **every distance in the energy model, bids and ETAs is a route length**
  (`EnergyModel.dist`). Robots recompute their route each step, so being pushed aside never
  leaves them on a stale path, and they skip waypoints they are already past.
- **Chargers where the work is** (24 bays): 8 along the back wall, 8 at the rack ends under the
  reserve block (middle cross-aisle, widened to 100) and 8 at the rack ends under the forward-pick
  block, next to the docks (front cross-aisle 85 tall). Rack-end bays sit between aisle mouths,
  so they never block an aisle. Every bay faces a cross-aisle (none can be walled in). The first
  version had all 24 along the back wall, ~500 units from the docks: robots spent ~17 % of their
  time driving to chargers. Measured alternatives (5 seeds × 600 s): a hub of 16 bays in the
  middle cross-aisle gridlocked robots in the aisle leading to it; chargers only at the front were
  worse under saturation; middle + front + back cut charger driving to ~5 % and gave +13 % jobs
  at saturation (430 vs 380) with zero deaths.
- **Choosing a bay — one robot per charger.** A returning robot takes the nearest free bay (by
  route) that its battery can reach and keeps it while it stays free. Only if none is in reach does
  it wait 32 units short of a taken one; the robot there gives way once it is charged. It docks only
  exactly in an empty bay.
- **Blocked aisles (failsafe).** A dead robot closes its aisle until it is picked up: routes go round it,
  no task is handed out in it, robots already inside drive out (reversing if they must) and robots
  heading into it give their task back. A robot whose program crashes is treated the same, where it was
  last seen. And for anything else, a robot that gets no closer to its target for 25 s treats the way
  ahead as blocked for a minute and goes another way. Checked live with one dead and one crashed robot:
  no other robot entered either aisle and 94 jobs finished in that minute.
- **Idle robots park.** A robot with nothing to do drives to a free bay instead of standing where
  its last task ended, and can still be given work on the way. Before, two idle robots in a one-way
  aisle could block it for good: tasks were carried in, abandoned and re-auctioned endlessly.
- **Where tasks appear** (`Warehouse.random_task`): pick and restock at a forward-pick shelf face;
  scan at a reserve (60 %) or forward shelf; transport is put-away *receiving → shelf* (50 %),
  order *forward shelf → packing* (25 %) or dispatch *packing → shipping* (25 %). Hand-placed
  points are moved out of racks to the nearest face (`snap`).
- **Capacity**: about 0.75 tasks/s for 18 robots (430 jobs in 500 s at saturation). At 0.65 tasks/s the backlog stays ~20 and robots are
  idle ~13 % of the time; at 0.5 the fleet is idle ~36 % (it simply runs out of work).

## 6. The robot state machine (`core/robot_model.py`)

**Transport adds one state.** `EXECUTING (to pickup) → WORKING (load) → CARRYING (to drop-off) →
WORKING (unload) → IDLE`. While CARRYING the robot drains ×1.35. If a robot must abort while it
holds a load, it **sets the load down where it is**; the allocator moves the task's pickup point
there and re-auctions it, so the next robot only carries it the rest of the way (progress kept —
the "pickup and delivery with transfers" pattern). Each robot also reports an **ETA** (seconds
until its task is done) and a progress fraction.

```
            assigned             arrived             done
   IDLE ───────────► EXECUTING ───────────► WORKING ───────► IDLE
    ▲  │                 │                     │
    │  │ battery<35%     │ remaining mission    │ remaining mission
    │  ▼                 ▼ unaffordable         ▼ unaffordable
    │ RETURNING ◄────────┴─────────────────────┘     (task released)
    │     │ arrived at charger
    │     ▼
    └─ CHARGING (+5 %/s, rejoins IDLE at ≥ 80 %)

   any state with battery = 0 away from a charger ──► DEAD
```

| State         | What the robot is doing                                                                  | Eligible for tasks? |
| ------------- | ---------------------------------------------------------------------------------------- | ------------------- |
| `IDLE`      | Parked in a charger (charging to 100 %), or driving to a free one to park: never standing in a walkway. Below 35 % (or after 2 s unused below 80 %) it goes to charge. | Yes |
| `EXECUTING` | Driving to its task                                                                      | No                  |
| `WORKING`   | Performing the task (2 s)                                                                | No                  |
| `RETURNING` | Driving to a free charger                                                                | No                  |
| `CHARGING`  | In a charger, gaining battery                                                            | No (until ≥ 80 %)  |
| `DEAD`      | Stranded with an empty battery                                                           | No                  |

**Per-tick abort check** (the "calculates the cost of the next task" requirement):

```
remaining = mission_energy(current position → task → nearest charger)    # while EXECUTING
          = work_left_fraction × work_cost + return(task → charger)     # while WORKING
abort if  battery − remaining × drain_factor < safety_floor (5 %)
```

`drain_factor` is the robot's own real consumption multiplier (1.0 – 1.3,
seeded from its ID, hidden from the allocator).

**Why abort is usually safe:** going straight to a charger normally costs no more than going via
the task, so a robot that aborts when the *via-task* budget runs out can still reach one. One-way
aisles can break this (leaving an aisle may mean going round), which the 5 % floor has to absorb.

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
        if not affordable(robot.battery, need): skip     # risk rule (or legacy 20 % reserve)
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
  view and keeps it that way until the robot's broadcast confirms it, so it isn't double-booked.
- **Nothing waits forever:** a task a robot never shows as its own for ~3 s, or whose robot goes
  silent for 5 s, is auctioned again; a give-back from a robot that no longer owns the task is ignored.

### The retry-loop bug (good story for questions)

First version: a robot refused a task (its own drain made it too expensive) → the
allocator saw it `IDLE` again on the next broadcast → re-offered the *same* task →
refused again… In a harsh-settings simulation this produced **12,000+ handoffs**.

Fix: each task remembers `refused[robot_id] = battery at refusal`. That robot is
skipped for that task until its battery is `retry_gain` (10 %) higher. A regression test
covers it (`test_robot_that_refused_is_not_offered_same_task_again`).

---

## 7b. Collision avoidance and docking bays

Robots are physical bodies of radius **13 units**, so two robots must stay at least
**26 units** (2 × radius) apart. This is implemented *decentrally*: each robot decides
for itself, using only what the others broadcast — the way a real swarm would work.

**Inputs.** Every robot publishes its position **and velocity** (20 Hz moving, 2 Hz standing still, at
once on any change; `core/broadcast.py`) on
`/robot_states` and subscribes to everyone else's. Because messages arrive late
(and faster at high sim speed), each receiver **dead-reckons** a neighbour to "now":
`pos = last_pos + velocity × age × sim_speed` (capped at 3 simulated seconds).

**Local planner (`RobotModel._move`).** Each tick a robot evaluates 25 candidate headings
(every 15° around the straight line to its goal) and picks the cheapest:

| Term | Effect |
|---|---|
| progress toward goal (`−cos θ`) | prefers going straight at the goal |
| crowding penalty (change in closeness to others, within `avoid_radius` 70) | prefers moving away from / not into neighbours |
| turn penalty + right-hand tie-break | smooth paths; head-on pairs both pass on the right |
| heading hysteresis | stops flip-flopping between two headings |
| **hard rule** | a heading that moves closer than the comfort distance (1.3 × 26 = 33.8) to anyone is rejected |

Sidestepping and going *around* a parked robot falls out of this — there is no
separate "go around" logic.

**Special cases handled.**
- *Exact arrival:* a robot drives right onto its task point or charging bay
  (`dock_tol` = 2 units). Only if another robot is already parked on that spot does it settle
  beside it, at the edge (`arrive_tol` = 27 units), so a parked robot can never block a task forever.
  Chargers are the exception: a robot only ever docks exactly in an empty one.
- *Jams:* if the last 12 moves cover a lot of path but little net distance (dithering in a
  pocket between two chargers), the robot **holds still for 4 simulated seconds** and
  retries. A waiting robot costs no energy.
- *Detours cost battery:* moving around others lengthens the path, so the robot-side
  energy check uses `detour_factor` = 1.25 on top of its drain factor.

**What is verified.**
- Headless (exact positions): minimum gap is 26.0 in every 18-robot run; head-on and
  crossing pairs pass without overlap; a task placed on a parked robot is still completed.
- Live ROS 2, 18 robots, positions dead-reckoned to a common instant
  (`scripts/separation_check.py`, 60 s, ~91,000 pair-samples per speed): closest approach
  19.9 units at 3× and 17.5 at 10×, with 5 and 8 pair-samples below 26 (< 1 in 10,000).
  (Measured before the warehouse floor.) Near-contacts happen while robots drive
  exactly into neighbouring docking bays, where clearance is tightest and message latency
  grows with sim speed. Before exact docking (robots stopped at the edge of their bay) it
  was 24.5. Avoidance is good but not a mathematical guarantee over a network.

**Honest limits.** Avoidance is reactive: a robot follows its aisle route, and goes round an aisle
only once it is known to be blocked (a dead or crashed robot) or after 25 s without progress.

---

## 7c. Three extensions on top of the risk gate

**1. Finish-time bids — a nearly-free robot can claim the next task (`queue_ahead`).** Before,
only idle robots could bid, so a task next to a robot finishing in 2 s went to an idle robot
across the map. Now a busy robot may claim **one** next task. Its bid starts from where its
current task ends and adds the time until it is free: `bid = eta·speed + distance(end → task)
+ 5·energy + 10·workload`. The battery check covers the rest of the current task **plus** the new
one. The task shows as *Queued* ("Next for R7"); when the robot finishes it starts straight away.
If the robot aborts its current task, the queued one is released too. This is the idea behind
time-extended allocation (the Open-RMF fleet manager also bids on finish time), limited to one task per robot.

**2. Planned relays for transports that are too long for one robot (`relay_split`).** Under
demanding drain the risk gate marked long cross-map transports *infeasible* — even a full robot
cannot carry them with a 1 % risk. The old fixed rule accepted them and finished them only through
hundreds of unplanned mid-route handoffs. Now the allocator **plans the relay**: it splits the route
into 2–4 equal legs (hand-over points kept out of aisles and chargers), each of which passes the gate
for a full robot. Leg *k+1* stays *Blocked* until leg *k* has delivered the load to the relay point;
the job counts as completed once, when the last leg finishes. Prior art: task relaying with
recharges (Calvo & Capitán, IEEE T-RO 2025). What is ours is planning the relay *from the risk gate*.

**3. Online drain learning (`learn_drain`).** The allocator does not know a robot's drain, so the
gate used the fleet-wide belief (μ 1.15, σ 0.144) for everyone — too cautious for an efficient
robot, too optimistic for a hungry one. Now, after every completed mission, the allocator
computes `ratio = battery used / nominal energy` and updates that robot's belief with a
conjugate Normal–Normal (Bayesian) update: prior = fleet spread, observation noise = per-mission
variation. The gate then uses the robot's own mean and sd. After about 5–8 missions the estimate
is within a few percent of the true value (test: 1.00 → 0.98, 1.15 → 1.13, 1.30 → 1.28). The
robot's true drain is broadcast **for display only** — the allocator never reads it — and the
dashboard shows learned vs true side by side. Closest prior work: Talamali et al. (AAMAS 2025),
auction plus online learning with unknown energy.

---

### Why robots sit idle, and what helped (warehouse floor)

Measured headless (18 robots, 3 seeds × 600 s, 0.5 tasks/s), classifying every robot every 0.5 s:
54 % working, 29 % charging or driving to a charger, **17 % idle**. Most idle time was robots
standing in an aisle with too little battery for *any* waiting task (median 48 % vs 86 % needed by
the cheapest one: the waiting tasks are long put-aways), waiting 10 s before topping up.
**Opportunity charging** (`idle_charge_after` 10 → 2 s) halves idle time (8.5 %) with slightly more
jobs and a smaller backlog, and changes nothing under saturation. Four other ideas were tested and
rejected because throughput dropped: charging to 95 %; letting idle robots bid before busy ones
(idle 5 %, but idle robots were sent across the floor for work a nearby robot would finish sooner);
splitting transports into relay legs at 80 %; reserving the fullest robot at a charger for an
unaffordable task. Lesson: an idle robot is not always lost work. Under saturation robots are idle
only ~1 % of the time; the ceiling was the ~31 % spent charging or driving to chargers, which sat
~500 units from the docks. Moving chargers next to the work (§5c) cut driving to chargers from
~14–17 % to ~5 %: +13 % jobs at saturation, and at 0.5 tasks/s the backlog fell from 33 to 12. With
that capacity the live task rate was raised to 0.65 tasks/s (robots idle ~13 %, backlog ~20).

## 8. ROS interface reference

### Topics

| Topic                | Type                 | Publisher → Subscriber                        | Rate / when                         |
| -------------------- | -------------------- | ---------------------------------------------- | ----------------------------------- |
| `/robot_states`    | `RobotState`       | each robot → allocator                        | 20 Hz moving, 2 Hz still            |
| `/task_assignment` | `TaskAssignment`   | allocator → robots (filtered by `robot_id`) | on assignment                       |
| `/task_completed`  | `TaskCompleted`    | robot → allocator                             | on finish                           |
| `/task_released`   | `TaskReleased`     | robot → allocator                             | on refusal/abort (reason + battery) |
| `/swarm_state`     | `SwarmState`       | allocator → dashboard                         | 5 Hz                                |
| `/swarm_events`    | `SwarmEvent`       | allocator → dashboard                         | on auction/deferral/handoff         |
| `/set_battery`     | `BatteryOverride`  | dashboard → robots                            | on demand (demo/test)               |
| `/robot_pickup`    | `Int32` (robot id) | dashboard → robots                            | a worker collected a dead robot     |
| `/sim_speed`       | `std_msgs/Float64` | dashboard → robots, allocator                 | latched (transient-local)           |

### Services

| Service          | Type                                                                | Purpose                               |
| ---------------- | ------------------------------------------------------------------- | ------------------------------------- |
| `add_task`     | `swarm_interfaces/AddTask` (x, y, priority, work_cost → task_id) | create a task                         |
| `set_auto_gen` | `std_srvs/SetBool`                                                | turn automatic task generation on/off |

### Key messages

- `RobotState`: `id, x, y, battery, state, workload, current_task_id, is_active, vx, vy`
  (velocity lets neighbours dead-reckon for collision avoidance), `carrying, eta, progress,
  task_kind, queued_task_id`, and display-only `true_drain`, `drain_est, drain_n` (learned
  estimate, filled in by the allocator)
- `Task`: `id, x, y, priority, work_cost, est_energy, status, assigned_to, kind, has_drop, dx, dy,
  work_time, handoffs, relocated, root, leg, legs` — status ∈ Pending, Queued, Assigned, Blocked
  (relay leg), Infeasible
- `TaskAssignment`: `robot_id, task_id, x, y, priority, work_cost, kind, has_drop, dx, dy, work_time`
- `TaskReleased`: `robot_id, task_id, reason, battery, set_down, x, y`
  — `reason` ∈ `insufficient_battery`, `low_battery`, `battery_depleted`, `busy`; `set_down` =
  the robot left its load at (x, y)
- `SwarmState`: robots[], tasks[], fleet_size, active_tasks, completed_count (jobs),
  handoff_count, relay_count, avg_battery, auto_gen, sim_speed — published at 10 Hz
- `AddTask.srv`: `x, y, priority, work_cost, kind, has_drop, dx, dy → task_id, success, message`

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
    │   │   ├── config.py          #    SwarmConfig dataclass (all tunables)
    │   │   ├── tasks.py           #    task KINDS; layout.py: the warehouse floor
    │   │   ├── energy.py          #    EnergyModel: travel, mission_energy (+ loaded leg), risk gate, bays
    │   │   ├── robot_model.py     #    RobotModel: states incl. CARRYING, queue one task, abort, free-bay docking
    │   │   └── allocator.py       #    Allocator: auction, finish-time bids, relays, drain learning, retry guard
    │   ├── ros_params.py          #    declares SwarmConfig fields as ROS parameters
    │   ├── robot_node.py          #    wraps RobotModel; sub: assignment, set_battery, sim_speed
    │   ├── allocator_node.py      #    wraps Allocator; services; auto task generation; state publisher
    │   ├── dashboard_node.py      #    HTTP server (stdlib) + ROS subscriptions/clients
    │   └── web/index.html         #    the single-page dashboard
    ├── launch/swarm.launch.py     # starts allocator + dashboard + N robots, parked in the chargers
    └── test/test_core.py          # 49 tests
scripts/smoke_test.py, smoke.sh    # end-to-end handoff check on the live ROS system
scripts/compare_policies.py        # headless ablation with confidence intervals
scripts/risk_calibration.py        # does the risk gate keep its promise?
scripts/separation_check.py        # closest-approach measurement on the live system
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

Served by `dashboard_node`: a plain Python HTTP server inside the ROS node, no web framework.
The design follows researched guidance (sources in `docs/REFERENCES.md`:
Open-RMF rmf-web, InOrbit, WCAG, ISA-101 operator-console practice, Astro/Carbon status systems).

### The one rule: each visual channel means one thing

| What | Encoded by | Values |
|---|---|---|
| Robot **state** | body colour **+ glyph** (never colour alone) | hollow grey = idle · blue ▶ driving · blue ● working · blue ■ carrying · teal ↩ returning · teal ⚡ charging · red ✕ dead |
| Robot **battery** | length of the ring around the robot | neutral ≥ 35 % · amber < 35 % (it will go charge) · red < 20 % (critical) |
| Task **kind** | shape | ● pick · ◆ transport (→ □ drop-off) · ▲ inventory scan · ✚ restock |
| Task **status** | fill | outline = waiting · filled = assigned / claimed next · dashed = relay leg waiting for its load · red ✕ = infeasible |
| Routes | line style | dashed = robot → target · solid arrow = pickup → drop-off · dotted teal = back to a charger (selected robot only) |

Red is reserved for real problems (dead robot, infeasible task, battery < 20 %), so it stands out.

### Header and KPI tiles
Live / stale / disconnected indicator (the map dims when data stops). Five tiles, each with
context: **Robots** (active / total, busy, charging, lost), **Average battery** (+ lowest and a
trend line), **Open tasks** (waiting / claimed next / in progress / infeasible + trend), **Completed**
(jobs — a relayed transport counts once — + rate per minute + trend), **Handoffs** (per 100 jobs
+ planned relays). Simulation speed 1×/3×/5× (3× default) and the auto-tasks toggle sit top-right.

### Map
Crisp on high-DPI screens; labels have a dark halo and are drawn last so robots never hide them.
The warehouse floor plan is drawn underneath: dock zones, racks with shelf lines, one-way chevrons
in every aisle, and the two charging rows. Routes are
drawn along the aisles, as the server computes them. **Zoom** 100–400 % with − / +, pinch,
⌘/Ctrl + scroll or double-click (the % button resets); drag to pan when zoomed in. A plain scroll
still scrolls the page and shows how to zoom. Shapes scale with the zoom, text does not. Robots are
drawn at their real footprint (the outer edge of the battery ring = radius 13). **Smooth motion:** the allocator publishes `/swarm_state`
at 10 Hz with a timestamp; the page polls every 100 ms and draws robots 250 ms in the past,
interpolating between the two snapshots around that moment (snapshot interpolation, as in
networked games). The earlier stutter came from 5 Hz data polled every 300 ms: each poll got one
or two updates, so robots jumped 24 or 48 units. **Click** a robot or task to select it (route,
next task, and the charger it would return to are drawn); hover for a tooltip; **Esc** clears.
"Labels" and "Routes" toggles reduce clutter. The legend uses the same glyphs as the map.

### Selected robot
State, battery (bullet bar with ticks at 35 % and 80 %), position (zone or aisle), current task
(kind, route, progress bar, ETA), the task it has claimed next, mission energy, and **learned drain
vs true hidden drain**. *Force battery %* sets the robot's battery — select a working robot, 8 %,
apply, to demonstrate a give-back (and, for a transport, the load being set down).

### Robots table
Sorted "needs attention first" (dead, below 20 %, below 35 %, returning, charging, busy, idle) or by
ID. Columns: state glyph, state, battery % + bar, task (→ next task), progress, ETA, learned drain
(true), tasks done. Rows update in place (hover and scroll are kept).

### Tasks table
Open work first (infeasible, waiting, next, in progress, relay legs), then priority. Columns: kind,
route (pickup → drop-off, ↻ if a load was set down part-way), status, priority, work time, estimated
mission %, robot, handoffs. Relay legs show "leg 2/3".

### Event log
Newest first, with time and a severity glyph: ● assigned (including "next, after T…") · ◐ waiting
· ▲ handoff (with reason and where a load was set down) · ⇄ relay split · ✕ infeasible. Filter
chips hide a kind; click a line to select its robot.

### Add task
Choose the kind (the hint shows its work time and energy), type coordinates or press **Place on
map** and click (for a transport: pickup, then drop-off). Priority 1–5; work energy blank = the
kind's typical value. A transport without a drop-off is rejected with a message.

### Dashboard HTTP API (useful for scripting)

```
GET  /api/state      snapshot: ts, robots, tasks, stations (chargers), layout, stats, events, history, kinds, limits
POST /api/task       {"kind":"transport","x":300,"y":150,"dx":800,"dy":450,"priority":5}
POST /api/battery    {"robot_id":7,"battery":8}
POST /api/pickup     {"robot_id":7}      (dead robot collected: continues from a free charger)
POST /api/autogen    {"enabled":false}
POST /api/speed      {"speed":10}
```

---

## 11. Simulation speed

`/sim_speed` is a latched `Float64`. Each robot advances **simulated** time as
`dt = 0.1 s × speed` per 0.1 s wall-clock tick, split into ≤ 0.1 s sub-steps so physics
stays accurate. The allocator multiplies the auto-generation probability by the same
factor so the load scales with the speed. Default is 3× (`SIM_SPEED` env /
`sim_speed:=` launch argument); the dashboard offers 1×, 3× and 5×, and 3× is all the demo needs.

---

## 12. Testing — what is proven and how

| Layer | How |
|---|---|
| Unit + headless (no ROS) | `pytest src/battery_swarm/test` — **74 tests**: closed aisles, crashed and stuck robots, message traffic, dead-robot pickup, late give-backs, silent robots, idle robots leave aisles, charger choice and giving way, lost or doubled assignments, splitting a transport no full robot can take; regressions from a code review (route-distance cache at aisle ends, best-case start cost with one-way aisles, zero drain variance, give-back while carrying, relay points never in an aisle or on a charger, zero work time), one robot per charger; warehouse routes never cross a rack and obey one-way aisles, routing around a rack, hand-placed points moved out of racks, tasks spawn in their zones, 18-robot warehouse run with no deaths or rack contact; energy (return trip, loaded leg), task kinds, transport load→carry→unload, set-down and carry-on, robot (refuse, abort, recharge, idle top-up, charging at 0 %), allocator (skip low battery, defer, infeasible, reassign, no refuse/re-offer loop), risk gate (margin grows with mission, ε ordering, ε = 0 legacy), finish-time queueing (near busy robot beats far idle one; both missions budgeted; abort releases the queued task), relays (legs serviceable, unblock in order, count once), drain learning (hungry vs efficient robot learned; gate changes per robot), collision avoidance, 18-robot swarm runs |
| Does the gate keep its promise? | `scripts/risk_calibration.py` |
| Which feature helps how much? | `scripts/compare_policies.py` (ablation, 95 % CIs) |
| End-to-end on real ROS 2 | `scripts/smoke.sh`: force a working robot to 8 %, require it gives the task back and a *different* robot completes it — PASS after every change |
| Separation on real ROS 2 | `scripts/separation_check.py [seconds]` — closest 20.4 units at 3× (contact 26) |

### Does the risk gate keep its promise? (`scripts/risk_calibration.py`)

The gate promises: P(a mission ends below the 5 % floor) ≤ ε. Over every mission robots accepted
(3 seeds × 400 s, saturated load), we count those that ended in a low-battery give-back or a dead
robot — an upper bound on real violations, because robots abort *before* reaching the floor.

| ε | default: bad endings | demanding: bad endings | robot-side refusals (default) |
|---|---|---|---|
| 0.20 | 1.09 % | 3.98 % | 39.9 % |
| 0.10 | 1.25 % | 2.09 % | 23.4 % |
| 0.05 | 1.26 % | 1.71 % | 13.6 % |
| 0.01 | 0.63 % | 1.41 % | 1.6 % |
| 0.001 | 0.18 % | 0.83 % | 0.3 % |

**Reading it.** At the default ε = 1 % the promise holds at default drain (0.63 %) and is slightly
exceeded under demanding drain (1.41 %, 13 of 922 missions). It was 1.8 % / 2.2 % at first. A controlled
test found why: with robots ignoring each other it fell to 0.04 %, and in 85 % of bad endings the
remaining route had jumped in one step (a robot nudged just past its target in a one-way aisle had to
loop round the next one). Letting it reverse up to 60 units (`layout.REVERSE`) removed most of it.

### Which feature helps how much? (`scripts/compare_policies.py`)

5 seeds × 400 simulated s, 18 robots, same tasks/robots/drains/noise for every policy. Two loads:
**saturated** (1.2 tasks/s, more than the fleet can do → measures capacity) and **normal**
(0.5 tasks/s → measures responsiveness). Values are means; "Δ vs fixed" is the paired per-seed
difference ± 95 % CI. Full table: `docs/results/ablation.txt`.

| Load / drain | Policy | Jobs done | Δ vs fixed | Handoffs | p90 service s |
|---|---|---|---|---|---|
| saturated / default | fixed 20 % | 253 | — | 51 | 106 |
| | risk gate | 261 | +8 ± 12 | 3.6 | 103 |
| | + finish-time queueing | **355** | **+102 ± 11** | 12 | 74 |
| | + drain learning (default) | 344 | +91 ± 11 | 10 | 81 |
| | oracle (true drains) | 344 | +90 ± 7 | 9 | 86 |
| | fixed 20 % + same extras | 311 | +58 ± 11 | 321 | 97 |
| | battery-unaware | 94 | −159 ± 12 | 14 | 70 |
| saturated / demanding | fixed 20 % | 226 | — | 186 | 125 |
| | risk gate | **292** | **+66 ± 11** | 2.8 | 87 |
| | + relays + queueing + learning | 264 | +38 ± 19 | 5 | 120 |
| normal / demanding | fixed 20 % | 150 | — | 189 | 33 |
| | risk gate | 149 | −1 ± 5 | 1.2 | 24 |
| | + relays + queueing + learning | 153 | +3 ± 12 | 4 | 73 |

**How to explain it honestly.**
1. **The risk gate's clear effect is on handoffs** (51 → 3.6, 186 → 2.8). Under demanding drain it also
   does 29 % more jobs and loses 0 instead of 0.6 robots per run. At default drain its gain in jobs
   (+8 ± 12) is within noise.
2. **Finish-time queueing is the biggest single gain** (261 → 355 jobs, +36 %).
3. **Drain learning makes no measurable difference**, and neither does telling the allocator the true
   drains (the oracle): knowing each robot's drain is not the bottleneck here.
4. **Planned relays are a trade-off.** They let long transports be served under demanding drain, but
   each leg repeats loading and unloading: 264 jobs against 292 for the gate alone, and a longer tail
   service time at normal load (73 against 24 s).
5. **Battery-unaware allocation** loses 16.0 of 18 robots at default drain, 17.6 under demanding drain.

Do not overclaim: simulation only; numbers depend on the settings; ε is a model probability under
a normal approximation, not a guarantee.

---

## 13. Limitations and honest caveats

- **Simulation, not physics.** Robots are discs that avoid each other and the racks, but there
  are no outer walls as obstacles, wheel dynamics, or Gazebo. Avoidance is reactive and relies on
  broadcast positions, so near-touches of ~1–2 units can still occur at high speed.
- **At default settings handoffs are rare** because the risk gate rarely approves a mission a
  robot later abandons. They appear with the legacy gate (`risk_epsilon=0`), under higher drain,
  or when you force a battery.
- **Greedy auction**, not globally optimal.
- **Risk rule assumptions.** The drain belief is learned per robot but the gate uses a normal
  approximation, and detours and congestion are covered only by fixed allowances
  (`dock_allowance`, robot-side `detour_factor`). At the strictest ε (0.1 %) the measured rate of
  bad endings slightly exceeds ε under demanding drain for that reason.
- **Rare robot losses remain** in demanding runs (about 2 in 10 runs of 18 robots), from the
  reactive planner circling in a crowd — not from the energy estimate.
- **No real charger queue** — warehouse: 24 bays for up to 20 robots, one robot per bay; a robot
  finding its bay taken waits nearby or picks another free bay (no first-come ordering).
- **One queued task per robot**, relays split only into equal straight-line legs, and work
  already done on a scan or restock is not kept when a robot gives it back (loads are).
- **Energy model is linear** in distance; real batteries are non-linear (load, payload, temperature).
- **Allocator is a single point of failure** (centralised auctioneer). A fully
  decentralised version would have robots bid peer-to-peer.
- **No persistence**: restart = fresh state.

### Natural extensions

Charger queues (fewer chargers, pick one by travel + expected wait); shelves and aisles
with a lane graph and A*; non-linear (CC-CV) charging; decentralised bidding; per-robot state
timeline and battery history on the dashboard; replay via `ros2 bag` + Foxglove; task deadlines;
Gazebo/Nav2 integration.

---

## 14. Likely questions and short answers

**Why a probability-based gate instead of a fixed 20 % reserve?**
Uncertainty scales with the mission: a fixed reserve is too cautious for short tasks and
too thin for long ones. The risk rule sizes the margin to the mission and to how unsure the
allocator is about that robot's drain. Measured at saturation: +66 ± 11 jobs and handoffs
186 → 2.8 per run under demanding drain; 51 → 3.6 handoffs at default drain (§12).

**Does the gate really hold its 1 %?**
At default drain yes (0.63 %); under demanding drain slightly not (1.41 %). Say both.

**Why let a busy robot claim its next task?**
A robot finishing in 2 s right next to a new task beats an idle robot across the map. Bidding by
finish time (ETA × speed + distance from where it will be) was the biggest single gain: +36 %
jobs at saturation.

**Does learning each robot's drain help?**
It works — estimates converge within a few percent and match an allocator told the true values —
but it changes neither jobs nor handoffs measurably at these settings. Say that.

**Why do relays reduce throughput?**
Each relay leg repeats loading/unloading, and long transports take capacity that could do several
short jobs. Without relays those transports are never done (marked infeasible); relays trade some
throughput for serving every job.

**Why does a robot refuse a task the allocator already approved?**
The allocator uses a nominal estimate; each robot knows its own true drain. Two-level
checking is cheap and safe.

**What stops two robots taking the same task?**
Only the allocator assigns; it marks the winner busy immediately and tasks have a single
`assigned_to`. Robots ignore assignments not addressed to them.

**What if a robot runs out of battery away from a charger?**
It goes `DEAD`, drops its task (`battery_depleted`), and the task is re-auctioned. A
short pop-up names the robot and where; after collecting it the worker presses **Picked up** in its row, and it
continues from a free charger. Until then its aisle is closed and the others go round it.

**How is this "battery-aware" vs. plain nearest-robot?**
Plain nearest-robot ignores energy; it will happily send a 20 % robot on a 25 % mission.
Here the *return-to-charger* energy is part of eligibility, and the robot re-checks it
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

## 14b. Relation to the reference papers

The seven papers the project builds on, verified, are listed in `docs/REFERENCES.md`.

Our synopsis ("Battery Aware Multi Robot Using ROS 2") cited **Advaith P and Anuj Tiwari,
"Battery-aware hierarchical task allocation in multi-robot systems for intelligent warehouse
control", ICC 2024 (B-HTA)**. We built a working system around the same ideas.

**What the B-HTA paper does.** A central layer clusters robots into zones with k-means and
sends each task to a zone. Inside a zone a decentralised market auction runs: each robot
computes a bid that blends distance and remaining charge (`α·cost − (1−α)·remaining`), the
lowest bid wins, and a robot below a charge threshold is given a charging task. It compares
four approaches (centralised and decentralised, each with and without battery) on the spread
of distance travelled per robot and the number of charging visits. It uses a linear battery
model and point-mass robots, and lists collision-free planning as future work.

**What our synopsis promised.** (1) battery state and discharge rate broadcast over DDS,
(2) an auction whose bid is penalised by distance-to-charger and discharge rate, with a
robot declining if it would breach its safety margin, (3) predictive handoff before the point of
no return, using Nav2.

| Idea | Paper / synopsis | This project |
|---|---|---|
| Battery in the bid | cost blends distance and charge | `distance + 5·energy% + 10·workload` |
| Return trip counted | pod to station in self cost | `mission_energy` includes task to nearest charger |
| Battery model | linear | linear, plus hidden per-robot drain factor |
| Charge when low | charging task under threshold | idle under 35% returns, rejoins at 80% |
| Safety margin | decline if breached | risk gate (P(end < 5 %) ≤ 1 %) to accept, 5% floor to continue |
| Predictive handoff | hand off before no-return | checked every tick; release then re-auction |
| Collision-free motion | future work | implemented (§7b) |

**Where we differ — say these first.**
1. *Bidding is central.* One allocator scores the bids; robots only veto. The synopsis said
   decentralised. Peer-to-peer bidding is listed as future work.
2. *No Nav2.* We use our own heading planner; the decision logic is in `core/` so Nav2 could
   replace the motion layer.
3. *No zones.* A flat auction is enough at 15–20 robots; zoning is for larger fleets.
4. *Discharge rate.* The allocator bids with the nominal drain. Each robot applies its own
   true drain when it decides, so a robot that drains faster refuses or aborts itself.
5. *Distance.* The paper uses Manhattan distance, we use Euclidean.

**What we added beyond the papers.** A hard feasibility gate before assignment; mid-task abort
with a retry guard against refuse/re-offer loops; decentralised collision avoidance and
per-robot docking bays; real ROS 2 nodes, a live dashboard and an end-to-end test.

---

## 15. Glossary

**Auction** — allocation by collecting costs ("bids") and choosing the lowest.
**Bid / cost** — the allocator's score for a robot–task pair; lower is better.
**Handoff** — a task given back by one robot and completed by another.
**Reserve** — battery % that must remain after a mission (allocator side, 20 %).
**Safety floor** — minimum battery % a robot lets itself end a mission at (5 %).
**Mission energy** — travel + work + return-to-charger energy.
**Serviceable** — could be done by a full robot from the best charger within the reserve.
**Transient-local QoS** — a topic keeps its last message for subscribers that join later.
**Drain factor** — a robot's real energy use ÷ the nominal estimate.
