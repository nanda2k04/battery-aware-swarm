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
make it, it **gives the task back, drives to a charging base, and the task is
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
                    /robot_states   (RobotState, 20 Hz each)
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
| `reserve`            | 20      | Legacy allocator rule (only when `risk_epsilon` = 0): % that must *remain* after a mission |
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
| `risk_epsilon`       | 0.01    | Allocator: accepted chance that a mission ends below the safety floor (0 = legacy 20 % rule) |
| `drain_noise`        | 0.1     | Per-mission random drain change (std-dev of a ×1.0 factor): payload, floor, temperature |
| `dock_allowance`     | 100     | Map units of manoeuvring the risk rule budgets for getting into a bay at a busy base |
| `idle_charge_after`  | 10      | Seconds idle away from base (below 80 %) before a robot goes to top up |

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

Default (risk) rule — planned need = (22.52 + 100 × 0.03 docking) × 1.485 = **37.9 %**:

- Robot at **90 %**: 90 − 37.9 = 52.1 ≥ 5 → **eligible**.
- Robot at **35 %**: 35 − 37.9 < 5 → **not eligible**, even though it is nearest.

Legacy rule (`risk_epsilon = 0`): 90 − 22.52 = 67.5 ≥ 20 eligible; 35 − 22.52 = 12.5 < 20 not.

Bid for the 90 % robot (workload 0): `360.6 + 22.52 × 5 + 0 × 10 = 473.2`. Lower wins.

### "Serviceable" tasks

A task is **`Infeasible`** if even a *full* robot starting at the best base couldn't do
it while keeping the reserve (e.g., a work cost of 95 %). It is marked and left alone
rather than retried forever.

### The risk-based gate (chance-constrained eligibility) — the default

**Problem with a fixed 20 % reserve.** It gives every mission the same margin, but the
uncertainty is not the same: if the drain estimate is 10 % off, that is 0.3 % of battery on
a 100-unit trip and 3 % on a 1000-unit trip. So the fixed reserve is too cautious for short
tasks near a base (it turns away robots that could safely do them) and can be too thin for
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
*at the base*, weaving past robots parked in other bays. The risk rule therefore budgets
`dock_allowance` (100 units) of manoeuvring; the old 20 % reserve had been absorbing this by accident.

**Idle top-up.** A stricter gate means a robot at, say, 50 % far from base may never be
offered anything, yet it is above the 35 % return threshold. So an idle robot away from base
for 10 s below 80 % goes to charge. (A robot reaching its charger at exactly 0 % now charges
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
- Generated task points stay ≥ 130 units from every base centre (outside the charging pads), so
  work never happens among parked, charging robots. Live generation is 0.5 tasks per simulated
  second — about two-thirds of the fleet's measured capacity, so the backlog stays bounded.
- **Transport energy:** `mission = travel(robot→pickup) + work + 1.35·travel(pickup→drop) +
  travel(drop→nearest base)`. The risk gate covers the whole thing, so a long loaded trip
  automatically needs a bigger margin.

---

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
    │     │ arrived at base
    │     ▼
    └─ CHARGING (+5 %/s, rejoins IDLE at ≥ 80 %)

   any state with battery = 0 away from a base ──► DEAD
```

| State         | What the robot is doing                                                                  | Eligible for tasks? |
| ------------- | ---------------------------------------------------------------------------------------- | ------------------- |
| `IDLE`      | Waiting. At a base it keeps charging to 100 %. Away from base, below 35 % it heads home (or after 10 s unused below 80 %). | Yes |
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
  view immediately, so it isn't double-booked before the robot's next 20 Hz broadcast.

### The retry-loop bug (good story for questions)

First version: a robot refused a task (its own drain made it too expensive) → the
allocator saw it `IDLE` again on the next broadcast → re-offered the *same* task →
refused again… In a harsh-settings simulation this produced **12,000+ handoffs**.

Fix: each task remembers `refused[robot_id] = battery at refusal`. That robot is
skipped for that task until its battery is `retry_gain` (10 %) higher. A regression test
covers it (`test_robot_that_refused_is_not_offered_same_task_again`).

### Liveness: lost messages and crashed robots

Two holes found in a later review (November 2026), both reproduced headless first:

- **Lost assignment.** The allocator marks a task `Assigned` when it publishes it. If the
  message never arrives, the robot keeps broadcasting `IDLE`, and the task used to stay
  `Assigned` forever. Now, if the robot hasn't reported the task as current or next for
  `assign_timeout` (2 s), it is re-auctioned.
- **Crashed robot process.** The allocator kept the robot's last state forever, and an idle
  stale robot kept *winning* new tasks. Now a robot silent for `robot_timeout` (3 s) is
  dropped and its tasks re-auctioned; it rejoins on its next report.

Both use wall-clock time (reports arrive at a wall-clock rate) and live in
`Allocator.check_liveness`, called every tick by `allocator_node`. Verified live: `kill -9`
of a working robot → "R2 stopped reporting: Restock T34 → re-auction" → R18 took it; 60 s
of normal running raised no false re-auctions. A lost assignment also sets the retry guard for that robot, so a robot that
never accepts can't win and lose the same task forever, and a late give-back from a dropped
robot is ignored if the task already belongs to another robot. Caveat: a dropped robot that was
only paused (not dead) may still finish a task that was meanwhile re-auctioned (there is no
cancel message), so it can be done twice; it is counted once.

---

## 7b. Collision avoidance and docking bays

Robots are physical bodies of radius **13 units**, so two robots must stay at least
**26 units** (2 × radius) apart. This is implemented *decentrally*: each robot decides
for itself, using only what the others broadcast — the way a real swarm would work.

**Inputs.** Every robot publishes its position **and velocity** at 20 Hz on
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
  A robot that is idle and close to its own bay steps into the bay before charging.
- *Jams:* if the last 12 moves cover a lot of path but little net distance (dithering in a
  pocket between two chargers), the robot **holds still for 4 simulated seconds** and
  retries. A waiting robot costs no energy.
- *Detours cost battery:* moving around others lengthens the path, so the robot-side
  energy check uses `detour_factor` = 1.25 on top of its drain factor.

**Docking at a free bay (the inner-bay trap).** Each base has 20 bays on a sunflower spiral,
34 units apart. Passing *between* two parked robots needs 2 × 26 = 52 units, so once robots charge
in the outer bays, the inner bays are walled in. Originally each robot docked at its own fixed
bay; a robot whose bay was inside held, then circled the pad until its battery ran out (traced
in demanding runs: 10 deaths in 10 runs). Now a returning robot docks at the **nearest free bay**
(re-picked every 1 s and whenever it gets stuck) — like real fleets, where any free charger
will do. Deaths in the same runs dropped from 10 to 2. Regression test:
`test_robot_whose_inner_bay_is_walled_in_docks_at_a_free_bay`.

**Docking bays (`core/energy.py: bay_point`).** Previously every robot returned to the
exact base centre, so they stacked. Now each robot has its **own bay** at its nearest base,
placed on a sunflower (golden-angle) spiral: `r = 24·√(id − 0.5)`, `angle = id·137.5°`.
Bays are ≥ 34 units apart, so 18–20 robots can all charge at once. The allocator and the
robot both cost the return trip **to the robot's own bay**, and robots start parked in their bays.
The dashboard draws each base as a dashed pad with a small ring for every bay; select a robot
and its own bay is highlighted.

**What is verified.**
- Headless (exact positions): minimum gap is 26.0 in every 18-robot run; head-on and
  crossing pairs pass without overlap; a task placed on a parked robot is still completed.
- Live ROS 2, 18 robots, positions dead-reckoned to a common instant
  (`scripts/separation_check.py`, 60 s, ~91,000 pair-samples per speed): closest approach
  19.9 units at 3× and 17.5 at 10×, with 5 and 8 pair-samples below 26 (< 1 in 10,000).
  The closest pairs were robots of the same base: near-contacts happen while robots drive
  exactly into neighbouring docking bays, where clearance is tightest and message latency
  grows with sim speed. Before exact docking (robots stopped at the edge of their bay) it
  was 24.5. Avoidance is good but not a mathematical guarantee over a network.

**Honest limits.** Avoidance is reactive (no global path planning), so a blocked robot
waits rather than reroutes; there are no static obstacles/walls; and a parked robot
never yields to a passing one.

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
into 2–4 equal legs (relay points pushed out of the charging pads), each of which passes the gate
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

## 7d. Conformal gate, limited chargers, drift (the paper extensions)

**Conformal risk gate (`risk_method` 1).** The Gaussian gate assumes the drain multiplier is
normal with a known spread. The conformal gate assumes nothing about its shape. After every
completed mission the allocator stores a *residual*: observed drain ratio divided by what it
expected for that robot *before* learning from this mission (so each residual is out-of-sample).
It keeps a fleet-wide window of these. The margin is then `robot mean x q`, where q is the
ceil((n+1)(1-eps))-th smallest residual -- the split-conformal quantile. With n >= 1/eps - 1
samples this bounds the chance a mission's drain exceeds the margin by eps on average, for any
residual distribution. Too few samples: it falls back to the Gaussian rule. Method 2 fits a
Gaussian to the same residuals (the fair baseline).

*Why it matters*: rare heavy missions (`drain_spike_prob` 5 %, x1.5) make the drain heavy-tailed.
At eps 1 % the Gaussian gate's real violation rate becomes 1.24 % (spiky) and 3.22 % (spiky +
demanding); the fitted Gaussian 0.67 % / 1.71 %; conformal 0.12 % / 0.62 % (exact per-admission
probabilities, `docs/results/calibration_conformal.txt`). In the saturated ablation the full
system with conformal completes 387 jobs vs 374 with the Gaussian gate, with 1.5 vs 5.9 handoffs
and p90 service 53 vs 64 s (`docs/results/ablation_conformal.txt`). Under demanding drain at
normal load it is more cautious and completes fewer jobs -- a trade-off to report. It is also the
best saturated policy with limited chargers (360.8 vs 343.5 jobs) and under drift (386.5 vs 374.8,
0.9 vs 5.7 handoffs), and in a short Gazebo comparison (42.5 vs 36.5 jobs over 2 runs each).

*Limited-charger results*: with 6 chargers for 18 robots, robots lost per saturated run fell from
about 5.6 to about 0.5 after three queue fixes found by tracing deaths: a low robot used to cross the
map to a far free charger and die (now it only goes if it can reach it), a robot kept a stale "go park"
spot through a task (a task now cancels it), and waiting robots stood among the chargers so free ones
looked taken (nobody waits inside the charger zone now). The charger-aware gate term gives a small,
non-significant gain (343.5 vs 337.4 jobs). Forgetting (`drain_forget`) did not help under drift: it
chased short swings of the fleet-wide factor and raised handoffs (26 vs 5.7).

**Limited chargers (`bays_per_base` K, `idle_drain`).** Only the K innermost bays per base
charge. A returning robot takes the nearest free charger at any base, or queues on the pad rim
and pays standby drain while it waits. A charged idle robot leaves the charger for a rim spot so
others can charge. The allocator's *charger-aware gate* adds the standby energy of the expected
queue at the base a mission ends next to: (robots charging or heading there - K + 1) x one charge
slot (35 -> 80 % at the charge rate) x idle_drain.

**Drift and correlated drain.** `drain_aging` makes each robot's battery hungrier every mission;
`drain_common_amp/period` adds a fleet-wide factor that rises and falls over time (a hot spell
hits every robot at once). `drain_forget` adds a little variance to each robot's belief before
every update, so the learner keeps following a drifting drain instead of freezing on its past.

## 7e. Gazebo + Nav2 mode

`ros2 launch battery_swarm swarm_gazebo.launch.py robots:=6 gui:=true` runs the same allocator,
robot brains and dashboard in a Gazebo Harmonic warehouse (25 x 15 m, shelf rows with 1.4 m
aisles, three charging pads). Each robot is a cylinder with a GPU lidar and its **own full Nav2
stack** (NavFn planner, Regulated Pure Pursuit controller, behaviours, BT navigator); one map
server is shared. The only difference from the kinematic mode is how a robot *moves*:
`RobotModel._move()` just requests a goal (`nav_goal`), `robot_node` sends it to Nav2 as
NavigateToPose, the real pose comes back from Gazebo (`sync_pose`, which also charges battery for
the distance actually driven), and arrival is Nav2's success (`nav_succeeded`). Nav2's
`distance_remaining` feeds the abort check, so a robot heading around a shelf budgets the real
path. Unreachable goals: a returning robot blocks that bay and picks another; a task point that
fails three times is given back as `unreachable`. Everything runs on Gazebo's clock. 6 robots run
at a real-time factor of about 1.0 on a 24-thread, 16 GB laptop. `scripts/gazebo_experiment.py`
compares gate methods there (headless).

## 8. ROS interface reference

### Topics

| Topic                | Type                 | Publisher → Subscriber                        | Rate / when                         |
| -------------------- | -------------------- | ---------------------------------------------- | ----------------------------------- |
| `/robot_states`    | `RobotState`       | each robot → allocator                        | 20 Hz                               |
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
- `SwarmState`: robots[], tasks[], bases[], fleet_size, active_tasks, completed_count (jobs),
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
    │   │   ├── config.py          #    SwarmConfig dataclass + default base positions
    │   │   ├── tasks.py           #    task KINDS and random_task()
    │   │   ├── energy.py          #    EnergyModel: travel, mission_energy (+ loaded leg), risk gate, bays
    │   │   ├── robot_model.py     #    RobotModel: states incl. CARRYING, queue one task, abort, free-bay docking
    │   │   └── allocator.py       #    Allocator: auction, finish-time bids, relays, drain learning, retry guard
    │   ├── ros_params.py          #    declares SwarmConfig fields as ROS parameters
    │   ├── robot_node.py          #    wraps RobotModel; sub: assignment, set_battery, sim_speed
    │   ├── allocator_node.py      #    wraps Allocator; services; auto task generation; state publisher
    │   ├── dashboard_node.py      #    HTTP server (stdlib) + ROS subscriptions/clients
    │   └── web/index.html         #    the single-page dashboard
    ├── launch/swarm.launch.py     # starts allocator + dashboard + N robots, spread around the bases
    └── test/test_core.py          # 89 tests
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
Base pads show their 20 charging bays. **Smooth motion:** the allocator publishes `/swarm_state`
at 10 Hz with a timestamp; the page polls every 100 ms and draws robots 250 ms in the past,
interpolating between the two snapshots around that moment (snapshot interpolation, as in
networked games). The earlier stutter came from 5 Hz data polled every 300 ms: each poll got one
or two updates, so robots jumped 24 or 48 units. **Click** a robot or task to select it (route,
next task, and the charger it would return to are drawn); hover for a tooltip; **Esc** clears.
"Labels" and "Routes" toggles reduce clutter. The legend uses the same glyphs as the map.

### Selected robot
State, battery (bullet bar with ticks at 35 % and 80 %), position and nearest base, current task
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
GET  /api/state      snapshot: ts, robots, tasks, bases (+bays), stats, events, history, kinds, limits
POST /api/task       {"kind":"transport","x":300,"y":150,"dx":800,"dy":450,"priority":5}
POST /api/battery    {"robot_id":7,"battery":8}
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
| Unit + headless (no ROS) | `pytest src/battery_swarm/test` — **89 tests**: energy (return trip, loaded leg), task kinds, transport load→carry→unload, set-down and carry-on, robot (refuse, abort, recharge, idle top-up, charging at 0 %), allocator (skip low battery, defer, infeasible, reassign, no refuse/re-offer loop), risk gate (margin grows with mission, ε ordering, ε = 0 legacy), finish-time queueing (near busy robot beats far idle one; both missions budgeted; abort releases the queued task), relays (legs serviceable, unblock in order, count once, relay points off the pads), drain learning (hungry vs efficient robot learned; gate changes per robot), free-bay docking (walled-in inner bay), collision avoidance, liveness (lost assignment re-auctioned after a grace period; silent robot dropped and its task re-auctioned; it rejoins when it reports again; a late give-back from a dropped robot is ignored), conformal gate (quantile, fallback, window size), spiky/aging/fleet-wide drain, forgetting, limited chargers (queue, standby drain, vacate when charged, charger-aware gate), warehouse layout (tasks and relays clear of shelves), Nav2-driven motion (goal requests, real-path energy, unreachable goals, path-length abort), Gazebo run files, launch overrides, state file, task pruning, 18-robot swarm runs |
| Does the gate keep its promise? | `scripts/risk_calibration.py` |
| Which feature helps how much? | `scripts/compare_policies.py` (ablation, 95 % CIs) |
| End-to-end on real ROS 2 | `scripts/smoke.sh`: force a working robot to 8 %, require it gives the task back and a *different* robot completes it — PASS after every change |
| Separation on real ROS 2 | `scripts/separation_check.py [seconds]` — closest 20.4 units at 3× (contact 26) |

### Does the risk gate keep its promise? (`scripts/risk_calibration.py`)

The gate promises: P(a mission ends below the 5 % floor) ≤ ε. Over every mission robots accepted
(5 seeds × 400 s, saturated load), we count those that ended in a low-battery give-back or a dead
robot — an upper bound on real violations, because robots abort *before* reaching the floor.

| ε | default: bad endings | demanding: bad endings | robot-side refusals (default) |
|---|---|---|---|
| 0.20 | 1.07 % | 2.36 % | 25.9 % |
| 0.10 | 1.23 % | 1.08 % | 14.5 % |
| 0.05 | 0.92 % | 1.18 % | 7.1 % |
| 0.01 | 0.50 % | 0.26 % | 0.45 % |
| 0.001 | 0.25 % | 0.00 % | 0.05 % |

**Reading it.** From ε = 0.05 down, the measured rate stays near or below ε; at loose ε it sits
around 1–2 % (the robot-side abort is the backstop that keeps it there). The refusals column is
the interesting one: a loose gate approves missions the robot then refuses (the plan-vs-execution
gap); at ε ≤ 0.01 the allocator and the robots agree almost always.

### Which feature helps how much? (`scripts/compare_policies.py`)

10 seeds × 400 simulated s, 18 robots, same tasks/robots/drains/noise for every policy. Two loads:
**saturated** (1.2 tasks/s, more than the fleet can do → measures capacity) and **normal**
(0.5 tasks/s like the live system → measures responsiveness). Values are means; "Δ vs fixed" is
the paired per-seed difference ± 95 % CI. Full table: `docs/results/ablation.txt`.

| Load / drain | Policy | Jobs done | Δ vs fixed | Handoffs | p90 service s |
|---|---|---|---|---|---|
| saturated / default | fixed 20 % | 294 | — | 22 | 75 |
| | risk gate | 304 | +10 ± 5 | 3 | 72 |
| | + finish-time queueing | **375** | **+81 ± 4** | 9 | 62 |
| | + drain learning (default) | 374 | +80 ± 6 | 6 | 64 |
| | oracle (true drains) | 368 | +74 ± 7 | 5 | 67 |
| | fixed 20 % + same extras | 340 | +46 ± 5 | 198 | 79 |
| saturated / demanding | fixed 20 % | 263 | — | 211 | 93 |
| | risk gate | **284** | **+21 ± 8** | 0.6 | 65 |
| | + relays + queueing + learning | 252 | −12 ± 10 | 2 | 115 |
| normal / demanding | fixed 20 % | 165 | — | 237 | 26 |
| | risk gate | 141 | −25 ± 3 | 0 | 17 |
| | + relays + queueing + learning | 158 | −7 ± 4 | 1.4 | 71 |

**How to explain it honestly.**
1. **The risk gate is the core result.** It almost eliminates handoffs (22 → 3, 211 → 0.6), never
   loses more robots than the fixed rule, and at saturation adds +3.5 % (default) and +8 %
   (demanding) completed jobs with shorter tail service times.
2. **Finish-time queueing is the biggest single gain** (+27 % at saturation): a nearly-free robot
   next to a task beats calling an idle robot from across the map.
3. **Drain learning works but buys little throughput.** It matches an allocator told the true
   drains (the oracle), and cuts handoffs about a third, but throughput is the same — at these
   settings, knowing each robot's drain exactly isn't the bottleneck.
4. **Planned relays are a trade-off.** Without them the gate marks long transports under demanding
   drain *infeasible* (they are simply never done — e.g. 39 of them in one run). Relays get every
   job done, but each leg repeats the load/unload handling, so fewer total jobs fit in the time. The
   fixed rule completes slightly more jobs under demanding drain at normal load, but only through
   ~240 handoffs per run: robots run nearly flat, drop the load part-way, and another robot carries
   on. That works in a simulation; in a real warehouse each of those is a robot stopped in an aisle
   at 5 % battery.
5. **Battery-unaware allocation** loses 10 of 18 robots at default drain and all 18 under
   demanding drain.

Do not overclaim: simulation only; numbers depend on the settings; ε is a model probability under
a normal approximation, not a guarantee.

---

## 13. Limitations and honest caveats

- **Simulation, not physics.** Robots are discs that avoid each other, but there are no
  walls/obstacles, wheel dynamics, or Gazebo. Avoidance is reactive and relies on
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
- **Chargers are unlimited by default** — 20 bays per base. With `bays_per_base` > 0 robots
  queue for a charger (see §7d); the queue estimate in the gate is a simple slot count, not a
  queueing model.
- **One queued task per robot**, relays split only into equal straight-line legs, and work
  already done on a scan or restock is not kept when a robot gives it back (loads are).
- **Energy model is linear** in distance; real batteries are non-linear (load, payload, temperature).
- **Allocator is a single point of failure** (centralised auctioneer). A fully
  decentralised version would have robots bid peer-to-peer.
- **Persistence is optional** (`state_file`): tasks and learned drains survive an allocator
  restart; without it a restart is a fresh state.
- **Conformal coverage is marginal**, over the fleet, not per robot; residuals come only from
  completed missions (aborted ones are censored), and the gate itself shapes which missions are
  admitted, so the exchangeability the guarantee assumes holds only approximately.
- **Gazebo mode**: about 6 robots on 16 GB (one Nav2 stack each), cylinder robots driven by
  velocity commands, energy from our linear model on the real driven path (not Gazebo's battery
  plugin); native Jazzy only (the Docker image is Humble without Nav2).

### Natural extensions

Non-linear (CC-CV) charging and a Peukert battery; decentralised bidding (CBBA) with allocator
failover; a censoring-aware conformal update; a queueing model for the charger term; per-robot
state timeline on the dashboard; replay via `ros2 bag` + Foxglove; task deadlines; real hardware.

---

## 14. Likely questions and short answers

**Why a probability-based gate instead of a fixed 20 % reserve?**
Uncertainty scales with the mission: a fixed reserve is too cautious for short tasks and
too thin for long ones. The risk rule sizes the margin to the mission and to how unsure the
allocator is about that robot's drain. Measured at saturation: +21 ± 8 jobs and handoffs
211 → 0.6 per run under demanding drain; +10 ± 5 jobs and 22 → 3 at default drain (§12).

**Why let a busy robot claim its next task?**
A robot finishing in 2 s right next to a new task beats an idle robot across the map. Bidding by
finish time (ETA × speed + distance from where it will be) was the biggest single gain: +27 %
jobs at saturation.

**Does learning each robot's drain help?**
It works — estimates converge within a few percent and match an allocator told the true values —
and cuts handoffs by about a third, but it doesn't raise throughput at these settings. Say that.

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

## 14b. Relation to the reference papers

The ten papers the project builds on, verified, are listed in `docs/REFERENCES.md`.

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
| Return trip counted | pod to station in self cost | `mission_energy` includes task to own bay |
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
**Mission energy** — travel + work + return-to-base energy.
**Serviceable** — could be done by a full robot from the best base within the reserve.
**Transient-local QoS** — a topic keeps its last message for subscribers that join later.
**Drain factor** — a robot's real energy use ÷ the nominal estimate.
