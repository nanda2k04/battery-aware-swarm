# Task kinds for the battery-aware swarm: research notes

Date: 2026-11-27. Scope: check the design "homogeneous, type-agnostic robots + distinct task
KINDS (Pick, Transport, Inventory scan, Restock)" against industry practice and the MRTA
literature, and pick defensible parameter values. Sources are listed at the end; inline tags
like [S3] point to them. Where a value is my own engineering estimate rather than a published
number, it says so.

Current in-progress code (checked while writing these notes): `core/tasks.py` already defines
Pick 3 s / 1.5–3 %, Transport 4 s / 2–4 % (two-point, min 150 units apart), Scan 8 s / 2–4 %,
Restock 12 s / 6–10 %, mix 40/35/15/10, and `SwarmConfig.loaded_drain = 1.3`. A robot that gives
back a transport while loaded sets the load down where it is (`RobotModel._release`). The notes
below check those choices.

---

## TL;DR verdict

* **Type-agnostic robots hold up.** Real goods-to-person and AMR fleets are homogeneous
  *within a workflow*: Amazon's Hercules drive units, Geek+ P-series, AutoStore grid robots,
  identical MiR/OTTO units under one fleet manager. Mixed fleets exist (Amazon runs more than a
  dozen robot types; LocusOne runs Origin/Vector/Max together), but each type does a different
  job in a different zone, and allocation among them is mostly a capability filter.
  An Omron AMR fleet-manager patent says existing warehouse systems "tend to use a fleet of
  homogeneous mobile robots, all having the same set of functions, capabilities and constraints" [S10].
  The classic warehouse MRTA/MAPD papers (Kiva-style RMFS, Ma et al. MAPD) also assume identical agents.
  This project is about *battery*, and heterogeneity would add a second axis that blurs
  the result (was the task refused because of energy or capability?). Keep robots identical
  and put the variety in the tasks. The fleet already has hidden per-robot drain factors
  (1.0–1.3×), and that is the heterogeneity that matters for the energy story.
* **Task kinds with different duration and energy are well supported.** The best citable
  anchor is Roy et al.'s Kiva-type RMFS model: pick at station 15 s, replenish a pod 90 s
  (6×), store/retrieve a pod 5 s each, robot 3 m/s, and an 80 % pick / 20 % replenishment mix,
  with one *pooled* fleet serving both [S1].
* **Loaded multiplier: 1.3–1.4 is justified; I recommend 1.35.** The MiR250 datasheet gives
  13 h active operation at max payload (250 kg) against 17 h 30 min with no payload, on a
  1.63 kWh battery [S5]. That is 125 W vs 93 W average, a **1.35×** whole-robot power ratio, with
  the payload 2.6× the robot's own 97 kg mass. Meißner & Massalski measured AGVs and confirm that
  translation, rotation and lifting energy all rise with payload [S6]. 1.3 (current) is fine as a
  "typical, not maximum, load" value.
* **Abandoned transport:** drop where you are and re-auction the remainder as a new
  transport from that point. This is a pickup-and-delivery-with-transfers (PDP-T) move
  [S12, S13], the same idea as relays/fragmentation in long-endurance MRTA [S14]. It is
  realistic, and it is the cleanest fit for the existing give-back + re-auction pipeline.
* **Time-extended bidding:** do it only as a one-slot lookahead with a finish-time bid,
  battery-checked against the *predicted* battery at the moment the robot becomes free. This is
  Open-RMF's model: cost = F − I, battery as a constraint, charging inserted when needed [S7, S8, S9].

---

## 1. Homogeneous vs heterogeneous fleets

### What real fleets look like

| System | Robot | Fleet makeup | Notes |
|---|---|---|---|
| Amazon (Kiva lineage) | Hercules / Titan drive units, Proteus AMR, Sequoia | **Many types overall** (more than 520k drive units and "more than a dozen other types" of robotic systems [S15]) but **one type per job/zone**: Hercules carries pods to pickers, Titan (2× lift) carries bulky pods, Proteus moves carts | Hercules lifts up to 1,250 lb [S15]. Within a pod-moving floor, every drive unit is interchangeable |
| Geek+ | P800 shelf-to-person | Homogeneous per site | Spec: 600 kg max payload; 4 s minimum lift; P-series "10 min charge for 1.5–2 h work", charge:discharge 1:6–1:8 [S16] |
| AutoStore | R5 / R5 Pro grid robots | Homogeneous grid fleet, any robot fetches any bin to any port | R5: ≥ 4 h charging/day, opportunity-charges "whenever they see an opportunity" [S17] |
| Locus | Origin (picking), Vector (600 lb), Max (3,000 lb) | **Mixed fleet** under LocusOne orchestration [S18] | Types split by payload class. Origin 14 h / 50 min charge; Max 8–10 h / ~90 min [S18] |
| MiR | MiR250 | Usually homogeneous per fleet | Data used for the loaded multiplier [S5] |
| OTTO (Rockwell) | OTTO 100 / 1500 | Usually homogeneous per fleet | OTTO 100: 150 kg, 6 h (90→10 %), 18 min charge; OTTO 1500: 1,900 kg, 10 h, 60 min [S19] |

### What warehouse MRTA papers assume

* **Gerkey & Matarić taxonomy** [S2]: this project is ST-SR (single-task robots, single-robot
  tasks), close to IA (instantaneous assignment) with a re-auction loop. The taxonomy does not
  need heterogeneity. Heterogeneity enters through the utility of robot *r* doing task *t*.
* **MAPD (Ma, Li, Kumar, Koenig, AAMAS 2017)** [S3]: identical agents. A task is just a pickup
  vertex and a delivery vertex, with no dwell times. The experiments use a simulated Kiva-like
  warehouse.
* **RMFS queueing (Roy, Nigam, Adan, de Koster, Resing)** [S1]: one robot class that can be
  *pooled* across order picking and replenishment, or split into dedicated fleets. This is the
  closest published analogue of "identical robots, different task kinds". Their finding: pooling
  cuts order-picking throughput time (abstract: "up to one-third") but can raise replenishment
  time up to 3×, because replenishment has a much longer service time (90 s vs 15 s). This is
  *exactly* the kind of mixed-duration interaction our kinds introduce, so the design has
  precedent.
* **Heterogeneous work** (Oliveira et al. smart-warehouse HMRTA [S20]; Wilde & Alonso-Mora fleet
  design [S21]; Calvo & Capitán T-RO 2025 [S14]; Notomista et al. energy-aware heterogeneous
  allocation) models heterogeneity when *some robots cannot do some tasks*, e.g. sensors, lift
  capacity, UAV vs UGV. Wilde & Alonso-Mora drop the assumption "that any type of robot is able
  to fulfil any task" on purpose. That is a fleet-*design* question, not ours.

### When heterogeneity is worth modelling

Model it only if one of these holds:
1. Some tasks are **infeasible** for some robots (payload class, lift height, a sensor such as an RFID reader or arm).
2. The research question is **fleet composition** (how many of each type to buy).
3. Robots differ systematically in **speed/energy**, and you want the allocator to learn that.
   The project already covers this through hidden per-robot drain factors and the chance-constrained gate.

None of these is the project's story. Adding robot types would mean a capability filter before
the auction and a second reason for "deferred"/"infeasible". That muddies the energy narrative
and the `compare_policies.py` comparison. **Verdict: keep type-agnostic.** For the write-up:
"robots are identical, like goods-to-person drive units; tasks differ in duration, work energy
and whether the robot travels loaded" (cite [S1], [S10]). If ever needed, a cheap optional
extension is a `capable_kinds` set per robot used only as a pre-filter in `Allocator.plan()`.
Do not build it now.

---

## 2. Task types: durations, energy, load effect

### Published or vendor numbers

| Quantity | Value | Source |
|---|---|---|
| Pick at G2P station | 15 s per pick (deterministic, model parameter) | Roy et al. [S1] |
| Replenish a pod | 90 s (6× a pick) | Roy et al. [S1] |
| Store / retrieve pod (lift/lower) | 5 s each | Roy et al. [S1] |
| Robot speed | 3 m/s (model); real AMRs 1.5–2 m/s (MiR250 2.0 m/s at max payload [S5]; OTTO 2.0 m/s [S19]) | |
| Task mix | 80 % pick / 20 % replenishment | Roy et al. [S1] |
| Robotic each-picking | ~500–2,400 picks/h industry range; ~600 picks/h typical vendor claim (≈ 6 s/pick); mobile manipulators ~70–80 picks/h | MMH / Honeywell / trade press [S22] |
| Inventory scanning | Drone: 200–400 pallet positions/h incl. recharge (Corvus), ~300/h (Gather AI); manual 40–60 locations/h; ground scanner up to 10,000 locations/h (Dexory, vendor) | [S23] |
| Geek+ P800 | 4 s min lift; 10 min charge ≈ 1.5–2 h work | [S16] |

### Load-dependent energy

* **MiR250 datasheet (2023-06-28)** [S5]: active operation 13 h at max payload vs 17 h 30 min
  with no payload, both 100→0 % at 22 °C; battery 1.63 kWh; robot 97 kg; max payload 250 kg.
  → average power 1.63 kWh / 13 h ≈ **125 W loaded** vs 1.63 / 17.5 ≈ **93 W empty** → **1.35×**.
  This is whole-robot average power, including computers, sensors and stops, which do not scale
  with load. The traction-only factor is therefore *higher* than 1.35. Our model applies the
  multiplier to travel energy only, so 1.35–1.5 is the defensible range for a heavy load.
* **Meißner & Massalski 2020** (Int J Adv Manuf Technol 110:481–498, open access) [S6]:
  measured AGV power split into translation, rotation and lift/lower. Energy for all three rises
  with payload. Earlier models often treated it as linear and ignored acceleration and handling.
  Their headline: an AGV is most efficient (energy per unit transported) at max payload and top
  speed. That is efficiency per kg moved; per metre the loaded robot still uses more.
* An energy-aware AMR fleet auction paper (arXiv 2603.21545) [S24] models per-segment energy
  with mass + payload + rolling friction + motor efficiency, and treats *loaded and unloaded legs
  separately*. That is the same structure as our `carry_energy` × `loaded_drain`.
* Physics sanity check: rolling resistance ∝ total mass, so drive power scales roughly with
  (m_robot + m_payload)/m_robot for the traction share only. For a MiR250 at max payload that is
  3.6× on traction, diluted to 1.35× overall by the constant hotel load. Our robots carry totes
  or shelves, not max payload all the time, so **1.3–1.4** is a sensible single value.

### Mapping to the simulation (calibrate ratios, not absolutes)

The sim compresses energy on purpose: 0.03 %/unit at 40 units/s is a **1.2 %/s** driving drain,
so a full battery is about 83 s of driving, against 13–17 h for a real AMR. Absolute seconds and
percent cannot be copied from industry. Keep the **ratios**:

* work time vs a typical leg: a random leg on the 1000×600 map is about 300–400 units ≈ 8–10 s.
  In the Roy layout, a 15 s pick against ~30–60 s of travel gives a ratio of 0.25–0.5. **Pick 3 s → ratio ≈ 0.35. OK.**
* Restock vs pick: published 6:1 (90 s vs 15 s). **Restock 12 s = 4:1.** Acceptable for a live demo.
  Use **15 s (5:1)** if you want to be closer to [S1] without tying robots up too long.
* Transport load + unload: 5 s + 5 s in [S1], against a 15 s pick, so handling ≈ 0.67 of a pick.
  Real cart-docking AMRs take longer to latch. **4 s (2 + 2) is fine.**
* Scan: one "scan task" = an aisle segment. Drone rate ≈ 9–18 s per pallet position. **8 s OK.**
  It should have the *lowest* work energy per second (sensors, slow creep, no lifting).
* Work energy per second of work (my estimate, not published): stationary power of a small AMR
  is roughly 30–50 % of its driving power (hotel load: compute, LiDAR, radios). The MMU energy
  review notes that non-motor loads are a large share for small robots [S25]. With 1.2 %/s
  driving, the baseline is about **0.4–0.6 %/s**, plus an actuator term for lifting or manipulation:

| Kind | Proposed time | Proposed energy | Implied %/s | Verdict |
|---|---|---|---|---|
| Pick | 3 s | 1.5–3 % | 0.5–1.0 | OK (lift/arm on top of hotel load) |
| Transport (load+unload) | 4 s | 2–4 % | 0.5–1.0 | OK; the travel penalty is in `loaded_drain` |
| Scan | 8 s | 2–4 % | 0.25–0.5 | OK: lowest rate, as it should be |
| Restock | 12 s | 6–10 % | 0.5–0.83 | OK: highest total, so it is the "big mission" that tests the gate |

  Optional refinement: derive work energy as `rate_kind × work_time × N(1, drain_noise)` instead of
  an independent uniform range, so duration and energy stay consistent. Not required.

* **Mix 40 / 35 / 15 / 10:** reasonable. Replenishment at 10 % is below Roy's 20 %, but Restock
  here also stands for maintenance, and a lower share keeps long missions from dominating.
  Cycle-count scanning really is a background activity, so 15 % is fine.
* **Loaded multiplier:** recommend **1.35** (MiR250-derived). Keep 1.3 if you prefer
  "typical load". Do not exceed ~1.5 without a source.
* **Loaded speed:** keep the same speed. MiR250 is rated 2.0 m/s *at max payload*; Geek+ lists
  similar loaded/unloaded speeds. No need for a speed penalty.

---

## 3. Modelling pickup-and-delivery tasks and abandonment

### How the literature models them

* **MAPD** [S3]: a task τj = (pickup sj, delivery gj), released online ("tasks can enter the
  system at any time"). No dwell: execution starts on reaching sj and ends at gj. Token Passing
  assigns each free agent the task with the **smallest h-value from its location to the pickup**.
  That is exactly our "distance to task" bid term. Experiments add tasks at a fixed **task
  frequency** (0.2–10 tasks per timestep), sampled from task endpoints. The metric is **service
  time** (average time from a task being added until it is finished), plus makespan and runtime.
  Agents need parking endpoints (the "well-formed" condition), the analogue of our bays.
* **MAPD with deadlines**: Wu et al. SoCS 2021 (MAPD-TD, offline, maximise on-time tasks) [S26];
  Makino & Ito IROS 2024 (online MAPD-D, deadline-aware token passing) [S27].
* **Open-RMF delivery** = pickup phase + drop-off phase. Tasks are composed of phases, and the
  planner adds internal phases such as charging automatically [S7, S8].
* **Pickup-and-delivery with transfers (PDP-T)** [S12, S13]: requests may change vehicle at a
  transfer point, and Coltin's thesis shows transfers can lower schedule cost, deployed on CoBots
  with autonomous hand-offs. Recent relay work uses "drop now, pick up later" asynchronous
  hand-offs [S28]. Calvo & Capitán (T-RO 2025) allow **recharge + task fragmentation + relay** for
  battery-limited heterogeneous teams [S14]. An electric-harvesting MRTA paper extracts the
  *remaining* tasks after charging events and re-assigns them [S29], which is our re-auction pattern.

### Options when a loaded transport is abandoned

| Option | Energy | Realism | Fit with our pipeline |
|---|---|---|---|
| **A. Drop at current position, re-auction "current pos → same drop-off"** (current impl) | Best: no wasted travel; the remaining carry is shorter for the next robot | PDP-T transfer / asynchronous relay [S12, S28]. In real aisles you would drop at a *designated buffer* to avoid blocking; our open map has no aisles | Direct: release event carries `at`, allocator rewrites pickup |
| B. Return the load to the original pickup | Worst: extra loaded travel exactly when battery is low | Only if the item must go back to storage | Poor: makes the robot *less* likely to survive |
| C. Carry the load to the charging base, hand over there | Medium: base is on the way, but the base becomes cluttered | Hand-off at a hub is how relay schemes work | Possible variant: pickup := base bay. Congestion risk at bases (our known death cause) |
| D. Finish delivery anyway if the floor allows | n/a | Unsafe under our rule | Contradicts the safety floor |

**Recommendation: A**, with three small guards:
1. Before the pickup (EXECUTING) a give-back is a plain re-auction; nothing moved.
2. Keep the dropped point **outside base pads and bays**. If the robot is within the bay radius
   of a base, nudge the drop point out, or charging robots will park on it.
3. The re-auctioned transport keeps its **original id, priority and creation time** (so service
   time stays honest) and records `progress` (fraction of carry done) for the dashboard and
   metrics. The retry guard still applies to the robot that dropped it.

For one-point kinds (Scan, Restock), the matching idea is **resumable work**: re-auction with
`work_left` instead of the full work. That is realistic for scanning (resume at the next
location), and for restock it is a judgement call. Optional, and cheap if `work_time`/`work_cost`
are already per-task fields.

---

## 4. Time-extended allocation (busy robots bidding)

* **TeSSI** (Nunes & Gini, AAAI 2015) [S4]: a temporal sequential single-item auction. Each robot
  keeps a **Simple Temporal Network** of its committed tasks and, for a new task, tries every
  insertion position that keeps the STN consistent with the task's time window. Its bid is the
  resulting **makespan** (TeSSIduo: a weighted mix of makespan and travel distance). The lowest
  bid wins. (The insertion details are from my knowledge of the paper; the abstract and survey
  pages confirm the STN, makespan and TeSSIduo parts.)
* **Open-RMF** [S7, S8, S9]: the dispatcher sends a BidNotice; each fleet adapter adds the new task
  to *all* currently queued tasks and solves for an assignment that finishes everything soonest
  relative to the requested start times. Maintainer definition: **cost = F − I** (F = expected
  finish, I = earliest allowed start). **Battery is a constraint, not a cost**: the state of charge
  must stay above a threshold, and `ChargeBattery` tasks are **injected** where predicted drain
  would cross `recharge_threshold`. Proposals carry `prev_cost`, `new_cost`, `finish_time`.
  Evaluators: `QuickestFinishEvaluator`, `LeastFleetCostEvaluator`, and the default
  `LeastFleetDiffCostEvaluator` (marginal cost) [S9].

**ETA formula for this project** (simple, one-slot lookahead):

```
t_free  = remaining time of current task
          = travel(pos -> pickup)/v + work_left + [carry(pickup -> drop)/v]   (0 if idle)
end_pt  = drop or task point of the current task (robot's own pos if idle)
B_free  = battery - remaining_mission_energy(current)            # predicted battery at t_free
ETA(t)  = t_free + dist(end_pt, t.pickup)/v + t.work_time + [dist(t.pickup, t.drop)/v]
gate    : chance-constrained check with B_free instead of battery,
          need = travel(end_pt->t) + work + carry×loaded + travel(t_end -> base)
          if it fails: either skip, or (RMF-style) add charge detour:
          ETA += travel(end_pt->base)/v + (resume_charge - B_at_base)/charge_rate + ...
bid     = ETA (or keep distance + 5·energy + 10·workload but with distance/time measured from end_pt)
```

Design cautions: keep the queue to **one** pending task per robot. Re-check at hand-over time,
because the hidden drain and per-mission noise make B_free uncertain. A refused queued task goes
through the normal give-back path. Measure before and after: tasks/s, mean service time,
handoffs. This changes the allocator's IA (instantaneous) character to TA (time-extended) in
Gerkey–Matarić terms [S2]. Say so in the write-up.

---

## 5. Other high-value, low-effort realism improvements

1. **Metrics** (cheap, makes every comparison stronger). Per task record `created`, `assigned`,
   `started`, `completed`:
   * waiting time = assigned − created
   * service / flow time = completed − created (the MAPD metric [S3])
   * throughput (tasks/s) by kind
   * makespan for a fixed batch (TeSSI's objective [S4])
   * energy per completed task
   * deadhead ratio = empty travel / total travel
   * robot utilisation split: busy / idle / charging
   * handoffs per 100 tasks
   * on-time rate if deadlines exist [S26, S27]

   Report by kind, so the long Restock tasks show up as the ones the gate defers or hands off.
2. **Arrival process.** The current Bernoulli-per-tick generator is already roughly Poisson. Add
   (a) **time-varying rate**: peaks or waves, e.g. alternate rate blocks the way the DRL order-picking
   study runs 2-hour blocks at different arrival rates [S30], or wave releases as in RMFS
   scheduling [S31]; (b) a **fixed batch** mode (N tasks at t=0) for makespan comparisons. This also
   stresses charging: peaks force the gate to choose between throughput and safety.
3. **Deadlines / time windows.** `due = created + slack × nominal_duration` (slack ~2–4), with
   priority derived from slack. Report the on-time %. It turns "deferred" into a measurable cost,
   and it is how MAPD-TD/MAPD-D and TeSSI frame the problem.
4. **Spatial structure (cheap version).** Draw Pick/Restock points from a "storage" region and
   Transport drop-offs near "stations" on one map edge (G2P style). There is no need for aisles.
   It produces realistic congestion near stations and longer loaded legs.
5. **Charger occupancy / queue.** This is already a stated limitation. It is the known source of
   the remaining deaths (congestion at bases). AutoStore's R5 Pro story (fewer chargers per robot)
   [S17] shows the charger ratio matters in practice. Only add it if time allows.

---

## Recommended parameter set (summary)

| Kind | work_time (s) | work energy (%) | weight | Two-point | Justification |
|---|---|---|---|---|---|
| Pick | 3 | 1.5–3.0 | 0.40 | no | ≈ 15 s pick scaled to sim; pick/travel ratio ≈ Roy et al. [S1] |
| Transport | 4 (2 load + 2 unload) | 2.0–4.0 | 0.35 | yes, ≥ 150 units | 5 s store + 5 s retrieve [S1]; loaded travel × loaded_drain |
| Inventory scan | 8 | 2.0–4.0 | 0.15 | no | drone/AMR scan rates [S23]; lowest %/s |
| Restock | 12 (or 15) | 6.0–10.0 | 0.10 | no | replenish 6× pick [S1]; heaviest mission, exercises the gate |
| `loaded_drain` | **1.35** (1.3 acceptable) | | | | MiR250 13 h vs 17.5 h [S5]; payload raises translation/lift energy [S6] |

Everything above is consistent with the current `core/tasks.py`. The only suggested changes:
`loaded_drain` 1.3 → 1.35 (optional), Restock 12 → 15 s (optional), and keeping a load dropped
on give-back outside base bays.

---

## Sources

* [S1] Roy, Nigam, Adan, de Koster, Resing, "Mobile Fulfillment Systems: Model and Design Insights", Transportation Science manuscript TS-2014-0083 (preprint) — parameter table (tpick 15 s, treplenish 90 s, tstore/tretrieval 5 s, vr 3 m/s, pr 0.8) and pooled vs dedicated robots. https://iadan.win.tue.nl/report-kiva.pdf (A later published version appeared as "Robot-storage zone assignment strategies in mobile fulfillment systems", Transportation Research Part E, 2019; verify the citation before using it in the paper.)
* [S2] Gerkey & Matarić, "A formal analysis and taxonomy of task allocation in multi-robot systems", IJRR 2004. https://cse-robotics.engr.tamu.edu/dshell/cs689/papers/gerkey04formal.pdf ; Korsah et al. extension: https://www.scribd.com/document/599483070/Korsah-IJRR-Taxonomy
* [S3] Ma, Li, Kumar, Koenig, "Lifelong Multi-Agent Path Finding for Online Pickup and Delivery Tasks", AAMAS 2017. https://arxiv.org/abs/1705.10868 ; https://www2.cs.sfu.ca/~hangma/pub/aamas17.pdf
* [S4] Nunes & Gini, "Multi-Robot Auctions for Allocation of Tasks with Temporal Constraints" (TeSSI), AAAI 2015. https://ojs.aaai.org/index.php/AAAI/article/view/9440 ; Nunes et al. 2017 survey/TePSSI: https://www-users.cse.umn.edu/~gini/publications/papers/Nunes2017ar.pdf
* [S5] MiR250 Specifications (Mobile Industrial Robots, 2023-06-28). https://www.hartfiel.com/wp-content/uploads/2024/04/MiR250-Specs.pdf
* [S6] Meißner & Massalski, "Modeling the electrical power and energy consumption of automated guided vehicles to improve the energy efficiency of production systems", Int J Adv Manuf Technol 110 (2020) 481–498. https://doi.org/10.1007/s00170-020-05796-8 ; open access: http://hdl.handle.net/2003/40161
* [S7] Programming Multiple Robots with ROS 2 — "Tasks in RMF". https://osrf.github.io/ros2multirobotbook/task.html
* [S8] Open-RMF Discourse: "Task Cost Estimation (#540)" (cost = F − I; battery as constraint) https://discourse.openrobotics.org/t/task-cost-estimation-540/44655 ; "How to use recharge_threshold? (#304)" https://discourse.openrobotics.org/t/how-to-use-recharge-threshold-304/44836 ; rmf_task README https://github.com/open-rmf/rmf_task ; ChargeBattery API https://openrmf.readthedocs.io/projects/rmf-task/en/latest/api/classrmf__task_1_1requests_1_1ChargeBattery.html
* [S9] rmf_ros2 bidding headers (Proposal: prev_cost, new_cost, finish_time; default LeastFleetDiffCostEvaluator). https://github.com/open-rmf/rmf_ros2/blob/main/rmf_task_ros2/include/rmf_task_ros2/bidding/Auctioneer.hpp ; https://github.com/open-rmf/rmf_ros2/blob/main/rmf_task_ros2/include/rmf_task_ros2/bidding/Response.hpp
* [S10] US 10,089,586 B2, "Job management system for a fleet of autonomous mobile robots" (Omron). https://patents.google.com/patent/US10089586B2/en
* [S12] Coltin, "Multi-agent Pickup and Delivery Planning with Transfers", PhD thesis, CMU 2014. https://www.ri.cmu.edu/publications/multi-agent-pickup-and-delivery-planning-with-transfers
* [S13] PDP with transfers / transshipment: Lyu & Yu, EJOR 305 (2023) https://ideas.repec.org/a/eee/ejores/v305y2023i1p260-270.html ; arXiv PDP-T: https://arxiv.org/abs/1803.03907
* [S14] Calvo & Capitán, "Heterogeneous Multi-robot Task Allocation for Long-Endurance Missions in Dynamic Scenarios", IEEE T-RO 2025. https://arxiv.org/abs/2411.02062
* [S15] Amazon, "Amazon robotics robots in fulfillment centers". https://aboutamazon.com/news/operations/amazon-robotics-robots-fulfillment-center ; IEEE Spectrum: https://spectrum.ieee.org/amazon-warehouse-robots
* [S16] Geek+ P-series pages/PDF. https://www.geekplus.com/technology-detail-page/p-series ; https://www.geekplus.com/hubfs/P-series-2.pdf
* [S17] AutoStore robot FAQ / R5 Pro. https://www.autostoresystem.com/faq/robots ; https://www.autostoresystem.com/insights/the-r5-pro-and-r5-pro-robots-made-for-a-larger-landscape
* [S18] Locus Robotics: LocusOne mixed fleet https://www.therobotreport.com/locus-robotics-introduces-locusone-multi-bot-warehouse-management/ ; Vector https://locusrobotics.com/products/locus-vector/
* [S19] OTTO Motors: https://ottomotors.com/100/ ; https://ottomotors.com/1500/
* [S20] Oliveira et al., "Efficient Task Allocation in Smart Warehouses with Multi-delivery Stations and Heterogeneous Robots". https://arxiv.org/abs/2203.00119
* [S21] Wilde & Alonso-Mora, "Designing Heterogeneous Robot Fleets for Task Allocation and Sequencing". https://arxiv.org/abs/2312.07234
* [S22] MMH, "Robotic Piece Picking Hits Tipping Point". https://www.mmh.com/article/robotic_piece_picking_hits_tipping_point/equipment_report ; Honeywell order-picking robotics https://automation.honeywell.com/us/en/products/warehouse-automation/solutions-by-technology/robotics/order-picking-technology
* [S23] IEEE Spectrum on Corvus drones https://spectrum.ieee.org/drone-warehouse-corvus-robotics ; NFI / Gather AI https://www.automatedwarehouseonline.com/nfi-drone-deployment-takes-flight-gather-ai/ ; Dexory https://www.dexory.com/inventory-drones-alternative (vendor figures)
* [S24] "Auction-Based Task Allocation with Energy-Conscientious Trajectory Optimization for AMR Fleets". https://arxiv.org/abs/2603.21545
* [S25] "A Review on Energy Efficiency in Autonomous Mobile Robots" (Robotic Intelligence and Automation, 2023). https://e-space.mmu.ac.uk/633612
* [S26] Wu et al., "Multi-Agent Pickup and Delivery with Task Deadlines", SoCS 2021. https://ojs.aaai.org/index.php/SOCS/article/view/18585
* [S27] Makino & Ito, "Online Multi-Agent Pickup and Delivery with Task Deadlines", IROS 2024. https://arxiv.org/abs/2403.12377
* [S28] Relay-based energy-efficient multi-robot pickup and delivery (VCST-RCP). https://arxiv.org/abs/2509.14127
* [S29] Multi-objective task allocation for electric harvesting robots (charging-based route reconstruction). https://arxiv.org/abs/2509.11025
* [S30] "Deep Reinforcement Learning for Dynamic Order Picking in Warehouse Operations". https://arxiv.org/abs/2408.01656
* [S31] SOAR: real-time order allocation and robot scheduling in RMFS (wave releases). https://arxiv.org/abs/2605.03842 ; RAWSim-O RMFS simulation https://arxiv.org/abs/1801.06703

Caveats: vendor throughput figures (picks/h, scans/h, runtimes) are marketing claims. The MiR
ratio is whole-robot average power over a duty cycle, not a controlled traction measurement. The
work-energy-per-second split (hotel ≈ 30–50 % of driving power) is my engineering estimate, not
a published value. I could not find a source for "Advaith & Tiwari, B-HTA, ICC 2024" online. It
is cited in the repo's STUDY_GUIDE and should be verified there, not from these notes.
