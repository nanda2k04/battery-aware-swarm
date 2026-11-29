# Completeness check, gaps in related work, and future work

Written 2026-11-29. It has three parts:

- **Part A** checks whether this repo does what its own docs promise.
- **Part B** lists the limitations and future work in the papers we build on, and whether this project addresses each one.
- **Part C** draws Part B together into the problems this project can claim to solve, and what to build next.

How each source was read is noted in Part B. See [`RELATED_WORK.md`](RELATED_WORK.md) for full citations.

---

## Part A: Is the project complete?

**Short answer:** the core system is complete and works. The fault tolerance between nodes has
two real holes, and a few supporting pieces are out of date or tied to Docker.

### What was verified on 2026-11-29 (native ROS 2 Jazzy, Ubuntu, no Docker)

| Check | Result |
|---|---|
| `colcon build` (both packages) | ✅ builds in about 9 s. The project targets Humble; Jazzy works without changes. |
| `pytest src/battery_swarm/test` | ✅ **49 passed**, matching the count in CLAUDE.md. |
| End-to-end handoff (`scripts/smoke_test.py` on a live 18-robot swarm) | ✅ **PASS**. R10 gave back T19 (`low_battery`) and R13 completed it. |
| Dashboard at :8080 | ✅ 18 robots, tasks assigned and completed, `/api/state` responds. |
| Features in docs vs code | ✅ All present: risk gate, finish-time queueing, relays, drain learning, set-down, retry guard, free-bay docking, collision avoidance. |

Not re-run (they take 5–15 min each): `compare_policies.py`, `risk_calibration.py` and
`separation_check.py`. Their stored results in `docs/results/` were not reproduced.

### Missing pieces and holes found

The first two were **confirmed with a short headless script against `core/allocator.py`**.

| # | Gap | Evidence | Impact |
|---|---|---|---|
| A1 | ✅ **Fixed 2026-11-29** (`check_liveness`, 4 regression tests, live check). **A lost assignment orphans the task forever.** `plan()` marks a task `ASSIGNED` as soon as it publishes. If the `/task_assignment` message never reaches the robot, the robot keeps broadcasting `IDLE / task -1`. `update_robot()` never reconciles this, so the task stays `ASSIGNED` and is never re-auctioned. | Script: after 50 allocator ticks the task was still `Assigned` to R1, R1 was idle, and nothing was re-assigned. | Rare on one machine (reliable DDS). Likely on real Wi-Fi robots. This directly undercuts the "no task is lost" story. |
| A2 | ✅ **Fixed 2026-11-29** (robot heartbeat timeout; live `kill -9` test passed). **No liveness check.** If a robot *process* crashes (as opposed to the robot reaching `DEAD`), the allocator keeps its last `RobotView` forever. An idle stale robot keeps **winning new tasks**, and its current task is never released. | Script: a stale view still got the next task. `grep` finds no timeout or last-seen logic in any node. | Same as A1. Fix: a heartbeat timeout plus releasing that robot's tasks. |
| A3 | ◐ **Partly fixed 2026-11-29:** optional `state_file` (tasks + learned drains survive a restart; verified live). Still one central allocator (no failover). **The allocator is a single point of failure with no persistence.** A restarted allocator forgets every task and belief. Robots carry on with tasks it no longer knows, and their completions are ignored. | `Allocator` state lives only in memory. | Already stated as a limitation ("persistence"). Worth pairing with A1/A2. |
| A4 | ✅ **Fixed 2026-11-29:** launch arg `swarm_params` (same values for every node; typos rejected; verified live). **Policy switches can't be set from launch.** `swarm.launch.py` passes only `base_xy`. `risk_epsilon`, `learn_drain`, `queue_ahead`, `relay_split` etc. can only be changed by editing `core/config.py`. CLAUDE.md says both node types **must** receive the same values, but launch gives no way to do that. | `launch/swarm.launch.py` | The ablations exist only headless. You can't show "fixed 20 % vs risk gate" on the live dashboard without editing code. |
| A5 | ✅ **Fixed 2026-11-29:** `ROS_DISTRO=jazzy WS=$PWD scripts/smoke.sh` (PASS natively). **The smoke test only runs in Docker.** `scripts/smoke.sh` hard-codes `/opt/ros/humble` and `/ws/...`. | Ran natively here with a manual wrapper. | Small fix: take the paths from the environment. |
| A6 | ✅ **Fixed 2026-11-29:** `.github/workflows/tests.yml` runs the unit tests on push/PR. **No CI.** There is no `.github/workflows`, so the 49 tests and the smoke test run only by hand. | `ls .github` → missing. | Easy win: a GitHub Action running pytest (2 s, no ROS) plus a Docker smoke job. |
| A7 | ◐ **Partly:** live checks are scripted (`smoke.sh`, `gazebo_experiment.py`) but not automated in CI (needs a ROS/Gazebo runner). **No ROS-level automated tests.** All 49 tests are pure `core/`. Topic wiring, parameter loading and launch are tested only by the manual smoke test. | `test/test_core.py` only. | `launch_testing` could cover A1/A2 once fixed. |
| A8 | ◐ **Partly fixed 2026-11-29:** README/CLAUDE.md/STUDY_GUIDE updated; paper .tex and deck updated but the PDF is not rebuilt (no LaTeX here). **Docs are out of date.** They say "ROS 2 Humble" and "macOS has no native ROS 2 — always use Docker". Native Jazzy works (verified above). The **paper** (`docs/paper/*.tex`/`.pdf`) and the **deck** still cite 7 papers, while `REFERENCES.md` now has 10. | | Update the README/CLAUDE.md run section, rebuild the paper PDF and regenerate the deck. |
| A9 | ✅ **Fixed 2026-11-29:** finished tasks beyond 5000 are pruned (oldest first). **The task table grows without limit.** Completed tasks are never removed from `Allocator.tasks`, and `plan()` scans all of them every 0.2 s. | `core/allocator.py` | Harmless for hours. Matters only for the long or multi-day runs the docs already mark "not verified". |
| A10 | **The allocator is greedy.** Tasks are assigned one at a time by priority, and each takes the cheapest robot. There is no global (Hungarian / joint) assignment. | `plan()` | A design choice, not a bug. Worth naming when compared with optimal-assignment papers. |

**Stated limitations that are already honest in the docs:** no obstacles or aisles, no global
path planning, no Gazebo/Nav2, unlimited chargers, linear battery, central bidding. These remain
true.

---

## Part B: Loopholes and future work in the related work

How each paper was read:

- **[full]:** full text read.
- **[part]:** opening sections read verbatim; later sections read through an automated summary.
- **[abs]:** abstract only.
- **[n/a]:** could not be fetched.

The Advaith & Tiwari ICC 2024 paper (IEEE paywall) and the Yang & Chakraborty IROS 2020 PDF
(link dead) could not be read, so their rows rely on the abstract or on what `STUDY_GUIDE.md` §14b
already records.

Column key:

- **Ours?** ✅ = this project addresses it, ◐ = partly, ✗ = no.

| Paper | Gap: stated by the authors (S) or unstated assumption (U) | Ours? | How / note |
|---|---|---|---|
| **Advaith & Tiwari, ICC 2024** (B-HTA) [n/a, from §14b] | (S) Collision-free planning left as future work | ✅ | Local collision avoidance plus docking bays (`_move`, `_free_bay`) |
| | (U) Linear battery, point-mass robots | ◐ | Still linear, but with hidden per-robot drain, per-mission noise and loaded-travel cost |
| | (U) No mid-task failure handling | ✅ | Abort every tick against the 5 % floor, set-down, re-auction |
| | (U) Simulation only, not on a ROS stack | ◐ | Real ROS 2 nodes. Still simulated robots. |
| **Latif et al., SWARM 2022** [full] | (S) "validate on real swarm robots" | ✗ | Simulation only |
| | (U) Battery model **deterministic and known** | ✅ | Drain is hidden. The allocator learns it (`learn_drain`) and bounds risk (ε). |
| | (U) Fixed, known task set; no arrivals | ✅ | Continuous random arrivals (0.5 tasks/sim-s), four task kinds |
| | (U) No trial count or variance reported | ✅ | 10 seeds, 95 % CIs, paired comparisons (`compare_policies.py`) |
| **Asghar et al., 2022** (risk-aware recharging) [part] | (S) Task routes **given**; no replanning mid-detour | ✅ | Tasks are allocated online. The robot re-checks every tick. |
| | (S) Assumes discharge processes are independent | ✗ | Same assumption (independent per-mission noise) |
| | (U) Offline centralised ILP | ✅ | Online, every 0.2 s |
| | (U) Risk model taken from prior work, not checked | ✅ | **We check calibration empirically** (`risk_calibration.py`: bad-ending rate ≤ ε) |
| **Calvo & Capitán, T-RO 2025** [part] | (S) No partial execution of tasks | ✅ | Set-down keeps progress. Planned relay legs. |
| | (S) Persistent tasks not considered | ✅ | Runs continuously with charge cycles |
| | (S) Small scenarios; exact solvers don't scale | ✅ | Auction runs at 5 Hz for 18 robots |
| | (U) Battery as a deterministic time budget | ✅ | Stochastic drain plus a chance constraint |
| | (U) One station, unlimited simultaneous charging | ✗ | Same: bays are unlimited chargers |
| | (U) Claims a ROS architecture, evaluates in MATLAB | ✅ | Evaluated on live ROS 2 (smoke test, separation check) |
| **Talamali et al., AAMAS 2025** [part] | (S) Assumes straight-line motion | ◐ | Straight-line goals, but with live local avoidance |
| | (S) Wind/environment future work | ✗ | — |
| | (U) Simulator = ground-truth physics (no model mismatch) | ◐ | Hidden drain and noise create mismatch, though we generate both |
| | (U) Fixed abort ratio, not learned | ◐ | Fixed floor (5 %), but the *gate* uses each robot's learned drain |
| | (U) "Decentralised" but one global view of bids | ✗ | Ours is openly central |
| **Li et al., 2026** (energy-aware auction, AMR) [part] | (S) "collision-aware allocation" future work | ◐ | Collisions handled in motion, and `detour_factor` pads the robot-side check. Bids don't model congestion. |
| | (S) Hardware validation future work | ✗ | — |
| | (S) Closed-form bid error about 15.7 % vs full optimisation | ✅ | We don't trust the estimate: a chance constraint plus learning absorb the error |
| | (U) **No charger or charging model in allocation** | ✅ | Return trip to the nearest bay is inside every mission cost. Charge and rejoin cycle. |
| | (U) Deterministic, known friction map | ✅ | Unknown drain, learned online |
| **Yang & Chakraborty, IROS 2020** [abs] | (U) Offline batch assignment; no execution or re-auction loop | ✅ | Online, with abort and re-auction |
| | (U) Consumption distribution assumed known | ✅ | Learned per robot |
| | Their gate is joint (multi-task knapsack); ours is per-mission | ✗ | Ours is simpler. Could adopt theirs for queued tasks. |
| **Goutham & Stockar, 2024** [part] | (S) Only small perturbations that keep the search tree's shape | ✅ | Re-auction from scratch each tick, so no tree to break |
| | (U) Linear energy, full refill, one charger, 2 robots / 25 tasks | ◐ | Linear too. 18 robots, continuous tasks. |
| **meSch, 2024** [part] | (S) Centralised (single point of failure) | ✗ | Same (see A3) |
| | (S) Not robust to new robots | ◐ | New robots join through `/robot_states`, but stale ones never leave (A2) |
| | (U) Same constant worst-case drain for all robots | ✅ | Per-robot hidden drain, learned |
| | (U) Collision avoidance assumed through spacing, not proven | ◐ | Implemented and measured, not proven |
| | Exclusive single charger (they solve the queue) | ✗ | **We don't**: unlimited bays |
| **TRAITS, AAMAS 2026** [part] | (S) Collision avoidance "abstracted away" | ✅ | Implemented |
| | (S) Constant provisioning rates | — | Not applicable |
| | (U) Offline; known battery; no charging | ✅ | Online, charge cycles, uncertain drain |
| | They model **Peukert** (non-linear) | ✗ | We are linear |
| **VCST-RCP, 2025** (relay delivery) [part] | (S) "online task arrivals" future work | ✅ | Online arrivals; relays planned when needed |
| | (S) Relays not synchronised (no co-presence) | ✅ | Leg k+1 stays BLOCKED until leg k delivers |
| | (S) Obstacle-rich environments future work | ✗ | — |
| | (U) Distance stands in for energy; no battery or charging | ✅ | Relays planned **from the battery risk gate** |
| | (U) Static, offline, no failures | ✅ | Unplanned relays via set-down on failure |
| **Notomista et al., 2021** [part] | (S) MIQP doesn't scale | ✅ | Auction |
| | (S) Robots may act on an outdated allocation | ◐ | Same exposure (A1) |
| | (U) Energy = control effort, no battery | ✅ | Battery percent with return-to-charge |
| **Fleet review, 2025** [abs] | Gaps not readable from the abstract | — | Full text needed |

### What the table shows

Across the 11 papers above, the **assumptions that recur** are:

1. Energy use is **known and deterministic** (Latif, Calvo, Li, meSch, Goutham, VCST).
2. Allocation is **offline or batch**, with no re-allocation during execution (Asghar, Calvo, Yang, Goutham, TRAITS, VCST).
3. **No collisions** or collision avoidance assumed (TRAITS, VCST, Li in allocation, Latif via the simulator).
4. Evaluation is **simulation-only, outside ROS** (almost all).
5. The **risk model is never checked** against outcomes (Asghar, Yang).

This project tackles **1, 2, 3 and 5 together**, and partly 4 (real ROS 2, simulated robots).
That combination is the defensible gap.

The points **still open in both the literature and this project** are:

- charger capacity and queues
- non-linear battery and ageing
- correlated drain (e.g. a hot day affects all robots)
- decentralised bidding that survives losing the central node
- hardware validation
- obstacle-rich maps

---

## Part C: Problems this project solves, and what to do next

### Problems this project can claim to solve, with evidence in the repo

1. **Allocating under unknown, varying energy use.** It does not assume a known drain model.
   It bounds the chance of a low-battery mission ending (ε) and **shows the bound holds**
   (`docs/results/calibration.txt`). Most related work assumes known energy or never checks its risk model.
2. **Online allocation with recovery during execution.** Tasks arrive continuously. A robot
   that won't make it gives the task back, sets down its load with progress kept, and the task
   is re-auctioned. A retry guard prevents refuse/re-offer loops.
3. **Learning each robot's energy behaviour without being told.** A per-robot Bayesian drain
   estimate feeds the risk gate and matches an oracle that knows the true drains (374 vs 368 jobs).
4. **Transports too long for any one robot.** Relay legs are planned from the risk gate and
   synchronised by BLOCKED legs. Prior relay planners ignore battery or plan offline.
5. **Seeing it run on a real middleware stack.** Real ROS 2 nodes, local collision avoidance,
   docking bays, and a dashboard an operator can read. Most related work is MATLAB or Python only.

### Future work, by value for effort

**Fix first (small, makes existing claims true):**
1. **A1 + A2:** assignment acknowledgement or timeout, plus a robot heartbeat timeout that releases its tasks. Add regression tests in `test_core.py` (both cases are reproducible headless).
2. **A4:** expose all `SwarmConfig` fields as launch arguments and pass the same values to every node.
3. **A5/A6:** run the smoke test natively, and add GitHub Actions CI.
4. **A8:** update the docs for native Jazzy, and bring the paper and deck to 10 references.

**Research extensions (each fills a gap still open in both the literature and this project):**
5. **Charger capacity:** limited bays per base with queueing in the energy cost (meSch, Zhen et al. IISE 2025). This is the biggest realism gap.
6. **Non-linear battery:** a Peukert or state-of-charge-dependent drain (TRAITS), optionally with ageing (battery-health-aware scheduling, arXiv 2603.22731).
7. **Correlated or drifting drain:** a shared fleet-wide factor, or forgetting in `DrainBelief`, so learning tracks wear and conditions. Re-run the risk calibration under correlation; the independence assumption is shared with Asghar.
8. **Joint chance constraint for queued tasks:** use Yang & Chakraborty's multi-task formulation instead of the per-mission gate.
9. **Decentralised bidding** (CBBA) with allocator failover, which addresses A3 and the meSch/Talamali centralisation critique.
10. **Congestion-aware bids:** add expected detour or crowd density to the bid (Li et al. future work).
11. **Real motion stack:** Nav2 plus Gazebo with warehouse aisles, then a small hardware test (TurtleBot-class robots). Hardware is the gap every paper lists.
12. **Smarter relay points:** Voronoi or Steiner placement (VCST-RCP) instead of equal splits.
