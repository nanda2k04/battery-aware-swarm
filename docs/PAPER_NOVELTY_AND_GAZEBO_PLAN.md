# Novelty, paper feature set and Gazebo plan

Written 2026-11-29. This is a proposal: nothing here is built yet. It builds on
[`RELATED_WORK.md`](RELATED_WORK.md) and [`GAPS_AND_FUTURE_WORK.md`](GAPS_AND_FUTURE_WORK.md).

> **"Not found" is not proof that something doesn't exist.** The novelty claims below are based on
> targeted web searches on 2026-11-29. Before submitting, repeat them on Google Scholar,
> IEEE Xplore and arXiv.

---

## 1. The prior work that matters most

**Open-RMF already does battery-aware allocation, and it runs in Gazebo.**
Its `rmf_task` TaskPlanner allocates tasks while accounting for battery level, and it automatically
inserts recharge tasks when the predicted charge falls below a recharge threshold
([rmf_task](https://github.com/open-rmf/rmf_task), [Discourse: recharge_threshold](https://discourse.openrobotics.org/t/how-to-use-recharge-threshold-304/44836)).
Its drain prediction is a **deterministic model** of battery, mechanical and power systems
([rmf_battery](https://index.ros.org/r/rmf_battery/)).

This shapes the paper in two ways:

- **"Battery-aware allocation in ROS/Gazebo" is not novel on its own.** A reviewer will ask why we
  don't just use Open-RMF.
- **Open-RMF makes the ideal baseline.** It is a widely used, deterministic, threshold-based system.
  Our angle is what it lacks: **uncertainty, risk bounds and learning.**

## 2. Candidate contributions: novelty check

Each row is a contribution we could claim. "Closest prior work" is the nearest match found in searches.

| # | Contribution | Closest prior work | Novelty | Status in repo |
|---|---|---|---|---|
| C1 | **Distribution-free (conformal) risk gate.** Bound P(battery ends below the floor) ≤ ε using conformal prediction on each robot's observed drain residuals, instead of today's normal approximation. The guarantee needs no Gaussian assumption and can be checked empirically. | Conformal prediction is used in robotics for trajectories ([Guarantees via stochastic rollouts, arXiv 2309.10874](https://arxiv.org/pdf/2309.10874)). Energy predictors give point estimates only ([Robotarium power prediction, arXiv 2603.13908](https://arxiv.org/html/2603.13908)). Chance-constrained assignment assumes known distributions (Yang & Chakraborty, IROS 2020). | **High.** No paper found that puts conformal energy intervals into task allocation. | Not built. The Gaussian gate and calibration script exist. |
| C2 | **Online per-robot drain learning feeding the risk gate,** with a calibration check. | Talamali et al. AAMAS 2025 (learned bid policy, no risk bound). A 2025 survey calls for "a transition towards Bayesian and probabilistic reasoning in MRTA". | **Medium-high** as a combination. | ✅ Built (`DrainBelief`) |
| C3 | **Charger-capacity-aware risk gate.** Limited bays per base; expected queue wait enters both the energy check (idle drain while waiting) and the bid. | DRL routing plus charging with queue dynamics ([arXiv 2607.05683](https://arxiv.org/html/2607.05683)); ICBBA-ACO smart charging ([MDPI Machines](https://doi.org/10.3390/machines14080953)); meSch (one exclusive charger). None combine this with a chance constraint. | **Medium.** The queue itself is known; joining it with the risk gate is new. | Not built (bays are unlimited) |
| C4 | **Risk-planned relays.** Split a transport into legs when no single robot passes the risk gate. | Bärtschi et al. TCS 2020 (theory, deterministic energy); VCST-RCP 2025 (distance only, offline). | **Medium.** | ✅ Built |
| C5 | **Drift-aware learning.** A forgetting factor or change detection in `DrainBelief`, so the gate tracks battery ageing and changing loads. | Battery-health-aware scheduling (BTC-X, MTC, [arXiv 2603.22731](https://arxiv.org/pdf/2603.22731)) models degradation but doesn't learn drain online inside a risk gate. | **Medium.** A small addition to C1/C2. | Not built |
| C6 | **Fault-tolerant execution.** Heartbeat, lost-assignment recovery, set-down handoff and re-auction. | Calvo & Capitán (plan repair); Goutham & Stockar (MCTS reallocation). | **Low** as a claim (engineering), but it strengthens the system. | ✅ Built (commit `b51fdb4`) |
| C7 | **Physics-in-the-loop evaluation.** Energy comes from Gazebo's battery model and the paths Nav2 actually drives, which the allocator never sees. That is a real model mismatch for C1/C2 to handle. | Most related work evaluates in MATLAB/Python with the same model generating ground truth (Talamali, Calvo, Asghar, Goutham). | **Strengthens** every claim rather than being a contribution by itself. | Not built |

### The paper this supports (recommended scope)

> **"Calibrated, learning, risk-bounded task allocation for battery-limited robot fleets"**
>
> Robots' energy use is unknown and varies. We learn it online and allocate tasks so that the
> chance of a mission ending below a safety floor is at most ε, without assuming a distribution
> (conformal). The allocator also accounts for limited chargers and plans relays when no single robot
> can safely carry a job. We show the risk bound **holds empirically** in physics simulation
> (Gazebo + Nav2), where energy comes from driven paths the allocator never sees, and compare against
> an Open-RMF-style deterministic threshold planner.

The core is **C1 + C2 + C3, evaluated with C7**. C4, C5 and C6 are supporting features.
This keeps one clear story ("risk you can trust, under model mismatch") instead of ten features.

## 3. Feature list

### Must-have for the paper

1. **C1 conformal gate.** Keep a window of each robot's (actual ÷ predicted) drain ratios. The gate
   uses the conformal (1−ε) quantile instead of μ + zσ, with a fleet-pooled window as a fallback
   until a robot has enough samples. Small change, in `core/energy.py` and `core/allocator.py`.
2. **C3 charger capacity.** Add `bays_per_base` (e.g. 3). A robot waits when the bays are full. The
   expected wait (queue length × mean charge time) adds idle drain to the gate and time to the bid.
   Choose the base by travel plus wait, not just distance.
3. **Baselines in one switchable policy setting:**
   - battery-unaware
   - fixed 20 % reserve
   - **Open-RMF-style:** deterministic drain plus a recharge threshold
   - Gaussian risk gate (current)
   - conformal risk gate (new)

   Launch arguments must pass the same values to all nodes (gap A4).
4. **Gazebo evaluation (C7)** on a small warehouse world. See §4.
5. **Metrics:**
   - risk calibration: bad-ending rate vs ε, the paper's key plot
   - deaths
   - give-backs
   - throughput
   - p90 service time
   - charger wait and utilisation
   - fairness of wear

   Report 95 % CIs over seeds, as `compare_policies.py` already does.
6. **Ablations:**
   - conformal on/off
   - learning on/off
   - charger limit 1 / 3 / ∞
   - drain distributions that are skewed or heavy-tailed, to show the Gaussian gate breaks where conformal holds

### Should-have (strengthens the paper)

7. **C5 drift:** a forgetting factor plus a test with a battery that slowly ages.
8. **Correlated drain:** a shared "hot day" factor; test calibration under correlation (the Asghar et al. assumption).
9. **Congestion term in the bid:** expected detour from crowd density (Li et al. future work).
10. **CI** (GitHub Actions) running pytest, plus a headless smoke test (gap A6).

### Nice-to-have (later or another paper)

11. Decentralised bidding (CBBA) with allocator failover.
12. Non-linear battery (Peukert or state-of-charge-dependent) in the simulator.
13. Real hardware (2–3 TurtleBot-class robots).
14. Voronoi/Steiner relay placement.

**Leave out:** zones/hierarchy, reinforcement-learning allocators, and the LLM angle. Each would
dilute the single story.

## 4. Can it be done in Gazebo? Yes, with care on scale

### What is already on this machine (checked 2026-11-29)

- ROS 2 Jazzy, plus **Gazebo Harmonic (gz-sim 8.15)** through the ROS vendor packages, plus `ros_gz` (bridge and sim).
- The **`LinearBatteryPlugin`** library is present (`libgz-sim8-linearbatteryplugin-system`).
  It models an ideal battery, supports recharging, and can stop draining on command
  ([gz-sim battery docs](https://gazebosim.org/api/sim/8/battery.html)).
- **Nav2 is not installed.** Install it with `sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup`.
- Hardware: 24 threads, 15 GB RAM, RTX 4050. **RAM is the limit:** 18 full Nav2 stacks plus lidar
  simulation is too heavy.

### Recommended architecture (needs your approval: it is an architectural change)

```
 allocator_node, dashboard_node    (unchanged: same topics)
          │ /task_assignment, /robot_states, ...
 ┌────────┴──────────────────────────────────────────┐
 │ robot_node (keeps RobotModel's decision logic:   │
 │ accept/refuse, abort, state machine)              │
 │  motion backend = "kinematic" (today)             │
 │                 | "gazebo" (new): send Nav2 goals,│
 │                   read real pose and battery      │
 └────────┬──────────────────────────────────────────┘
          │ NavigateToPose / odom / battery (ros_gz_bridge)
 Gazebo Harmonic: warehouse world, N diff-drive robots,
 LinearBatteryPlugin per robot, charger pads
```

- **Keep `core/` as the single source of decisions.** Only the *motion and battery source* changes.
  The dashboard and allocator stay as they are.
- **Scale:** start with **6–10 robots**. To keep it light:
  - Use ground-truth localisation (Gazebo pose to `odom`/`map`) instead of AMCL or SLAM, with a static map.
  - Run each robot with Nav2's planner and controller only.
  - Turn lidar off or down to a low rate.

  Keep the 18-robot kinematic sim for large statistical runs. Use Gazebo to show the risk gate's
  calibration survives real motion. Both sets of results go in the paper.
- **Energy ground truth:** use the battery plugin's power-load model, or have the robot node add up
  energy from the motion it actually drove. The allocator still never sees the true model.
- **World:** a simple shelves-and-aisles SDF (aisles are themselves a stated gap: "no obstacles"),
  with three charger pads.

### Effort (rough)

| Step | Work |
|---|---|
| Install Nav2; one robot drives to goals in a warehouse world | 1–2 days |
| Gazebo motion backend in `robot_node`, battery bridge, 1 robot end-to-end with the allocator | 2–3 days |
| Scale to 6–10 robots; tune Nav2 and performance; docking at chargers | 3–5 days |
| C1 conformal gate + C3 charger queue + baselines (all in `core/`, with tests) | 3–4 days |
| Experiments (kinematic: many seeds; Gazebo: fewer, longer runs) and plots | 3–5 days |
| Paper rewrite around the new story | 1 week |

**Main risks:**

- **Nav2 robots blocking each other in narrow aisles.** Mitigations: wider aisles, Nav2 collision
  monitor, or keeping our local avoidance for the last metre.
- **Simulation not running in real time with 10 robots.** Mitigation: use fewer robots, or a
  real-time factor below 1, with sim time used everywhere.

## 5. Suggested order

1. Build **C1 conformal gate + C3 charger capacity + baselines** in the existing kinematic sim.
   This is cheap and testable, and decides whether the story holds before investing in Gazebo.
2. Run calibration under skewed or heavy-tailed drain. **If conformal holds where Gaussian fails,
   that is the paper's key result.**
3. Then build the Gazebo backend (§4) and repeat the main experiments at 6–10 robots.
