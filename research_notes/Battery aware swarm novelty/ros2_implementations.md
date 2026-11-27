# Existing ROS / ROS 2 implementations and open-source code for battery-aware MRTA, fleet management and decentralised collision avoidance

Scope: comparable software to a student ROS 2 Humble package (18 robot nodes, central auction allocator, battery-feasibility check incl. return-to-charger, mid-task give-back and re-auction, hidden per-robot drain factor, candidate-heading reactive collision avoidance using neighbours' broadcast pos+vel, per-robot docking bays, web dashboard, pure-Python core). Research date: Nov 2026. About 17 tool calls; many claims rest on search snippets and forum threads rather than source code, flagged where relevant.

## Q1. Comparable systems and repos (Open-RMF, Nav2, MRTA packages, CBBA, Robotarium, ARGoS/Buzz, GitHub sims)

### Takeaway
The individual building blocks already exist as software. Battery-aware task planning with automatic charging-task insertion is a production feature of **Open-RMF** (rmf_task). Charger docking is in **Nav2** (opennav_docking). Auction and CBBA allocators exist mostly as standalone Python/C++ code or ROS 1 packages, not maintained ROS 2 packages. Swarm simulators (ARGoS with Buzz, Robotarium) model batteries and safe collision avoidance. I found no maintained open-source ROS 2 package that combines auction MRTA with battery feasibility **and** in-execution give-back plus re-auction.

### Cited Findings
**Open-RMF (most mature comparator; OSRF / Open Robotics, ROS 2, actively maintained)**
- Architecture: the Dispatcher sends a `BidNotice` to all fleet adapters. Each adapter returns a `BidProposal` whose cost is computed with `rmf_task::agv::TaskPlanner`. The Dispatcher picks the winner by a configurable criterion such as fastest-to-finish or lowest cost. — [ROS 2 Multi-Robot Book, Tasks chapter](https://osrf.github.io/ros2multirobotbook/task.html)
- "`ChargeBattery` tasks are optimally injected into a robot's schedule" when the robot lacks charge for a sequence of tasks. Each robot is assumed to have a dedicated charger waypoint (`is_charger`). — [ROS 2 Multi-Robot Book](https://osrf.github.io/ros2multirobotbook/task.html)
- TaskPlanner estimates the battery after each candidate task. If the estimate is below `recharge_threshold`, it checks whether a recharge first makes the task feasible: if so it inserts a recharge, otherwise it drops that sequence. Idle robots are sent to charge by a TaskManager timer that estimates the drain of returning to the charger now, using a safety factor on the threshold. — [Open-RMF Discourse #184](https://discourse.openrobotics.org/t/how-doe-sthe-automatic-go-to-battery-task-work-184/44768); [#304 recharge_threshold](https://discourse.openrobotics.org/t/how-to-use-recharge-threshold-304/44836); [#566 safety factor during continuous tasks](https://discourse.openrobotics.org/t/apply-the-safety-factor-for-retreating-to-charger-during-continuous-tasks-566/44631)
- Below `recharge_threshold` (with `account_for_battery_drain`), "the robot will not be assigned new tasks and can only perform charging tasks." — [Discourse #489 Dynamic Charging](https://discourse.openrobotics.org/t/dynamic-charging-489/44671)
- Known rough edges: a user reports robots under 10 % still bidding, linked to a battery-drain-estimation bug for composed task sequences. A planner "insufficient battery capacity" error appears when no robot can cover a task. — [Discourse #489](https://discourse.openrobotics.org/t/dynamic-charging-489/44671); [Discourse #206](https://discourse.openrobotics.org/t/insufficient-battery-capacity-206/44885)
- Code: [open-rmf/rmf_task](https://github.com/open-rmf/rmf_task). Its changelog lists "Allow charging tasks to run indefinitely" in 2.3.3, Dec 2023 (per the search snippet). — [rmf_task CHANGELOG (jazzy)](https://docs.ros.org/en/jazzy/p/rmf_task/_sources/CHANGELOG.rst.txt)
- Web UI: [open-rmf/rmf-web](https://github.com/open-rmf/rmf-web) is "a web-based interface for users to visualize and control" Open-RMF deployments. Per a third-party guide, its robot cards show location, battery level, status and fleet. — [Ubiquity Robotics Open-RMF guide](https://learn2.ubiquityrobotics.com/jazzy-devel/open_rmf/open_rmf_guide.html)

**Nav2 docking**
- `opennav_docking` provides a Docking Server, "a general framework which can be used with arbitrary types of robots and docks," with a `SimpleChargingDock` plugin, staging poses, `isCharging()`, and dock/undock action servers. It is now part of Nav2. I found no multi-robot dock reservation in it. — [Nav2 Docking Server docs](https://docs.nav2.org/configuration/packages/configuring-docking-server.html); [Discourse announcement](https://discourse.openrobotics.org/t/new-nav2-docking-server/38036); [opennav_docking README](https://docs.ros.org/en/jazzy/p/opennav_docking/__README.html)

**MRTA / auction / CBBA code**
- [Nick-Sullivan/task_allocation](https://uithub.com/Nick-Sullivan/task_allocation) is a ROS package with a sequential single-item auction and a `centralised_auction` subpackage. It appears to be ROS 1 and has no battery handling (inferred from search results; not checked against the code).
- CBBA implementations are standalone, not ROS 2 packages: [zehuilu/CBBA-Python](https://github.com/zehuilu/CBBA-Python), [keep9oing/consensus-based-bundle-algorithm](https://relatedrepos.com/gh/keep9oing/consensus-based-bundle-algorithm) (Python, last updated around 2022), [fade2black's Rust CBBA](https://fade2black.github.io/blog/cbba) (explicitly not production-ready), and the [SPACE simulator CBBA plugin](https://space-simulator.readthedocs.io/en/latest/pages/plugins/cbba.html). The algorithm itself comes from [MIT ACL](https://acl.mit.edu/projects/consensus-based-bundle-algorithm) (bundle-building plus consensus phases; ACBBA and CCBBA variants).
- [IMT pkg-multibot](https://imt-mobisyst.github.io/pkg-multibot/) offers ROS 2 multi-robot architecture packages (multi-DomainID communication, warehouse pick-and-deliver demo). Its page mentions no battery, allocation method or collision avoidance.
- A hierarchical auction MRTA system evaluated in pyrobosim (ROS-based simulator) exists. Whether it handles battery is unconfirmed. — [arXiv 2405.02484](https://arxiv.org/abs/2405.02484v1)

**Swarm platforms**
- Robotarium (Georgia Tech): remotely accessible swarm testbed whose safety layer uses control barrier functions ("safety barrier certificates"). When a user command is unsafe, the closest safe command in the least-squares sense runs instead, at up to 20 Hz. — [Pickem et al., arXiv 1609.04730](https://arxiv.org/pdf/1609.04730); [Wang et al., arXiv 1604.00640](https://arxiv.org/pdf/1604.00640); robust version: [Emam, Glotfelter, Egerstedt, arXiv 1909.02966](https://arxiv.org/pdf/1909.02966)
- Buzz: MIT-licensed swarm programming language with ARGoS and Khepera IV integration. — [buzz-lang/Buzz](https://github.com/buzz-lang/Buzz); [NESTLab/Buzz](https://github.com/NESTLab/Buzz); [arXiv 1507.05946](https://arxiv.org/pdf/1507.05946)
- ARGoS foot-bot has a battery sensor and an arena battery entity with a discharge model (e.g. `delta` per step). — [ARGoS forum](https://www.argos-sim.info/forum/viewtopic.php?f=3&p=1186)

### Inferences
- "Battery-aware assignment with a return-to-charger feasibility check" is **not novel as software**. Open-RMF already does feasibility-with-recharge insertion in its bids. The student's `travel + work + return-to-nearest-base ≥ reserve` check is a simpler single-task version of the same idea.
- The per-robot docking-bay layout (sunflower spiral) overlaps with Nav2's staging-pose and dock concept, though Nav2 targets a single robot per dock and has no fleet bay assignment.
- I found no maintained ROS 2 CBBA or auction package. A clean, tested, ROS-free-core auction allocator with ROS 2 wrappers therefore has modest engineering value, but it is not a research contribution.

### Gaps
- Exact rmf_task source behaviour (formula, safety-factor value) was not read from `TaskPlanner.cpp`. The forum descriptions are maintainer or user statements.
- I did not verify activity metrics (stars, last commit) for any repo.
- I found no GitHub battery-aware ROS 2 swarm simulator comparable in scope. This is absence of evidence from a limited search, not proof.

## Q2. Does Open-RMF consider battery in bids, and does it reassign tasks mid-execution when battery is low?

### Takeaway
**Battery in bids: yes.** The fleet adapter's TaskPlanner costs each bid including predicted drain and inserted charging tasks, and robots below threshold receive no new tasks. **Mid-execution reassignment: no.** Open-RMF maintainers state it cannot reassign an ongoing task. Only queued tasks can be reassigned, for example after decommissioning a robot. In-flight handoff is left to the system integrator. This is the clearest gap the student project fills, at small scale.

### Cited Findings
- Bids come from `rmf_task::agv::TaskPlanner`, which injects `ChargeBattery` tasks when charge is insufficient. — [ROS 2 Multi-Robot Book](https://osrf.github.io/ros2multirobotbook/task.html)
- A maintainer (mxgrey, 12 Mar 2025) says Open-RMF does not reassign in-progress tasks because "there's no generally sound way to move a task that has already started" between robots. The integrator must decide when and how. Another maintainer (aaronchongth) says RMF "is unable to re-assign the current ongoing task" but decommissioning lets users re-assign all queued tasks. — [Discourse #634 Handling Robot Breakdowns](https://discourse.openrobotics.org/t/handling-robot-breakdowns-in-open-rmf-634/44582)
- The rmf_fleet_adapter changelog lists a fleet-level "reassign dispatched tasks" API (#348) for queued tasks. I did not see its signature. — [rmf_fleet_adapter CHANGELOG (jazzy)](https://docs.ros.org/en/jazzy/p/rmf_fleet_adapter/CHANGELOG.html)
- Auto-charging applies to idle robots (timer-based), and allocation-time recharges are scheduled *before* a task, not during one. — [Discourse #184](https://discourse.openrobotics.org/t/how-doe-sthe-automatic-go-to-battery-task-work-184/44768)

### Inferences
- Open-RMF's design avoids mid-task battery aborts by planning conservatively. The student project instead adds a runtime safety-floor abort plus re-auction, driven by a hidden drain factor the planner cannot see. That makes the battery model *uncertain* at plan time, which Open-RMF assumes away. This "plan-time estimate vs runtime reality" gap, together with the retry-exclusion guard against refusal loops, is the most defensible point of difference.
- Caveat: the student's tasks are atomic point tasks (work at one point), so a "handoff" restarts the task. It does not transfer a payload or partial progress, which is exactly the hard case mxgrey cites. The novelty claim should be scoped accordingly.

### Gaps
- I did not verify whether any Open-RMF-based commercial or academic fork implements in-flight battery handoff.

## Q3. Decentralised collision avoidance standards vs a candidate-heading planner

### Takeaway
A planner that samples about 25 candidate headings and scores them against neighbours' broadcast position and velocity is a variant of well-established sampling-based reactive methods: Dynamic Window Approach (1997) style velocity sampling combined with velocity-obstacle-style use of neighbour velocities. ORCA/RVO2 and CBF safety filters are the standard, more principled alternatives. **This component is not novel.**

### Cited Findings
- DWA (Fox, Burgard, Thrun, IEEE RAM 1997) searches directly in velocity space over reachable, admissible velocities. It picks the one that maximises an objective of goal progress, forward speed and clearance, and was demonstrated up to 95 cm/s on RHINO. — [CMU RI page](https://www.ri.cmu.edu/publications/the-dynamic-window-approach-to-collision-avoidance); [UW abstract](https://rse-lab.cs.washington.edu/abstracts/colli-ieee.abstract.html)
- ORCA (Optimal Reciprocal Collision Avoidance) has a reference C++ implementation, RVO2 (Apache-2.0, OpenMP-parallel, 2D). I found no official ROS 2 wrapper. — [ORCA project page (UNC GAMMA)](https://gamma.cs.unc.edu/ORCA/); [snape/RVO2](https://github.com/snape/RVO2)
- D-ORCA is a decentralised ORCA for quadrotor swarms using ROS messaging with PX4 SITL in Gazebo. — [UMD GAMMA D-ORCA](https://gamma.umd.edu/researchdirections/aerialswarm/dorca/)
- CBF safety filters (Robotarium) minimally modify nominal commands to stay in a provably safe set. — [arXiv 1609.04730](https://arxiv.org/pdf/1609.04730); [arXiv 1909.02966](https://arxiv.org/pdf/1909.02966)

### Inferences
- Unlike ORCA or CBFs, the student planner gives no reciprocity or safety guarantee. This matches the repo's own measured result: closest approach 24.5 units against a 26-unit contact distance. Honest framing is "a DWA-like sampled-heading local planner with dead-reckoned neighbour prediction," and benchmarking it against RVO2 would be a meaningful evaluation addition.
- Dead-reckoning neighbours from broadcast velocity is the standard input assumption of VO/RVO/ORCA, not a new idea.

### Gaps
- I did not retrieve primary citations for velocity obstacles (Fiorini and Shiller 1998), RVO (van den Berg et al. 2008) or the social force model (Helbing and Molnár 1995). They are cited here only from memory, so the report writer should source them or omit them.
- I did not check for a ROS 2 ORCA package beyond the search results, and nh-ORCA is unverified.

## Q4. ROS 2 / recent papers (2020–2026) on battery- or energy-aware MRTA with evaluation; metrics reported

### Takeaway
Energy-aware MRTA is an active literature, but few papers ship ROS 2 code, and charging plus mid-mission reallocation is evaluated even more rarely. Reported metrics are typically energy saved, makespan or completion time, tasks completed, robot lifetime or charging time, and rescheduling latency.

### Cited Findings
- Li, Bakshi, Chu, Li, Chen, "Auction-Based Task Allocation with Energy-Conscientious Trajectory Optimization for AMR Fleets" (arXiv 2603.21545, Mar 2026, preprint). It uses a sequential auction with energy-based and zone-aware bids, and event-triggered warm-start rescheduling for faults, priority arrivals and "energy deviations." Results: 505 scenarios across 3 factory layouts; 11.8 % energy saving vs nearest-task; distance bids beat energy bids by 3.5 % in uniform workspaces; zone-aware energy bids win by 2–2.4 % under friction heterogeneity; rescheduling under 10 ms. No charging and no code link. ROS use not stated. — [arXiv 2603.21545](https://arxiv.org/abs/2603.21545)
- Calvo and Capitan, "Heterogeneous Multi-robot Task Allocation for Long-Endurance Missions in Dynamic Scenarios" (IEEE T-RO 2025). It allows "robot recharges and the possibility of fragmenting and/or relaying certain tasks" and includes online plan repair. It is formulated as a MILP plus heuristic, compared against exact solutions on small instances, with an aerial inspection case. No code found. — [arXiv 2411.02062](https://arxiv.org/abs/2411.02062)
- Latif, Gui, Munir, Parasuraman, "Energy-Aware Multi-Robot Task Allocation in Persistent Tasks" (SWARM 2022). It is distributed and energy-conscious for foraging, minimising transit to the charger and recharge time while maximising lifetime and tasks completed. Baseline: a greedy nearest-bin, recharge-at-max strategy. No numbers in the abstract. — [arXiv 2112.15282](https://arxiv.org/abs/2112.15282)
- An energy-aware multi-robot scheduling paper (VUB) uses a ROS/Gazebo TurtleBot3 warehouse case. It reports about 15 % lower completion time vs energy-unaware methods (from the search snippet only). — [VUB research portal](https://researchportal.vub.be/en/publications/energy-aware-multi-robot-task-scheduling-using-meta-heuristic-opt/)
- ICBBA-ACO for smart charging stations (MDPI *Machines*) combines MATLAB simulation with ROS verification and a 200 ms online feasibility requirement, using a distance-derived energy model (from the snippet). — [doi:10.3390/machines14080953](https://doi.org/10.3390/machines14080953)
- A grid-based multi-robot coordination framework (ScienceDirect, 2026) has a charging workflow in its architecture, but its experiments *disable* battery depletion and charging. Battery-aware task generation is listed as future work. — [ScienceDirect S2666720726000937](https://www.sciencedirect.com/science/article/pii/S2666720726000937)
- An energy-aware coverage paper with charging-station-aware allocation and proactive recharging reports makespan 1845.2→1480.1 (charging-sufficient) and 1278.0→1161.8 (charging-sparse). It is an SSRN preprint and not peer-reviewed. — [SSRN 6506800](https://papers.ssrn.com/sol3/papers.cfm?abstract_id=6506800)
- Other related work: Consensus-based dynamic allocation considering payload consumption (arXiv 2412.10087); TRAITS, battery and temporal constraints (arXiv 2602.13866). — [arXiv 2412.10087](https://arxiv.org/pdf/2412.10087); [arXiv 2602.13866](https://arxiv.org/abs/2602.13866v1)
- The project's own cited paper, "Advaith & Tiwari, ICC 2024 (B-HTA)", **could not be found** in searches. — searched via WebSearch; no matching record

### Inferences
- Task relaying or handoff with recharges already exists in the literature (Calvo and Capitan, T-RO 2025), and energy-deviation-triggered rescheduling also exists (arXiv 2603.21545). The student system's *idea* is not new. What may be distinctive is a **runnable, open, ROS 2-native, containerised reference implementation** of these ideas with tests, which most of these papers do not release.
- To be credible, a novel contribution would need quantitative evaluation using the same metrics: tasks completed per unit time, energy per task, robots lost or stranded, number of handoffs, idle and charging time, and makespan. These should compare against baselines such as battery-unaware, Open-RMF-style conservative planning without runtime abort, and nearest-task. The repo's `compare_policies.py` is a start.

### Gaps
- The B-HTA ICC 2024 reference is unverified and should be checked against IEEE Xplore with the exact title or DOI.
- I did not establish whether the ROS 2 papers released code, beyond the absence of links on their arXiv abstract pages.
- No systematic search of thesis repositories (e.g. DiVA, TU Delft) was done because of the tool-call budget.

## Q5. Existing live web dashboards for MRTA / fleets

### Takeaway
Web dashboards for robot fleets already exist. The main one is rmf-web, Open-RMF's official React web UI with robot battery, task and map views. A student dashboard is useful engineering but not novel.

### Cited Findings
- [open-rmf/rmf-web](https://github.com/open-rmf/rmf-web) visualises and controls Open-RMF deployments. Fleet adapters push task and robot state to its API server (`server_uri`), and Docker images are published. — [rmf-web repo](https://github.com/open-rmf/rmf-web); [Ubiquity guide](https://learn2.ubiquityrobotics.com/jazzy-devel/open_rmf/open_rmf_guide.html)
- Third-party dashboards also exist, e.g. [ekumenlabs/rmf_inorbit_dashboard](https://www.github.com/ekumenlabs/rmf_inorbit_dashboard) and the [rmf_demos_panel](https://index.ros.org/p/rmf_demos_panel/).

### Inferences
- The student's dependency-free (stdlib HTTP + vanilla JS) dashboard is lighter than rmf-web, which is a deployment-convenience point rather than a research contribution.

### Gaps
- None material.
