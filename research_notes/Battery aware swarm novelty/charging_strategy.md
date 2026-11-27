# Charging Strategy in Multi-Robot Systems and Its Integration with Task Allocation

Scope: prior work (2013–2026) on how charging decisions are made and coupled to task allocation. It is assessed against the student project's policy: idle robot <35% goes to the nearest base, linear charging, rejoins at 80%, one private bay per robot (no queue, unlimited chargers), linear battery, no degradation. Research date: Nov 2026. About 20 searches and fetches. Paywalled papers are summarised from their abstracts or snippets, and each such item is flagged.

## 1. Joint charging scheduling + task allocation (threshold vs opportunistic, partial charging, charging-as-a-task)

### Takeaway
Joint task-plus-charging scheduling is a mature, crowded area. It splits into two strands. OR-style AGV scheduling (MILP, Benders, metaheuristics, with partial and flexible charging) is common at ports and factories. AMR-fleet "task + charge managers" (MINLP plus greedy or Hungarian) come out of the mobile-computing community. A fixed low/high SOC threshold policy like the project's 35%/80% is the standard *baseline* in these papers, not a contribution.

### Cited Findings
- **Partial charging in AGV scheduling** (IEEE conference, ~2024): a two-stage approach. A hybrid genetic-whale algorithm assigns transport tasks, then a rule-based heuristic schedules tasks and charging under a partial-charging policy, minimising makespan — [IEEE Xplore](https://ieeexplore.ieee.org/iel8/10745918/10745995/10746221.pdf) (seen via search snippet only; full venue not confirmed).
- **Flexible battery management with logic-based Benders decomposition** (Computers & Operations Research, 2025, inferred from the URL journal code): the master problem assigns tasks to AGVs and the subproblem optimises each AGV's charging operations — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0305054825001844) (abstract only).
- **Matheuristic for AGV scheduling with flexible charging and job release** (likely Applied Soft Computing, 2025): jointly optimises job allocation and sequence, plus when each charge starts and how long it lasts — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S1568494625008427) (abstract only).
- **Heterogeneous multi-load AGVs with battery constraints** (Computers & Operations Research, ~2021): partial charging is allowed, and an AGV may leave the charger once it is above a critical threshold — [ScienceDirect](https://www.sciencedirect.com/science/article/pii/S0305054821002586).
- **Integrated quay crane + AGV scheduling with charging decisions** (Engineering Optimization, 2025) — [Taylor & Francis](https://www.tandfonline.com/doi/full/10.1080/0305215X.2025.2543277) (title only seen).
- **TCM: Task allocation and Charging Manager for AMR fleets** (Chavan & Brocanelli, IEEE ACSOS 2022). It is formulated as an MINLP that trades off task downtime against battery "quality of life", with a polynomial-time multi-period greedy that re-plans periodically for robustness to energy-model errors. It reaches a performance ratio of 1.15 vs Gurobi. The paper introduces Energy-usage EFfectiveness (EEF), defined as total energy drawn over energy spent on useful work, since trips to chargers are counted as waste. It notes that AMRs "must have coordinated access to shared charging stations to minimize queuing time" — [NSF PAR PDF](https://par.nsf.gov/servlets/purl/10379472), DOI 10.1109/ACSOS55765.2022.00024.
- **MTC: Maintenance-aware Task and Charge scheduling** (Atik, Chavan, Grosu, Brocanelli, IEEE Trans. Mobile Computing, ~2024). Extends TCM: an LP relaxation picks maintenance windows, and Kuhn–Munkres (Hungarian) then does task assignment and charge scheduling to minimise task downtime plus battery degradation. It reports up to 3.45x lower combined cost and up to 68% less capacity degradation vs baselines — [Wayne State PDF](https://dgrosu.eng.wayne.edu/_resources/pdfs/tmc24-amr-cr.pdf).
- **Sustainability-aware online task and charge allocation** for ground robot fleets (IEEE, ~2024): event-triggered Kuhn–Munkres assignment trading revenue vs degradation, plus a faster greedy variant. It reports up to 20% longer battery life with minimal revenue loss in simulation — [IEEE Xplore 10771308](https://ieeexplore.ieee.org/document/10771308/) (seen via search snippet only).
- **Fixed-threshold auction + recharge planner** (Latif/Parasuraman et al., arXiv 2112.15282, "Energy-Aware Multi-Robot Task Allocation in Persistent Tasks"): an auction allocates tasks. When the battery falls below a threshold (30% in the experiments), a planner sends the robot to an available recharging station, and it then rejoins the pool. This is structurally very close to the student project — [arXiv](https://arxiv.org/pdf/2112.15282); [ResearchGate](https://www.researchgate.net/publication/357526974_Energy-Aware_Multi-Robot_Task_Allocation_in_Persistent_Tasks).
- **Resource-based auction with refill stations** (Robotics and Autonomous Systems, ~2017): bidders cost task bundles that include detours to refill stations based on remaining resources. This effectively treats "charging as part of the bid" — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S092188901730310X) (abstract only).
- **Auction-based allocation with energy-conscientious trajectories for AMR fleets** (arXiv 2603.21545, 2026): one task per round goes to the lowest energy bid. It reports 11.8% average energy savings vs nearest-task allocation, and the best bid metric depends on the terrain regime — [arXiv](https://arxiv.org/html/2603.21545).
- **Open-RMF (production ROS 2 framework)** already folds charging into its task planner. `recharge_threshold` is the minimum charge before the robot must return to its charger (example value 0.2). `finishing_request` can be `charge`, `park` or `nothing`. ChargingTask is auto-generated by the fleet adapter "when charging condition is met" — [ROS 2 Multi-Robot Book: task types](https://osrf.github.io/ros2multirobotbook/task_types.html); [Fleet adapter tutorial](https://osrf.github.io/ros2multirobotbook/integration_fleets_adapter_tutorial.html). Community threads describe a second parameter, `recharge_soc` (the charge target), plus `account_for_battery_drain`. They also report that the planner inserts charging tasks when predicted drain is too high, and a 1.2x safety factor when idle — [discourse #489](https://discourse.openrobotics.org/t/dynamic-charging-489/44671), [#304](https://discourse.openrobotics.org/t/how-to-use-recharge-threshold-304/44836), [#566](https://discourse.openrobotics.org/t/apply-the-safety-factor-for-retreating-to-charger-during-continuous-tasks-566/44631) (community forum, not official docs).

### Inferences
- The project's "check travel + work + return-to-base with a reserve before assigning" is essentially what Open-RMF does with `account_for_battery_drain` + `recharge_threshold`. Latif et al. 2021 do the same with an auction + 30% threshold. **This mechanism is not novel on its own.**
- Fixed thresholds (35%/80%) are the baseline that nearly every paper above beats. Keeping them is fine for a demo, but a novelty claim cannot rest on them.
- The OR literature (partial or flexible charging) optimises offline over a known job set. The project is online and reactive, which is closer to TCM/MTC (multi-period re-planning) and Open-RMF.

### Gaps
- Could not read full texts of the paywalled AGV papers to compare their exact charging rules.
- No source found that explicitly models "charging as an auctionable task" competing with regular tasks inside a single-item auction (Open-RMF's planner inserts charging into a robot's schedule, which is the nearest analogue). This needs a targeted search before it can be claimed as a gap.

## 2. Charger-capacity / queue-aware allocation

### Takeaway
Limited chargers are modelled in two ways. AGV/RMFS operations research uses analytic queueing (single queues, semi-open queueing networks). Recent AMR scheduling papers use explicit non-overlap (disjunctive) constraints. The project's "unlimited private bay per robot" is the simplifying assumption these works specifically relax.

### Cited Findings
- **Zou, Xu, Gong, de Koster** (EJOR 267(2):733–753, 2018). Compares battery swapping vs plug-in vs inductive charging in a Kiva-style robotic mobile fulfilment system, using a semi-open queueing network (charging as a single queue, swapping as a nested SOQN) validated by simulation. Per the abstract, inductive charging is best, swapping beats plug-in on retrieval throughput time by up to 4.88% but costs more, and **ignoring battery recovery underestimates required robots and cost by >15%** — [RePEc/IDEAS](https://ideas.repec.org/a/eee/ejores/v267y2018i2p733-753.html); [EUR repository](https://repub.eur.nl/pub/103931). DOI 10.1016/j.ejor.2017.12.008. Abstract only.
- **AGV charging scheduling with capacitated charging stations at automated ports** (Transportation Research Part E, 2025, inferred from the URL code S1366554525…): minimises AGV total operation time, with a rule engine for task assignment and a learning engine with a hybrid metaheuristic — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S1366554525001218) (abstract only).
- **Li, Li, Chu, Li, Chen** (UT Austin, arXiv 2603.22731, Mar 2026). Shared chargers are modelled with pairwise ordering binaries (non-overlapping sessions) and a penalty on waiting time. Experiments use 1, 2 and 4 chargers, 2–12 robots and 20–120 tasks. No queueing theory is used — [arXiv](https://arxiv.org/html/2603.22731v1).
- **meSch** (Naveed, Dang, Kumar, Panagou; arXiv 2406.04560, submitted to IROS 2025): persistent-task robots recharge **one at a time at a single station**. The paper proves feasibility for heterogeneous discharge rates and also treats a mobile station with uncertain state — [arXiv](https://arxiv.org/abs/2406.04560v2).
- EV-sharing literature uses M/M/C/K and M/D/C models for chargers and closed queueing networks for fleet sizing. Findings include that adding chargers can reduce the fleet size needed, and that with high charge-time variance two slow chargers can beat one fast charger on total delay — [arXiv 2007.06687 (Fleet sizing and charger allocation in EV sharing)](https://arxiv.org/pdf/2007.06687); [M/D/C equilibrium model (ResearchGate)](https://www.researchgate.net/publication/349234204_An_electric_vehicle_charging_station_access_equilibrium_model_with_MDC_queueing). Details are from search snippets.
- Open-RMF practitioners discuss charger/resource contention at scale — [ROSCon 2024 talk PDF](https://roscon.ros.org/2024/talks/OpenRMF_and_the_Challenge_of_Resource_Contention_in_Large-Scale_Robot_Fleets.pdf) (title seen; contents not read).
- A non-peer-reviewed AMR fleet simulator README reports that threshold-only charging causes charger queues, and that topping up whenever idle cut p95 cycle time by about 72% at the cost of about 4x more charging sessions — [GitHub amr-fleet-manager](https://github.com/AfnanAhmd004/amr-fleet-manager) (**unverified; hobby project**).

### Inferences
- Adding k chargers per base (k < robots), a FIFO or priority queue, and making the allocator's energy/time check include **expected wait at the chosen base** is a well-motivated and feasible extension. Picking the base by least `travel + expected_wait` instead of nearest is a small change that is measurable in the existing headless test harness.
- The literature mostly couples queues to *charging* decisions, not to the *feasibility check before task assignment*. A robot can afford a task only if it can reach a base *and get a slot* before hitting the reserve. Combining that with the project's mid-task handoff may be an under-explored niche (see §7).

### Gaps
- No AMR/MRTA paper found that uses an explicit M/M/c or M/D/c estimate *inside an online auction bid*. EV literature does this for routing, but I found no robot-swarm equivalent. Absence of evidence, not proof.
- Full text of the TR-E port paper not read.

## 3. Opportunistic charging and adaptive thresholds

### Takeaway
Opportunistic (idle-time) charging is the commercial default for some vendors. Adaptive or learned thresholds are an active research topic: decentralised adaptive thresholds, RL with PPO for warehouse AMRs and port AGVs, and queue-dependent "HighLow" heuristics. Replacing fixed 35%/80% with an adaptive rule is a credible but not novel extension.

### Cited Findings
- **OTTO 100 datasheet:** "autonomous opportunity charging" is the default, with 10→90% in about 18 min at 98 A — [OTTO datasheet PDF](https://s3.amazonaws.com/assets.ottomotors.com/pdf/OTTO-100-Data-Sheet.pdf?mtime=20230420102327).
- **Decentralised energy-aware MRTA with adaptive threshold** (Robotics and Autonomous Systems, 2024): replaces the conventional fixed recharge threshold with an adaptive energy threshold and considers energy both at allocation and during execution — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0921889024001465) (abstract via snippet only; the page returned 403).
- **Bischoff, Rinciog, Meyer** (arXiv 2505.11136, May 2025, under review at LION19): PPO agents for AMR charging decisions in block-stacking warehouses, built on the open-source SLAPStack simulator. Flexible RL beats heuristic charging baselines on service time, but open-ended action spaces converge more slowly and less stably, while guided ones generalise less well — [arXiv](https://arxiv.org/abs/2505.11136).
- **DRL for dynamic battery management of autonomous order pickers** (arXiv 2607.05683, 2026): benchmarks against a fixed-threshold heuristic and a "HighLow" heuristic whose upper threshold varies with the order queue — [arXiv](https://arxiv.org/html/2607.05683v1) (snippet only).
- **RL AGV scheduling at container terminals with resilient charging** (Zhou et al., IET Intelligent Transport Systems, 2025): PPO jointly schedules transport and charging, with low/middle/high tiers at 20% and 80% — [Wiley](https://ietresearch.onlinelibrary.wiley.com/doi/full/10.1049/itr2.70027) (snippet only).
- **MiRCharge docs (v1.4, 2017):** a charging action ends on time limit or battery %, whichever comes first (example minimum 25%) — [MiRCharge PDF](https://iptech1.com/wp-content/uploads/2019/01/mircharge-user-guide-v-14.pdf) (old MiR100 docs; not checked against current MiR Fleet).

### Inferences
- Cheap, testable extensions: (a) opportunistic top-up when idle *and* within distance d of a base *and* a charger is free; (b) a load-adaptive threshold, e.g. go-charge threshold = f(pending-task queue length, fraction of fleet charging); (c) a load-adaptive rejoin level instead of fixed 80%, which amounts to partial charging. Each fits in `core/` with a unit test and can be compared with `scripts/compare_policies.py`.
- RL is feasible but probably exceeds "a few weeks" if done properly with tuning and baselines. A heuristic adaptive threshold is the realistic scope.

### Gaps
- Could not access the full text of the RAS 2024 adaptive-threshold paper to see its exact rule.
- No numeric results retrieved for 2505.11136 or 2607.05683.

## 4. Battery health / degradation-aware allocation

### Takeaway
Degradation-aware fleet allocation is recent (2022–2026) and still thin. Existing work uses reduced-form proxies (SOC-window penalties, charge-mode wear, calendar aging at high SOC), not electrochemical models. The project models no degradation at all, so adding a simple proxy would bring it in line with the 2022+ literature but would not lead it.

### Cited Findings
- **Li et al., "Fleet-Level Battery-Health-Aware Scheduling for AMRs"** (arXiv 2603.22731, Mar 2026). Claims to be the first fleet-level framework jointly handling degradation-aware assignment, sequencing, charging-mode choice (standard vs fast, with different wear) and shared-charger coordination. Wear is modelled as mode coefficient × charge duration, plus idle (calendar) aging ∝ post-charge SOC × waiting time. **DoD is not explicitly modelled, charging is constant-rate (not CC-CV), and coefficients are not validated on cells.** It uses a MILP plus a hierarchical matheuristic. On one illustrative instance it reports ~54% lower degradation vs rule-based dispatch, results within ~2% of the MILP, and a ~20x speedup at 12 robots/120 tasks. Its "first" claim and single-instance headline should be treated cautiously — [arXiv](https://arxiv.org/html/2603.22731v1).
- The same paper states the gaps: MRTA and EV-routing work generally ignore degradation, battery-health work focuses on single robots, and energy-aware fleet allocation "weakly integrates" long-term degradation and charger contention — [arXiv](https://arxiv.org/html/2603.22731v1).
- **TCM (ACSOS 2022)** and **MTC (TMC ~2024)** treat battery quality of life via SOC thresholds chosen for a desired lifespan, plus EEF. MTC adds maintenance and reports up to 68% less capacity degradation — [NSF PAR](https://par.nsf.gov/servlets/purl/10379472); [Wayne State PDF](https://dgrosu.eng.wayne.edu/_resources/pdfs/tmc24-amr-cr.pdf).
- **Health-aware MPC for a cooperative AGV production system** (Sensors, 2019): estimates SOC, predicts SOH, and adds a load-balancing term by battery status to the MPC cost — [PMC6387442](https://pmc.ncbi.nlm.nih.gov/articles/PMC6387442/).
- **ML-based agile AGV scheduling** (Soft Computing, 2025): uses an ML energy predictor and a battery-health coefficient in [0,1] that prioritises healthier robots — [Springer](https://link.springer.com/article/10.1007/s00500-025-10851-1) (snippet only).
- **Integrated AGV scheduling at container terminals with battery swapping and degradation** (~2024–25): heterogeneous degradation across battery procurement batches is solved jointly with task assignment and swap timing via hybrid GA — [ResearchGate](https://www.researchgate.net/publication/386382409_An_integrated_scheduling_method_for_AGVs_in_an_automated_container_terminal_considering_battery_swapping_and_battery_degradation) (snippet only).

### Inferences
- Feasible student extension: add `soh` per robot (capacity scale factor), a per-cycle wear increment that grows with DoD (for example ∝ DoD^k, a common empirical form; **the specific form needs a citation the student must find**), and a bid term that penalises assigning deep-discharge missions to low-SOH robots. Report fleet-level SOH spread after N simulated hours. This matches the reduced-form level of Li et al. 2026.
- The project's hidden per-robot drain factor (1.0–1.3x) already looks like heterogeneous health. Re-framing it as SOH and letting the allocator *learn* it online from observed drain would be a small, defensible twist.

### Gaps
- Found no MRTA paper with an explicit DoD-based cycle-aging model, which Li et al. 2026 also say they do not model. This is plausibly open, but only one paper's self-report supports it.
- Did not verify the 2024 Sustainability-aware IEEE paper's exact degradation model.

## 5. Non-linear battery models (CC-CV, Peukert) in MRTA

### Takeaway
Non-linear charging is well established in **EV routing** (piecewise-linear concave charging functions, Montoya et al. 2017), but I found **almost no MRTA/AMR work** using CC-CV or Peukert. The AMR papers found (Li et al. 2026, Open-RMF) use constant-rate charging. This is a real, low-cost gap for a simulator project.

### Cited Findings
- **E-VRP with nonlinear charging functions** (Montoya et al., Transportation Research Part B 103:87–110, 2017): each station has a piecewise-linear concave charging function. A 3-segment approximation is argued to be sufficient — [DIMACS EVRP page](http://dimacs.rutgers.edu/programs/challenge/vrp/evrp/); [ResearchGate](https://www.researchgate.net/publication/282236963_The_electric_vehicle_routing_problem_with_non-linear_charging_functions).
- Follow-ups: exact and heuristic methods for E-VRP-NL — [arXiv 2108.01273](https://arxiv.org/html/2108.01273v1). Improved formulations (Froger et al.) — [CIRRELT 2017-30](https://www.cirrelt.ca/documentstravail/cirrelt-2017-30.pdf). Branch-price-and-cut with heterogeneous chargers and nonlinear recharging (Transportation Science, 2024/25) — [INFORMS](https://pubsonline.informs.org/doi/10.1287/trsc.2024.0725).
- Ignoring nonlinearity can produce routes that are infeasible on tour-duration limits when re-checked under a nonlinear model (reported in the E-VRP-NL literature) — [arXiv 2108.01273](https://arxiv.org/pdf/2108.01273) (snippet-level).
- Li et al. 2026 (AMR fleet) explicitly use constant-rate charging per mode, not CC-CV — [arXiv](https://arxiv.org/html/2603.22731v1).
- Partial recharging for EV routing with time windows: Keskin & Çatay, Transportation Research Part C, 2016 (cited by Li et al.) — [arXiv 2603.22731 references](https://arxiv.org/html/2603.22731v1).

### Inferences
- A CC-CV curve makes charging from 80→100% much slower than 20→80%. This strengthens the case for **partial charging plus a rejoin level that adapts to demand**, because the last 20% is expensive in time. Implementing a 3-segment piecewise-linear charge rate in `RobotModel.step` is a few hours' work, and it turns the 80% rejoin point into something with a principled justification.
- Peukert (rate-dependent capacity) matters little at low, steady AMR currents; I found no MRTA source using it. A CC-CV charge curve is the better-value choice.

### Gaps
- No MRTA/AMR paper with CC-CV or Peukert found in this pass. This should be confirmed with a targeted IEEE Xplore search before it is claimed as a gap.

## 6. Mobile chargers, robot-to-robot charging, battery swapping

### Takeaway
Mobile-charger rendezvous for persistent multi-robot tasks is an established line (Mathew/Smith/Waslander, around 2013–2015, and meSch 2024/25). Battery swapping is studied mainly in RMFS and port-AGV operations research (Zou et al. 2018) and is sold commercially (Ocado). Both are well covered, and either is heavier to implement than threshold or queue changes.

### Cited Findings
- **Mathew, Smith, Waslander: multi-robot rendezvous planning for recharging in persistent tasks** (IEEE T-RO, ~2015; ICRA 2013 graph-based version): dedicated mobile charging robots rendezvous with workers. The single-recharge case is solved by ILP/TSP transformation, and recurring rendezvous by fixed and receding-horizon strategies — [ResearchGate (T-RO)](https://www.researchgate.net/publication/260122207_Multirobot_Rendezvous_Planning_for_Recharging_in_Persistent_Tasks); [ICRA 2013 PDF](https://ece.uwaterloo.ca/~sl2smith/papers/2013ICRA_Recharge.pdf).
- **Mobile recharger path planning and recharge scheduling** (arXiv 2102.12296) — [arXiv](https://arxiv.org/html/2102.12296v1) (title only).
- **Persistent robot charging problem for long-duration autonomy** (arXiv 2409.00572, 2024): schedules UAVs at a charging depot to minimise charging resources — [arXiv](https://arxiv.org/pdf/2409.00572) (snippet).
- **Adaptive ergodic search with energy-aware scheduling** (arXiv 2505.11663, 2025): a shared mobile charging station travels with the robot team — [arXiv](https://arxiv.org/pdf/2505.11663) (snippet).
- **meSch** handles a mobile charger with uncertain state — [arXiv](https://arxiv.org/abs/2406.04560v2).
- **Zou et al., EJOR 2018:** swapping vs charging in RMFS; see §2 — [IDEAS](https://ideas.repec.org/a/eee/ejores/v267y2018i2p733-753.html).
- **Ocado battery swap:** vendor claims sub-60-second swaps with fleet software that spreads battery use evenly — [Ocado IA](https://ocadointelligentautomation.com/systems/battery-swap) (vendor marketing).

### Inferences
- A mobile charger agent in the project would mean a new robot type, rendezvous planning and new ROS topics. That is probably too large for a few weeks unless kept trivial, e.g. a "charger robot" that is itself auctioned as a task to stranded or low robots.
- Swapping can be mimicked cheaply as "charging with a fixed short duration but a limited stock of packs per base". Combined with a queue (§2), this would allow a small replication of Zou et al.'s qualitative comparison in simulation.

### Gaps
- No robot-to-robot (peer) energy-sharing papers were retrieved in this pass.
- No academic source found on market-based or auction allocation of swap stations for robot fleets.

## 7. Industrial practice (Locus, Geek+, MiR, OTTO, Amazon, Open-RMF)

### Takeaway
Public vendor documentation is sparse. Confirmed practices are threshold-triggered charging with a charge target (Open-RMF, MiR), opportunity charging as a default (OTTO), and swap stations (Ocado). No technical documentation was found for Amazon Robotics, Geek+ or Locus charging *policy*.

### Cited Findings
- Open-RMF: `recharge_threshold`, a charge target, an auto-generated ChargingTask, and `finishing_request: charge` — [ROS 2 Multi-Robot Book](https://osrf.github.io/ros2multirobotbook/task_types.html). Known issues include robots below threshold idling without docking, and tasks assigned below threshold — [discourse #313](https://discourse.openrobotics.org/t/rmf-would-never-trigger-dock-to-charge-a-robot-313/44770), [#304](https://discourse.openrobotics.org/t/how-to-use-recharge-threshold-304/44836).
- OTTO: opportunity charging by default — [OTTO 100 datasheet](https://s3.amazonaws.com/assets.ottomotors.com/pdf/OTTO-100-Data-Sheet.pdf?mtime=20230420102327).
- MiR: charge action ends on % or time; example 25% minimum — [MiRCharge v1.4 PDF](https://iptech1.com/wp-content/uploads/2019/01/mircharge-user-guide-v-14.pdf) (2017).
- Locus: a 2019 patent application on the charging station describes upper and lower voltage thresholds for full charge and for protective shutdown, not a fleet scheduling policy — [FreePatentsOnline US 2019/0092179](https://www.freepatentsonline.com/y2019/0092179.html).
- Geek+: public sustainability material only, no charging policy found — [Geek+ sustainability](https://www.geekplus.com/company/sustainability).
- Industry commentary (2026) argues charging is "the AMR decision nobody models until it's too late" — [Robotics Tomorrow, Aug 2026](https://www.roboticstomorrow.com/story/2026/08/charging-is-the-amr-decision-nobody-models-until-its-too-late-how-to-get-fleet-charging-right-before-it-costs-you/26950/) (opinion piece; not read in full).
- Patents describe moving unfinished tasks from a low-battery robot to one with enough charge, which is mid-task handoff — [USPTO 12600568](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12600568), [USPTO 12681505](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12681505) (seen via search snippet only; claims not verified).

### Inferences
- The project's design (reserve check + threshold + target) mirrors Open-RMF's production design. Citing Open-RMF as the industrial reference point is honest and defensible.

### Gaps
- Amazon Robotics (Kiva/Proteus), Geek+, Locus and MiR Fleet charging scheduling policies: **no primary documentation found**. Any claim about them should be flagged as unverifiable.
- Charger-to-robot ratios quoted on aggregator sites (e.g. 1:4–6) have no cited basis, so they are excluded.

## 8. Coverage map: well-covered vs gaps (especially combined with mid-task handoff)

### Takeaway
Individually, every charging ingredient in the project is covered by prior work: reserve-checked assignment, threshold charging, rejoin target, and handoff on low battery. Reasonably open combinations, suitable for a few-week simulator study, are (1) **queue-aware feasibility plus mid-task handoff**, (2) **non-linear (CC-CV) charging with demand-adaptive rejoin level**, and (3) **lightweight degradation (DoD/SOH) proxy in an online auction with handoff**. These rest on absence of evidence from this search pass.

### Cited Findings
- Mid-task handoff under low battery exists: a Texas A&M master's thesis has worker robots hand off tasks to helper robots waiting at chargers — [CORE PDF](https://core.ac.uk/download/187128024.pdf) (snippet only). Warehouse patents describe moving tasks before shutdown (see §7). Heterogeneous MRTA for long-endurance missions with recharging and relays (arXiv 2411.02062, 2024) — [arXiv](https://arxiv.org/html/2411.02062v3) (snippet only).
- Gap statements from the most recent fleet paper: degradation and charger contention are "weakly integrated" in energy-aware fleet allocation — [Li et al. 2026](https://arxiv.org/html/2603.22731v1).
- Fixed-threshold recharge with auction re-entry (30%) is already published — [Latif et al. arXiv 2112.15282](https://arxiv.org/pdf/2112.15282).

### Inferences
**Well covered (not novel):**
- Fixed low/high SOC thresholds and recharge-then-rejoin (Open-RMF; Latif et al. 2021; TCM baselines).
- Energy-feasibility check including return-to-charger before assignment (Open-RMF `account_for_battery_drain`; refill-station auctions).
- Joint offline task + charge scheduling with partial charging (AGV operations research, 2021–2025).
- Mobile chargers and rendezvous (Mathew et al.; meSch).
- Swap vs charge evaluation (Zou et al. 2018).

**Partially covered (incremental contribution possible):**
- Shared charger capacity in *online* auction allocation. Offline MILPs (Li 2026) and single-station proofs (meSch) exist, but not a simple online bid with an expected-wait term.
- Adaptive thresholds. They exist (RAS 2024, RL papers), but not combined with the project's retry guard and handoff.
- Degradation-aware fleet allocation. It is new (2022–2026) and uses proxies only.

**Apparent gaps (verify before claiming):**
1. *Queue-aware handoff:* when a robot aborts mid-task, choose the base (and decide whether to abort *now* or after finishing) using expected charger wait, and re-auction the task taking the queue into account.
2. *CC-CV charge curve + partial-charge rejoin chosen from demand* in a live MRTA/ROS 2 system. EV-routing has the model; MRTA appears not to.
3. *Handoff cost accounting:* measuring energy wasted per handoff (EEF-style, after Chavan & Brocanelli 2022) and minimising it via degradation/SOH-aware bids.

**Feasible student extensions (a few weeks each, all in `core/` + tests + `compare_policies.py`):**
- E1. Finite chargers per base (e.g. 2) with a FIFO queue, base choice by travel + expected wait, and a reserve check that includes the wait. Metrics: wait time, throughput, handoffs, dead robots vs the current unlimited-bay model. Highest value-to-effort.
- E2. 3-segment piecewise-linear CC-CV charging, plus a rejoin level that adapts to queue length (partial charging). Compare against fixed 80%.
- E3. Opportunistic top-up when idle near a free charger. Compare against the 35% threshold, as in the "HighLow" and OTTO-default style.
- E4. SOH proxy (DoD-dependent wear per cycle) plus a bid penalty. Report SOH spread and throughput.
- E5 (stretch). An EEF metric (energy drawn over useful work energy) reported on the dashboard, a cheap way to quantify handoff and charging-trip waste.

### Gaps
- This pass did not systematically search IEEE Xplore for "task handoff" + "charging queue". Novelty claims for gaps 1–3 need a dedicated literature check (Google Scholar or IEEE Xplore with the exact phrases) before going into a report.
- Several citations come from search snippets or abstracts only and are flagged inline. The report writer should not quote specific numbers from them beyond what is stated here.
