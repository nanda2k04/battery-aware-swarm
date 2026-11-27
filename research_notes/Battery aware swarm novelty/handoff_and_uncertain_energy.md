# Battery-triggered task handoff and uncertain / heterogeneous energy in multi-robot task allocation (MRTA)

Scope: prior work relevant to the project's (1) predictive mid-task abort and task re-auction when battery becomes insufficient, (2) hidden per-robot drain factor (1.0-1.3x) unknown to a central allocator, robot-side re-check/refusal, 5% safety floor, (3) retry guard against refuse/re-offer loops, (4) no learning of drain, no partial-progress transfer.

Method note: ~19 searches/fetches (Nov 2026). Most findings are from arXiv abstract pages or search-engine summaries of abstracts; full texts were NOT read unless stated. Items marked [abstract-only] or [unverified] should be checked before being quoted in a novelty claim.

---

## Q1. Dynamic task reallocation / handover triggered by low battery or failure (incl. UAV persistent missions, point of no return, RTH reserve)

### Takeaway
Battery-triggered handoff is well established: helper/worker handoff theses (Texas A&M, ~2015-2017), market-based recharging (CMU), relay of tasks between UAVs in long-endurance missions (Calvo & Capitan, IEEE T-RO 2025), event-triggered rescheduling on "energy deviations" in auctions (Li et al., arXiv 2026), and industrial "point of no return" / return-to-home logic in drone patents and autopilots. The project's mechanism (remaining-mission-energy check every tick + abort above a floor + re-auction) is a standard pattern; it is not novel by itself.

### Cited Findings
- Mishra (M.S. thesis, Texas A&M, advisor N. Amato), "A Task Hand-off Framework for Multi-Robot Systems": workers hand off their current task to helper robots waiting at charging stations when battery runs low; assumes no progress is lost; tasks finished faster with handoffs enabled. [abstract-only] — [core.ac.uk PDF](https://core.ac.uk/download/187128024.pdf)
- Mishra (undergrad thesis, Texas A&M, 2015) "Constraint Aware Behavior in Multi-Robot Systems": low-battery workers call for help; nearest helper responds; helper can swap immediately or wait for replacement. [abstract-only; attribution of which core.ac.uk PDF is which is from search summary] — [core.ac.uk PDF](https://core.ac.uk/download/159487741.pdf)
- Motes (undergrad thesis, Texas A&M) "Multi Agent Persistent Task Performance": predicts time and place a worker will reach a low-battery threshold so handoff is proactive — conceptually the closest prior to the project's "predictive handoff before the point of no return". [abstract-only; exact URL among core.ac.uk results not confirmed] — [core.ac.uk PDF](https://core.ac.uk/download/87267356.pdf)
- Calvo & Capitan, "Heterogeneous Multi-robot Task Allocation for Long-Endurance Missions in Dynamic Scenarios", IEEE Transactions on Robotics 2025 (arXiv Nov 2024): allows recharges due to limited battery, tasks that can be fragmented or relayed to other robots, coalition tasks, and online plan repair on unexpected events. Trigger details not in abstract. — [arXiv 2411.02062](https://arxiv.org/abs/2411.02062)
- Li, Bakshi, Chu, Li, Chen, "Auction-Based Task Allocation with Energy-Conscientious Trajectory Optimization for AMR Fleets", arXiv Mar 2026 (preprint): sequential single-item auction with closed-form energy bids from a physics-based battery model (~15.7% bid error); event-triggered warm-start rescheduling covering robot faults, priority arrivals and **energy deviations**; <10 ms rescheduling; 11.8% energy savings vs nearest-task over 505 scenarios (2-20 robots). No online learning of consumption mentioned. [abstract-only] — [arXiv 2603.21545](https://arxiv.org/abs/2603.21545)
- Latif, Gui, Munir, Parasuraman, "Energy-Aware Multi-Robot Task Allocation in Persistent Tasks", SWARM 2022 (arXiv Dec 2021): distributed energy-conscious allocation for continuous foraging, minimizing transit to charger and recharge time; search summary reports a fixed 30% low-battery threshold and Robotarium evaluation [threshold unverified from abstract]. — [arXiv 2112.15282](https://arxiv.org/abs/2112.15282)
- Notomista et al., "A Resilient and Energy-Aware Task Allocation Framework for Heterogeneous Multi-Robot Systems" (arXiv 2021; published IEEE T-RO 2022 per my recollection [unverified]): online optimization-based allocation minimizing energy, handles environmental conditions and component failures. — [arXiv 2105.05586](https://arxiv.org/pdf/2105.05586)
- "On a dynamic and decentralized energy-aware technique for multi-robot task allocation", Robotics and Autonomous Systems 2024: decentralized method for heterogeneous robots with an adaptive recharge threshold, energy considered both at allocation and during execution. [abstract-only] — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0921889024001465)
- "The Autonomous Recharging Problem: Formulation and a market-based solution" (CMU Robotics Institute): market/auction approach to deciding when robots recharge in a team. [title-level only; year/venue not confirmed, I believe ICRA 2013] — [CMU RI](https://ri.cmu.edu/?p=122463)
- Kamra et al., IEEE TASE 2018: combinatorial multi-robot battery exchange (task robots vs battery-carrying robots). — [PDF](https://act.usc.edu/publications/Kamra_TASE2018.pdf)
- meSch (arXiv 2024): multi-agent energy-aware scheduling for task persistence with a mobile charging station. — [arXiv 2406.04560](https://arxiv.org/abs/2406.04560)
- Point of no return / RTH in drones (non-peer-reviewed but shows the idea is industrial practice):
  - Patent US10068489B2 "Managing energy during flight of UAVs for safe return to ground": compares remaining energy vs landing energy at candidate transition points along the mission plan and selects one where return is still feasible. — [RPX Insight](https://insight.rpxcorp.com/pat/US10068489B2)
  - Another patent auto-returns when (remaining battery − predicted total consumption) ≤ threshold — essentially the project's floor check. — [USPTO PDF 11919637](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11919637)
  - A patent adds a distance-scaled reserve (10% <100 m, 20% 100-150 m, 30% beyond). — [USPTO PDF 11302203](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11302203)
  - Wingtra docs: RTH battery need estimated continuously from distance, altitude, wind; wind raises the RTH trigger. — [Wingtra KB](https://knowledge.wingtra.com/early-rth-due-to-low-battery)
  - ArduPilot community discussion of a distance/altitude-based "intelligent battery failsafe" (point-of-no-return estimator). [informal forum] — [ArduPilot Discourse](https://discuss.ardupilot.org/t/thoughts-on-distance-altitude-based-intelligent-battery-failsafe/19433?page=2)
- Mobile-charger rendezvous (UAV-UGV) with stochastic energy: see Q3 (Asghar/Tokekar group, arXiv 2204.04767, 2209.06308).

### Inferences
- "Abort when remaining-mission energy + reserve exceeds battery, release task, re-auction" is a known pattern in both MRTA research and drone autopilot practice. The project should frame it as an implementation of established practice, not a contribution.
- The project's variant — mission energy defined as robot→task + remaining work + task→nearest charger, re-checked every tick by the robot with its private drain — is a reasonable combination but has close analogues (Motes' predictive threshold, Li et al.'s energy-deviation trigger, US10068489B2 transition points).

### Gaps
- Could not read full texts of the Texas A&M theses or Calvo & Capitan to confirm exact handoff triggers.
- The project's CLAUDE.md cites "Advaith & Tiwari ICC 2024 (B-HTA)" as its anchor paper; I did not locate/verify it in this pass.

---

## Q2. Learning / estimating per-robot energy consumption online and using it in allocation or planning

### Takeaway
Online energy estimation exists (RLS, Bayesian, GP energy maps, online-calibrated NNs) but is mostly used for single-robot path planning or mission-energy prediction, not fed back into a multi-robot allocator's bids. I found no paper that learns a per-robot drain factor online and feeds it into auction bids plus feasibility; this is the clearest open niche relative to the project.

### Cited Findings
- Bayesian mission-energy prediction for a UGV: blends prior with real-time measurements to adaptively update mission energy requirement; reported more accurate than an RLS baseline even with moderately imprecise priors. [search summary; exact paper identity not confirmed — appears to be the AUV/UGV runtime energy estimation line] — [ResearchGate: Runtime Energy Estimation and Route Optimization for AUVs](https://www.researchgate.net/publication/317485885_Runtime_Energy_Estimation_and_Route_Optimization_for_Autonomous_Underwater_Vehicles)
- RLS with forgetting factor to identify drone battery/energy model parameters and estimate flight-time margin (fuzzy systems), MDPI Technologies 2023. — [MDPI 2227-7080/11/1/12](https://www.mdpi.com/2227-7080/11/1/12)
- ML UAV energy models (Energies 2022): tree ensembles best predictors; NNs can be calibrated online. — [doi 10.3390/en15186810](https://doi.org/10.3390/en15186810)
- Spatial GP energy map learned from onboard measurements for energy-efficient ground-robot path planning (PMLR/CoRL 2019, Wei et al.). Single robot, path planning not allocation. — [PMLR v100](http://proceedings.mlr.press/v100/wei20a/wei20a.pdf)
- Online learning of edge energy costs for EV navigation with Gaussian posterior updates (Thompson-sampling-style, regret analysis), arXiv 2021. Routing, not MRTA. — [arXiv 2111.02314](https://arxiv.org/pdf/2111.02314)
- HMR-ODTA (arXiv 2025): online diverse task allocation for heterogeneous mobile robots; travel energy estimated from payload and velocity; reserves energy to return to dock. Model-based, not learned. [abstract-only] — [arXiv 2505.08419](https://arxiv.org/pdf/2505.08419)
- DREAM (arXiv 2023): decentralized RL with an energy consumption model for goal allocation conditioned on battery levels (GNN). — [arXiv 2309.17433](https://arxiv.org/pdf/2309.17433)
- Physics-constrained multi-task energy consumption prediction for safe operation of mobile robots (2025/26, ResearchGate). [title-level only] — [ResearchGate](https://www.researchgate.net/publication/416539044_Physics-constrained_multi-task_energy_consumption_prediction_for_the_safe_operation_of_embodied_mobile_robots)
- Li et al. 2026 use a zone-aware energy bid for friction heterogeneity — heterogeneity is spatial (environment), modeled not learned. — [arXiv 2603.21545](https://arxiv.org/abs/2603.21545)

### Inferences
- A feasible, defensible extension for the project: estimate each robot's drain factor online (e.g., RLS or a conjugate Bayesian update on observed-vs-nominal energy per distance), publish mean+variance in `/robot_states`, and have the allocator use it in both bids and the reserve check. This targets a gap I could not find filled in MRTA literature, though individual ingredients exist.
- Because the project's drain is a constant multiplier, a simple scalar estimator converges fast; a more convincing study would make drain time-varying (aging, payload) and show the estimator tracks it.

### Gaps
- No search hit combining "per-robot learned energy model" + "auction/MRTA" + "battery feasibility". Absence of evidence after ~5 queries, not proof of absence; a Google Scholar pass on "battery state estimation multi-UAV task allocation Kalman" is advisable.

---

## Q3. Chance-constrained / risk-aware / robust MRTA under stochastic energy or travel cost

### Takeaway
This is a mature area: chance-constrained CBBA (Ponda/How, 2012), chance-constrained assignment and knapsack (Yang & Chakraborty), CVaR/risk sensitivity in MRTA (Nam & Shell 2015-16; Zhou & Tokekar), and explicitly battery-risk chance constraints in UAV-UGV recharging (Asghar/Tokekar group, 2022). Any "probabilistic feasibility" extension in the project would be applying existing methods, not inventing them.

### Cited Findings
- Ponda, Johnson & How (ACC 2012) and Ponda PhD thesis (MIT 2012): Robust CBBA with distributed chance-constrained approximation; risk-allocation rule splits a global risk threshold into per-agent risks. — [MIT DSpace 81757](https://dspace.mit.edu/handle/1721.1/81757); [thesis](https://dspace.mit.edu/handle/1721.1/77100)
- Whitbrook, Meng & Chung, Applied Intelligence 2018: ROB-M robustness module for distributed allocation; ~100 Monte Carlo samples vs 10,000 in robust CBBA. — [Springer s10489-018-1169-3](https://link.springer.com/article/10.1007/s10489-018-1169-3)
- Yang & Chakraborty: chance-constrained multi-robot generalized assignment with stochastic resource consumption (each robot has its own resource/energy budget); extended to knapsack. [abstract via ResearchGate; full text not read] — [ResearchGate](https://www.researchgate.net/publication/349286187_Algorithm_for_Multi-Robot_Chance-Constrained_Generalized_Assignment_Problem_with_Stochastic_Resource_Consumption)
- Nam & Shell, "When to do your own thing: Analysis of cost uncertainties in multi-robot task allocation at run-time", ICRA 2015 — [dblp](https://dblp.dagstuhl.de/rec/conf/icra/NamS15.html); and RA-L 2016 sensitivity of optimal assignment under probabilistic costs (region of costs where assignment stays optimal; risk measures). — [PDF](https://cse-robotics.engr.tamu.edu/dshell/papers/ral2016_risk.pdf)
- Zhou & Tokekar survey "Multi-Robot Coordination and Planning in Uncertain and Adversarial Environments" (2021): reviews chance-constrained and CVaR approaches in MRTA. — [arXiv 2105.00389](https://arxiv.org/pdf/2105.00389)
- Risk-adaptive allocation ("Desperate Times Call for Desperate Measures", arXiv 2021): switches between risk-averse and risk-seeking, uses CVaR-like measures. — [arXiv 2108.00346](https://arxiv.org/pdf/2108.00346v1)
- Risk-aware submodular optimization for multi-robot coordination (CVaR), Zhou & Tokekar. — [arXiv 2003.10492](https://arxiv.org/pdf/2003.10492)
- Shi/Asghar/Tokekar et al., "Risk-aware UAV-UGV Rendezvous with Chance-Constrained MDP" (arXiv 2022): stochastic UAV energy, constraint on probability of running out of charge, LP solution. — [arXiv 2204.04767](https://arxiv.org/abs/2204.04767v1)
- "Risk-aware Resource Allocation for Multiple UAVs-UGVs Recharging Rendezvous" (arXiv 2022): ILP with knapsack-style chance constraint that P(no UAV runs out of charge) ≥ tolerance; bicriteria approximation. Closest prior to "chance-constrained battery feasibility" in multi-robot. — [arXiv 2209.06308](https://arxiv.org/abs/2209.06308v1)
- Robust drone delivery with battery consumption in an uncertainty set (worst-case for some trips). [NSF PAR, title not confirmed] — [NSF PAR 10291025](https://par.nsf.gov/servlets/purl/10291025)
- RESCUE (Cordeiro, Tardieu, Pautet, ECRTS 2025): multi-robot planning (MCTS) under resource-cost uncertainty (wind/terrain affecting battery) with mixed criticality; guaranteed safe return of every non-faulty robot; up to 40% more objectives completed. Not an auction (could not confirm reallocation mechanism). — [Dagstuhl LIPIcs.ECRTS.2025.5](https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.ECRTS.2025.5)
- AURA (Rossano, Lim, How, arXiv 2025): uncertainty-aware auction; proactive reallocation up to 18% better expected mission value than reactive replanning; uncertainty is in task requirements, not energy. — [arXiv 2509.22469](https://arxiv.org/html/2509.22469v2)
- Energy-Aware MAPPO with depletion safety constraints (MDPI Robotics 2026): battery depletion as a constraint in a constrained Dec-POMDP. — [doi 10.3390/robotics15050095](https://doi.org/10.3390/robotics15050095)

### Inferences
- The project's fixed 20% allocator reserve and 5% robot floor are a deterministic surrogate for a chance constraint. Replacing the 20% with "P(battery − mission·drain ≥ floor) ≥ 1−ε" using a per-robot drain distribution is a direct, feasible extension, but it is an application of Ponda/Yang-Chakraborty/Asghar-style formulations.
- The novelty angle, if any, is the coupling: learned per-robot drain posterior → chance-constrained eligibility → reactive abort as a backstop, with measured trade-off between ε, handoff count and robots lost.

### Gaps
- No CVaR-specific battery MRTA paper found in this pass.
- RESCUE's reallocation mechanism unconfirmed (PDF unreadable via fetch).

---

## Q4. Task splitting / partial completion / progress transfer between robots

### Takeaway
Progress-preserving handoff is explicitly studied (Texas A&M hand-off framework assumes no progress lost; Calvo & Capitan T-RO 2025 allow fragmented/relayed tasks; relay pickup-and-delivery chains). The project's "redo the whole task" is the weaker baseline; adding progress transfer would bring it to par with prior work, not beyond it.

### Cited Findings
- Hand-off framework assuming zero progress lost; suited to exploration/coverage tasks. — [core.ac.uk](https://core.ac.uk/download/187128024.pdf)
- Calvo & Capitan (T-RO 2025): tasks that can be fragmented or relayed between robots, plus a category that cannot (coalition tasks). — [arXiv 2411.02062](https://arxiv.org/abs/2411.02062)
- DELIVER (arXiv 2025): Voronoi-based relay planning — each robot covers a segment of a pickup-and-delivery chain and hands over at computed transfer points via ROS messages. — [arXiv 2508.19114](https://arxiv.org/pdf/2508.19114)
- Collaborative delivery by energy-sharing (ALGOSENSORS 2017): agents transfer energy when co-located. — [PDF](https://www.lri.fr/~bampas/papers/algosensors2017-delivery.pdf)
- CARE (UConn): complete coverage under robot failures, reallocation by task worth, remaining energy, location. [presentation only] — [CARE slides](https://linkslab.engr.uconn.edu/wp-content/uploads/sites/246/2020/09/CARE_Presentation.pdf)
- Warehouse-robot patent: incomplete transport/picking tasks handed to a higher-charge robot before shutdown. — [USPTO PDF 12600568](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12600568)

### Inferences
- Easy project extension: store `work_done` on a released task so the next robot only pays `work_cost − work_done` (and the allocator re-costs accordingly). Then compare total energy wasted with vs without progress transfer — a measurable result the repo could own.

### Gaps
- Did not search the formal "divisible task" / "task splitting" MRTA literature (e.g., divisible-load or split-delivery VRP) — follow-up needed.

---

## Q5. Refusal/rejection loops and oscillation in auction-based reallocation — named in prior work?

### Takeaway
I found no source that names the specific "robot refuses → task re-offered to same robot → refuses again" loop. Related phenomena are known in general terms: CBBA's convergence guarantee depends on its bid structure (diminishing marginal gain) and dynamic/asynchronous variants need extra machinery; event-triggered rescheduling with "bounded trigger frequency" (Li et al. 2026) is a guard against excessive re-planning. The project's retry guard (exclude robot until +10% battery) is akin to a tabu list / hysteresis, standard engineering, but documenting the bug (12,000+ handoffs) is a useful, honest lesson rather than a research contribution.

### Cited Findings
- CBBA: alternating bundle-building and consensus; conflict-free assignments within bounded iterations; provably good approximate solutions. — [MIT ACL CBBA page](https://acl.mit.edu/projects/consensus-based-bundle-algorithm); [How et al. decentralized planning PDF](https://dspace.mit.edu/bitstream/handle/1721.1/58889/How_Decentralized%20planning.pdf?sequence=1)
- Static CBBA requires full re-solving to allocate a new task (relevant to dynamic arrival). — [Emergent Mind topic page](https://www.emergentmind.com/topics/consensus-based-bundle-algorithm-cbba) [aggregator]
- Li et al. 2026 explicitly bound rescheduling trigger frequency in their event-triggered auction. — [arXiv 2603.21545](https://arxiv.org/abs/2603.21545)
- Auction algorithm sensitivity for MRTA (arXiv 2023) — possibly relevant to instability under cost perturbation [not read]. — [arXiv 2306.16032](https://arxiv.org/pdf/2306.16032)

### Inferences
- The loop arises because the allocator's cost model (nominal drain) and the robot's (private drain) disagree — a model-mismatch / information-asymmetry oscillation. Prior work avoids it implicitly by either sharing the true cost (bidder computes its own bid, as in CBBA/SSI auctions where the robot bids with its own cost) or by robustness margins. In a true auction where each robot bids with its own drain, the loop would not occur; it is an artifact of a central allocator with a hidden robot-side veto. That is worth stating honestly.
- [unverified, from memory] CBBA convergence relies on "diminishing marginal gains" of scoring functions; violations can cause non-convergence — check Choi, Brunet & How, IEEE T-RO 2009 before citing.

### Gaps
- No paper found explicitly naming refuse/re-offer oscillation or proposing a battery-gain-based retry guard. Search was limited (2 queries); a targeted search for "task rejection" / "chattering" / "tabu" in market-based MRTA (e.g., TraderBots, Dias et al.) is recommended.

---

## Q6. Which combinations appear NOT yet studied (candidate novelty / extensions)?

### Takeaway
Individually, every component of the project exists in literature. The combination that I could not find in any single paper is: **hidden heterogeneous per-robot drain, learned online from execution and fed back into a central auction's bids and a chance-constrained eligibility test, with predictive mid-task abort as a backstop, retry/hysteresis guard, and progress-preserving re-auction — evaluated on a ROS 2 fleet of ~18 robots.** This is an integration/novel-combination claim, appropriate for a student project, not a fundamental algorithmic novelty.

### Cited Findings (what each nearest neighbour lacks, per abstracts)
- Li et al. 2026: energy-deviation rescheduling, but physics model, not learned per-robot drain; no chance constraint. — [arXiv 2603.21545](https://arxiv.org/abs/2603.21545)
- Asghar/Tokekar group 2022: chance-constrained battery risk, but recharging rendezvous, not task re-auction with learned drain. — [arXiv 2209.06308](https://arxiv.org/abs/2209.06308v1)
- Ponda/How 2012: chance-constrained distributed auction, not battery-handoff-specific. — [MIT DSpace](https://dspace.mit.edu/handle/1721.1/81757)
- Calvo & Capitan 2025: relay/recharge with online repair; uncertainty modelling not stated in abstract. — [arXiv 2411.02062](https://arxiv.org/abs/2411.02062)
- Texas A&M handoff theses: progress-preserving, predictive handoff, but helper/worker roles, no learned energy. — [core.ac.uk](https://core.ac.uk/download/187128024.pdf)
- RESCUE 2025: resource uncertainty + safe return guarantees, MCTS not auction. — [Dagstuhl](https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.ECRTS.2025.5)
- AURA 2025: proactive uncertainty-aware auction, uncertainty in task needs not energy. — [arXiv 2509.22469](https://arxiv.org/html/2509.22469v2)

### Inferences — feasible extensions, ranked by effort/value
1. **Online drain estimation fed to allocator** (low effort, highest novelty value): per-robot estimator (RLS or Normal-Normal Bayesian on observed/nominal energy ratio) published on `/robot_states`; allocator uses estimated drain in bid and reserve. Metric: handoffs, refusals, wasted energy, robots lost vs current policy and vs oracle drain.
2. **Chance-constrained eligibility** (medium): replace fixed 20% reserve with P(success) ≥ 1−ε using drain posterior; sweep ε to plot throughput vs handoffs vs failures (cf. Ponda 2012, Asghar 2022 as baselines conceptually).
3. **Progress transfer** (low): `work_done` carried with released task; measure energy saved vs redo-from-scratch (cf. Mishra thesis assumption).
4. **Retry-guard analysis** (low): characterise loop frequency vs drain variance with/without guard and with learned drain (the learned drain should make the guard nearly redundant — a nice empirical result).
5. **Decentralised self-bidding comparison** (medium): robots bid with private drain (CBBA/SSI style) — expected to eliminate refusal loops; compare with central + veto.

### Gaps
- Novelty assessment is bounded by abstract-level reading and ~19 queries; a systematic Scholar/IEEE Xplore search ("battery-aware task reallocation", "energy uncertainty auction robots", "learned energy model task allocation") is needed before claiming "not yet studied" in writing. Phrase any claim as "we did not find prior work that combines ...".
- B-HTA (Advaith & Tiwari, ICC 2024), the project's stated anchor paper, was not verified in this pass.
