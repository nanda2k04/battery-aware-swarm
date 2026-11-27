# Energy-/Battery-Aware Multi-Robot Task Allocation: Auction, Market and Consensus Prior Art

Scope: prior work for each idea in the student allocator (central greedy auction over idle robots; eligibility = battery minus (travel to task + work + travel to nearest charger) must stay at or above a 20% reserve; bid = distance + 5·energy% + 10·workload; priority ordering; infeasible-task marking; linear energy proportional to distance). Reference paper: B-HTA (Advaith & Tiwari, ICC 2024). Research date: Nov 2026. About 17 tool calls. Several full texts were paywalled, so method details come from abstracts where noted.

## Q1. What is B-HTA (Advaith & Tiwari, ICC 2024), and what exactly does it do?

### Takeaway
B-HTA exists and is indexed on IEEE Xplore. It is a two-layer method: a centralized layer assigns tasks by warehouse zone, and a decentralized in-zone market auction factors each robot's battery level into assignment. Its abstract reports more balanced allocation and fewer recharging instances than a fully centralized approach and other decentralized auction methods. I could not retrieve the full text, so the exact bid formula, metrics and numbers are unverified here.

### Cited Findings
- Title: "Battery-Aware Hierarchical Task Allocation in Multi-Robot Systems for Intelligent Warehouse Control", IEEE Xplore document 10883748 — [IEEE Xplore](https://ieeexplore.ieee.org/document/10883748)
- Abstract summary: a higher-level centralized layer does zone-wise task allotment. A lower-level decentralized layer uses a market auction within each zone and accounts for each robot's battery level. Simulations show more balanced allocation and fewer recharging instances than a fully centralized approach and other decentralized auction-based methods — [IEEE Xplore](https://ieeexplore.ieee.org/document/10883748); [Bohrium listing (Anuj Tiwari)](https://www.bohrium.com/scholar/5733Y985/Anuj_Tiwari)
- Venue and date: search metadata lists it as a 2024 Tenth Indian Control Conference (ICC) paper. A ResearchGate entry dates it to December 2024 and names Advaith P. N. and Anuj Tiwari as authors. This is secondary metadata only; the IEEE page did not render for direct confirmation — [IEEE Xplore](https://ieeexplore.ieee.org/document/10883748)

### Inferences
- From the abstract, B-HTA's evaluation metrics appear to be allocation balance and number of recharging instances, with a centralized approach and other decentralized auctions as baselines.
- The brief's description of the bid (α·cost − (1−α)·remaining charge), k-means zoning and the charging-task threshold match the abstract's high-level structure, but I could not verify them against the paper text.
- B-HTA already covers the core ideas "battery in the auction bid", "balanced allocation" and "go charge below a threshold". The student project's differences (central rather than zone-and-peer auction, a hard return-to-charger feasibility reserve, and robot-side re-checks with handoff) are differences in mechanism, not new concepts.

### Gaps
- Exact B-HTA bid equation, α value, zoning method (k-means), robot and task counts, and quantitative results could not be verified because the full text was paywalled and the IEEE page did not render. The team should confirm these from their own copy of the PDF.
- I did not confirm whether B-HTA's bid or feasibility includes return-to-charger energy.

## Q2. Which papers put battery/energy into auction bids or use it as a feasibility constraint, including return-to-charger energy?

### Takeaway
Energy in bids and energy as a feasibility constraint are both well established. Examples: market-based recharging (CMU, about 2012); an energy-weighted bid for balanced allocation (Lee et al., 2013); energy-aware distributed auctions with recharge planning, where a task's cost includes the return to the bin (Latif et al., SWARM 2022); fuel-limited CBBA (Whitten et al., ACC 2011); and physics-based energy bids in sequential single-item (SSI) auctions (Li et al., arXiv 2026). Reserving energy for the trip back to a charger is also common: CBBA variants force a docking station at the end of each plan, and adaptive energy thresholds decide when to visit a battery stockpile (Bagchi et al., RAS 2024).

### Cited Findings
- **Latif, Gui, Munir, Parasuraman (arXiv 2112.15282, 2021; accepted at SWARM 2022)**, "Energy-Aware Multi-Robot Task Allocation in Persistent Tasks": an energy-conscious distributed task allocation algorithm for continuous foraging. It aims to minimize transit time to the charging station and recharge time, and to maximize robot lifetime. It beats a greedy baseline (closest bin, recharge to full), but the abstract gives no figures — [arXiv](https://arxiv.org/abs/2112.15282)
  - Search-engine summary of the full text: a distributed auction that handles recharge planning and task allocation together, with deadlock avoidance. Each task's cost is the battery needed to collect it and return to the bin. I did not read this in the full text myself — [arXiv PDF](https://arxiv.org/pdf/2112.15282)
- **"Market-based Coordination of Recharging Robots" (CMU Robotics Institute, about 2012)**: a market-based, charge-aware distributed algorithm that factors battery life into task allocation and reportedly outperforms earlier recharging strategies. The page now returns 404, so authors and venue are unverified — [CMU RI](https://ri.cmu.edu/?p=7579)
- **Lee, Han, Kim (RiTA 2012; Springer AISC vol. 208, pp. 549–559, 2013; DOI 10.1007/978-3-642-37374-9_53)**: a market-based multi-agent framework that allocates tasks using robot capabilities, task requirements and remaining energy. A bid weight spreads tasks so that particular robots are not overused. Tested on a simulated cleaning mission — [SeoulTech Pure](https://pure.seoultech.ac.kr/en/publications/market-based-multiagent-framework-for-balanced-task-allocation/)
- **Whitten et al. (ACC 2011), CBBA extension**: models each agent's remaining fuel mass and burn rate, which together bound the maximum remaining flight time. In other words, fuel acts as a feasibility constraint inside a consensus auction — [ACC 2011 proceedings PDF](https://skoge.folk.ntnu.no/prost/proceedings/acc11/data/papers/0813.pdf)
- **EPFL DISAL student project (2025–26)**: compares CBBA with Hoplites for drone inspection. Each plan ends at a docking station, so the return-to-base leg is part of the plan. This is a student project, not peer-reviewed — [EPFL DISAL](https://disalw3.epfl.ch/teaching/student_projects/ay_2025-26/ws/DISAL-SP203_summary.pdf)
- **Li, Bakshi, Chu, Li, Chen (UT Austin; arXiv 2603.21545, Mar 2026)**: SSI auction where the bid is b_i(t) = E(q_i→pickup, unloaded) + E(pickup→dropoff, payload). E is a closed-form physics model: rolling friction μ(M+w)g·d plus a kinetic term, divided by motor efficiency η. Across 505 scenarios (2–20 robots, up to 100 tasks), energy- and distance-based bids saved 11.8% energy on average versus nearest-task allocation. The paper notes that fleet-level methods usually rely on "simplified energy surrogates" such as distance-proportional or battery-level approximations — [arXiv HTML](https://arxiv.org/html/2603.21545v1)
- **Bagchi, Nair, Das (Robotics and Autonomous Systems vol. 180, Oct 2024; DOI 10.1016/j.robot.2024.104762)**: decentralized dynamic MRTA for tasks that arrive at runtime. It considers energy both at allocation time and during execution, and uses a decentralized adaptive energy threshold to decide whether to visit a battery stockpile after each task. Conflicts are resolved by mobile agents rather than auctions. Evaluated in Webots and Tartarus — [Bohrium](https://www.bohrium.com/paper-details/on-a-dynamic-and-decentralized-energy-aware-technique-for-multi-robot-task-allocation/1055807886602534954-2579)
- **Zitouni, Maamri, Zitouni (Int. J. Artificial Intelligence 17(1):102–138, 2019)**: MRTA with energetic, spatial and temporal constraints, where energy is a hard constraint — [IJAI PDF](https://www.aut.upt.ro/~rprecup/IJAI_60.pdf); related distributed version: [AGH CSCI journal](https://journals.agh.edu.pl/csci/article/view/3427)
- **Tang et al. (2018)**: an auction-based allocation scheme under limited energy resources. Details unverified; only a Scribd copy was found — [Scribd](https://www.scribd.com/document/385539067/Tang)
- **Notomista et al. (arXiv 1903.08641)**: robots choose tasks considering the energy needed to execute them, alongside global allocation specifications — [arXiv](https://arxiv.org/pdf/1903.08641)
- **Notomista, Mayya, Emam, et al., Egerstedt (arXiv 2105.05586, 2021)**: an online optimization framework that minimizes robots' energy consumption at each time step, with task priorities as constraints, aimed at long-duration autonomy and survivability. Validated in simulation and on real robots. It is optimization-based, not an auction — [arXiv](https://arxiv.org/abs/2105.05586)
- **Calvo & Capitan (IEEE Transactions on Robotics, 2025; arXiv 2411.02062)**: heterogeneous MRTA for long-endurance missions with limited batteries. Robots can recharge, and tasks can be fragmented or relayed between robots. Uses an MILP plus a heuristic, with online plan repair — [arXiv](https://arxiv.org/abs/2411.02062)
- **Fleet-Level Battery-Health-Aware Scheduling for AMRs (arXiv 2603.22731, 2026)**: an MILP and hierarchical matheuristic that jointly chooses assignments, charging decisions and access to shared chargers, and accounts for battery degradation. Not an auction — [arXiv](https://arxiv.org/pdf/2603.22731)
- **Hu, He, Shen (Frontiers in Neurorobotics, 2023)**: multi-AGV warehouse scheduling with battery constraints, split into a task-assignment layer and a path-planning layer — [PMC](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC9868608/)
- **Drones 2026 (event-triggered bid assignment)**: scores tasks partly on predicted energy and reports 4.3% and 3.0% energy savings versus auction and CBBA baselines — [MDPI Drones PDF](https://mdpi-res.com/d_attachment/drones/drones-10-00684/article_deploy/drones-10-00684.pdf)
- **EPJ Conf. 2026 (e-puck swarm in Webots)**: robots choose task aisles from their battery percentage, with a 30% charging threshold and decentralized logic — [EPJ Conf](https://www.epj-conferences.org/articles/epjconf/pdf/2026/10/epjconf_gcmm2025_03003.pdf)

### Inferences
- These are **not novel**: energy or battery terms in bids (CMU about 2012, Lee 2013, B-HTA 2024, Li 2026); energy as a hard eligibility constraint (Whitten 2011, Zitouni 2019); counting the return trip to a charger or bin in a task's energy cost (Latif 2021/22; CBBA docking-station plans); and going to charge below a threshold (B-HTA, Bagchi 2024, EPJ 2026).
- The linear, distance-proportional energy model is exactly the "simplified energy surrogate" that Li et al. (2026) criticize. It is a known limitation and should be presented as one.
- A plausible small contribution is the combination: a hard reserve of 20% after a full mission (travel, work, nearest-charger return), plus a robot-side re-check using a hidden per-robot drain factor, plus mid-task abort, give-back and re-auction. I found no paper that specifically pairs a central allocator with robot-side give-back caused by heterogeneous, unknown drain. Absence in about 17 searches is weak evidence, so treat this as "not found", not "novel".

### Gaps
- I did not find a paper that explicitly matches "abort mid-task, return the task, re-auction it to a robot that can finish". Related ideas include task relay and fragmentation (Calvo & Capitan 2025) and re-auction in market-based MRTA. A targeted search ("task reallocation battery failure re-auction") is still needed.
- Whitten et al. 2011 fuel-CBBA: the title and authors came from a search snippet and were not read in full.
- The CMU recharging report's authors and year are unverified because the page returns 404.

## Q3. Which surveys and taxonomies classify energy-aware MRTA?

### Takeaway
The canonical taxonomies are Gerkey & Matarić (2004: ST/MT, SR/MR, IA/TA), Korsah, Stentz & Dias iTax (IJRR 2013, adding interrelated utilities and constraints), and Nunes, Manner, Mitiche & Gini (RAS 2017, adding temporal and ordering constraints). None of them treats energy as a first-class axis. The student allocator is ST-SR-IA (single-task robots, single-robot tasks, instantaneous assignment, repeated online). Recent surveys from 2025–2026 do address energy, charging and battery management.

### Cited Findings
- **Gerkey & Matarić (2004)**: the baseline MRTA taxonomy, with axes for single- versus multi-task robots, single- versus multi-robot tasks, and instantaneous versus time-extended assignment. It assumes independent tasks — [arXiv 2207.09650 summary](https://ar5iv.labs.arxiv.org/html/2207.09650)
- **Korsah, Stentz, Dias, "A comprehensive taxonomy for multi-robot task allocation", IJRR 32(12):1495–1512, 2013, DOI 10.1177/0278364913496484**: extends Gerkey & Matarić to interrelated utilities and constraints, and maps categories to operations-research models — [CMU RI](https://www.ri.cmu.edu/publications/a-comprehensive-taxonomy-for-multi-robot-task-allocation); [Crossref](https://api.crossref.org/works/10.1177%2F0278364913496484)
- **Nunes, Manner, Mitiche, Gini, "A taxonomy for task allocation problems with temporal and ordering constraints", RAS vol. 90, 2017** — [UMN PDF](https://www-users.cs.umn.edu/~gini/papers/NunesRAS.pdf). Li et al. (2026) cite it as noting that auction mechanisms lack physics-based cost models — [arXiv 2603.21545](https://arxiv.org/html/2603.21545v1)
- **Hamidoğlu, Elghirani, Gül, Kadry, "A Survey of Hybrid Energy-Aware and Decentralized Game-Theoretic Approaches in Intelligent MRTA", Computers, Materials & Continua 87(3), 2026, DOI 10.32604/cmc.2026.077060**: covers taxonomy, static and dynamic allocation, coalition formation, energy-harvesting robotic networks and game-theoretic MRTA — [Tech Science](https://www.techscience.com/cmc/online/detail/26256)
- **Meseguer Valenzuela & Blanes Noguera, "Task Allocation in Mobile Robot Fleets: A review" (arXiv 2501.08726, Jan 2025)**: treats energy minimization as a central objective and reviews AI-based methods — [arXiv](https://arxiv.org/abs/2501.08726v1)
- **A review of MRTA with battery-management constraints (Crossref DOI 10.7148/2025-0448)**: argues that fleet allocation models often ignore battery limits and charging or swapping, which reduces availability. Authors and venue were not confirmed — [Crossref](https://api.crossref.org/works/10.7148%2F2025-0448)
- **Springer Current Robotics Reports MRTA survey (DOI 10.1007/s43154-022-00087-4, 2022)**: covers centralized versus decentralized MRTA but is not energy-focused — [Springer PDF](https://link.springer.com/content/pdf/10.1007%2Fs43154-022-00087-4.pdf)
- **Market-based multi-robot coordination survey (Dias et al., CMU)** and a 2022 J. Intelligent & Robotic Systems systematic review of market approaches — [CMU RI](https://ri.cmu.edu/?p=9369); [Springer JIRS](https://link.springer.com/content/pdf/10.1007/s10846-022-01803-0.pdf)
- **Frontiers in Robotics and AI research topic** "Resource- and Energy-Aware Multi-Robot Operations: Scheduling, Recharging, and Long-Horizon Persistence" (call for papers): covers recharge orchestration, mobile chargers and opportunity charging. It signals that the area is active — [Frontiers](https://www.frontiersin.org/research-topics/74372/resource--and-energy-aware-multi-robot-operations-scheduling-recharging-and-long-horizon-persistenceundefined)

### Inferences
- Under Gerkey & Matarić / iTax, the project is an ST-SR-IA problem (instantaneous assignment, repeated at 5 Hz) with cross-schedule-dependency-free utilities. That is the easiest and most-studied class. The energy reserve adds a per-robot resource constraint, which iTax handles under constraints rather than as a new class.

### Gaps
- I could not open the full texts of the 2025–2026 surveys to extract any energy-specific sub-taxonomy.
- I did not locate a survey dedicated solely to "MRTA with recharging" in a peer-reviewed journal. The Crossref 10.7148/2025-0448 item may be one, but its details are unverified.

## Q4. Is there prior art for workload or fairness balancing terms in bids?

### Takeaway
Yes. Lee, Han & Kim (2013) use a bid weight explicitly to spread tasks and avoid overusing particular robots, tied to energy level. B-HTA (2024) reports "more balanced allocation" as a result. Group auctions and Eisenberg–Gale market formulations also address workload balance and fairness. A "+10 × completed tasks" penalty is a simple instance of an established idea.

### Cited Findings
- Lee, Han, Kim (2013): a bid weight distributes tasks evenly so that particular robots are not used too often, with energy-level awareness — [SeoulTech Pure](https://pure.seoultech.ac.kr/en/publications/market-based-multiagent-framework-for-balanced-task-allocation/)
- B-HTA (2024): a battery-aware market auction gives "more balanced allocation" — [IEEE Xplore](https://ieeexplore.ieee.org/document/10883748)
- Group-based auctions for surveillance report balanced workload across auctioneers — [Academia.edu](https://www.academia.edu/109353274/Robust_Multi_robot_Task_Assignment_in_Surveillance)
- DISPATCH (arXiv 2511.17915, preprint): extends the Eisenberg–Gale market-equilibrium framework with spatial travel costs to trade off efficiency and fairness — [arXiv](https://arxiv.org/html/2511.17915v2)
- Liu & Shell (RSS 2013): a market-based method with optimal assignments, in contrast to heuristic mechanisms — [RSS IX](https://roboticsproceedings.org/rss09/p33.html)
- Workload balancing in multi-robot aircraft assembly using auctions (Tereshchuk et al.) — [arXiv 1902.08905](https://arxiv.org/pdf/1902.08905)

### Inferences
- Using a count of *completed tasks* as the workload proxy, rather than queued tasks or energy used, is a design choice but not novel in kind. The weights (1, 5, 10) are hand-tuned. Without an ablation the project cannot claim they improve fairness.

### Gaps
- I found no single canonical "fairness term" formula; prior work splits between bid weighting and equilibrium or utility approaches.

## Q5. What prior work does decentralized peer-to-peer bidding with battery or energy (CBBA, PI, DMCHBA, etc.)?

### Takeaway
CBBA with fuel or energy constraints exists (Whitten et al., 2011), and CBBA plans ending at docking stations have been used. Recent CBBA variants (2024–2026) handle reallocation and energy-aware bidding. Decentralized energy-aware allocation without auctions also exists (Bagchi 2024; Latif 2022). I could not verify specific battery-aware versions of the PI algorithm or DMCHBA in this session.

### Cited Findings
- Fuel-constrained CBBA (Whitten et al., ACC 2011) — [PDF](https://skoge.folk.ntnu.no/prost/proceedings/acc11/data/papers/0813.pdf)
- CBBA with docking-station end-of-plan constraint versus Hoplites (EPFL student project) — [EPFL](https://disalw3.epfl.ch/teaching/student_projects/ay_2025-26/ws/DISAL-SP203_summary.pdf)
- Improved CBBA for heterogeneous multi-UAV reallocation after damage (Drones 2024) — [OUCI](https://ouci.dntb.gov.ua/works/4LMZ3E6l)
- SECBBA, a deadlock-free CBBA for heterogeneous UAV swarms under multiple constraints (Aerospace 2026, DOI 10.3390/aerospace13070601) — [CiteDrive](https://www.citedrive.com/en/discovery/distributed-task-allocation-and-trajectory-planning-for-heterogeneous-uav-swarms-in-multi-constraint-environments/)
- An event-triggered energy-aware bid assignment beats CBBA by 3.0% in energy, and its authors note that standard CBBA does not recompute residual-energy pressure at each disturbance (Drones 2026) — [MDPI](https://mdpi-res.com/d_attachment/drones/drones-10-00684/article_deploy/drones-10-00684.pdf)
- Distributed energy-aware auction with recharge planning (Latif et al., SWARM 2022) — [arXiv](https://arxiv.org/abs/2112.15282)
- Decentralized adaptive energy threshold with mobile-agent conflict resolution (Bagchi et al., RAS 2024) — [Bohrium](https://www.bohrium.com/paper-details/on-a-dynamic-and-decentralized-energy-aware-technique-for-multi-robot-task-allocation/1055807886602534954-2579)
- Decentralized game-based auction for scheduling robotic EV chargers under uncertain demand — [AMiner](https://aminer.org/pub/667cf16401d2a3fbfce63907/decentralized-game-based-auction-algorithm-for-scheduling-robotic-chargers-to-service-evs)

### Inferences
- The project's central allocator is a step *back* from both B-HTA (decentralized in-zone auction) and CBBA-style consensus. The project docs already state this honestly, and they should keep saying it.

### Gaps
- The Performance Impact (PI) algorithm (Zhao, Wang, Chen and follow-ups) and DMCHBA: I found no source in this session showing a battery- or recharge-aware variant, and I did not verify their original citations. Searches for "PI algorithm energy battery" returned nothing relevant.
- The original CBBA paper (Choi, Brunet, How, IEEE T-RO 2009) and TeSSI (Nunes & Gini, AAAI 2015) were not directly fetched. Their citations are well known but unverified here.

## Q6. Which open problems do recent works name explicitly (uncertain energy, heterogeneous drain, online learning, etc.)?

### Takeaway
The open problems named in the literature are: physics-based or non-linear energy models instead of distance surrogates; stochastic or uncertain energy use (most MRTA scheduling is deterministic); recharge-aware auctions and auctions with schedules; limited-energy and energy-harvesting MRTA; learning-based real-time decentralized MRTA; joint allocation with charger access and battery degradation; and hardware validation. The project's hidden per-robot drain factor touches the "uncertain energy" gap, but only with a simple heuristic: re-cost, refuse or abort, and give back the task.

### Cited Findings
- Li et al. (2026): no prior work integrates physics-based energy bids, direction- and payload-dependent costs, and event-triggered rescheduling together. Fleet-level methods use "simplified energy surrogates" (distance-proportional or battery-level). Auctions lack physics-based cost models. Hardware and collision-aware allocation are future work — [arXiv](https://arxiv.org/html/2603.21545v1)
- Asghar, Shi, Karapetyan et al. (arXiv 2209.06308, 2022): UAV energy use is stochastic, and prior deterministic multi-robot scheduling ignored this. They pose a chance-constrained recharging-rendezvous ILP that keeps the probability of no battery failure above a tolerance. Task order is fixed, so open task assignment is not covered — [arXiv](https://arxiv.org/pdf/2209.06308); [ar5iv](https://ar5iv.labs.arxiv.org/html/2209.06308)
- Hamidoğlu et al. (2026) list as open questions: MRTA with limited energy sources or harvesting; energy-efficient decentralized game-theoretic MRTA; and hybrid learning-based models for real-time, large-scale MRTA — [Tech Science](https://www.techscience.com/cmc/online/detail/26256)
- A 2024 paper (per search summary) notes that MILP formulations model heterogeneous robots and battery constraints but not recharges, and that auction methods rarely consider schedules or task-ordering constraints. I could not identify which paper this is, so it is unverified — [search result cluster incl. arXiv 2411.02062](https://arxiv.org/abs/2411.02062)
- A Crossref-indexed review says battery limits and charging or swapping are often ignored in fleet allocation models — [Crossref](https://api.crossref.org/works/10.7148%2F2025-0448)
- Battery health and degradation in fleet scheduling is still emerging (arXiv 2603.22731, 2026) — [arXiv](https://arxiv.org/pdf/2603.22731). A 2026 offline MRTA paper models drain with Peukert's law (non-linear) — [alphaXiv 2602.13866](https://www.alphaxiv.org/abs/2602.13866.md)
- The Frontiers research topic lists recharge orchestration, mobile chargers and opportunity charging as current themes — [Frontiers](https://www.frontiersin.org/research-topics/74372/resource--and-energy-aware-multi-robot-operations-scheduling-recharging-and-long-horizon-persistenceundefined)

### Inferences
- Gaps the project could legitimately point toward (but does not yet close): (a) heterogeneous, unknown per-robot drain that the allocator never sees, handled through robot-side refusal and re-auction rather than probabilistic constraints; (b) a retry-exclusion rule that prevents refusal loops, which I did not see discussed in the auction literature I found; (c) no charger queues, non-linear battery model, learning or decentralization, all of which the literature flags as open and the project lists as limitations.
- An honest positioning: "a working ROS 2 implementation that combines known ideas (energy-feasible eligibility with return-to-charger reserve, energy- and workload-weighted greedy auction, threshold charging), plus robot-side give-back under hidden drain heterogeneity." No algorithmic novelty should be claimed against B-HTA, Latif 2022, Lee 2013 or fuel-CBBA.

### Gaps
- I found no source that explicitly names "heterogeneous, unknown per-robot drain rates in auction-based MRTA" as an open problem. The closest is stochastic energy in recharging rendezvous (Asghar et al., 2022).
- I did not search for MRTA papers that learn drain online (for example Bayesian or adaptive estimation of energy per distance). This is a candidate follow-up search.
