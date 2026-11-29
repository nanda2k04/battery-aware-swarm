# Related work: a survey beyond the core references

This survey was compiled on 2026-11-29. It maps each feature in the codebase to published work
and adds to the papers in [`REFERENCES.md`](REFERENCES.md), without replacing them.

**How sources were checked:** venues and DOIs were confirmed against publisher pages (IEEE
Xplore, Springer, AAAI, Elsevier), Crossref, OpenAlex, or university repositories. Each entry is
labelled with its status:

- **Peer-reviewed:** confirmed published in a journal or conference.
- **Preprint:** arXiv only. No journal or conference version was found, so it can be cited as a preprint only.
- **Classic:** a standard, widely cited reference that Calvo & Capitán 2025 already cites (traced in `REFERENCES.md`).

Only titles, venues and abstracts were checked. Read a paper's full text before quoting it.

---

## 1. Battery- and energy-aware task allocation (the project's core)

*Code:* `core/energy.py` (`mission_energy`, `affordable`) and the bid in `core/allocator.py`.

| Paper | Venue | Status | Relevance to this project |
|---|---|---|---|
| M. Dilefeld, T. Claus, F. Herrmann. *Review: Multi-robot task allocation with battery management constraints in intralogistics* | ECMS 2025 (European Conference on Modelling and Simulation), pp. 448–454 · [doi:10.7148/2025-0448](https://api.crossref.org/works/10.7148%2F2025-0448) · [TU Dresden record](https://fis.tu-dresden.de/portal/en/publications/review(402e2dd7-60ed-4370-a5d3-604f3e2e5b6c).html) | Peer-reviewed | **The most directly relevant survey.** It finds that most AGV/AMR allocation work ignores battery capacity and charging, which is the gap this project targets. Useful for framing the motivation. |
| H. Aziz, A. Pal, A. Pourmiri, F. Ramezani, B. Sims. *Task Allocation using a Team of Robots* | Current Robotics Reports, 2022 · [doi:10.1007/s43154-022-00087-4](https://link.springer.com/article/10.1007/s43154-022-00087-4) | Peer-reviewed | A recent general survey of MRTA, covering centralised and decentralised methods. Good to cite alongside Korsah 2013. |
| A. Meseguer Valenzuela, F. Blanes Noguera. *Task Allocation in Mobile Robot Fleets: A review* | [arXiv:2501.08726](https://arxiv.org/abs/2501.08726), 2025 | Preprint | Reviews 52 papers on allocation in mobile robot fleets, with energy consumption as a key criterion. |
| M. Goutham, S. Stockar. *Resilient Fleet Management for Energy-Aware Intra-Factory Logistics* | [arXiv:2403.11034](https://arxiv.org/abs/2403.11034), 2024 | Preprint | Uses Monte Carlo Tree Search to reallocate tasks in real time across a battery-powered factory fleet. It is an alternative to our re-auction-on-abort design. |
| G. Notomista, S. Mayya, Y. Emam, C. Kroninger, A. Bohannon, S. Hutchinson, M. Egerstedt. *A Resilient and Energy-Aware Task Allocation Framework for Heterogeneous Multi-Robot Systems* | [arXiv:2105.05586](https://arxiv.org/abs/2105.05586) (published in IEEE T-RO 2022) | Preprint (journal version not re-checked here) | Treats online energy-aware allocation as an optimisation problem, where we use an auction. A good contrast for "why an auction". |
| *TRAITS*: offline MRTA for warehouse robots with battery constraints | [arXiv:2602.13866](https://www.arxiv.org/pdf/2602.13866), 2026 | Preprint | Models battery drain with **Peukert's law** (non-linear). This directly addresses our stated limitation of a linear battery model. |
| *MRTAgent*: real-time warehouse MRTA with coordinated heterogeneous plays | [arXiv:2502.16079](https://arxiv.org/abs/2502.16079), 2025 | Preprint | A reinforcement-learning allocator that handles battery management and collision avoidance. A learning-based alternative to our rule-based gate. |
| L. Zhen, Q. Zhang, Z. Tan, S. Wang. *Scheduling AGVs in ports with battery charging and swapping* | IISE Transactions 57(10):1245–1262, 2025 · [RePEc](https://ideas.repec.org/a/taf/uiiexx/v57y2025i10p1245-1262.html) | Peer-reviewed | Combines assignment, task sequencing and charging/swapping in one model (MILP). It covers **charger queues**, which our model leaves out because bays are unlimited. |

## 2. Chance-constrained / risk-bounded allocation

*Code:* the risk gate, `EnergyModel.affordable` / `planned_need`, P(end < 5 %) ≤ ε.

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| F. Yang, N. Chakraborty. *Algorithm for Multi-Robot Chance-Constrained Generalized Assignment Problem with Stochastic Resource Consumption* | IEEE/RSJ IROS 2020, pp. 4329–4336 · [doi:10.1109/IROS45743.2020.9341726](https://api.crossref.org/works/10.1109%2FIROS45743.2020.9341726) · [PDF](https://ras.papercept.net/images/temp/IROS/files/1762.pdf) | Peer-reviewed (IEEE) | **The closest IEEE match to our risk gate.** Each robot has a battery budget, task consumption is random, and assignment must keep the budget satisfied with high probability (each robot solves a chance-constrained knapsack). Our gate is a simpler per-mission version: a normal approximation, one task at a time. **Added to `REFERENCES.md` as #8.** |
| F. Yang, N. Chakraborty. Chance-constrained joint path planning and task assignment | IEEE MRS 2019 · [PDF](https://yangfan.github.io/assets/pdf/MRS2019.pdf) | Peer-reviewed (IEEE) | Extends the chance constraint to random travel costs. Relevant because our uncertainty is in drain per unit distance travelled. |
| S. Ponda, L. Johnson, J. How. *Distributed chance-constrained task allocation for autonomous multi-agent teams* | American Control Conference 2012 · [IEEE Xplore 6315626](https://ieeexplore.ieee.org/document/6315626/authors) | Peer-reviewed (IEEE) | The earliest chance-constrained auction. It divides a global risk budget among agents. `REFERENCES.md` already mentions it but doesn't list it. |
| A. B. Asghar et al., 2022 (already reference #3) | arXiv:2209.06308 | Preprint | Already cited. |

## 3. Market/auction-based allocation and finish-time (time-extended) bids

*Code:* the `plan()` auction and `queue_ahead` finish-time bids in `core/allocator.py`.

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| M. B. Dias, R. Zlot, N. Kalra, A. Stentz. *Market-Based Multirobot Coordination: A Survey and Analysis* | Proceedings of the IEEE 94(7):1257–1270, 2006 · [CMU RI page](https://www.ri.cmu.edu/publications/market-based-multirobot-coordination-a-survey-and-analysis-2) | Peer-reviewed (IEEE) | **The standard citation for auction allocation.** It justifies "a central auctioneer with robot veto" as a recognised market design. |
| E. Nunes, M. Manner, H. Mitiche, M. Gini. *A taxonomy for task allocation problems with temporal and ordering constraints* | Robotics and Autonomous Systems 90, 2017 (tech report 2016) · [PDF](https://www-users.cs.umn.edu/~gini/papers/NunesRAS.pdf) | Peer-reviewed | Introduces the **TeSSI** temporal sequential single-item auction. Our one-task look-ahead (`queue_ahead`) is a limited case of time-extended assignment (TA in Gerkey–Matarić terms), and this paper gives the vocabulary for it. |
| B. P. Gerkey, M. J. Matarić. *A formal analysis and taxonomy of task allocation in multi-robot systems* | IJRR 23(9), 2004 | Classic | The ST-SR-IA / TA taxonomy. |
| H.-L. Choi, L. Brunet, J. P. How. *Consensus-based decentralized auctions for robust task allocation* (CBBA) | IEEE T-RO 25(4), 2009 | Classic | The obvious algorithm for the "decentralised bidding" listed as future work. |

## 4. Online learning of each robot's energy use

*Code:* `learn_drain` and `DrainBelief` (Normal–Normal update per robot).

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| Talamali et al., AAMAS 2025 (already reference #5) | arXiv:2504.08585 | Peer-reviewed | Still the closest match. |
| *Learning Hierarchical Control Systems for Autonomous Systems with Energy Constraints* | [arXiv:2403.14536](https://arxiv.org/abs/2403.14536), 2024 | Preprint | The upper level assigns tasks and routes, and refines time and energy estimates as missions finish. This is the same loop as our drain learning. |
| *HMR-ODTA: Online Diverse Task Allocation for a Team of Heterogeneous Mobile Robots* | [arXiv:2505.08419](https://arxiv.org/abs/2505.08419), 2025 | Preprint | Energy depends on velocity and **payload**. This supports our `loaded_drain` multiplier from another source. |

**Finding:** no peer-reviewed paper was found that pairs an auction with an explicitly **Bayesian
(conjugate) per-robot drain estimate** feeding a chance constraint. This combination looks like a
real contribution of the project, worth stating carefully: "we did not find", not "no one has".

## 5. Battery handoffs and relay transport

*Code:* abort → set-down → re-auction; planned relay legs (`_relay_points`).

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| A. Bärtschi, J. Chalopin, S. Das, Y. Disser, B. Geissmann, D. Graf, A. Labourel, M. Mihalák. *Collaborative delivery with energy-constrained mobile robots* | Theoretical Computer Science 810:2–14, 2020 (conference version: SIROCCO 2016, Springer LNCS) · [arXiv:1608.08500](https://arxiv.org/abs/1608.08500) · [Maastricht record](https://cris.maastrichtuniversity.nl/en/publications/collaborative-delivery-with-energy-constrained-mobile-robots-3/) | Peer-reviewed | **The theory behind planned relays.** Energy-limited agents hand a package along to reach a target. Its "returning delivery" variant, where each agent must get back to its start, matches our return-to-base requirement. **Added to `REFERENCES.md` as #9.** |
| *Energy Efficient Multi Robot Package Delivery under Capacity-Constraints via Voronoi-Constrained Networks* (VCST-RCP) | [arXiv:2509.14127](https://arxiv.org/abs/2509.14127), 2025 | Preprint | Builds a relay network first, then schedules pickups, relays and deliveries (up to 34 % shorter fleet distance in their tests). Our relay points are equal splits along the route. This paper shows a smarter placement. |
| *DELIVER: LLM-guided multi-robot pickup and delivery with Voronoi-based relay planning* | [arXiv:2508.19114](https://arxiv.org/abs/2508.19114), 2025 | Preprint | ROS 2 + Gazebo relay planning, so it shares our stack. |
| Calvo & Capitán, IEEE T-RO 2025 (already reference #4) | arXiv:2411.02062 | Peer-reviewed | Already cited. |

## 6. Persistent missions and recharge scheduling

*Code:* idle < 35 % → charge, rejoin at 80 %, idle top-up.

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| N. Mathew, S. L. Smith, S. L. Waslander. *Multirobot Rendezvous Planning for Recharging in Persistent Tasks* | IEEE T-RO ([author PDF](https://ece.uwaterloo.ca/~sl2smith/papers/2013TRO-Recharging_in_Persistent_Tasks_final.pdf); submitted 2013, published around 2015) | Peer-reviewed (check the year and volume on IEEE Xplore before citing) | Schedules recharging for robots on persistent tasks. |
| K. Ben Naveed et al. *meSch: Multi-Agent Energy-Aware Scheduling for Task Persistence* | [arXiv:2406.04560](https://arxiv.org/abs/2406.04560), 2024–25 | Preprint | Shares **one charger** with exclusive access. This is the charger-queue problem we leave out. |
| *The Persistent Robot Charging Problem for Long-Duration Autonomy* | [arXiv:2409.00572](https://arxiv.org/abs/2409.00572), 2024 | Preprint | An optimal recharge schedule for heterogeneous fleets. |
| *Fleet-Level Battery-Health-Aware Scheduling for Autonomous Mobile Robots* | [arXiv:2603.22731](https://arxiv.org/abs/2603.22731), 2026 | Preprint | Adds battery **degradation** to charging decisions. A natural extension beyond our linear model. |

## 7. Collision avoidance

*Code:* `RobotModel._move`, a candidate-heading local planner that uses neighbours' position and velocity.

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| J. van den Berg, S. J. Guy, M. Lin, D. Manocha. *Reciprocal n-Body Collision Avoidance* (ORCA) | ISRR 2009; Springer Tracts in Advanced Robotics vol. 70, pp. 3–19, 2011 · [doi:10.1007/978-3-642-19457-3_1](https://www.doi.org/10.1007/978-3-642-19457-3_1) | Peer-reviewed | **The standard reference for velocity-based multi-robot avoidance.** Our planner uses the same inputs (neighbour position and velocity) but searches candidate headings instead of solving ORCA's linear program. Cite it as the established method and say why ours differs: simpler, no guarantee. This matches the "avoids collisions, not guarantees" wording in CLAUDE.md. |

## 8. Warehouse robotics context

| Paper | Venue | Status | Relevance |
|---|---|---|---|
| P. R. Wurman, R. D'Andrea, M. Mountz. *Coordinating Hundreds of Cooperative, Autonomous Vehicles in Warehouses* | AI Magazine 29(1), 2008 · [doi:10.1609/aimag.v29i1.2082](https://www.doi.org/10.1609/AIMAG.V29I1.2082) | Peer-reviewed | The Kiva system paper, the canonical source for "identical warehouse drive units". Supports the type-agnostic robot design. |
| *Adaptive Task Planning for Multi-Robot Smart Warehouse* | IEEE Access, 2021 · doi:10.1109/ACCESS.2021.3058190 | Peer-reviewed (IEEE) | Warehouse task planning and order batching, without a battery model. Useful as a non-battery-aware baseline in the literature. |

---

## What this means for the project

1. **Done (Nov 2026):** Yang & Chakraborty IROS 2020 (risk gate), Bärtschi et al. TCS 2020 (relays)
   and Dias et al. Proc. IEEE 2006 (auction design) were added to `REFERENCES.md` as #8–#10.
2. **Cite ORCA** in the collision-avoidance section, and frame our planner as a simplified local method.
3. **Novelty claim, stated carefully:** no paper was found that combines an auction, a per-robot
   Bayesian drain estimate and a chance-constrained gate, plus relays planned from that gate.
4. **The literature backs the limitations already stated:** non-linear battery (TRAITS / Peukert),
   charger queues (meSch, Zhen et al.), decentralised bidding (CBBA), and smarter relay
   placement (VCST-RCP).
5. **`REFERENCES.md` currently relies on two preprints:** Asghar 2022 and Li 2026. Yang & Chakraborty
   (IEEE) can back the chance-constraint idea with a peer-reviewed source.
