# References

The seven papers this project builds on. Each was checked against arXiv, Crossref or
Semantic Scholar (titles, authors, venue, year). Six are from 2022–2026; the one older paper
(Korsah 2013) is kept because two of the recent ones cite it.

| # | Paper | Venue, year | What this project takes from it |
|---|---|---|---|
| 1 | P. Advaith, A. Tiwari — *Battery-Aware Hierarchical Task Allocation in Multi-Robot Systems for Intelligent Warehouse Control* | 10th Indian Control Conference (ICC), 2024 · [doi:10.1109/ICC64753.2024.10883748](https://doi.org/10.1109/ICC64753.2024.10883748) | The reference paper: a market auction with battery level and the return trip inside the bid, compared against battery-unaware allocation. |
| 2 | E. Latif, Y. Gui, A. Munir, R. Parasuraman — *Energy-Aware Multi-Robot Task Allocation in Persistent Tasks* | SWARM 2022 · [arXiv:2112.15282](https://arxiv.org/abs/2112.15282) | Auction allocation where a task's cost includes getting back to the charger, plus charge-below-threshold and rejoin. |
| 3 | A. B. Asghar, G. Shi, N. Karapetyan, J. Humann, J.-P. Reddinger — *Risk-aware Resource Allocation for Multiple UAVs-UGVs Recharging Rendezvous* | arXiv preprint, 2022 · [arXiv:2209.06308](https://arxiv.org/abs/2209.06308) | The chance-constraint idea behind the risk gate: bound the probability of running out of charge instead of keeping a fixed reserve. |
| 4 | Á. Calvo, J. Capitán — *Heterogeneous Multi-robot Task Allocation for Long-Endurance Missions in Dynamic Scenarios* | IEEE Transactions on Robotics, 2025 · [arXiv:2411.02062](https://arxiv.org/abs/2411.02062) | Task allocation with recharges and tasks relayed between robots — the prior art for our handoff, set-down and planned relays. |
| 5 | M. S. Talamali, G. Miyauchi, T. Watteyne, M. S. Couceiro, R. Groß — *Ready, Bid, Go! On-Demand Delivery Using Fleets of Drones with Unknown, Heterogeneous Energy Storage Constraints* | AAMAS 2025 · [arXiv:2504.08585](https://arxiv.org/abs/2504.08585) | Auctions when each robot's energy use is unknown and must be learned — the closest work to our online drain learning. |
| 6 | J. Li, S. Bakshi, J. Chu, S. Li, D. Chen — *Auction-Based Task Allocation with Energy-Conscientious Trajectory Optimization for AMR Fleets* | arXiv preprint, 2026 · [arXiv:2603.21545](https://arxiv.org/abs/2603.21545) | Energy-aware auction for warehouse robots that reschedules when energy use deviates from the estimate. |
| 7 | G. A. Korsah, A. Stentz, M. B. Dias — *A Comprehensive Taxonomy for Multi-Robot Task Allocation* | International Journal of Robotics Research 32(12), 2013 | The standard vocabulary for the problem (our allocator is single-task robots, single-robot tasks, mostly instantaneous assignment). |

## Older work, and where it is cited

Classic papers are not listed separately when a recent paper above already builds on them
(checked with Semantic Scholar's reference lists):

- **Calvo & Capitán 2025** cites Gerkey & Matarić 2004 (the original task-allocation taxonomy),
  Korsah 2013, and Choi, Brunet & How 2009 (consensus-based auctions, CBBA).
- **Li et al. 2026** cites Korsah 2013 and Latif et al. 2022.
- Ponda, Johnson & How 2012 (distributed chance-constrained task allocation, ACC) is the earliest
  chance-constrained auction; Asghar et al. 2022 covers the same idea for battery risk, so it
  stands in for it here.

## Other sources for specific numbers

These are not papers, but a few parameters come from them:

- **MiR250 data sheet** (Mobile Industrial Robots): 13 h at maximum payload vs 17.5 h empty on
  the same battery, which gives the 1.35× loaded-travel factor.
- **Open-RMF** (Open Robotics fleet manager): bids on a robot's finish time and keeps battery as
  a constraint — the pattern behind our finish-time bids.
- **Roy, Nigam, Adan, de Koster, Resing** — Kiva-style warehouse queueing model: replenishment
  takes about 6× as long as a pick, used to sanity-check the restock time.
- **Warehouse layout** (the structured floor, `core/layout.py`): the standard flow receiving →
  put-away → storage → picking → packing → shipping and the U-shaped plan
  ([Flexport](https://www.flexport.com/blog/everything-you-need-to-know-about-warehouse-processes/),
  [Shopify](https://www.shopify.com/blog/warehouse-design)); about 70 % of the floor for storage
  ([Logistics Cluster](https://log.logcluster.org/en/print-preview/124)); storage in the middle with
  stations at the edge and one-way lanes in Kiva-style robot warehouses
  ([D'Andrea, IEEE CSS](https://IEEECSS.org/sites/ieeecss/files/2019-06/IoCT2-SS-DAndrea-1.pdf),
  [All About Lean](https://www.allaboutlean.com/amazon-kiva-storage-strategies/)); replenishment from
  reserve to forward pick and cycle counts at the shelf (Oracle WMS docs).
- Dashboard readability: WCAG 2.1 (contrast, never colour alone), the ISA-101 operator-console
  practice of keeping normal states neutral, and Open-RMF's web dashboard.

The earlier, much longer research notes (about 300 links gathered while designing the project)
were folded into this file and `STUDY_GUIDE.md`. They remain in the git history at commit
`ed5bc35` if a source ever needs to be traced: `git show ed5bc35 --stat`.
