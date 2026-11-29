# References

The ten papers this project builds on. Each was checked against arXiv, Crossref or
Semantic Scholar (titles, authors, venue, year). Papers 1–7 are the original core list (six are
from 2022–2026; Korsah 2013 is kept because two of the recent ones cite it). Papers 8–10 were
added in November 2026 to give peer-reviewed sources for the risk gate, planned relays and the
auction design. The wider survey is in [`RELATED_WORK.md`](RELATED_WORK.md).

| # | Paper | Venue, year | What this project takes from it |
|---|---|---|---|
| 1 | P. Advaith, A. Tiwari — *Battery-Aware Hierarchical Task Allocation in Multi-Robot Systems for Intelligent Warehouse Control* | 10th Indian Control Conference (ICC), 2024 · [doi:10.1109/ICC64753.2024.10883748](https://doi.org/10.1109/ICC64753.2024.10883748) | The reference paper: a market auction with battery level and the return trip inside the bid, compared against battery-unaware allocation. |
| 2 | E. Latif, Y. Gui, A. Munir, R. Parasuraman — *Energy-Aware Multi-Robot Task Allocation in Persistent Tasks* | SWARM 2022 · [arXiv:2112.15282](https://arxiv.org/abs/2112.15282) | Auction allocation where a task's cost includes getting back to the charger, plus charge-below-threshold and rejoin. |
| 3 | A. B. Asghar, G. Shi, N. Karapetyan, J. Humann, J.-P. Reddinger — *Risk-aware Resource Allocation for Multiple UAVs-UGVs Recharging Rendezvous* | arXiv preprint, 2022 · [arXiv:2209.06308](https://arxiv.org/abs/2209.06308) | The chance-constraint idea behind the risk gate: bound the probability of running out of charge instead of keeping a fixed reserve. |
| 4 | Á. Calvo, J. Capitán — *Heterogeneous Multi-robot Task Allocation for Long-Endurance Missions in Dynamic Scenarios* | IEEE Transactions on Robotics, 2025 · [arXiv:2411.02062](https://arxiv.org/abs/2411.02062) | Task allocation with recharges and tasks relayed between robots — the prior art for our handoff, set-down and planned relays. |
| 5 | M. S. Talamali, G. Miyauchi, T. Watteyne, M. S. Couceiro, R. Groß — *Ready, Bid, Go! On-Demand Delivery Using Fleets of Drones with Unknown, Heterogeneous Energy Storage Constraints* | AAMAS 2025 · [arXiv:2504.08585](https://arxiv.org/abs/2504.08585) | Auctions when each robot's energy use is unknown and must be learned — the closest work to our online drain learning. |
| 6 | J. Li, S. Bakshi, J. Chu, S. Li, D. Chen — *Auction-Based Task Allocation with Energy-Conscientious Trajectory Optimization for AMR Fleets* | arXiv preprint, 2026 · [arXiv:2603.21545](https://arxiv.org/abs/2603.21545) | Energy-aware auction for warehouse robots that reschedules when energy use deviates from the estimate. |
| 7 | G. A. Korsah, A. Stentz, M. B. Dias — *A Comprehensive Taxonomy for Multi-Robot Task Allocation* | International Journal of Robotics Research 32(12), 2013 | The standard vocabulary for the problem (our allocator is single-task robots, single-robot tasks, mostly instantaneous assignment). |
| 8 | F. Yang, N. Chakraborty — *Algorithm for Multi-Robot Chance-Constrained Generalized Assignment Problem with Stochastic Resource Consumption* | IEEE/RSJ IROS 2020, pp. 4329–4336 · [doi:10.1109/IROS45743.2020.9341726](https://doi.org/10.1109/IROS45743.2020.9341726) | Peer-reviewed backing for the risk gate: each robot's battery budget must hold with high probability while task energy use is random. Our gate is a simpler per-mission version (normal approximation, one task at a time). |
| 9 | A. Bärtschi, J. Chalopin, S. Das, Y. Disser, B. Geissmann, D. Graf, A. Labourel, M. Mihalák — *Collaborative Delivery with Energy-Constrained Mobile Robots* | Theoretical Computer Science 810:2–14, 2020 (conference version SIROCCO 2016) · [arXiv:1608.08500](https://arxiv.org/abs/1608.08500) | Theory behind planned relays: energy-limited agents hand an item along to reach a target, including the "returning" variant where each agent must get back to its start, like our return-to-base rule. |
| 10 | M. B. Dias, R. Zlot, N. Kalra, A. Stentz — *Market-Based Multirobot Coordination: A Survey and Analysis* | Proceedings of the IEEE 94(7):1257–1270, 2006 | The standard reference for auction-based allocation. Our central auctioneer with robot veto is one of the market designs it describes. |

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
- Dashboard readability: WCAG 2.1 (contrast, never colour alone), the ISA-101 operator-console
  practice of keeping normal states neutral, and Open-RMF's web dashboard.

The earlier, much longer research notes (about 300 links gathered while designing the project)
were folded into this file and `STUDY_GUIDE.md`. They remain in the git history at commit
`ed5bc35` if a source ever needs to be traced: `git show ed5bc35 --stat`.
