# Round 2: highest-value next improvements (core model + live dashboard)

Accessed 2026-11-27. Scope: things the project does **not** do yet. Earlier notes in this folder
and in `research_notes/Battery aware swarm novelty/` already cover the charging literature (Zou
et al. 2018, Open-RMF thresholds, meSch, opportunistic charging), the novelty gap for online
drain learning, and dashboard readability. This round turns those into concrete, few-day work
items with the formulas, code hooks and sources needed to start.

Evidence labels: **[read]** I opened the source and read the relevant part; **[snippet]** from
a search summary or abstract only; **[inference]** my own reasoning, not from a source.

---

## 0. What I checked in the repo first (so nothing here repeats work)

- `core/energy.py`: `planned_need(nominal, drain_mean=None, drain_sd=None)` and
  `affordable(...)` **already accept per-robot `drain_mean`/`drain_sd`**. The allocator just
  passes nothing, so the fleet prior (μ 1.15, σ ≈ 0.144) is used for everyone. A1 is mainly
  "fill in those two arguments".
- `web/index.html` **already does snapshot interpolation**: it keeps up to 30 timestamped
  snapshots, smooths a clock offset between the allocator stamp and `performance.now()`, and
  draws robots `DELAY` seconds in the past (lines ~157 and ~429). B1's interpolation half is
  done; only the transport question (polling vs push) is left.
- `dashboard_node.py`: `ThreadingHTTPServer`, a full snapshot on every `GET /api/state`
  (robots, tasks, **bases with every bay recomputed**, kinds, limits, events, history). The
  history holds only **fleet aggregates at 1 Hz**, with no per-robot series.
- `scripts/compare_policies.py`: reports **means over seeds** (done, lost, handoffs, trips,
  per-robot distance sd, mean service time). It has no percentiles, CIs, warm-up deletion,
  paired differences, fairness index or energy per task.

---

## A1. Online per-robot drain estimation

### What the literature gives
- Conjugate Normal updates (known observation variance; and Normal-Gamma / Normal-Inverse-Gamma
  when the variance is unknown) are standard. Murphy's note has the closed forms
  **[read: TOC/intro]**. [Murphy, *Conjugate Bayesian analysis of the Gaussian distribution*, UBC 2007](https://cs.ubc.ca/~murphyk/Papers/bayesGauss.pdf)
- RLS with a forgetting factor is the usual alternative for slowly drifting energy parameters.
  The forgetting factor has to be tuned, and making it depend on the error tracks better.
  **[snippet]** [Time-varying cost parameter estimation for mobile-robot transport (arXiv 1512.02456)](https://arxiv.org/pdf/1512.02456);
  [Pentzer, Brennan, Reichard: online power-model parameters (EKF + RLS), skid-steer](https://pure.psu.edu/en/publications/on-line-estimation-of-vehicle-motion-and-power-model-parameters-f/)
- In the Tiwari et al. range-estimation framework, online estimation reached about 93.9% range
  accuracy against about 83% offline **[snippet]**. [Tiwari, Xiao, Malik, Chong, Mechatronics 2019](https://acris.aalto.fi/ws/portalfiles/portal/31402456/ELEC_Tiwari_A_Unified_Framework_Mechatronics_57_173.pdf)
- **Closest allocation paper:** *Ready, Bid, Go!* (Talamali, Miyauchi, Watteyne, Couceiro, Gross;
  AAMAS 2025). Drones with **unknown, heterogeneous energy storage and no prior energy model**
  learn online whether to bid in an auction, based on charge, parcel mass and distance
  **[read: abstract]**. Their approach learns a bid/no-bid policy. The project's approach would
  learn a drain *distribution* that feeds a chance constraint, which is a different and more
  interpretable mechanism. [arXiv 2504.08585](https://arxiv.org/abs/2504.08585)
- A 2026 Robotarium paper argues that kinematics-only energy models are the dominant but weak
  approach and learns power with an autoregressive MLP **[snippet]**. Cite it as motivation only.
  [arXiv 2603.13908](https://arxiv.org/pdf/2603.13908)

### Concrete estimator for this project [inference, built from Murphy's formulas]
The simulation's true drain for mission k of robot i is `r = d_i · e_k`, with
`d_i ~ U(1, 1.3)` (hidden, fixed) and `e_k ~ N(1, 0.1)`.

1. **Observation (one per mission or mission segment, NOT per tick).** Take
   `r̂ = (battery drop over the segment) / (nominal energy of what was actually done)`. The
   nominal energy is distance moved × `energy_per_unit` × (1.35 when loaded) plus the work cost.
   Ticks within one mission share the same `e_k`, so updating every tick would treat about 100
   correlated samples as independent and the estimate would become far too confident.
2. **Where to compute it without changing any `.msg`:** in the allocator, from the battery and
   positions it already receives on `/robot_states`, between assignment and
   completed/released. Skip segments that include charging. (A message field such as
   `observed_drain` in `TaskCompleted` would be cleaner, but it needs `docker compose build`.)
3. **Normal-Normal update with known noise** (σ_e = `drain_noise` = 0.1, so σ_obs ≈ 0.1·m):
   - prior: `m0 = 1.15`, `s0 = 0.3/√12 ≈ 0.0866` (sd of U(1,1.3))
   - precision update: `τ_n = τ_{n-1} + 1/σ_obs²`; mean update
     `m_n = (τ_{n-1} m_{n-1} + r̂/σ_obs²) / τ_n`; `s_n = 1/√τ_n`
   - **predictive sd for the next mission** (this is what goes into the gate):
     `sd_pred = sqrt(s_n²·(1 + σ_e²) + σ_e²·m_n²)`. This has the same structure as the fleet
     formula in `energy.py`, with `var_fleet` replaced by `s_n²`.
   - Pass `drain_mean = m_n` and `drain_sd = sd_pred` to `affordable()` / `planned_need()`.
4. **Worked numbers** (z = 2.33). Prior-only multiplier: 1.15 + 2.33·0.144 ≈ **1.49** for
   every robot. After 5 missions, s_n ≈ 0.044. For an efficient robot (d = 1.0) the multiplier
   is ≈ 1.0 + 2.33·√(0.0019 + 0.0100) ≈ **1.25**. For a hungry robot (d = 1.3) it is
   ≈ 1.3 + 2.33·√(0.0019 + 0.0169) ≈ **1.62**. So learning loosens the gate for efficient robots
   (more tasks) and tightens it for hungry ones (fewer refusals and deaths). This is the effect
   to measure.
5. Optional: a forgetting factor (multiply τ by λ ≈ 0.98 before each update) if you add drain
   drift such as battery ageing. Without drift, the plain conjugate update is correct and simpler.

**Evaluation:** three arms on the same seeds: prior-only (current), learned, and **oracle**
(allocator knows d_i). Report tasks done, refusals and handoffs, robots lost, and energy per
task. The oracle bounds how much learning can gain. Add a unit test in `test_core.py` that the
posterior mean converges to d_i within ±0.03 after N simulated missions.

---

## A2. Charger capacity and queues: simplest credible model

### Sources
- **MAPD-b** (Bavaro & Amigoni, AAMAS 2025). Read the extended abstract **[read]**: grid
  warehouse, A*, token passing. Agents consume `C_m` per move and `C_w` per wait. A path is
  accepted only if, at the delivery point, the battery still reaches **an available charging
  station**, and that return path is **reserved in the shared token**. Recharge is 0.1·B per
  step. They **assume as many chargers as agents (m = n)** and list m < n as future work. No
  agent ran out of battery in their runs. The cost was about twice as many A* calls, and
  results are averaged over 20 runs. [AAMAS 2025 p2428](https://aamas.csc.liv.ac.uk/Proceedings/aamas2025/pdfs/p2428.pdf).
  The project's per-robot bays are the same m = n assumption, so m < n is an open,
  citable extension.
- **Open-RMF**: `rmf_charging_schedule` assigns chargers from a YAML file, and "the schedule
  author must make sure two robots are never assigned the same charger at the same time", so
  it does no arbitration **[snippet]**. A separate reservation system / `queue_manager`
  (`rmf_reservation_node`) was added so robots do not negotiate traffic into chargers and
  parking spots **[snippet]**.
  [rmf_charging_schedule](https://index.ros.org/p/rmf_charging_schedule/),
  [rmf_reservation_node](https://index.ros.org/p/rmf_reservation_node/),
  [ROSCon 2024: resource contention](https://roscon.ros.org/2024/talks/OpenRMF_and_the_Challenge_of_Resource_Contention_in_Large-Scale_Robot_Fleets.pdf),
  [Discourse: different charger if mine is busy](https://discourse.openrobotics.org/t/is-it-possible-to-tell-a-robot-to-use-a-different-charger-if-his-standard-is-already-in-use-533/44658)
- Open-RMF fleet parameters: `recharge_threshold`, `recharge_soc`, `account_for_battery_drain`
  **[snippet: API docs]**. [EasyFullControl::FleetConfiguration](https://docs.ros.org/en/jazzy/p/rmf_fleet_adapter/generated/classrmf__fleet__adapter_1_1agv_1_1EasyFullControl_1_1FleetConfiguration.html)
- Queueing and contention background (Zou 2018, M/M/c and M/D/c models, meSch) is already in
  `Battery aware swarm novelty/charging_strategy.md` §2.

### Simplest credible model [inference]
- `chargers_per_base: int` in `SwarmConfig` (for example 2, giving 6 plugs for 18 robots).
  Bays stay as **waiting spots**. Only the first k robots at a base charge; the rest wait FIFO.
  Waiting drains nothing (linear model, MAPD-b's `C_w = 0` case), or optionally a small
  `idle_drain`.
- When going to charge, pick the base that minimises `travel_time + expected_wait`, where
  `expected_wait ≈ ceil((queue_len + 1 − free_plugs)/k) × mean_session_time`. A simple
  deterministic estimate is enough; an Erlang-C formula is not needed.
- Gate change: none for energy, because a waiting robot is not draining. Robots that wait at a
  base are simply unavailable longer, which shows up in throughput.
- Optional MAPD-b-style variant: reserve a plug slot at assignment time.
- **Metrics:** mean and p95 charger wait, plug utilisation per base, queue length over time,
  and tasks/s vs k. A sweep over k = 1..6 per base gives a clean "how many chargers do 18
  robots need" plot, the m < n question MAPD-b leaves open.

---

## A3. Warehouse layout realism: shelves, aisles, roadmaps

### Sources
- **RHCR** (Li et al., AAAI 2021): lifelong MAPF in warehouses, with replanning every h steps
  and collisions resolved only within a window w ≥ h. Throughput is similar to full-horizon
  planning at much lower runtime, up to 1000 agents. It is neither complete nor optimal
  **[snippet]**. [arXiv 2005.07371](https://arxiv.org/abs/2005.07371v2) ·
  [AAAI](https://ojs.aaai.org/index.php/AAAI/article/view/17344)
- **League of Robot Runners** (Amazon-sponsored lifelong MAPF + task scheduling competition;
  2023 and 2024 editions; grid warehouse maps; entries open-sourced) **[snippet]**.
  [Scaling lifelong MAPF to realistic settings (arXiv 2404.16162)](https://arxiv.org/abs/2404.16162v1)
- MAPF-b above uses 4-connected grids and A* with a Manhattan heuristic **[read]**.
- Task assignment combined with lifelong path finding in warehouses, where rule-based systems
  remain competitive **[snippet]**. [arXiv 2502.07332](https://arxiv.org/pdf/2502.07332)
- **Reactive avoidance limits:** ORCA-type methods deadlock in **corridors** (two agents from
  opposite ends stall in the middle) and in symmetric crossings. Fixes add a coordination
  layer such as ORCA-MAPF or Cooperative-ORCA* **[snippet]**.
  [Cooperative-ORCA* (SoCS)](https://ojs.aaai.org/index.php/SOCS/article/download/43087/50647/47192),
  [Social mini-games survey (arXiv 2508.13459)](https://arxiv.org/pdf/2508.13459),
  [Robotica: ORCA deadlock](https://www.cambridge.org/core/journals/robotica/article/abs/addressing-the-deadlock-problem-of-the-optimal-reciprocal-collision-avoidance-algorithm-in-distributed-multirobot-navigation/70CEA27CFAE13D30DD3ABCD189F9019D)

### Is reactive-only acceptable for a simulation paper? [inference]
Yes, **in open space**, if it is stated as a limitation and the claim is "avoids collisions in
open space" (already done in CLAUDE.md). As soon as aisles are added, a purely reactive planner
will deadlock in single-width aisles, and the literature says so. So aisles come with a
roadmap.

### Few-day version ("MAPF-lite") [inference]
1. Static shelf rectangles (for example 6 rows of racks). Tasks sit at **access points** next to
   racks rather than uniformly in free space.
2. A coarse grid or lane graph (cell ≈ 25 units). A* path from robot to task to drop-off to bay.
   Use **one-way aisles** (directed edges), which removes most head-on aisle conflicts without
   MAPF.
3. Keep the existing reactive layer for robot-robot avoidance along the path, following
   waypoints.
4. **Critical consistency point:** `EnergyModel.travel()` must use **path length**, not
   Euclidean distance, in both the allocator gate and the robot re-check. Otherwise the risk
   rule is miscalibrated. `detour_factor` 1.25 then covers only local avoidance.
5. Effort is 2–3 days with tests. Highest realism gain, but also the most risk to the existing
   verified results (separation and policy numbers would need re-running).

---

## A4. Evaluation metrics and statistics for MRTA papers

### Sources
- **Number of seeds / power:** Colas, Sigaud, Oudeyer, *How Many Random Seeds?* (2018). Welch's
  t-test and bootstrap CIs, how seed count drives type-I/II error, and a companion repo
  **[snippet]**. [arXiv 1806.08295](https://arxiv.org/abs/1806.08295v2) ·
  [code](https://github.com/flowersteam/rl-difference-testing) · follow-up
  [Hitchhiker's guide (arXiv 1904.06979)](https://arxiv.org/pdf/1904.06979v1.pdf). A 2026
  playbook gives a paired-design rule of thumb `n ≈ 8/(Δ/s)²` for α = 0.05 and power 0.8
  **[snippet]**. [arXiv 2605.00428](https://arxiv.org/pdf/2605.00428)
- **Warm-up deletion (initial-transient bias):** Welch's graphical method averages each time
  index across replications and truncates where the curve flattens. MSER-5 is an automatable
  alternative **[snippet]**.
  [Warwick AutoSimOA warm-up review](https://warwick.ac.uk/fac/soc/wbs/projects/autosimoa/current_work/website_warmup_methods_total_doc.pdf)
- **Bootstrap at the right unit:** resample **runs (seeds)**, not individual tasks, because
  tasks within a run are correlated. The percentile method is unreliable with very few runs
  **[snippet]**. [arXiv 2611.02699](https://arxiv.org/pdf/2611.02699),
  [effect-size CIs (arXiv 2007.10899)](https://arxiv.org/pdf/2007.10899)
- **Fairness:** Jain's index `J = (Σx)² / (n·Σx²)`, range [1/n, 1]. It is used in multi-robot
  and mTSP work on per-agent load **[snippet]**. Original:
  [Jain, Chiu, Hawe, DEC-TR-301 (1984), arXiv cs/9809099](https://arxiv.org/abs/cs/9809099);
  robot use: [Fair mTSP (arXiv 2404.08157)](https://arxiv.org/html/2404.08157v4),
  [DISPATCH (arXiv 2511.17915)](https://arxiv.org/html/2511.17915v4)
- MAPD/MAPD-b report **makespan** (time the last task completes, for a finite task set) and
  **service time** (appearance to completion) **[read]**.

### Recommended metric set for `compare_policies.py` [inference]
| Metric | Why | How |
|---|---|---|
| Throughput (tasks/s) after warm-up | Steady state, not start-up | Drop the first ~60 s (check with a Welch plot over 10 seeds) |
| Service time **p50 / p90 / p95 / max** | Means hide the long tail created by handoffs | Per-task list per run; percentile per run, then mean ± CI over seeds |
| Handoff-affected tasks: service time separately | Shows what a handoff costs | Tag tasks with `handoffs > 0` |
| Robots lost, refusals, aborts | Safety | Counts per run |
| **Energy per completed task** (% battery) | Efficiency, comparable across policies | Total charge drawn / tasks done |
| Idle / travelling / working / charging / waiting time share | Utilisation breakdown, a stacked bar | Time in each state |
| **Jain index** on tasks per robot (and on distance) | Fairness / load balance | Per run |
| Charger wait p95, plug utilisation (if A2 is done) | Queue cost | Per base |
| Makespan for a fixed batch of N tasks | Classic MRTA comparability | Separate "batch" mode: inject N tasks, no autogen |

**Statistics:** 20–30 seeds (10 is on the low side for small effects). Use the **paired
difference** per seed (same seeds across policies is already the design, so exploit it): mean
Δ ± 95% t-CI, or a bootstrap over seeds, plus Welch/paired t p-value. Report median and IQR for
skewed metrics. Always state the absolute numbers next to percentage changes.

---

## A5. Recent (2023–2026) battery-aware MRTA to cite or compare against

Not already in the earlier notes:
- **Bavaro & Amigoni, MAPD-b with A-TP, AAMAS 2025** **[read]**. The closest warehouse analogue:
  feasibility = "can still reach an available charger after delivery", with the charger path
  reserved. It makes a good **conceptual baseline**: the project's gate is the chance-constrained
  version of A-TP's deterministic check, and A-TP's guarantee depends on "(c) the consumption
  model is accurate", which is exactly the assumption the risk rule relaxes. Their n = m charger
  assumption equals the project's per-robot bays.
  [AAMAS 2025](https://aamas.csc.liv.ac.uk/Proceedings/aamas2025/pdfs/p2428.pdf) ·
  [researchr record](https://researchr.org/publication/BavaroA25)
- **Kudo & Cai, Anytime Multi-Task MAPD Under Energy Constraint, IEEE RA-L 9(11):10145–10152,
  2024.** Cited by MAPD-b as limited to a fixed charger per agent, charging only after a set of
  tasks **[read: as cited in MAPD-b; paper itself not found online in this round]**.
- **Talamali et al., *Ready, Bid, Go!*, AAMAS 2025**: auction plus online learning with
  unknown energy models **[read: abstract]**. [arXiv 2504.08585](https://arxiv.org/abs/2504.08585)
- **Soysal, Çimen, Belbağ, Pickup and delivery with EVs under stochastic battery depletion**,
  Computers & Industrial Engineering 146 (2020) 106512. An older stochastic-energy PDP
  reference, cited in MAPD-b.
- Already covered in earlier notes, still the main 2026 comparators: TRAITS
  ([arXiv 2602.13866](https://www.arxiv.org/pdf/2602.13866)), energy-aware auction AMR fleets
  ([arXiv 2603.21545](https://arxiv.org/abs/2603.21545)), battery-health-aware fleet scheduling
  ([arXiv 2603.22731](https://arxiv.org/pdf/2603.22731)), ECMS 2025 review
  ([Crossref](https://api.crossref.org/works/10.7148%2F2025-0448)).
- A chance-constrained routing method reference (GP-estimated uncertain energy, chance
  constraints / recourse, 2020) **[snippet]**. [arXiv 2010.11376](https://arxiv.org/pdf/2010.11376)
- Searches for a 2024–2025 paper combining *chance-constrained eligibility* + *online auction*
  + *mid-task handoff* found nothing. That is absence of evidence after about 4 queries, not
  proof.

---

## B1. Smooth rendering and polling vs push

### Sources
- Gambetta, *Entity Interpolation*: render other entities about one update interval in the
  past so two authoritative samples always bracket the render time. Motion is accurate but
  late **[read]**. [gabrielgambetta.com](https://gabrielgambetta.com/entity-interpolation.html)
- Valve Source: default interpolation delay of 100 ms (`cl_interp 0.1`) at about 20
  snapshots/s, so a single lost snapshot still leaves two to interpolate between. Effective
  lerp = `max(cl_interp, cl_interp_ratio / cl_updaterate)` **[snippet]**.
  [Source Multiplayer Networking](https://developer.valvesoftware.com/wiki/Source_Multiplayer_Networking),
  [Interpolation](https://developer.valvesoftware.com/wiki/Interpolation)
- MDN SSE: `text/event-stream`, `id`/`event`/`retry` fields, automatic reconnect, comment lines
  as keep-alive. **Over HTTP/1.1 there is a limit of 6 connections per browser + domain across
  all tabs** **[read]**.
  [MDN: Using server-sent events](https://developer.mozilla.org/en-US/docs/Web/API/Server-sent_events/Using_server-sent_events)
- stdlib SSE pattern: `ThreadingHTTPServer` + one `queue.Queue` per subscriber + a write/flush
  loop that ends on `BrokenPipeError` **[snippet; gist only partially visible]**.
  [gist](https://gist.github.com/YoRyan/6b4d629cca7422d15f93754938168fb7)

### Assessment for this dashboard [inference]
- Interpolation is **already implemented** correctly in the Gambetta/Valve style: server
  timestamps, smoothed clock offset, render delay. One check worth doing: `DELAY` should be
  ≥ 2 × the effective snapshot interval (Valve's ratio of 2). At a 300 ms poll that means
  ≥ 0.6 s. If it is lower, robots will sometimes extrapolate or freeze when one poll is late.
- **SSE is the right push option** for a stdlib server (one-way server → browser, works through
  `ThreadingHTTPServer`, no extra dependency, auto-reconnect). WebSockets need a handshake and
  framing implementation or a third-party package, and buy nothing here because commands
  already go over POST.
- The gain is moderate: lower latency (push at the `/swarm_state` rate rather than poll), no
  fetch overlap, less parsing. The bigger and cheaper win is **payload slimming**: send
  `bases/bays/kinds/limits` once (a `/api/static` endpoint or the first SSE event) and only
  dynamic fields after that. Bays are currently recomputed for every robot on every snapshot.
- Keep polling as a fallback when `EventSource` errors repeatedly. Mention the 6-connection
  limit in the README (several tabs on the same host will block).

---

## B2. Fleet-dashboard features worth adding next

| Feature | Evidence | Notes [inference] |
|---|---|---|
| **State timeline (Gantt/swimlane), one row per robot** | Grafana's State timeline panel: one band per entity, colour by state, numeric series bucketed by thresholds **[snippet]** [Grafana docs](https://grafana.com/docs/grafana/latest/panels/visualizations/state-timeline/) | Best single addition for explaining *handoffs*: you can see a robot go EXECUTING → RETURNING → CHARGING while another picks the task up. Needs a per-robot state-change log in `dashboard_node` (only transitions, so tiny). Draw on canvas with the same hues and glyph legend. |
| **Per-robot battery history** (selected-robot panel) | uPlot: about 45 KB, canvas, fast **[snippet]** [uPlot](https://leeoniya.github.io/uPlot) | Hand-rolled canvas is fine (one line plus 35/20% threshold lines). Ring buffer of 300 s at 1 Hz × 18 robots is negligible. With A1, also show estimated drain m_n ± sd. |
| **Alarm acknowledge** | ISA-18.2 states: Normal, Unacknowledged, Acknowledged, RTN-Unacknowledged, Shelved, Out-of-service **[snippet: vendor docs]** [Iconics state diagram](https://documentation.iconics.com/v10.97.3/Content/Alarming/Alarm%20Server/Alarm%20References/alarm-state-transition-diagram.htm), [OPC UA Part 9 alarms](https://reference.opcfoundation.org/Core/Part9/4.8) | Lite version: alarms for DEAD, Infeasible, battery < reserve, stall > N s. States unack → ack → cleared (or RTN-unack if the condition clears before ack). Blinking/badge only while unacknowledged. Client-side only. |
| **Replay** | `ros2 bag record -s mcap`, then open in the Foxglove web app (merges files into one timeline, plots fields, no ROS needed to view) **[snippet]** [Foxglove playback](https://docs.foxglove.dev/docs/visualization/playback), [ROS 2 docs: Foxglove](https://docs.ros.org/en/kilted/Related-Projects/Visualizing-ROS-2-Data-With-Foxglove.html) | **Near-zero code**: record `/swarm_state /swarm_events /robot_states` during a demo and replay later. In-dashboard replay (JSONL of snapshots + a scrub bar feeding the existing interpolation buffer) is about 1 day if wanted. |
| Heatmap (where tasks spawn / where robots stall or die) | General | Low value while tasks are uniform. Becomes useful with A3 aisles (congestion hotspots). |
| Pan/zoom | General | Low value at 1000×600. The canvas already uses `setTransform`, so a view matrix is an hour's work if bases get crowded at the docking bays. |
| Open-RMF reference | rmf-web: robots list, task list with cancel, task states **[snippet]** [rmf-web](https://github.com/open-rmf/rmf-web) | "Cancel task" is the one rmf-web operator action this dashboard lacks. |

---

## B3. Accessibility and performance checks

- **Automated tools miss canvas problems.** In a vendor audit of 10 chart libraries, all scored
  **zero axe-core violations, including three with a completely unlabeled `<canvas>`**. A clean
  Lighthouse/axe run says little about chart usability **[snippet]**.
  [ApexCharts accessibility audit](https://apexcharts.com/blog/charting-library-accessibility-audit/)
- Canvas needs either ARIA on the element (`role="img"` + `aria-label`) or fallback content.
  A data table inside `<canvas>` is read as one string, so point to a real table instead
  **[snippet]**. [Chart.js accessibility](https://www.chartjs.org/docs/latest/general/accessibility.html),
  [PaulJAdam canvas demo](https://pauljadam.com/demos/canvas.html),
  [WHATWG issue 7490](https://www.github.com/whatwg/html/issues/7490)
- WCAG 1.4.11 non-text contrast: ≥ 3:1 for meaning-bearing marks (state rings, battery arcs,
  task outlines) against adjacent colours **[snippet; secondary]**.
  [Charts accessibility practices](https://mgifford.github.io/ACCESSIBILITY.md/examples/CHARTS_GRAPHS_ACCESSIBILITY_BEST_PRACTICES.html),
  [WCAG 2.2 SC 1.4.11](https://www.w3.org/WAI/WCAG22/Understanding/non-text-contrast.html)

**Checklist (about 2–3 h) [inference]:** `role="img"` plus a live-updated `aria-label` summary on
the canvas ("18 robots: 12 working, 4 charging, 0 dead; 7 open tasks"). The robots table is the
accessible equivalent: make rows keyboard-focusable, and have Enter select the robot on the map.
Use `aria-live="polite"` only for critical events (not the whole log, or it floods screen
readers). Check the 3:1 contrast of each state hue against the background with a script. Honour
`prefers-reduced-motion` (disable interpolation easing and blinking). Then run Lighthouse
(Accessibility and Performance) and axe DevTools as a floor, not a pass. For performance, record
10 s in the Chrome DevTools Performance panel at 10× sim speed: frame time should stay under
16 ms and there should be no long tasks from JSON parsing (which payload slimming in B1 reduces).

---

## Ranked list (value for effort, a few days of work)

| # | Item | Effort | Why |
|---|---|---|---|
| 1 | **A1 online per-robot drain (Normal-Normal per mission → existing `planned_need(drain_mean, drain_sd)` hook) + oracle arm** | 0.5–1 day | Fills the clearest novelty gap. The code hook already exists. Expect efficient robots ≈ 1.25× margin, hungry ones ≈ 1.62×, vs 1.49× for all now. [Murphy](https://cs.ubc.ca/~murphyk/Papers/bayesGauss.pdf), [Ready Bid Go](https://arxiv.org/abs/2504.08585) |
| 2 | **A4 stats upgrade in `compare_policies.py`** (warm-up cut, p50/p90/p95 service, paired Δ ± 95% CI over 20–30 seeds, Jain index, energy per task, state-time shares) | 0.5 day | Makes every existing and future claim defensible in the paper. Cheap. [Colas](https://arxiv.org/abs/1806.08295v2), [Jain](https://arxiv.org/abs/cs/9809099) |
| 3 | **A2 k chargers per base + FIFO wait + base choice by travel + expected wait; sweep k** | 1–1.5 days | Removes the m = n assumption that MAPD-b names as open future work. Produces a "chargers needed" plot. [MAPD-b](https://aamas.csc.liv.ac.uk/Proceedings/aamas2025/pdfs/p2428.pdf), [rmf_charging_schedule](https://index.ros.org/p/rmf_charging_schedule/) |
| 4 | **B2 per-robot state timeline (swimlane) + battery history in the selected-robot panel** | 0.5–1 day | Makes handoffs and charging cycles visible at a glance, the best demo and presentation aid. [Grafana state timeline](https://grafana.com/docs/grafana/latest/panels/visualizations/state-timeline/) |
| 5 | **B2 replay via `ros2 bag record -s mcap` + Foxglove** | 1–2 h | Near-zero code. Lets you replay a demo or bug run and plot any field. [Foxglove playback](https://docs.foxglove.dev/docs/visualization/playback) |
| 6 | **A5 position against MAPD-b A-TP** in STUDY_GUIDE and paper (deterministic reserved-charger check vs chance-constrained gate) | 1–2 h | A strong 2025 warehouse comparator. Its guarantee assumes an accurate consumption model, which is exactly what the project relaxes. [AAMAS 2025](https://aamas.csc.liv.ac.uk/Proceedings/aamas2025/pdfs/p2428.pdf) |
| 7 | **B1 payload slimming + SSE push with polling fallback** (keep current interpolation; check `DELAY` ≥ 2 × snapshot interval) | 0.5 day | Lower latency and CPU, stdlib only. WebSockets add nothing here. Watch the 6-connection HTTP/1.1 limit. [MDN SSE](https://developer.mozilla.org/en-US/docs/Web/API/Server-sent_events/Using_server-sent_events), [Valve](https://developer.valvesoftware.com/wiki/Source_Multiplayer_Networking) |
| 8 | **B2 alarm acknowledge (ISA-18.2-lite)** for DEAD / Infeasible / below-reserve / stalled | 0.5 day | Operator-grade behaviour: alarms stay visible until acknowledged, and noise drops after. [ISA-18.2 state diagram](https://documentation.iconics.com/v10.97.3/Content/Alarming/Alarm%20Server/Alarm%20References/alarm-state-transition-diagram.htm) |
| 9 | **B3 accessibility pass** (canvas `role=img` + live summary, keyboard table selection, 3:1 contrast check, reduced motion, Lighthouse/axe as a floor) | 2–3 h | Cheap polish. Automated tools alone pass unlabeled canvases. [ApexCharts audit](https://apexcharts.com/blog/charting-library-accessibility-audit/) |
| 10 | **A3 shelves + one-way-aisle roadmap with A*, path-length energy** (keep reactive layer for robot-robot) | 2–3 days | Biggest realism gain, but costliest, and verified numbers must be re-run. Reactive-only would deadlock in aisles. [RHCR](https://arxiv.org/abs/2005.07371v2), [Cooperative-ORCA*](https://ojs.aaai.org/index.php/SOCS/article/download/43087/50647/47192) |

Suggested order: 2 → 1 → 3 (each reuses the improved stats), then 4 + 5 for the demo, then 6–9
as polish. Do 10 only if a reviewer or the presentation needs a "real warehouse" look.
