"""Tunable constants shared by the allocator and every robot.

All energy values are battery percent; distances are map units.
"""
from dataclasses import dataclass

DEFAULT_BASES = ((100.0, 300.0), (500.0, 300.0), (900.0, 300.0))


@dataclass
class SwarmConfig:
    battery_max: float = 100.0
    energy_per_unit: float = 0.03     # battery % per map unit travelled
    reserve: float = 20.0             # allocator: battery that must remain after a mission
    safety_floor: float = 5.0         # robot: abort a task if it would end below this
    low_battery_return: float = 35.0  # idle robot below this goes to charge
    resume_charge: float = 80.0       # charging robot rejoins the pool above this
    idle_charge_after: float = 10.0   # idle away from base this long (s) and below resume_charge -> go charge
    speed: float = 40.0               # map units / second
    charge_rate: float = 5.0          # battery % / second at a base
    work_duration: float = 2.0        # seconds of work for a task that doesn't state its own
    loaded_drain: float = 1.35        # travel while loaded costs this x the empty rate (MiR250:
                                      # 13 h at max payload vs 17.5 h empty ≈ 1.35x power)
    drain_variance: float = 0.3       # a robot's real drain is 1.0..1+variance x the estimate
    drain_noise: float = 0.1          # per-mission random drain change (std-dev, x1.0): payload/terrain
    risk_epsilon: float = 0.01        # allocator: accepted chance a mission ends below safety_floor;
                                      # 0 = legacy fixed `reserve` rule instead
    risk_method: float = 0.0          # how the chance rule sizes the margin from observed drain residuals:
                                      # 0 Gaussian with the assumed noise (default), 1 conformal quantile
                                      # (distribution-free), 2 Gaussian fitted to the residuals
    conformal_window: float = 500.0   # most recent fleet-wide residuals kept for methods 1 and 2
    bays_per_base: float = 0.0        # chargers per base (the innermost bays); 0 = every bay charges
                                      # (unlimited). Limited: robots queue for a free charger and a
                                      # charged idle robot leaves the charger for a parking spot
    idle_drain: float = 0.0           # standby battery %/s while queueing or parked away from a charger
    charger_aware: float = 1.0        # allocator: budget the expected charger queue (standby drain)
                                      # at the base a mission ends at (only with limited chargers)
    drain_forget: float = 0.0         # allocator: variance added to each robot's drain belief before every
                                      # update, so learning keeps following a drifting drain (0 = off)
    drain_aging: float = 0.0          # simulator: each accepted mission makes the robot's drain x(1 + aging)
    drain_common_amp: float = 0.0     # simulator: fleet-wide drain factor 1 + amp*sin(2 pi t / period),
    drain_common_period: float = 300.0  # the same for every robot at time t (correlated, e.g. a hot day)
    drain_spike_prob: float = 0.0     # simulator: chance a mission's hidden drain is spiked (heavy tail)
    drain_spike_size: float = 0.5     # ... by this much: x(1 + size)
    dock_allowance: float = 100.0     # chance rule: map units of manoeuvring budgeted to get
                                      # into a bay past robots parked at a busy base
    learn_drain: float = 1.0          # 1: learn each robot's drain online and use it in the risk gate
    relay_split: float = 1.0          # 1: a transport too long for one robot is split into relay legs
    queue_ahead: float = 1.0          # 1: a busy robot may claim one next task (bids by finish time)
    energy_weight: float = 5.0        # bid cost per battery % a mission consumes
    workload_weight: float = 10.0     # bid cost per task a robot already completed
    retry_gain: float = 10.0          # a robot that gave a task back needs this much more battery to retry it
    robot_timeout: float = 3.0        # wall s with no state report -> robot dropped, its tasks re-auctioned
    assign_timeout: float = 2.0       # wall s a robot may fail to report an assigned task before re-auction
    detour_factor: float = 1.25       # robot-side margin for detours around other robots
    robot_radius: float = 13.0        # physical footprint; two robots keep >= 2x this apart
    clearance_margin: float = 1.3     # keep this x (2 x radius) from others; absorbs comms latency
    avoid_radius: float = 70.0        # neighbours closer than this steer a robot away
    map_width: float = 1000.0
    map_height: float = 600.0
