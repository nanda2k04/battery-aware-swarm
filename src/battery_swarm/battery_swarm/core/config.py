"""Tunable constants shared by the allocator and every robot.

All energy values are battery percent; distances are map units.
"""
from dataclasses import dataclass

SIM_SPEED_MIN, SIM_SPEED_MAX = 0.1, 20.0                            # allowed /sim_speed multipliers


def clamp_speed(speed: float) -> float:
    """A simulation-speed multiplier within the allowed range."""
    return max(SIM_SPEED_MIN, min(SIM_SPEED_MAX, float(speed)))


@dataclass
class SwarmConfig:
    battery_max: float = 100.0
    energy_per_unit: float = 0.03     # battery % per map unit travelled
    reserve: float = 20.0             # allocator: battery that must remain after a mission
    safety_floor: float = 5.0         # robot: abort a task if it would end below this
    low_battery_return: float = 35.0  # idle robot below this goes to charge
    resume_charge: float = 80.0       # charging robot rejoins the pool above this
    idle_charge_after: float = 2.0    # idle away from base this long (s) and below resume_charge -> go top up
                                      # (opportunity charging; was 10 s: robots stood idle in the aisles)
    speed: float = 40.0               # map units / second
    charge_rate: float = 5.0          # battery % / second at a base
    work_duration: float = 2.0        # seconds of work for a task that doesn't state its own
    loaded_drain: float = 1.35        # travel while loaded costs this x the empty rate (MiR250:
                                      # 13 h at max payload vs 17.5 h empty ≈ 1.35x power)
    drain_variance: float = 0.3       # a robot's real drain is 1.0..1+variance x the estimate
    drain_noise: float = 0.1          # per-mission random drain change (std-dev, x1.0): payload/terrain
    risk_epsilon: float = 0.01        # allocator: accepted chance a mission ends below safety_floor;
                                      # 0 = legacy fixed `reserve` rule instead
    risk_method: float = 0.0          # how the chance rule sizes the margin: 0 Gaussian with the assumed
                                      # noise (default), 1 conformal quantile of observed drain residuals
                                      # (distribution-free), 2 Gaussian fitted to those residuals
    conformal_window: float = 500.0   # most recent fleet-wide residuals kept (never fewer than 1/eps)
    # Simulator stress tests (all off by default; the robots' hidden drain, unknown to the allocator):
    drain_spike_prob: float = 0.0     # chance a mission's drain is spiked (heavy tail: slippery floor, pallet)
    drain_spike_size: float = 0.5     # ... by this much: x(1 + size)
    drain_aging: float = 0.0          # battery wear: each accepted mission makes the drain x(1 + aging)
    drain_common_amp: float = 0.0     # fleet-wide factor 1 + amp*sin(2 pi t / period), same for every
    drain_common_period: float = 300.0  # robot at time t (correlated drain, e.g. a hot spell)
    # Realism options (all off by default so the measured results stay reproducible):
    typed_fleet: float = 0.0          # 1: robots carry one tool (gripper / fork / vision, fixed mix by id)
                                      # and only take task kinds that need it (`tasks.TOOL_FOR`)
    charge_taper: float = 0.0         # 1: charging slows linearly above 80 % (CC-CV), to 20 % of the rate at full
    eco_mode: float = 0.0             # 1: a robot that would give its task back for low battery first
                                      # slows down to save energy if that lets it finish (robot-side only;
                                      # the allocator gate still plans at normal speed)
    eco_speed: float = 0.78           # ECO: speed x this ...
    eco_drain: float = 0.75           # ... and driving energy x this (assumed, not measured; work energy unchanged)
    dock_allowance: float = 100.0     # chance rule: map units of manoeuvring budgeted to get
                                      # into a bay past robots parked at a busy base
    learn_drain: float = 1.0          # 1: learn each robot's drain online and use it in the risk gate
    relay_split: float = 1.0          # 1: a transport too long for one robot is split into relay legs
    queue_ahead: float = 1.0          # 1: a busy robot may claim one next task (bids by finish time)
    energy_weight: float = 5.0        # bid cost per battery % a mission consumes
    workload_weight: float = 10.0     # bid cost per task a robot already completed
    retry_gain: float = 10.0          # a robot that gave a task back needs this much more battery to retry it
    detour_factor: float = 1.25       # robot-side margin for detours around other robots
    robot_radius: float = 13.0        # physical footprint; two robots keep >= 2x this apart
    clearance_margin: float = 1.3     # keep this x (2 x radius) from others; absorbs comms latency
    avoid_radius: float = 70.0        # neighbours closer than this steer a robot away
