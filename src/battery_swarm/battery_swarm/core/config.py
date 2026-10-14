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
    speed: float = 40.0               # map units / second
    charge_rate: float = 5.0          # battery % / second at a base
    work_duration: float = 2.0        # seconds spent performing a task
    drain_variance: float = 0.3       # a robot's real drain is 1.0..1+variance x the estimate
    energy_weight: float = 5.0        # bid cost per battery % a mission consumes
    workload_weight: float = 10.0     # bid cost per task a robot already completed
    retry_gain: float = 10.0          # a robot that gave a task back needs this much more battery to retry it
    map_width: float = 1000.0
    map_height: float = 600.0
