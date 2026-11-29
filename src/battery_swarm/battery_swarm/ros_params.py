"""Declare/read every SwarmConfig field as a ROS parameter."""
from dataclasses import fields

from .core.config import SwarmConfig


def parse_overrides(text: str) -> dict:
    """'risk_method=1, drain_spike_prob=0.05' -> {'risk_method': 1.0, ...}: SwarmConfig fields
    set from a launch argument, so the allocator and every robot get the same values."""
    names = {f.name for f in fields(SwarmConfig)}
    out = {}
    for item in filter(None, (p.strip() for p in text.split(','))):
        key, _, value = item.partition('=')
        key = key.strip()
        if key not in names:
            raise ValueError(f'unknown SwarmConfig field {key!r} in swarm_params')
        out[key] = float(value)
    return out


def load_config(node) -> SwarmConfig:
    kwargs = {}
    for f in fields(SwarmConfig):
        node.declare_parameter(f.name, f.default)
        kwargs[f.name] = float(node.get_parameter(f.name).value)
    return SwarmConfig(**kwargs)
