"""Declare/read the shared SwarmConfig + base list as ROS parameters."""
from dataclasses import fields

from .core.config import DEFAULT_BASES, SwarmConfig


def parse_overrides(text: str) -> dict:
    """'risk_method=1, bays_per_base=2' -> {'risk_method': 1.0, ...}: SwarmConfig fields set
    from a launch argument, so the allocator and every robot get the same values."""
    names = {f.name for f in fields(SwarmConfig)}
    out = {}
    for item in filter(None, (p.strip() for p in text.split(','))):
        key, _, value = item.partition('=')
        key = key.strip()
        if key not in names:
            raise ValueError(f'unknown SwarmConfig field {key!r} in swarm_params')
        out[key] = float(value)
    return out


def load_config(node):
    defaults = SwarmConfig()
    kwargs = {}
    for f in fields(SwarmConfig):
        node.declare_parameter(f.name, getattr(defaults, f.name))
        kwargs[f.name] = float(node.get_parameter(f.name).value)

    flat = [c for b in DEFAULT_BASES for c in b]
    node.declare_parameter('base_xy', flat)
    xy = list(node.get_parameter('base_xy').value)
    bases = [(float(xy[i]), float(xy[i + 1])) for i in range(0, len(xy) - 1, 2)]
    return SwarmConfig(**kwargs), bases
