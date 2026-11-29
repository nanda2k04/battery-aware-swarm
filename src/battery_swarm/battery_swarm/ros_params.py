"""Declare/read every SwarmConfig field as a ROS parameter."""
from dataclasses import fields

from .core.config import SwarmConfig


def load_config(node) -> SwarmConfig:
    kwargs = {}
    for f in fields(SwarmConfig):
        node.declare_parameter(f.name, f.default)
        kwargs[f.name] = float(node.get_parameter(f.name).value)
    return SwarmConfig(**kwargs)
