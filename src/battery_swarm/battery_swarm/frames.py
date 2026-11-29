"""Where the warehouse layout sits in the robots' `map` frame: the one calibration a deployment
needs (in Gazebo the world frame is the map frame). No ROS imports.

Layout units -> metres with S, y flipped (the layout's y points down, ROS's up):
    X = x * S,   Y = (MAP_H - y) * S
Every charging bay is a dock (`bay_<k>`, k = index in Warehouse().bays) that a robot enters
nose-first facing north, where the charger is.
"""
import math
from typing import List, Tuple

from .core.layout import MAP_H, Warehouse

S = 0.025                    # metres per layout unit: a 25 x 15 m warehouse; 40 units/s = 1 m/s
DOCK_YAW = math.pi / 2       # docked robots face north (+Y)


def to_world(x: float, y: float) -> Tuple[float, float]:
    return x * S, (MAP_H - y) * S


def to_map(X: float, Y: float) -> Tuple[float, float]:
    return X / S, MAP_H - Y / S


def docks() -> List[dict]:
    """Every charging bay as a dock: id, layout point, and the docked robot pose [X, Y, yaw]."""
    out = []
    for k, (x, y) in enumerate(Warehouse().bays):
        X, Y = to_world(x, y)
        out.append(dict(id=f'bay_{k}', point=(x, y), pose=[round(X, 3), round(Y, 3), DOCK_YAW]))
    return out
