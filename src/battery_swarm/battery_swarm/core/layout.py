"""Warehouse layout for the Gazebo world. Pure logic, no ROS.

Map units as everywhere else (1000 x 600 map, y down as on the dashboard).
Shelf rows sit above and below the charging band (bases at y = 300, pads reach
~130 from a base), with cross-aisles, so robots can drive between them.
"""
from typing import Sequence, Tuple

Rect = Tuple[float, float, float, float]          # x0, y0, x1, y1

M_PER_UNIT = 0.025         # 1 map unit = 2.5 cm: map 25 x 15 m, speed 40 u/s = 1 m/s
SHELF_CLEAR = 20.0         # task points stay this far from a shelf (0.5 m: the pick face)

_SEGMENTS = ((60.0, 300.0), (360.0, 640.0), (700.0, 940.0))       # cross-aisles between
_ROWS = ((55.0, 80.0), (135.0, 160.0), (440.0, 465.0), (520.0, 545.0))
WAREHOUSE_SHELVES: Tuple[Rect, ...] = tuple(
    (x0, y0, x1, y1) for y0, y1 in _ROWS for x0, x1 in _SEGMENTS)


def inside(x: float, y: float, rects: Sequence[Rect], margin: float = 0.0) -> bool:
    """Is (x, y) within `margin` of any rectangle?"""
    return any(x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin
               for x0, y0, x1, y1 in rects)


def push_out(x: float, y: float, rects: Sequence[Rect], margin: float) -> Tuple[float, float]:
    """Move (x, y) to the nearest point at least `margin` outside every rectangle it is in."""
    for x0, y0, x1, y1 in rects:
        if x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin:
            options = ((x0 - margin - x, 0.0), (x1 + margin - x, 0.0),
                       (0.0, y0 - margin - y), (0.0, y1 + margin - y))
            dx, dy = min(options, key=lambda o: abs(o[0]) + abs(o[1]))
            x, y = x + dx, y + dy
    return x, y
