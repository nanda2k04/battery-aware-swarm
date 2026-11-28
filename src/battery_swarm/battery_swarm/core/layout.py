"""Floor layouts: where things are, how robots get from A to B, where tasks appear.
Pure logic, no ROS.

Two layouts, picked with `SwarmConfig.warehouse_layout`:

* `Warehouse` (default, 1): a structured, U-shaped warehouse. Docks along the south
  wall (receiving -> packing -> shipping), two rack blocks in the middle (reserve
  storage at the back, forward-pick storage near the docks), three cross-aisles,
  and two dedicated charging stations along the back wall. Robots drive along the
  aisles and cross-aisles, so every distance is a route length, not a straight line.
  Sources for the design: docs/REFERENCES.md, "Warehouse layout".
* `OpenFloor` (0): the original open floor: three round charging pads with 20 bays
  each, straight-line travel, tasks anywhere outside the pads. All results in
  docs/results were measured on this layout.

Map units, y pointing down (0 = back wall, 600 = dock wall).
"""
import math
import random
from typing import Dict, List, Optional, Sequence, Tuple

from .tasks import KINDS, MIN_TRANSPORT, PICK, RESTOCK, SCAN, TRANSPORT, random_task as _open_task

Point = Tuple[float, float]

GOLDEN_ANGLE = 2.399963229728653
BAYS_PER_BASE = 20      # open floor: chargers around each base (any robot may use any free one)
BAY_SPACING = 24.0


def distance(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


def bay_point(base: Point, robot_id: int) -> Point:
    """Open floor: each robot has its own parking/charging bay around a base (a
    sunflower spiral), so robots never need to occupy the same spot to charge."""
    n = max(1, robot_id)
    r = BAY_SPACING * math.sqrt(n - 0.5)
    a = n * GOLDEN_ANGLE
    return base[0] + r * math.cos(a), base[1] + r * math.sin(a)


class OpenFloor:
    """The original layout: open floor, straight lines, round charging pads."""
    name = 'open'
    exclusive_bays = False   # a robot may charge beside a taken bay (as the published results assume)

    def __init__(self, bases: Sequence[Point], width: float = 1000.0, height: float = 600.0):
        self.bases = [tuple(b) for b in bases]
        self.width, self.height = width, height
        self.bays = [bay_point(b, i) for b in self.bases for i in range(1, BAYS_PER_BASE + 1)]

    def dist(self, a: Point, b: Point) -> float:
        return distance(a[0], a[1], b[0], b[1])

    def route(self, a: Point, b: Point) -> List[Point]:
        return [b]

    def point_along(self, a: Point, b: Point, f: float) -> Point:
        return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f

    def nearest_bay(self, x: float, y: float, robot_id: Optional[int] = None) -> Tuple[Point, float]:
        """Nearest base; with a robot_id, that robot's own bay at it."""
        base = min(self.bases, key=lambda b: distance(x, y, b[0], b[1]))
        point = bay_point(base, robot_id) if robot_id is not None else base
        return point, distance(x, y, point[0], point[1])

    def bay_candidates(self, x: float, y: float) -> List[Point]:
        base = min(self.bases, key=lambda b: distance(x, y, b[0], b[1]))
        return [bay_point(base, i) for i in range(1, BAYS_PER_BASE + 1)]

    def start_bay(self, i: int) -> Point:
        return bay_point(self.bases[i % len(self.bases)], i + 1)

    def penetration(self, x: float, y: float, radius: float) -> float:
        return 0.0                               # nothing solid on the open floor

    def snap(self, x: float, y: float) -> Point:
        return x, y

    def random_task(self, rng: random.Random) -> dict:
        return _open_task(rng, self.width, self.height, self.bases)

    def describe(self) -> dict:
        return dict(name=self.name, zones=[], racks=[],
                    stations=[dict(id=i, label=f'Base {i + 1}', shape='pad', x=b[0], y=b[1],
                                   bays=[bay_point(b, n) for n in range(1, BAYS_PER_BASE + 1)])
                              for i, b in enumerate(self.bases)])


# --- the structured warehouse ---------------------------------------------------------------

WALL = 20.0                                   # keep-out strip along the walls
BLOCK_A = (120.0, 240.0)                      # reserve storage (rack rows), y range
BLOCK_B = (340.0, 440.0)                      # forward-pick storage, y range (middle cross-aisle
                                              # 100 tall: room for chargers beside the traffic)
RACK_W, PITCH, RACKS = 30.0, 110.0, 8         # 8 rack rows per block, 80-wide aisles between
RACK_X = [100.0 + PITCH * k for k in range(RACKS)]          # left edge of each rack row
AISLE_X = [60.0 + PITCH * j for j in range(RACKS + 1)]     # centre of each of the 9 aisles
FACE = 18.0                                   # task point: this far from the rack it works on
APRON = 20.0                                  # approach point this far outside an aisle end: enter straight
# One-way aisles, alternating (as in Kiva-style robot warehouses): +1 southbound, -1 northbound.
# Two-way aisles jammed at their ends (head-on robots at the doorways).
AISLE_DIR = [1 if j % 2 == 0 else -1 for j in range(RACKS + 1)]
DOCK_Y = (525.0, 595.0)                       # docks (front cross-aisle 85 tall, chargers beside it)
BAY_Y, BAY_PITCH, BACK_BAYS = 30.0, 36.0, 8    # back-wall charging row
END_GAP = 14.0                                # rack-end chargers: bay centre this far from the rack end

ZONES = [
    # id, label, purpose, rectangle
    ('reserve', 'Reserve storage', 'storage', (WALL, BLOCK_A[0], 1000 - WALL, BLOCK_A[1])),
    ('forward', 'Forward pick', 'storage', (WALL, BLOCK_B[0], 1000 - WALL, BLOCK_B[1])),
    ('receiving', 'Receiving', 'dock', (WALL, DOCK_Y[0], 330.0, DOCK_Y[1])),
    ('packing', 'Packing', 'dock', (345.0, DOCK_Y[0], 655.0, DOCK_Y[1])),
    ('shipping', 'Shipping', 'dock', (670.0, DOCK_Y[0], 1000 - WALL, DOCK_Y[1])),
]
ZONE_RECT: Dict[str, Tuple[float, float, float, float]] = {z[0]: z[3] for z in ZONES}


class Warehouse:
    """U-shaped warehouse with rack aisles and dedicated charging stations.

    Travel: the floor is a ladder of open areas, north to south: back cross-aisle (with
    the chargers) | reserve rack block | middle cross-aisle | forward-pick rack block |
    front cross-aisle + docks. Cross-aisles are two-way and crossed in straight lines; a
    rack block can only be crossed inside one of its 9 aisles, which are one-way and
    alternate south/north. So a route is a polyline through the aisle ends ("doorways"),
    and its length is the travel distance. Routes are found by trying each aisle in both
    overall directions (no graph search), which is cheap enough to cost every bid."""
    name = 'warehouse'
    exclusive_bays = True    # one robot per charger: a taken bay means wait or go elsewhere

    def __init__(self):
        # Chargers sit where the work is (measured: robots spent ~17 % of their time driving to a
        # back-wall-only charger row, ~5 % with this placement; +13 % jobs at saturation):
        #  - 8 at the rack ends under the reserve block, in the middle cross-aisle,
        #  - 8 at the rack ends under the forward-pick block, next to the docks,
        #  - 8 along the back wall.
        # Rack-end bays sit between aisle mouths, so they never block an aisle.
        cols = [x + RACK_W / 2 for x in RACK_X]
        x0 = 500.0 - BAY_PITCH * BACK_BAYS / 2
        back = [(x0 + BAY_PITCH / 2 + BAY_PITCH * i, BAY_Y) for i in range(BACK_BAYS)]
        self.stations = [
            dict(id=0, label='Middle chargers', shape='spots', x=500.0, y=BLOCK_A[1] + END_GAP,
                 bays=[(x, BLOCK_A[1] + END_GAP) for x in cols]),
            dict(id=1, label='Front chargers', shape='spots', x=500.0, y=BLOCK_B[1] + END_GAP,
                 bays=[(x, BLOCK_B[1] + END_GAP) for x in cols]),
            dict(id=2, label='Back chargers', shape='row', x=500.0, y=BAY_Y,
                 rect=(x0, BAY_Y - 24, x0 + BAY_PITCH * BACK_BAYS, BAY_Y + 24), bays=back),
        ]
        self.bays = [b for s in self.stations for b in s['bays']]
        self.bases = [(s['x'], s['y']) for s in self.stations]
        self._bay_cache: Dict[Tuple[int, int], Tuple[Point, float]] = {}
        self._dist_cache: Dict[Tuple[int, int, int, int], float] = {}

    # -- geometry --------------------------------------------------------
    # levels, north to south: 0 back cross-aisle, 1 reserve block, 2 middle cross-aisle,
    # 3 forward-pick block, 4 front cross-aisle + docks
    EDGES = (BLOCK_A[0], BLOCK_A[1], BLOCK_B[0], BLOCK_B[1])   # boundary between level i and i+1

    @staticmethod
    def _level(x: float, y: float) -> Tuple[int, int]:
        """(level, aisle). The aisle only matters inside a rack block (levels 1 and 3)."""
        if y < BLOCK_A[0]:
            return 0, -1
        if y <= BLOCK_A[1]:
            return 1, Warehouse._aisle(x)
        if y < BLOCK_B[0]:
            return 2, -1
        if y <= BLOCK_B[1]:
            return 3, Warehouse._aisle(x)
        return 4, -1

    @staticmethod
    def _aisle(x: float) -> int:
        return max(0, min(RACKS, int(round((x - AISLE_X[0]) / PITCH))))

    @staticmethod
    def _in_aisle(x: float, j: int) -> float:
        """x moved into aisle j (with room for the robot), if it was in a rack."""
        return min(AISLE_X[j] + 27.0, max(AISLE_X[j] - 27.0, x))

    @staticmethod
    def _length(poly: Sequence[Point]) -> float:
        return sum(distance(*poly[i], *poly[i + 1]) for i in range(len(poly) - 1))

    def _door(self, L: int, side: int) -> float:
        """y of the south (side +1) or north (side -1) end of rack block level L."""
        return self.EDGES[L] if side > 0 else self.EDGES[L - 1]

    def _walk(self, a: Point, b: Point, d: int) -> Optional[List[Point]]:
        """Polyline a .. b travelling overall south (d = +1) or north (d = -1) through the
        one-way aisles, or None if this direction can't connect them. A start or end in an
        aisle that runs the other way first loops out of (or into) it from its far end."""
        (la, ja), (lb, jb) = self._level(*a), self._level(*b)
        head: List[Point] = [a]
        start = la
        if la in (1, 3):                         # leave our aisle at the end it flows to
            xa = self._in_aisle(a[0], ja)
            side = AISLE_DIR[ja]
            if abs(xa - a[0]) > 0.5:
                head.append((xa, a[1]))
            y = self._door(la, side)
            head += [(xa, y), (xa, y + side * APRON)]
            start = la + side
        tail: List[Point] = [b]
        end = lb
        if lb in (1, 3):                         # enter the target aisle at the end it flows from
            xb = self._in_aisle(b[0], jb)
            side = AISLE_DIR[jb]
            y = self._door(lb, -side)
            tail = [(xb, y - side * APRON), (xb, y)] + ([(xb, b[1])] if abs(xb - b[0]) > 0.5 else []) + [b]
            end = lb - side
        if (end - start) * d < 0:
            return None
        free = [L for L in (1, 3) if min(start, end) < L < max(start, end)]   # blocks crossed end to end
        if not free:
            return head + tail
        best = None
        for j, x in enumerate(AISLE_X):
            if AISLE_DIR[j] != d:
                continue
            mid: List[Point] = []
            for L in (free if d > 0 else reversed(free)):
                y0, y1 = self._door(L, -d), self._door(L, d)
                mid += [(x, y0 - d * APRON), (x, y0), (x, y1), (x, y1 + d * APRON)]
            poly = head + mid + tail
            c = self._length(poly)
            if best is None or c < best[0]:
                best = (c, poly)
        return best[1]

    def _path(self, a: Point, b: Point) -> List[Point]:
        """Full polyline a .. b, the shorter of the southbound and northbound options."""
        (la, ja), (lb, jb) = self._level(*a), self._level(*b)
        if la == lb and (la not in (1, 3) or (ja == jb and (b[1] - a[1]) * AISLE_DIR[ja] >= 0)):
            return [a, b]                        # same open area (or downstream in our aisle): straight
        options = [p for p in (self._walk(a, b, +1), self._walk(a, b, -1)) if p is not None]
        return min(options, key=self._length)

    def dist(self, a: Point, b: Point) -> float:
        key = (int(round(a[0])), int(round(a[1])), int(round(b[0])), int(round(b[1])))
        d = self._dist_cache.get(key)
        if d is None:
            d = self._length(self._path(a, b))
            if len(self._dist_cache) > 200000:
                self._dist_cache.clear()
            self._dist_cache[key] = d
        return d

    def route(self, a: Point, b: Point) -> List[Point]:
        """Waypoints from a to b (excluding a, ending exactly at b)."""
        out: List[Point] = []
        prev = a
        for p in self._path(a, b)[1:]:
            if distance(prev[0], prev[1], p[0], p[1]) > 0.5:
                out.append(p)
                prev = p
        return out or [b]

    def point_along(self, a: Point, b: Point, f: float) -> Point:
        """The point a fraction f of the way along the route from a to b."""
        poly = self._path(a, b)
        legs = [distance(*poly[i], *poly[i + 1]) for i in range(len(poly) - 1)]
        left = f * sum(legs)
        for (p, q), L in zip(zip(poly, poly[1:]), legs):
            if left <= L and L > 0:
                k = left / L
                return p[0] + (q[0] - p[0]) * k, p[1] + (q[1] - p[1]) * k
            left -= L
        return b

    def penetration(self, x: float, y: float, radius: float) -> float:
        """How deep a robot of this radius centred at (x, y) would reach into a rack (0: clear).
        The local planner never makes this worse, so racks are solid like other robots."""
        for y0, y1 in (BLOCK_A, BLOCK_B):
            if y0 - radius < y < y1 + radius:
                k = int((x - RACK_X[0] + PITCH / 2) // PITCH)
                deepest = 0.0
                for i in (k - 1, k):
                    if 0 <= i < RACKS:
                        x0 = RACK_X[i]
                        dx = max(x0 - x, 0.0, x - (x0 + RACK_W))
                        dy = max(y0 - y, 0.0, y - y1)
                        deepest = max(deepest, radius - math.hypot(dx, dy))
                return max(0.0, deepest)
        return 0.0

    def snap(self, x: float, y: float) -> Point:
        """A reachable work spot for a point given by hand: inside the walls, and moved out
        of a rack to the nearer of its two faces."""
        x = min(1000 - WALL - 13, max(WALL + 13, x))
        y = min(600 - WALL - 13, max(WALL + 13, y))
        if self.penetration(x, y, 13.0) > 0:
            k = min(range(RACKS), key=lambda i: abs(RACK_X[i] + RACK_W / 2 - x))
            left, right = RACK_X[k] - FACE, RACK_X[k] + RACK_W + FACE
            x = left if abs(x - left) <= abs(x - right) else right
            for y0, y1 in (BLOCK_A, BLOCK_B):    # off the rack's ends too
                if y0 - 13 < y < y0 + FACE:
                    y = y0 + FACE
                elif y1 - FACE < y < y1 + 13:
                    y = y1 - FACE
        for y0, y1 in (BLOCK_A, BLOCK_B):        # in a cross-aisle: not hugging a rack block's edge
            if y0 - 15 < y < y0:
                y = y0 - 15
            elif y1 < y < y1 + 15:
                y = y1 + 15
        return x, y

    # -- charging --------------------------------------------------------

    def nearest_bay(self, x: float, y: float, robot_id: Optional[int] = None) -> Tuple[Point, float]:
        """The charging bay with the shortest route from (x, y), and that route length."""
        key = (int(round(x)), int(round(y)))
        hit = self._bay_cache.get(key)
        if hit is None:
            p = (float(key[0]), float(key[1]))
            bay = min(self.bays, key=lambda b: self.dist(p, b))
            hit = (bay, self.dist(p, bay))
            if len(self._bay_cache) > 50000:
                self._bay_cache.clear()
            self._bay_cache[key] = hit
        return hit

    def bay_candidates(self, x: float, y: float) -> List[Point]:
        return self.bays

    def start_bay(self, i: int) -> Point:
        # spread the fleet over the charger rows: robot 1 middle, 2 front, 3 back, 4 middle, ...
        s = self.stations[i % len(self.stations)]['bays']
        return s[(i // len(self.stations)) % len(s)]

    # -- tasks -----------------------------------------------------------

    @staticmethod
    def rack_face(rng: random.Random, block: str) -> Point:
        """A spot in an aisle, next to one face of a rack row, inside the given block."""
        y0, y1 = BLOCK_A if block == 'A' else BLOCK_B
        k = rng.randrange(RACKS)
        x = RACK_X[k] - FACE if rng.random() < 0.5 else RACK_X[k] + RACK_W + FACE
        return x, rng.uniform(y0 + FACE, y1 - FACE)

    @staticmethod
    def dock_point(rng: random.Random, zone: str) -> Point:
        x0, y0, x1, y1 = ZONE_RECT[zone]
        return rng.uniform(x0 + 25, x1 - 25), rng.uniform(y0 + 20, y1 - 20)

    def random_task(self, rng: random.Random) -> dict:
        """One task, drawn from the kind mix, placed where that work happens:
        pick / restock at a forward-pick shelf, scan mostly in reserve storage,
        transport = put-away (receiving -> shelf), order to packing (forward shelf ->
        packing) or dispatch (packing -> shipping)."""
        names = list(KINDS)
        kind = KINDS[rng.choices(names, weights=[KINDS[n].weight for n in names])[0]]
        drop = None
        if kind.name == PICK or kind.name == RESTOCK:
            x, y = self.rack_face(rng, 'B')
        elif kind.name == SCAN:
            x, y = self.rack_face(rng, 'A' if rng.random() < 0.6 else 'B')
        else:
            while True:
                u = rng.random()
                if u < 0.5:
                    a, b = self.dock_point(rng, 'receiving'), self.rack_face(rng, 'A' if rng.random() < 0.6 else 'B')
                elif u < 0.75:
                    a, b = self.rack_face(rng, 'B'), self.dock_point(rng, 'packing')
                else:
                    a, b = self.dock_point(rng, 'packing'), self.dock_point(rng, 'shipping')
                if distance(*a, *b) >= MIN_TRANSPORT:
                    break
            (x, y), drop = a, b
        return dict(x=x, y=y, priority=rng.randint(1, 5),
                    work_cost=rng.uniform(*kind.work_energy), kind=kind.name, drop=drop)

    def describe(self) -> dict:
        racks = [(x, y0, x + RACK_W, y1) for y0, y1 in (BLOCK_A, BLOCK_B) for x in RACK_X]
        return dict(name=self.name,
                    zones=[dict(id=i, label=l, kind=k, rect=r) for i, l, k, r in ZONES],
                    racks=racks, stations=self.stations, blocks=[BLOCK_A, BLOCK_B],
                    aisles=[dict(x=x, dir=d) for x, d in zip(AISLE_X, AISLE_DIR)])


def make_layout(cfg, bases: Sequence[Point]):
    """The layout a SwarmConfig asks for (`warehouse_layout` 1 = Warehouse, 0 = OpenFloor)."""
    if getattr(cfg, 'warehouse_layout', 0.0) > 0:
        return Warehouse()
    return OpenFloor(bases, cfg.map_width, cfg.map_height)
