"""The SLAM map as the organiser's 1 m arena grid -- pure Python (unit-tested), no rclpy.

Scoring (Rulebook §9, AirMouse Phase 4D) checks the map per 1 m x 1 m grid
cell: walls, openings and accessible directions around each cell. Survivor
tags are also judged by 1 m grid box. Cartographer's /map is a fine grid in
its own frame (origin and heading = where the drone started), so this module:

1. Alignment: finds the arena's wall directions (the maze is a modular grid,
   so walls run along two perpendicular axes) and where the 1 m grid lines
   fall, from the occupied cells alone. No operator input.
2. Edges: classifies every cell edge as WALL, OPEN or UNKNOWN by sampling
   the fine map along it.
3. Grid frame: cell (0, 0) is the cell the drone started in (the entry
   point); +col along the arena axis nearest the drone's initial heading,
   +row 90 degrees counter-clockwise from that. Mapping these indices to the
   organiser's labels (A1, ...) is left to the GCS: the convention isn't
   published yet.

Edge states use the same 2-bit values as map_grid (UNKNOWN 0, FREE 1 = open,
OCCUPIED 2 = wall), so map_grid.pack() packs them unchanged.

Assumes thin walls standing on the 1 m grid lines (corridors 1 m, rooms 2 m,
Annexure 2 §3).

Over the radio: MAVLink TUNNEL type ARENA_GRID, the grid split into parts of
<= 128 bytes (a 15 x 15 grid is 2 parts). custom-gcs/gcs/backend/app/
radio_protocol.py mirrors the format.

ARENA_GRID payload:
    <B gen> <B part> <B nparts> <h theta_cdeg> <H offset_u_mm> <H offset_v_mm>
    <h entry_u> <h entry_v> <b col0> <b row0> <B cols> <B rows>
    <edges, 2 bits each, 4 per byte, first in the low bits>
Edge stream: v_edges row by row (rows x (cols + 1)), then h_edges row by row
((rows + 1) x cols); part k carries edges k * EDGES_PER_PART onwards. gen
changes whenever the grid does, so the GCS never mixes parts of two grids.
"""

from __future__ import annotations

import math
import struct
import threading
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .map_grid import FREE_MAX, OCCUPIED_MIN, TUNNEL_PAYLOAD_MAX, pack

UNKNOWN, OPEN, WALL = 0, 1, 2

CELL_M = 1.0
MIN_WALL_POINTS = 40  # fewer occupied fine cells than this: no alignment yet
MAX_ALIGN_POINTS = 4000  # occupied cells used for alignment (evenly subsampled)
COARSE_STEP_DEG = 1.0
FINE_STEP_DEG = 0.1
EDGE_SAMPLES = 10  # samples along each edge, over its middle 70 %
EDGE_MARGIN = 0.15  # fraction of the edge skipped at each end (corners)
EDGE_BAND_M = 0.15  # half-width of the band searched across the grid line
WALL_MIN_FRACTION = 0.4
OPEN_MIN_FRACTION = 0.6
OPEN_MAX_WALL_FRACTION = 0.2
# SLAM drift: on a revisit Cartographer often redraws a wall 0.2-0.35 m off
# its first position (and fades the first one). A straight run of wall
# pixels parallel to the edge within SHIFTED_BAND_M of the line still counts
# as that edge's wall (grid lines are 1 m apart, so it can't be a neighbour's).
# OFF by default (SHIFTED_WALL_MIN > EDGE_SAMPLES): over 7 annex5 runs it added
# 9 true walls (1476 -> 1485 of 1617) but 7 false ones where the drift reached
# ~0.5 m (a wall half-way between two lines); the sticky memory keeps the
# first, on-line reading anyway. sim/tools/eval_arena_walls.py's "shifted"
# variants turn it on (6).
SHIFTED_BAND_M = 0.4
SHIFTED_WALL_MIN = EDGE_SAMPLES + 1  # samples on one line parallel to the edge (6 when on)
MAX_CELLS = 20  # per axis; the arena is at most 15 x 15
NEAR_WINDOW_DEG = 2.0  # rotation search around the previous alignment
LOCK_MIN_POINTS = 300  # ...used only if that one saw at least this much wall
# With a heading prior (the drone's yaw at START: the pilot sets it down
# facing along a wall), the first fit only searches this far from it, so
# clutter in an open area can't tilt the grid to a random angle.
PRIOR_WINDOW_DEG = 10.0

ARENA_GRID_TYPE = 0x8003
_ARENA_HEADER = struct.Struct("<BBBhHHhhbbBB")
EDGES_PER_PART = (TUNNEL_PAYLOAD_MAX - _ARENA_HEADER.size) * 4


@dataclass(frozen=True)
class OccupancyMap:
    """A nav_msgs/OccupancyGrid's fields (row-major, row 0 at origin_y,
    origin assumed unrotated, as Cartographer publishes it)."""

    data: Sequence[int]
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float

    def value_at(self, x: float, y: float) -> int:
        c = math.floor((x - self.origin_x) / self.resolution)
        r = math.floor((y - self.origin_y) / self.resolution)
        if 0 <= c < self.width and 0 <= r < self.height:
            return self.data[r * self.width + c]
        return -1


@dataclass(frozen=True)
class Alignment:
    """Arena frame in the map frame: u = x cos(theta) + y sin(theta),
    v = -x sin(theta) + y cos(theta); grid lines at u = offset_u + k,
    v = offset_v + k. theta is in [-45, 45) degrees, offsets in [0, 1)."""

    theta_rad: float
    offset_u: float
    offset_v: float
    support: int = 0  # occupied cells it was estimated from

    def to_arena(self, x: float, y: float) -> Tuple[float, float]:
        c, s = math.cos(self.theta_rad), math.sin(self.theta_rad)
        return x * c + y * s, -x * s + y * c

    def to_map(self, u: float, v: float) -> Tuple[float, float]:
        c, s = math.cos(self.theta_rad), math.sin(self.theta_rad)
        return u * c - v * s, u * s + v * c


@dataclass(frozen=True)
class ArenaGrid:
    """Edge states of the explored part of the arena.

    Cells are indexed (col, row) relative to the entry cell. The grid covers
    cols col0 .. col0 + cols - 1 and rows row0 .. row0 + rows - 1.
    v_edges[r][k]: the edge on the west side of column col0 + k, row row0 + r
                   (k = cols is the east side of the last column).
    h_edges[k][c]: the edge on the south side of row row0 + k, column col0 + c
                   (k = rows is the north side of the last row)."""

    alignment: Alignment
    entry_u: int  # grid-line index (floor) of the entry cell's west side
    entry_v: int
    col0: int
    row0: int
    cols: int
    rows: int
    v_edges: List[List[int]]
    h_edges: List[List[int]]

    def cell_of(self, x: float, y: float) -> Tuple[int, int]:
        """Map-frame point -> (col, row) of its cell, relative to the entry cell."""
        return cell_index(self.alignment, self.entry_u, self.entry_v, x, y)

    def cell_walls(self, col: int, row: int) -> Optional[Tuple[int, int, int, int]]:
        """(north, east, south, west) edge states of a cell, or None outside the grid."""
        c, r = col - self.col0, row - self.row0
        if not (0 <= c < self.cols and 0 <= r < self.rows):
            return None
        return self.h_edges[r + 1][c], self.v_edges[r][c + 1], self.h_edges[r][c], self.v_edges[r][c]


def cell_index(al: Alignment, entry_u: int, entry_v: int, x: float, y: float) -> Tuple[int, int]:
    u, v = al.to_arena(x, y)
    return math.floor(u - al.offset_u) - entry_u, math.floor(v - al.offset_v) - entry_v


def _occupied_points(m: OccupancyMap) -> List[Tuple[float, float]]:
    pts = []
    res = m.resolution
    for r in range(m.height):
        base = r * m.width
        y = m.origin_y + (r + 0.5) * res
        for c in range(m.width):
            if m.data[base + c] >= OCCUPIED_MIN:
                pts.append((m.origin_x + (c + 0.5) * res, y))
    return pts


def _sharpness(pts: Sequence[Tuple[float, float]], theta: float, bin_m: float) -> int:
    """How strongly the points pile up on lines along the two axes at theta:
    sum of squared histogram counts of both projections."""
    c, s = math.cos(theta), math.sin(theta)
    hu: dict = {}
    hv: dict = {}
    for x, y in pts:
        ku = math.floor((x * c + y * s) / bin_m)
        kv = math.floor((-x * s + y * c) / bin_m)
        hu[ku] = hu.get(ku, 0) + 1
        hv[kv] = hv.get(kv, 0) + 1
    return sum(n * n for n in hu.values()) + sum(n * n for n in hv.values())


def _phase(values: Sequence[float]) -> float:
    """Circular mean of values modulo CELL_M, in [0, CELL_M). Points on walls
    across this axis share one phase; points along walls on this axis are
    spread over whole cells and cancel out."""
    sx = sy = 0.0
    for val in values:
        a = 2.0 * math.pi * val / CELL_M
        sx += math.cos(a)
        sy += math.sin(a)
    return (math.atan2(sy, sx) / (2.0 * math.pi) * CELL_M) % CELL_M


def estimate_alignment(
    m: OccupancyMap, near: Optional[Alignment] = None, prior_rad: Optional[float] = None
) -> Optional[Alignment]:
    """Arena axes and grid-line offsets from the occupied cells, or None if
    too little wall has been mapped yet. near: the previous alignment; if it
    was estimated from at least LOCK_MIN_POINTS wall cells, the rotation is
    only searched within NEAR_WINDOW_DEG of it (much less work, and the grid
    can't jump to a different solution mid-flight). prior_rad: the expected
    wall direction (map frame, any multiple of 90 deg is the same); until the
    fit is locked the rotation is searched only within PRIOR_WINDOW_DEG of it."""
    pts = _occupied_points(m)
    if len(pts) < MIN_WALL_POINTS:
        return None
    if len(pts) > MAX_ALIGN_POINTS:
        step = len(pts) / MAX_ALIGN_POINTS
        pts = [pts[int(i * step)] for i in range(MAX_ALIGN_POINTS)]
    bin_m = max(m.resolution, 0.05)

    def best(degs):
        return max(degs, key=lambda d: _sharpness(pts, math.radians(d), bin_m))

    support = len(pts)
    if (near is None or near.support < LOCK_MIN_POINTS) and prior_rad is not None:
        p = (math.degrees(prior_rad) + 45.0) % 90.0 - 45.0
        k = int(PRIOR_WINDOW_DEG / COARSE_STEP_DEG)
        coarse = best([p + i * COARSE_STEP_DEG for i in range(-k, k + 1)])
        n = int(COARSE_STEP_DEG / FINE_STEP_DEG)
    elif near is None or near.support < LOCK_MIN_POINTS:
        coarse = best([-45.0 + i * COARSE_STEP_DEG for i in range(int(90 / COARSE_STEP_DEG))])
        n = int(COARSE_STEP_DEG / FINE_STEP_DEG)
    else:
        coarse = math.degrees(near.theta_rad)
        n = int(NEAR_WINDOW_DEG / FINE_STEP_DEG)
    deg = best([coarse + i * FINE_STEP_DEG for i in range(-n, n + 1)])
    deg = (deg + 45.0) % 90.0 - 45.0
    theta = math.radians(deg)

    c, s = math.cos(theta), math.sin(theta)
    us = [x * c + y * s for x, y in pts]
    vs = [-x * s + y * c for x, y in pts]
    return Alignment(theta, _phase(us), _phase(vs), support)


def _edge_counts(
    m: OccupancyMap, al: Alignment, along_u: bool, fixed: float, start: float
) -> Tuple[int, int, int, int]:
    """(wall, free, clear, line) sample counts of the grid-line segment
    fixed = const, from start to start + 1 (along_u: the segment runs along
    u, a horizontal edge, v = fixed). Of EDGE_SAMPLES points along it:
    wall = a wall pixel in the +-EDGE_BAND_M band, free = no wall and free on
    both sides, clear = every pixel of the band known free (no wall, no
    unknown); line = the most samples with a wall pixel on one line parallel
    to the edge within +-SHIFTED_BAND_M (only looked for when wall is short
    of a WALL, else 0)."""
    res = m.resolution
    nband = max(1, int(round(EDGE_BAND_M / res)))
    wall = free = clear = 0
    span = 1.0 - 2 * EDGE_MARGIN
    ts = [start + EDGE_MARGIN + span * (i + 0.5) / EDGE_SAMPLES for i in range(EDGE_SAMPLES)]
    for t in ts:
        hit = False
        free_before = free_after = False
        all_free = True
        for k in range(-nband, nband + 1):
            d = fixed + k * res
            x, y = al.to_map(t, d) if along_u else al.to_map(d, t)
            val = m.value_at(x, y)
            if val >= OCCUPIED_MIN:
                hit = True
                break
            if 0 <= val <= FREE_MAX:
                if k < 0:
                    free_before = True
                elif k > 0:
                    free_after = True
            else:
                all_free = False
        if hit:
            wall += 1
        elif free_before and free_after:  # seen free on both sides: can pass here
            free += 1
            if all_free:
                clear += 1
    line = 0
    if wall < WALL_MIN_FRACTION * EDGE_SAMPLES and SHIFTED_WALL_MIN <= EDGE_SAMPLES:
        nwide = max(nband, int(round(SHIFTED_BAND_M / res)))
        rows = [0] * (2 * nwide + 1)  # per offset row: bit i = sample i hit a wall pixel
        for i, t in enumerate(ts):
            for k in range(-nwide, nwide + 1):
                d = fixed + k * res
                x, y = al.to_map(t, d) if along_u else al.to_map(d, t)
                if m.value_at(x, y) >= OCCUPIED_MIN:
                    rows[k + nwide] |= 1 << i
        # two neighbouring rows: a wall between pixel rows or slightly tilted
        line = max(bin(rows[j] | rows[j + 1]).count("1") for j in range(len(rows) - 1))
    return wall, free, clear, line


def _classify(wall: int, free: int, line: int = 0) -> int:
    if wall >= WALL_MIN_FRACTION * EDGE_SAMPLES or line >= SHIFTED_WALL_MIN:
        return WALL
    if free >= OPEN_MIN_FRACTION * EDGE_SAMPLES and wall <= OPEN_MAX_WALL_FRACTION * EDGE_SAMPLES:
        return OPEN
    return UNKNOWN


def _edge_state(m: OccupancyMap, al: Alignment, along_u: bool, fixed: float, start: float) -> int:
    """State of the grid-line segment fixed = const, from start to start + 1."""
    wall, free, _, line = _edge_counts(m, al, along_u, fixed, start)
    return _classify(wall, free, line)


def _cell_evidence(m: OccupancyMap, al: Alignment) -> dict:
    """{(u, v) grid-line index: number of map cells that are clearly free
    (<= FREE_MAX) or clearly wall (>= OCCUPIED_MIN) inside that 1 m cell}.

    Only a cell's interior counts (more than EDGE_BAND_M from its grid
    lines): a wall pixel spilling over the line says nothing about the cell
    behind it, whose edges are read from the band anyway. Cartographer's
    undecided values (46-54) don't count either: with a turned map frame they
    fill a wedge outside the arena (2026-11-28 sim: 10 rows behind the start
    line), which used to pull the whole window off the maze."""
    res = m.resolution
    band = EDGE_BAND_M
    ev: dict = {}
    for r in range(m.height):
        base = r * m.width
        y = m.origin_y + (r + 0.5) * res
        for c in range(m.width):
            val = m.data[base + c]
            if val < 0 or FREE_MAX < val < OCCUPIED_MIN:
                continue
            u, v = al.to_arena(m.origin_x + (c + 0.5) * res, y)
            fu, fv = u - al.offset_u, v - al.offset_v
            ku, kv = math.floor(fu), math.floor(fv)
            du, dv = fu - ku, fv - kv
            if du <= band or du >= 1.0 - band or dv <= band or dv >= 1.0 - band:
                continue
            key = (ku, kv)
            ev[key] = ev.get(key, 0) + 1
    return ev


def _window(ev: dict, eu: int, ev_: int) -> Tuple[int, int, int, int]:
    """Grid-line index range (u0, u1, v0, v1) of the grid: every cell with
    evidence, plus the entry cell. If that is more than MAX_CELLS on an axis
    (stray LiDAR rays out of the entry, a corridor outside the arena, ...),
    the MAX_CELLS x MAX_CELLS window that still holds the entry cell and holds
    the most evidence, trimmed to the cells with evidence in it. No direction
    is assumed: the arena can lie on any side of the entry, in any map-frame
    rotation."""
    # only cells a window holding the entry can reach
    n = MAX_CELLS
    cells = {k: w for k, w in ev.items() if abs(k[0] - eu) < n and abs(k[1] - ev_) < n}
    us = [k[0] for k in cells] + [eu]
    vs = [k[1] for k in cells] + [ev_]
    u0, u1, v0, v1 = min(us), max(us), min(vs), max(vs)
    if u1 - u0 + 1 <= n and v1 - v0 + 1 <= n:
        return u0, u1, v0, v1

    def span(lo, hi, e):  # window starts that keep e inside and fit [lo, hi]
        if hi - lo + 1 <= n:
            return [lo]
        return list(range(max(lo, e - n + 1), min(e, hi - n + 1) + 1))

    # summed-area table over [u0, u1] x [v0, v1]: mass of any window in O(1)
    nu, nv = u1 - u0 + 1, v1 - v0 + 1
    sat = [[0] * (nv + 1) for _ in range(nu + 1)]
    for (cu, cv), w in cells.items():
        sat[cu - u0 + 1][cv - v0 + 1] += w
    for i in range(1, nu + 1):
        for j in range(1, nv + 1):
            sat[i][j] += sat[i - 1][j] + sat[i][j - 1] - sat[i - 1][j - 1]

    def mass(a, b):
        i0, j0 = a - u0, b - v0
        i1, j1 = min(i0 + n, nu), min(j0 + n, nv)
        return sat[i1][j1] - sat[i0][j1] - sat[i1][j0] + sat[i0][j0]

    best = None
    for a in span(u0, u1, eu):
        for b in span(v0, v1, ev_):
            w = mass(a, b)
            if best is None or w > best[0]:  # ties keep the first start (deterministic)
                best = (w, a, b)
    _, a, b = best
    inside = [k for k in cells if a <= k[0] < a + n and b <= k[1] < b + n] + [(eu, ev_)]
    return (
        min(k[0] for k in inside),
        max(k[0] for k in inside),
        min(k[1] for k in inside),
        max(k[1] for k in inside),
    )


def build_grid(
    m: OccupancyMap,
    al: Alignment,
    start_x: float = 0.0,
    start_y: float = 0.0,
    memory: Optional["EdgeMemory"] = None,
) -> Optional[ArenaGrid]:
    """Edge states for every cell the map has seen (free space or wall inside
    it). start_x/y: where the drone took off in the map frame (Cartographer's
    origin by default); its cell is (0, 0) and is always in the grid. At most
    MAX_CELLS per axis (see _window). memory: the EdgeMemory kept across
    updates (sticky walls), or None for this map alone."""
    evidence = _cell_evidence(m, al)
    if not evidence:
        return None
    su, sv = al.to_arena(start_x, start_y)
    eu = math.floor(su - al.offset_u)
    ev = math.floor(sv - al.offset_v)
    u0, u1, v0, v1 = _window(evidence, eu, ev)
    cols, rows = u1 - u0 + 1, v1 - v0 + 1
    if memory is not None:
        memory.begin(al)

    def state(key, along_u: bool, fixed: float, start: float) -> int:
        counts = _edge_counts(m, al, along_u, fixed, start)
        return _classify(counts[0], counts[1], counts[3]) if memory is None else memory.edge(key, counts)

    v_edges = [
        [state(("v", u0 + k, v0 + r), False, al.offset_u + (u0 + k), al.offset_v + (v0 + r)) for k in range(cols + 1)]
        for r in range(rows)
    ]
    h_edges = [
        [state(("h", u0 + c, v0 + k), True, al.offset_v + (v0 + k), al.offset_u + (u0 + c)) for c in range(cols)]
        for k in range(rows + 1)
    ]
    return ArenaGrid(al, eu, ev, u0 - eu, v0 - ev, cols, rows, v_edges, h_edges)


# 9 annex5 runs (eval_arena_walls.py, 10 s snapshots): 5 / 2 kept all but 2 of
# the 1900+ walls ever mapped with no false wall the raw grid didn't have too;
# 4 / 2 kept all and added 2 false ones; false walls never read above 4.
STICKY_MIN_SAMPLES = 5  # an edge read this strongly as wall (of EDGE_SAMPLES) ...
STICKY_MIN_UPDATES = 2  # ... in this many grid updates stays WALL from then on
FLOWN_MARGIN = 0.25  # pose this far inside a cell (from every grid line) counts as in it
TRACK_MAX = 5000  # poses kept between grid updates (5 Hz: 1000 s)


class EdgeMemory:
    """Sticky walls for the arena grid (pass the same instance to every
    build_grid call).

    Why: on a revisit SLAM has drifted 0.1-0.3 m, and Cartographer counts the
    new scans' free-space hits through the old wall position, so a wall that
    was clearly mapped fades to free (2026-11-28 annex5 runs: 3-20 of ~230
    walls lost by the end, every one read clear free across the whole band
    for the rest of the flight). The map alone can't tell such a faded wall
    from a real opening, so an edge read as a strong wall
    (>= STICKY_MIN_SAMPLES) in STICKY_MIN_UPDATES updates stays WALL until
    the drone itself flies through it (its SLAM pose moves from well inside
    one cell to well inside the 4-neighbour across that edge; add_pose).
    open_updates > 0 also re-opens it after that many updates in a row with
    the whole band clear free and no wall line near (off by default: the
    faded walls above would re-open too).

    Edges are keyed by grid-line index in the alignment's frame (not by
    window position), so they stay on their edge as the map and the window
    grow; when the alignment moves the keys follow the grid lines
    (_index_shift: only an offset wrapping across 0 / 1 shifts them)."""

    def __init__(
        self,
        min_samples: int = STICKY_MIN_SAMPLES,
        min_updates: int = STICKY_MIN_UPDATES,
        open_updates: int = 0,
    ) -> None:
        self.min_samples = min_samples
        self.min_updates = min_updates
        self.open_updates = open_updates
        self.strong: dict = {}  # key -> updates it read as a strong wall
        self.open_streak: dict = {}  # sticky key -> updates in a row read clear open
        self.flown: set = set()  # keys the drone flew through
        self._al: Optional[Alignment] = None
        self._last_cell: Optional[Tuple[int, int]] = None
        self._poses: List[Tuple[float, float]] = []
        self._lock = threading.Lock()

    # -- inputs ---------------------------------------------------------------

    def add_pose(self, x: float, y: float) -> None:
        """Drone (SLAM) position in the map frame; any thread, a few Hz."""
        with self._lock:
            self._poses.append((x, y))
            if len(self._poses) > TRACK_MAX:
                del self._poses[: len(self._poses) - TRACK_MAX]

    def is_sticky(self, key) -> bool:
        return key not in self.flown and self.strong.get(key, 0) >= self.min_updates

    # -- build_grid hooks ---------------------------------------------------------

    def begin(self, al: Alignment) -> None:
        """Start of a grid update under alignment al: move the keys if the
        alignment changed, then take in the poses since the last update."""
        if self._al is not None and self._al != al:
            su, sv = self._index_shift(self._al, al)
            if su or sv:
                self.strong = {(o, a + su, b + sv): n for (o, a, b), n in self.strong.items()}
                self.open_streak = {(o, a + su, b + sv): n for (o, a, b), n in self.open_streak.items()}
                self.flown = {(o, a + su, b + sv) for (o, a, b) in self.flown}
                if self._last_cell is not None:
                    self._last_cell = (self._last_cell[0] + su, self._last_cell[1] + sv)
        self._al = al
        with self._lock:
            poses, self._poses = self._poses, []
        for x, y in poses:
            cell = self._confident_cell(al, x, y)
            if cell is None:
                continue
            last = self._last_cell
            self._last_cell = cell
            if last is None or cell == last:
                continue
            du, dv = cell[0] - last[0], cell[1] - last[1]
            if abs(du) + abs(dv) != 1:
                continue  # jumped (missed poses / diagonal): which edge is unclear
            if du:
                key = ("v", max(cell[0], last[0]), cell[1])
            else:
                key = ("h", cell[0], max(cell[1], last[1]))
            self.flown.add(key)
            self.open_streak.pop(key, None)

    def edge(self, key, counts: Tuple[int, int, int, int]) -> int:
        """State of one edge this update, from its _edge_counts."""
        wall, free, clear, line = counts
        if key in self.flown:
            # the drone flew through it: no wall can stand across its own
            # path, whatever a drifted wall nearby makes the map say
            return OPEN
        raw = _classify(wall, free, line)
        if max(wall, line if SHIFTED_WALL_MIN <= EDGE_SAMPLES else 0) >= self.min_samples:
            self.strong[key] = self.strong.get(key, 0) + 1
            self.open_streak.pop(key, None)
        if not self.is_sticky(key) or raw == WALL:
            return raw
        if self.open_updates > 0:
            if raw == OPEN and clear >= EDGE_SAMPLES and line == 0:
                n = self.open_streak.get(key, 0) + 1
                if n >= self.open_updates:
                    del self.strong[key]
                    self.open_streak.pop(key, None)
                    return raw
                self.open_streak[key] = n
            else:
                self.open_streak.pop(key, None)
        return WALL

    # -- helpers ------------------------------------------------------------------

    @staticmethod
    def _confident_cell(al: Alignment, x: float, y: float) -> Optional[Tuple[int, int]]:
        u, v = al.to_arena(x, y)
        fu, fv = u - al.offset_u, v - al.offset_v
        ku, kv = math.floor(fu), math.floor(fv)
        if min(fu - ku, fv - kv) < FLOWN_MARGIN or max(fu - ku, fv - kv) > 1.0 - FLOWN_MARGIN:
            return None
        return ku, kv

    @staticmethod
    def _index_shift(old: Alignment, new: Alignment) -> Tuple[int, int]:
        """How the grid-line indices move from old to new. The alignment is
        fitted to the walls, so a change means the map content moved (or the
        fit jittered): every grid line moved by the smallest amount that
        explains the offset change, i.e. the indices only shift when an
        offset wraps across 0 / 1 (0.99 -> 0.01: line k + 0.99 is now
        k + 1 + 0.01). A turn of the content about the map origin leaves
        arena coordinates as they are."""

        def shift(a: float, b: float) -> int:
            d = (b - a + 0.5) % 1.0 - 0.5
            return round(a + d - b)

        return shift(old.offset_u, new.offset_u), shift(old.offset_v, new.offset_v)


def edge_stream(grid: ArenaGrid) -> List[int]:
    return [e for row in grid.v_edges for e in row] + [e for row in grid.h_edges for e in row]


def encode_parts(grid: ArenaGrid, gen: int) -> List[bytes]:
    """ARENA_GRID TUNNEL payloads for the whole grid (see the module docstring)."""
    al = grid.alignment
    edges = edge_stream(grid)
    nparts = max(1, (len(edges) + EDGES_PER_PART - 1) // EDGES_PER_PART)
    parts = []
    for part in range(nparts):
        chunk = edges[part * EDGES_PER_PART : (part + 1) * EDGES_PER_PART]
        header = _ARENA_HEADER.pack(
            gen & 0xFF,
            part,
            nparts,
            int(round(math.degrees(al.theta_rad) * 100)),
            int(round(al.offset_u * 1000)) % 1000,
            int(round(al.offset_v * 1000)) % 1000,
            grid.entry_u,
            grid.entry_v,
            grid.col0,
            grid.row0,
            grid.cols,
            grid.rows,
        )
        parts.append(header + pack(chunk))
    return parts


def decode_part(payload: bytes) -> Optional[Tuple[tuple, int, int, bytes]]:
    """-> (header fields minus part/nparts, part, nparts, packed edges), or None."""
    if len(payload) < _ARENA_HEADER.size:
        return None
    f = _ARENA_HEADER.unpack_from(payload)
    if f[2] == 0 or f[1] >= f[2]:
        return None
    return (f[0],) + f[3:], f[1], f[2], payload[_ARENA_HEADER.size :]


class ArenaGridSender:
    """Holds the latest grid's payloads and hands them out one per call, round
    robin, so a GCS that starts late or misses a packet fills in. gen counts up
    each time the grid changes."""

    def __init__(self) -> None:
        self._parts: List[bytes] = []
        self._next = 0
        self._gen = 0
        self._last: Optional[Tuple[tuple, List[int]]] = None

    def update(self, grid: ArenaGrid) -> None:
        al = grid.alignment
        key = (
            (round(al.theta_rad, 4), round(al.offset_u, 3), round(al.offset_v, 3),
             grid.entry_u, grid.entry_v, grid.col0, grid.row0, grid.cols, grid.rows),
            edge_stream(grid),
        )
        if key == self._last:
            return
        self._last = key
        self._gen = (self._gen + 1) & 0xFF
        self._parts = encode_parts(grid, self._gen)
        self._next = 0

    def next_payload(self) -> Optional[bytes]:
        parts = self._parts  # one read: update() may swap it from another thread
        if not parts:
            return None
        i = self._next % len(parts)
        self._next = i + 1
        return parts[i]


# -- the way through the arena grid ----------------------------------------------------

_STEPS = ((0, 1, 0), (1, 0, 1), (0, -1, 2), (-1, 0, 3))  # (dcol, drow, index in cell_walls: N E S W)


def cell_center(grid: ArenaGrid, col: int, row: int) -> Tuple[float, float]:
    al = grid.alignment
    return al.to_map(al.offset_u + grid.entry_u + col + 0.5, al.offset_v + grid.entry_v + row + 0.5)


def route(grid: ArenaGrid, start: Tuple[float, float], goal: Tuple[float, float]) -> Optional[List[Tuple[float, float]]]:
    """Shortest way from start to goal (map-frame points, on the grid's own
    frame -- i.e. drift-corrected) through OPEN edges only, cell centre to
    cell centre: [start, corner centres..., goal]. None if either is outside
    the grid or no OPEN way joins them. Every step goes through the middle
    of a 1 m opening, the safest line in a maze of 1 m corridors."""
    s = grid.cell_of(*start)
    g = grid.cell_of(*goal)
    if grid.cell_walls(*s) is None or grid.cell_walls(*g) is None:
        return None
    prev = {s: None}
    queue = [s]
    for cell in queue:
        if cell == g:
            break
        walls = grid.cell_walls(*cell)
        for dc, dr, k in _STEPS:
            nxt = (cell[0] + dc, cell[1] + dr)
            if walls[k] == OPEN and nxt not in prev and grid.cell_walls(*nxt) is not None:
                prev[nxt] = cell
                queue.append(nxt)
    if g not in prev:
        return None
    cells = []
    c = g
    while c is not None:
        cells.append(c)
        c = prev[c]
    cells.reverse()
    pts = [start]
    for i in range(1, len(cells) - 1):  # turns only (straight runs need no point)
        a, b, n = cells[i - 1], cells[i], cells[i + 1]
        if (b[0] - a[0], b[1] - a[1]) != (n[0] - b[0], n[1] - b[1]):
            pts.append(cell_center(grid, *b))
    if len(cells) > 1:
        pts.append(cell_center(grid, *cells[-1]))
    pts.append(goal)
    return pts


def wall_segments(grid: ArenaGrid) -> List[Tuple[float, float, float, float]]:
    """Every edge that is not OPEN (WALL or UNKNOWN), as a map-frame segment:
    what a path through the grid must keep clear of."""
    al = grid.alignment
    out = []

    def corner(col, row):
        return al.to_map(al.offset_u + grid.entry_u + col, al.offset_v + grid.entry_v + row)

    for r in range(grid.rows):
        for k in range(grid.cols + 1):
            if grid.v_edges[r][k] != OPEN:
                col, row = grid.col0 + k, grid.row0 + r
                out.append(corner(col, row) + corner(col, row + 1))
    for k in range(grid.rows + 1):
        for c in range(grid.cols):
            if grid.h_edges[k][c] != OPEN:
                col, row = grid.col0 + c, grid.row0 + k
                out.append(corner(col, row) + corner(col + 1, row))
    return out


def _seg_dist(p, q, a, b) -> float:
    """Distance between segments pq and ab."""
    def pt_seg(x, y, a0, a1, b0, b1):
        dx, dy = b0 - a0, b1 - a1
        n = dx * dx + dy * dy
        t = 0.0 if n == 0 else max(0.0, min(1.0, ((x - a0) * dx + (y - a1) * dy) / n))
        return math.hypot(x - a0 - t * dx, y - a1 - t * dy)

    def cross(o, a1, b1):
        return (a1[0] - o[0]) * (b1[1] - o[1]) - (a1[1] - o[1]) * (b1[0] - o[0])

    d1, d2 = cross(p, q, a), cross(p, q, b)
    d3, d4 = cross(a, b, p), cross(a, b, q)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
        return 0.0
    return min(pt_seg(p[0], p[1], a[0], a[1], b[0], b[1]), pt_seg(q[0], q[1], a[0], a[1], b[0], b[1]),
               pt_seg(a[0], a[1], p[0], p[1], q[0], q[1]), pt_seg(b[0], b[1], p[0], p[1], q[0], q[1]))


def clearance_fn(segments: Sequence[Tuple[float, float, float, float]], near: Tuple[float, float],
                 radius: float = 3.0, half_thickness: float = 0.04):
    """clear(a, b): the smallest distance from the straight line a -> b to a
    wall face (segments within `radius` of `near` only)."""
    r2 = (radius + 1.0) ** 2
    local = [((x0, y0), (x1, y1)) for x0, y0, x1, y1 in segments
             if min((x0 - near[0]) ** 2 + (y0 - near[1]) ** 2, (x1 - near[0]) ** 2 + (y1 - near[1]) ** 2) <= r2]

    def clear(a, b) -> float:
        best = math.inf
        for s0, s1 in local:
            best = min(best, _seg_dist(a, b, s0, s1))
        return max(0.0, best - half_thickness)

    return clear


def best_cell_shift(grid: ArenaGrid, pose: Tuple[float, float], yaw: float,
                    scan: Sequence[Tuple[float, float]], max_shift: int = 1, tol_m: float = 0.12,
                    half_thickness: float = 0.04) -> Tuple[Tuple[int, int], int, int]:
    """Which whole-cell shift of `pose` (map frame, drift-corrected) makes the
    live scan fit the grid's WALL edges best. Grid snapping only knows the
    drift modulo 1 m; when SLAM slips more than that (Gazebo annex5 run
    20261129_070906: 1.15 m on the way home) the corrected pose sits one cell
    off and the way through the grid runs into walls. scan: returns in the
    LiDAR frame (x forward), yaw: the LiDAR's map-frame heading. Returns
    ((dcol, drow), inliers of that shift, inliers of (0, 0)); a return is an
    inlier within tol_m of a WALL edge's face."""
    al = grid.alignment
    c, s = math.cos(yaw), math.sin(yaw)
    rel = [(px * c - py * s, px * s + py * c) for px, py in scan]
    walls = []

    def corner(col, row):
        return al.to_map(al.offset_u + grid.entry_u + col, al.offset_v + grid.entry_v + row)

    for r in range(grid.rows):
        for k in range(grid.cols + 1):
            if grid.v_edges[r][k] == WALL:
                col, row = grid.col0 + k, grid.row0 + r
                walls.append(corner(col, row) + corner(col, row + 1))
    for k in range(grid.rows + 1):
        for cc in range(grid.cols):
            if grid.h_edges[k][cc] == WALL:
                col, row = grid.col0 + cc, grid.row0 + k
                walls.append(corner(col, row) + corner(col + 1, row))
    ca, sa = math.cos(al.theta_rad), math.sin(al.theta_rad)
    reach2 = 16.0

    def inliers(px, py):
        near = [w for w in walls if min((w[0] - px) ** 2 + (w[1] - py) ** 2, (w[2] - px) ** 2 + (w[3] - py) ** 2) < reach2]
        n = 0
        for dx, dy in rel:
            qx, qy = px + dx, py + dy
            for x0, y0, x1, y1 in near:
                ex, ey = x1 - x0, y1 - y0
                t = max(0.0, min(1.0, ((qx - x0) * ex + (qy - y0) * ey) / (ex * ex + ey * ey)))
                if math.hypot(qx - x0 - t * ex, qy - y0 - t * ey) - half_thickness <= tol_m:
                    n += 1
                    break
        return n

    best = ((0, 0), inliers(*pose))
    zero = best[1]
    for dc in range(-max_shift, max_shift + 1):
        for dr in range(-max_shift, max_shift + 1):
            if (dc, dr) == (0, 0):
                continue
            px, py = pose[0] + dc * ca - dr * sa, pose[1] + dc * sa + dr * ca
            col, row = grid.cell_of(px, py)
            if grid.cell_walls(col, row) is None:
                continue
            n = inliers(px, py)
            if n > best[1]:
                best = ((dc, dr), n)
    return best[0], best[1], zero
