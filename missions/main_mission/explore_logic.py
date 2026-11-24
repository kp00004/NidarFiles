"""Exploration + path following for the Main Mission -- pure, no rclpy.

Everything here works in the SLAM map frame (Cartographer's /map; origin and
heading = where Cartographer started). main_mission_logic.py turns the
setpoints into the FCU's local frame.

Reused, unchanged (onboard-autonomy, already unit-tested):
    frontier_detector.detect_frontiers()   where the known map meets unknown
    exploration_policy.score_candidates()  which frontier next (distance vs
                                           information, visited, hysteresis,
                                           blacklist) + apply_sweep_radius()

Added here (ported from TeamArdra/gps_denied path_follower_position.py and
frontier_explorer.py, Rish-736, adapted to these modules):
  * PlanningGrid: the map coarsened to `plan_res_m`, with a clearance field
    (distance from each cell to the nearest wall cell). A cell closer to a
    wall than `hard_clearance_m` (the drone's radius incl. guards + a small
    margin) is blocked -- A* plans a point, so without it a path could graze
    a wall. Between hard_clearance_m and soft_clearance_m a cell is allowed
    but costs more, so A* keeps to the middle of a corridor instead of being
    forbidden from it (2026-11-24: a single 0.42 m hard inflation closed
    every 1 m corridor of the rulebook's Annexure 5 maze). Unknown counts as
    blocked (never plan through what has not been seen). Cells behind the start line are blocked too: the entry is
    on the arena boundary, so whatever the LiDAR sees out of the entry gap is
    the hall, not the arena (see ExploreConfig.behind_start_m).
  * astar(): 8-connected A* over that grid with the clearance cost (no
    diagonal squeeze between two blocked cells), collinear points merged.
  * Explorer.choose(): frontier -> nearest reachable free cell -> A* path;
    a frontier that fails is blacklisted (the policy's own blacklist).
  * PathFollower: carrot point `lookahead_m` along the path (bounded step, so
    the drone never gets a far target), a small push away from walls closer
    than `repulsion_radius_m`, face the direction of travel, and a stuck
    check (no progress -> the caller blacklists the goal and replans).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from nidar_autonomy.exploration_policy import (
    apply_sweep_radius,
    record_failure,
    record_visit,
    score_candidates,
)
from nidar_autonomy.frontier_detector import detect_frontiers
from nidar_autonomy.geometry import wrap
import heapq

Point = Tuple[float, float]
Cell = Tuple[int, int]

FREE = 0
BLOCKED = 100


@dataclass(frozen=True)
class ExploreConfig:
    plan_res_m: float = 0.1  # planning cell size (>= the /map resolution)
    # Wall clearance, measured from a cell's centre to the nearest wall cell's
    # centre (a wall cell = where the wall surface is). 1 m corridor: its
    # centre is ~0.5 m from both walls, ~0.4 m if Cartographer thickens a wall
    # by a cell -- both clear 0.36; a 0.6 m gap (0.3 m) does not.
    hard_clearance_m: float = 0.30  # to wall-CELL centres (~0.35 to the wall face): drone radius incl. guards ~0.34; closer = blocked
    soft_clearance_m: float = 0.60  # closer than this costs extra: paths keep to the middle
    soft_weight: float = 4.0  # step cost x (1 + weight) right at hard_clearance_m
    # Cartographer's /map: every cell starts at 50 (unknown odds); a few
    # "miss" scans pull free space into the 40s, a mature map into the 10s;
    # walls go 50 -> 80. Main Mission (Sim) 2026-10-21: a fresh map had its
    # free space at 40-44, so a stricter "free" (25) left NOTHING traversable.
    occupied_at: int = 50  # /map value counted as a wall
    free_below: int = 48  # /map value counted as free
    min_frontier_cells: int = 6
    snap_radius_m: float = 1.0  # frontier/start -> nearest free planning cell
    max_goal_attempts: int = 5  # frontiers tried per choose() before giving up
    # Fly to the REACHABLE cell nearest a frontier (within approach_radius_m),
    # not to the frontier itself: in 1 m corridors the cells between the
    # drone and a frontier are often still "not sure" (seen once) and so
    # blocked, the snapped goal lands in a disconnected pocket, A* fails, the
    # frontier is blacklisted and exploration ends early (Annexure 5 2D sim,
    # 2026-11-25: 30 % coverage). From the approach cell the LiDAR sees the
    # gap and the next plan goes through.
    approach_radius_m: float = 2.5
    # Arena limits relative to the entry pose (no arena layout is known):
    behind_start_m: float = 0.5  # block anything further behind the start line
    # Entry funnel: the drone is placed in the launch box just OUTSIDE the
    # entry, so until it is past the entry wall (entry_funnel_depth_m ahead)
    # only a strip +-entry_funnel_halfwidth_m wide is in bounds -- otherwise
    # it explores the hall along the outside of the arena (Annexure 5 2D sim,
    # 2026-11-25: 2% coverage) and would collect geofence penalties.
    entry_funnel_depth_m: float = 0.7
    entry_funnel_halfwidth_m: float = 0.8
    max_range_m: float = 21.5  # ~15 m x 15 m arena diagonal
    # exploration_policy weights (its own defaults, from gps_denied)
    min_goal_distance_m: float = 0.7
    info_weight: float = 0.4
    hysteresis_bonus: float = 2.0
    visit_cell_m: float = 0.75
    visit_weight: float = 0.6
    visit_radius_m: float = 1.5
    max_failures: int = 3
    sweep_radius_m: float = 5.0
    # A frontier the drone already flew to and that is still there can't be
    # cleared by the LiDAR (e.g. a not-sure cell at a wall tip): skip any
    # frontier this close to a goal already reached (Main Mission (Sim)
    # 2026-10-21 ping-ponged between two such goals).
    reached_radius_m: float = 0.75


@dataclass(frozen=True)
class FollowConfig:
    lookahead_m: float = 0.6  # carrot distance along the path
    # Corners: the drone flies straight at the carrot, so a carrot 0.6 m past
    # a 90 deg turn cuts ~0.2 m inside it -- in a 1 m corridor that is the wall
    # (Annexure 5 2D sim, 2026-11-24). At a turn sharper than corner_turn_deg
    # (judged over corner_window_m, so the grid's 45 deg stair-steps don't
    # count) the carrot waits at the corner until the drone is within
    # corner_reach_m of it.
    corner_turn_deg: float = 35.0
    corner_window_m: float = 0.3
    corner_reach_m: float = 0.2
    goal_tolerance_m: float = 0.35
    repulsion_radius_m: float = 0.6  # walls closer than this push the setpoint away
    repulsion_gain: float = 0.5
    repulsion_max_m: float = 0.25
    # Line of sight: the drone flies STRAIGHT at its setpoint, so the setpoint
    # must be reachable in a straight line that keeps this clearance (wall-cell
    # centre distance, like ExploreConfig.hard_clearance_m). Otherwise the
    # carrot is pulled back along the path. Without it a carrot 0.6 m along a
    # path that wraps round a wall end sat behind the wall, and with the
    # repulsion offset the setpoint was ~0.9 m away -- through the wall
    # (Annexure 5 2D sim, 2026-11-25: 19 % of ticks closer than 0.34 m).
    los_clearance_m: float = 0.36
    los_min_carrot_m: float = 0.15
    yaw_min_step_m: float = 0.25  # only turn towards the carrot if it is this far
    # Turn the nose gently: the SLAM pose lags the FCU's heading, so fast turns
    # make the two frames disagree (Main Mission (Sim) 2026-10-21: a 50 deg/s
    # turn skewed the setpoints and the drone hit a wall).
    yaw_rate_max_rps: float = math.radians(30)
    # "travel": nose turns towards the carrot (above). "hold": keep the
    # heading the path started with and fly sideways/backwards -- the 360 deg
    # LiDAR doesn't need the nose pointed, and every turn degrades 2D SLAM and
    # the optical-flow EKF (Gazebo annex5 2026-11-25: constant turning, then
    # SLAM error 0.26 -> 1.5 m and a wall hit).
    yaw_mode: str = "travel"
    stuck_window_s: float = 12.0
    stuck_min_move_m: float = 0.4


@dataclass(frozen=True)
class EntryPose:
    """Where the mission started, in the map frame. `yaw` = the direction
    into the arena (the drone is placed facing into it)."""

    x: float
    y: float
    yaw: float

    def ahead(self, x: float, y: float) -> float:
        """Signed distance of (x, y) along the entry heading."""
        return (x - self.x) * math.cos(self.yaw) + (y - self.y) * math.sin(self.yaw)

    def side(self, x: float, y: float) -> float:
        """Signed distance of (x, y) to the left of the entry heading."""
        return -(x - self.x) * math.sin(self.yaw) + (y - self.y) * math.cos(self.yaw)


def in_bounds(entry: "EntryPose", x: float, y: float, cfg: "ExploreConfig") -> bool:
    """Arena limits relative to the entry: not behind the start line, inside
    the entry funnel until past the entry wall, within max range."""
    a = entry.ahead(x, y)
    if a < -cfg.behind_start_m:
        return False
    if a < cfg.entry_funnel_depth_m and abs(entry.side(x, y)) > cfg.entry_funnel_halfwidth_m:
        return False
    return math.hypot(x - entry.x, y - entry.y) <= cfg.max_range_m


# --------------------------------------------------------------------------- grid


class PlanningGrid:
    """The /map dict (frontier_detector's shape: info.resolution/width/height/
    origin.position, row-major data, -1 unknown, 0..100 occupancy) reduced
    to a traversable/blocked grid for A*."""

    def __init__(self, grid: dict, cfg: ExploreConfig, entry: Optional[EntryPose] = None) -> None:
        info = grid["info"]
        self.src_res = float(info["resolution"])
        src_w, src_h = int(info["width"]), int(info["height"])
        self.origin = (float(info["origin"]["position"]["x"]), float(info["origin"]["position"]["y"]))
        data = grid["data"]
        factor = max(1, int(round(cfg.plan_res_m / self.src_res)))
        self.res = self.src_res * factor
        self.width = math.ceil(src_w / factor)
        self.height = math.ceil(src_h / factor)
        n = self.width * self.height
        occupied = bytearray(n)
        free = bytearray(n)  # at least one source cell confidently free
        for row in range(src_h):
            crow = row // factor
            base = row * src_w
            for col in range(src_w):
                v = data[base + col]
                i = crow * self.width + col // factor
                if v >= cfg.occupied_at:
                    occupied[i] = 1
                elif 0 <= v < cfg.free_below:
                    free[i] = 1
        self.occupied = occupied
        self.seen_free = free
        # clearance field: distance (m) from each cell centre to the nearest
        # wall cell centre, up to soft_clearance_m (beyond that: math.inf)
        hard = cfg.hard_clearance_m
        soft = max(cfg.soft_clearance_m, hard)
        reach = math.ceil(soft / self.res)
        offsets = []
        for dr in range(-reach, reach + 1):
            for dc in range(-reach, reach + 1):
                d = math.hypot(dc, dr) * self.res
                if d < soft:
                    offsets.append((dc, dr, d))
        clearance = [math.inf] * n
        for i in range(n):
            if not occupied[i]:
                continue
            c0, r0 = i % self.width, i // self.width
            for dc, dr, d in offsets:
                c, rr = c0 + dc, r0 + dr
                if 0 <= c < self.width and 0 <= rr < self.height:
                    j = rr * self.width + c
                    if d < clearance[j]:
                        clearance[j] = d
        self.clearance = clearance
        # traversable = seen free, not a wall, and at least hard_clearance_m
        # from every wall; unknown/uncertain = blocked
        blocked = bytearray(1 if occupied[i] or not free[i] or clearance[i] < hard - 1e-9 else 0 for i in range(n))
        # step-cost multiplier: 1 in the open, up to 1 + soft_weight next to the hard limit
        band = soft - hard
        self.cost = [
            1.0 + cfg.soft_weight * ((soft - d) / band) ** 2 if band > 0 and d < soft else 1.0
            for d in clearance
        ]
        # arena limits relative to the entry
        if entry is not None:
            for i in range(n):
                if blocked[i]:
                    continue
                x, y = self.center((i % self.width, i // self.width))
                if not in_bounds(entry, x, y, cfg):
                    blocked[i] = 1
        self.blocked = blocked

    # -- geometry -----------------------------------------------------------------
    def cell(self, p: Point) -> Cell:
        return (math.floor((p[0] - self.origin[0]) / self.res), math.floor((p[1] - self.origin[1]) / self.res))

    def center(self, c: Cell) -> Point:
        return (self.origin[0] + (c[0] + 0.5) * self.res, self.origin[1] + (c[1] + 0.5) * self.res)

    def inside(self, c: Cell) -> bool:
        return 0 <= c[0] < self.width and 0 <= c[1] < self.height

    def free(self, c: Cell) -> bool:
        return self.inside(c) and not self.blocked[c[1] * self.width + c[0]]

    def nearest_free(self, p: Point, radius_m: float) -> Optional[Point]:
        """Centre of the closest traversable cell within `radius_m` of p
        (breadth-first over cells, any state), or None."""
        start = self.cell(p)
        max_steps = math.ceil(radius_m / self.res)
        if self.free(start):
            return self.center(start)
        seen = {start}
        queue = deque([(start, 0)])
        best = None
        while queue:
            c, d = queue.popleft()
            if d > max_steps:
                break
            if self.free(c):
                q = self.center(c)
                dist = math.hypot(q[0] - p[0], q[1] - p[1])
                if dist <= radius_m and (best is None or dist < best[0]):
                    best = (dist, q)
                continue
            for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n = (c[0] + dc, c[1] + dr)
                if n not in seen and self.inside(n):
                    seen.add(n)
                    queue.append((n, d + 1))
        return None if best is None else best[1]

    def segment_clearance(self, a: Point, b: Point, step_m: float = 0.05) -> float:
        """Smallest wall clearance along the straight line a -> b, 0 where it
        crosses unknown, a wall or the map edge. The first step_m around a is
        skipped: the drone is already there (a tight spot must not freeze it)."""
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step_m))
        worst = math.inf
        for k in range(1, n + 1):
            q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            c = self.cell(q)
            if not self.inside(c):
                return 0.0
            i = c[1] * self.width + c[0]
            if self.occupied[i] or not self.seen_free[i]:
                return 0.0
            worst = min(worst, self.clearance[i])
        return worst

    def sees(self, a: Point, b: Point, step_m: float = 0.05) -> bool:
        """No wall cell on the straight line a -> b (unknown does not block a
        LiDAR's view of a frontier)."""
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step_m))
        for k in range(1, n):
            q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            c = self.cell(q)
            if self.inside(c) and self.occupied[c[1] * self.width + c[0]]:
                return False
        return True

    def reachable_from(self, p: Point, snap_m: float) -> Dict[Cell, None]:
        """Every free cell connected to p's nearest free cell, with A*'s moves
        (8-connected, no diagonal squeeze between blocked cells)."""
        s = self.nearest_free(p, snap_m)
        if s is None:
            return {}
        start = self.cell(s)
        seen: Dict[Cell, None] = {start: None}
        queue = deque([start])
        while queue:
            cur = queue.popleft()
            for dc, dr, _ in _MOVES:
                nxt = (cur[0] + dc, cur[1] + dr)
                if nxt in seen or not self.free(nxt):
                    continue
                if dc and dr and not (self.free((cur[0] + dc, cur[1])) and self.free((cur[0], cur[1] + dr))):
                    continue
                seen[nxt] = None
                queue.append(nxt)
        return seen

    def wall_points_near(self, p: Point, radius_m: float) -> List[Point]:
        """Centres of occupied (not merely inflated) cells within radius."""
        c0 = self.cell(p)
        reach = math.ceil(radius_m / self.res)
        pts = []
        for dr in range(-reach, reach + 1):
            for dc in range(-reach, reach + 1):
                c = (c0[0] + dc, c0[1] + dr)
                if self.inside(c) and self.occupied[c[1] * self.width + c[0]]:
                    q = self.center(c)
                    if math.hypot(q[0] - p[0], q[1] - p[1]) <= radius_m:
                        pts.append(q)
        return pts


def normalize_grid(grid: dict, cfg: ExploreConfig) -> dict:
    """Cartographer's /map holds probabilities (free space ~10-20, walls
    ~50-80), but frontier_detector only counts a cell as free when it is
    exactly 0 (its synthetic test maps): on a real map it would find no
    frontier at all (seen in Main Mission (Sim), 2026-10-21). Map it to
    the detector's three values: free -> 0, wall -> 100, and unknown OR not
    sure yet -> -1. Cartographer leaves a ring of not-sure cells (between
    free_below and occupied_at) around what it has seen; counting them as
    walls breaks the frontier into crumbs smaller than min_frontier_cells,
    and exploration stops early (Main Mission (Sim) 2026-10-21: "map
    complete" after 45 s). Not sure = still worth looking at."""
    data = [
        0 if 0 <= v < cfg.free_below else (100 if v >= cfg.occupied_at else -1)
        for v in grid["data"]
    ]
    return {"info": grid["info"], "data": data}


_MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


def astar(grid: PlanningGrid, start: Cell, goal: Cell) -> Optional[List[Cell]]:
    """Cheapest 8-connected cell path start -> goal over free cells; a step
    costs its length x the clearance cost of the cell it enters. Diagonals
    may not squeeze between two blocked cells. None if unreachable."""
    if not grid.free(start) or not grid.free(goal):
        return None
    w = grid.width

    def h(c: Cell) -> float:  # octile distance: admissible (every cost >= 1)
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    g_cost = {start: 0.0}
    came: Dict[Cell, Cell] = {}
    heap = [(h(start), 0, start)]
    tie = 0
    closed = set()
    while heap:
        _, _, cur = heapq.heappop(heap)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            return path[::-1]
        if cur in closed:
            continue
        closed.add(cur)
        base = g_cost[cur]
        for dc, dr, step in _MOVES:
            nxt = (cur[0] + dc, cur[1] + dr)
            if nxt in closed or not grid.free(nxt):
                continue
            if dc and dr and not (grid.free((cur[0] + dc, cur[1])) and grid.free((cur[0], cur[1] + dr))):
                continue
            cost = base + step * grid.cost[nxt[1] * w + nxt[0]]
            if cost < g_cost.get(nxt, math.inf):
                g_cost[nxt] = cost
                came[nxt] = cur
                tie += 1
                heapq.heappush(heap, (cost + h(nxt), tie, nxt))
    return None


def _merge_collinear(cells: List[Cell]) -> List[Cell]:
    if len(cells) <= 2:
        return cells
    out = [cells[0]]
    for prev, cur, nxt in zip(cells, cells[1:], cells[2:]):
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            out.append(cur)
    out.append(cells[-1])
    return out


def plan_path(grid: PlanningGrid, start: Point, goal: Point, snap_m: float) -> Optional[List[Point]]:
    """A* (astar) between the nearest free cells to start/goal. The path
    starts at `start` itself and ends at the free cell nearest the goal."""
    s = grid.nearest_free(start, snap_m)
    g = grid.nearest_free(goal, snap_m)
    if s is None or g is None:
        return None
    sc, gc = grid.cell(s), grid.cell(g)
    if sc == gc:
        path = [s, g] if s != g else [s]
    else:
        cells = astar(grid, sc, gc)
        if cells is None:
            return None
        path = [grid.center(c) for c in _merge_collinear(cells)]
        path[0], path[-1] = s, g
    return [start] + path[1:] if math.hypot(s[0] - start[0], s[1] - start[1]) > 1e-6 else path


def path_length(path: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


# ------------------------------------------------------------------------ explorer


@dataclass
class Choice:
    goal: Point
    path: List[Point]
    frontier_count: int


@dataclass
class Explorer:
    cfg: ExploreConfig
    visited: Dict[Tuple[int, int], int] = field(default_factory=dict)
    blacklist: Dict[Tuple[float, float], int] = field(default_factory=dict)
    goal: Optional[Point] = None
    frontier_count: int = 0
    reached: List[Point] = field(default_factory=list)

    def record_pose(self, x: float, y: float) -> None:
        record_visit(self.visited, x, y, self.cfg.visit_cell_m)

    def arrived(self, goal: Point) -> None:
        """The drone got to `goal`: whatever frontier is left there now has
        been looked at from close range -- don't send it back."""
        self.reached.append(goal)
        if self.goal == goal:
            self.goal = None

    def fail(self, goal: Point) -> None:
        record_failure(self.blacklist, goal[0], goal[1])
        if self.goal == goal:
            self.goal = None

    def choose(self, grid_dict: dict, pose: Point, entry: EntryPose, grid: Optional[PlanningGrid] = None) -> Optional[Choice]:
        """Best reachable frontier and the path to it, or None (= nothing
        reachable left to explore right now)."""
        c = self.cfg
        grid = grid or PlanningGrid(grid_dict, c, entry)
        frontiers = [f for f in detect_frontiers(normalize_grid(grid_dict, c)) if f.cell_count >= c.min_frontier_cells]
        # frontiers outside the arena limits are not ours to explore
        frontiers = [
            f for f in frontiers
            if in_bounds(entry, f.x, f.y, c)
            and not any(math.hypot(f.x - rx, f.y - ry) < c.reached_radius_m for rx, ry in self.reached)
        ]
        self.frontier_count = len(frontiers)
        scored = score_candidates(
            frontiers, pose=pose, current_goal=self.goal, visited=self.visited, blacklist=self.blacklist,
            min_goal_distance=c.min_goal_distance_m, info_weight=c.info_weight,
            hysteresis_bonus=c.hysteresis_bonus, visit_cell_size=c.visit_cell_m,
            visit_weight=c.visit_weight, visit_radius=c.visit_radius_m, max_failures=c.max_failures,
        )
        # local-first (apply_sweep_radius), the far ones only as fallbacks
        near = apply_sweep_radius(scored, c.sweep_radius_m)
        scored = near + [t for t in scored if t not in near]
        reachable = grid.reachable_from(pose, c.snap_radius_m)
        tried = 0
        seen = set()
        for target in scored:
            key = (round(target.x, 2), round(target.y, 2))
            if key in seen:
                continue
            seen.add(key)
            if tried >= c.max_goal_attempts:
                break
            tried += 1
            goal = (target.x, target.y)
            approach = _nearest_reachable(grid, reachable, goal, c.approach_radius_m)
            if approach is None:
                record_failure(self.blacklist, goal[0], goal[1])
                continue
            if math.hypot(approach[0] - pose[0], approach[1] - pose[1]) < c.min_goal_distance_m:
                # already as close as the map allows: looked at from here
                self.reached.append(goal)
                continue
            path = plan_path(grid, pose, approach, c.snap_radius_m)
            if path is None or len(path) < 2:
                record_failure(self.blacklist, goal[0], goal[1])
                continue
            self.goal = goal
            return Choice(goal=goal, path=path, frontier_count=len(frontiers))
        self.goal = None
        return None


def _nearest_reachable(grid: PlanningGrid, reachable: Dict[Cell, None], p: Point, radius_m: float) -> Optional[Point]:
    """The reachable cell centre closest to p, within radius_m, that can SEE
    p (no wall cell on the straight line; unknown is fine). Otherwise the
    nearest reachable cell can be on the far side of a wall: the drone flies
    there, can't look through it, marks the frontier reached, and runs out
    of frontiers (Gazebo Annexure 5, 2026-11-25: goals ping-ponged near the
    entry, 'map complete' at 80 s)."""
    c0 = grid.cell(p)
    reach = math.ceil(radius_m / grid.res)
    best = None
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            c = (c0[0] + dc, c0[1] + dr)
            if c in reachable:
                q = grid.center(c)
                d = math.hypot(q[0] - p[0], q[1] - p[1])
                if d <= radius_m and (best is None or d < best[0]) and grid.sees(q, p):
                    best = (d, q)
    return None if best is None else best[1]


# ------------------------------------------------------------------------- follower


@dataclass
class FollowCommand:
    target: Point  # map frame setpoint
    yaw: float  # map frame heading
    reached: bool
    stuck: bool
    remaining_m: float


class PathFollower:
    def __init__(self, cfg: FollowConfig) -> None:
        self.cfg = cfg
        self.path: List[Point] = []
        self._index = 0
        self._yaw: Optional[float] = None
        self._yaw_at: Optional[float] = None
        self._progress: deque = deque()

    def set_path(self, path: Sequence[Point], now: float) -> None:
        """New or replanned path. The stuck window is NOT reset here: a
        replan every few seconds must not hide that the drone isn't moving
        (only clear() resets it)."""
        self.path = list(path)
        self._index = 0
        if not self._progress:
            self._progress.append((now, self.path[0]))

    def clear(self) -> None:
        self.path = []
        self._progress.clear()

    def step(self, now: float, pose: Point, yaw: float, walls: Sequence[Point],
             clear: Optional[Callable[[Point, Point], float]] = None) -> FollowCommand:
        """`clear(a, b)`: the smallest wall clearance along the straight line
        a -> b (PlanningGrid.segment_clearance); None = no line-of-sight check."""
        c = self.cfg
        if self._yaw is None:
            self._yaw = yaw
        if not self.path:
            return FollowCommand(pose, self._yaw, True, False, 0.0)
        # progress along the path: closest segment at or after the current one
        best_i, best_d = self._index, float("inf")
        for i in range(self._index, len(self.path) - 1):
            d = _dist_to_segment(pose, self.path[i], self.path[i + 1])
            if d < best_d - 1e-9:
                best_i, best_d = i, d
            if d > best_d + 2.0:
                break  # well past the nearest part: stop looking further along
        self._index = best_i
        end = self.path[-1]
        to_end = math.hypot(end[0] - pose[0], end[1] - pose[1])
        remaining = to_end if self._index >= len(self.path) - 2 else (
            math.hypot(self.path[self._index + 1][0] - pose[0], self.path[self._index + 1][1] - pose[1])
            + path_length(self.path[self._index + 1:])
        )
        if to_end <= c.goal_tolerance_m:
            return FollowCommand(end, self._yaw, True, False, 0.0)
        carrot = _point_along(self.path, self._index, pose, c.lookahead_m)
        corner = _next_corner(self.path, self._index, pose, c)
        if corner is not None:
            carrot = corner
        if clear is not None and clear(pose, carrot) < c.los_clearance_m:
            # pull the carrot back along the path until it is in sight
            dist = min(c.lookahead_m, math.hypot(carrot[0] - pose[0], carrot[1] - pose[1]))
            while dist > c.los_min_carrot_m:
                dist *= 0.7
                carrot = _point_along(self.path, self._index, pose, dist)
                if clear(pose, carrot) >= c.los_clearance_m:
                    break
        # wall repulsion (low-cost potential field from the mapped walls)
        px = py = 0.0
        for wx, wy in walls:
            dx, dy = pose[0] - wx, pose[1] - wy
            d = math.hypot(dx, dy)
            if 1e-6 < d < c.repulsion_radius_m:
                push = c.repulsion_gain * (c.repulsion_radius_m - d) / c.repulsion_radius_m
                px += push * dx / d
                py += push * dy / d
        mag = math.hypot(px, py)
        if mag > c.repulsion_max_m:
            px, py = px * c.repulsion_max_m / mag, py * c.repulsion_max_m / mag
        target = (carrot[0] + px, carrot[1] + py)
        if clear is not None and (px or py) and clear(pose, target) < c.los_clearance_m:
            target = carrot  # the push itself would take it out of sight
        if c.yaw_mode != "hold" and math.hypot(carrot[0] - pose[0], carrot[1] - pose[1]) >= c.yaw_min_step_m:
            want = math.atan2(carrot[1] - pose[1], carrot[0] - pose[0])
            dt = 0.0 if self._yaw_at is None else max(0.0, now - self._yaw_at)
            step = c.yaw_rate_max_rps * dt
            turn = wrap(want - self._yaw)
            self._yaw = wrap(self._yaw + max(-step, min(step, turn)))
        self._yaw_at = now
        # stuck: moved less than stuck_min_move_m over the last stuck_window_s
        self._progress.append((now, pose))
        while self._progress and now - self._progress[0][0] > c.stuck_window_s:
            self._progress.popleft()
        oldest_t, oldest_p = self._progress[0]
        stuck = (
            now - oldest_t >= c.stuck_window_s * 0.95
            and math.hypot(pose[0] - oldest_p[0], pose[1] - oldest_p[1]) < c.stuck_min_move_m
        )
        return FollowCommand(target, self._yaw, False, stuck, remaining)


def _dist_to_segment(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    seg = dx * dx + dy * dy
    t = 0.0 if seg == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def _offset_along(path: Sequence[Point], i: int, distance: float) -> Point:
    """The point `distance` m along the path from vertex i (negative = back)."""
    left = abs(distance)
    step = 1 if distance >= 0 else -1
    cur = path[i]
    j = i
    while 0 <= j + step < len(path):
        nxt = path[j + step]
        d = math.hypot(nxt[0] - cur[0], nxt[1] - cur[1])
        if d >= left:
            f = left / d if d > 0 else 0.0
            return (cur[0] + f * (nxt[0] - cur[0]), cur[1] + f * (nxt[1] - cur[1]))
        left -= d
        cur = nxt
        j += step
    return cur


def _next_corner(path: Sequence[Point], index: int, pose: Point, c: FollowConfig) -> Optional[Point]:
    """The first sharp turn within lookahead_m ahead of pose, if the drone is
    not yet within corner_reach_m of it (else look further: carry on)."""
    travelled = 0.0
    prev = pose
    for i in range(index + 1, len(path) - 1):
        v = path[i]
        travelled += math.hypot(v[0] - prev[0], v[1] - prev[1])
        prev = v
        if travelled > c.lookahead_m:
            return None
        back = _offset_along(path, i, -c.corner_window_m)
        ahead = _offset_along(path, i, c.corner_window_m)
        a_in = math.atan2(v[1] - back[1], v[0] - back[0])
        a_out = math.atan2(ahead[1] - v[1], ahead[0] - v[0])
        if abs(wrap(a_out - a_in)) > math.radians(c.corner_turn_deg):
            if math.hypot(v[0] - pose[0], v[1] - pose[1]) > c.corner_reach_m:
                return v
    return None


def _point_along(path: Sequence[Point], index: int, pose: Point, distance: float) -> Point:
    """The point `distance` metres along the path from pose's projection on
    segment `index`."""
    ax, ay = path[index]
    bx, by = path[index + 1]
    dx, dy = bx - ax, by - ay
    seg = math.hypot(dx, dy)
    t = 0.0 if seg == 0 else max(0.0, min(1.0, ((pose[0] - ax) * dx + (pose[1] - ay) * dy) / (seg * seg)))
    cur = (ax + t * dx, ay + t * dy)
    left = distance
    i = index
    while True:
        nxt = path[i + 1]
        d = math.hypot(nxt[0] - cur[0], nxt[1] - cur[1])
        if d >= left:
            f = left / d if d > 0 else 0.0
            return (cur[0] + f * (nxt[0] - cur[0]), cur[1] + f * (nxt[1] - cur[1]))
        left -= d
        cur = nxt
        i += 1
        if i >= len(path) - 1:
            return path[-1]


__all__ = [
    "Choice", "EntryPose", "ExploreConfig", "Explorer", "FollowCommand", "FollowConfig",
    "PathFollower", "PlanningGrid", "normalize_grid", "path_length", "plan_path", "wrap",
]
