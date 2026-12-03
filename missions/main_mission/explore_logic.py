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

import copy
import math
from collections import deque
from dataclasses import dataclass, field, replace
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from nidar_autonomy.exploration_policy import (
    apply_sweep_radius,
    is_blacklisted,
    record_failure,
    record_visit,
    score_candidates,
)
from nidar_autonomy.frontier_detector import detect_frontiers
from nidar_autonomy.geometry import wrap
import heapq
import random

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
    max_goal_attempts: int = 5  # frontiers tried per choose() (path plans) before giving up
    # Frontiers that no reachable cell can see are skipped without using up an
    # attempt (maze_bench 2026-11-29, random arena 35: hall frontiers beyond
    # the arena's side wall took all 5 attempts three replans in a row ->
    # 'map complete' at 58 s with 16 % seen and 20 frontiers left inside).
    max_unreachable_checks: int = 40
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
    # Entry corner (detect_entry_corner): the rulebook's entry gap is at an
    # arena CORNER, so on one side of the gap the arena's side wall runs
    # straight ahead from the gap edge, with the hall right outside it. Past
    # the funnel the drone could slip round that wall's end and explore the
    # hall along the OUTSIDE of the arena (maze_bench 2026-11-29: 3 % of
    # frontier runs never got in, 0.9 % seen, then 'no path back to the
    # entry' -- the funnel blocks the way back; grid runs went outside late
    # and landed out there). Once the corner side is known, anything further
    # than its wall + corner_block_margin_m to that side is out of bounds for
    # the first corner_block_depth_m ahead: the outside strip is cut off from
    # the entry, and no arena cell is beyond that wall. Detection is strict
    # (wall line on one side only, side wall found near the gap) and leaves
    # the old behaviour when unsure. 0 depth = off.
    corner_block_depth_m: float = 3.0
    corner_block_margin_m: float = 0.15  # < hard clearance - half a cell: the strip outside the wall stays sealed
    corner_probe_near_m: float = 1.0  # entry-wall probe band to each side of the gap
    corner_probe_far_m: float = 2.5
    corner_wall_min_frac: float = 0.6  # arena side: the entry wall line shows in this much of the band
    corner_open_max_frac: float = 0.3  # corner side: at most this much (hall clutter)
    corner_edge_max_m: float = 1.2  # the corner side wall must be this close to the start, sideways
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
    # Goal commitment (frontier mode): keep flying to the current goal while
    # its frontier is still there and reachable, unless another frontier's
    # PATH is at least goal_switch_margin_m shorter. The policy scores by
    # straight-line distance, which in a maze says little about the way
    # there: the drone flipped between two frontiers on every 3 s replan
    # (maze_bench.py 2026-11-28, random arena 11: goals (6.2, 4.8) <-> (9.9,
    # 8.2) for 90 s, 'no progress' every ~12 s). None = the old behaviour.
    goal_switch_margin_m: Optional[float] = 1.0
    goal_keep_radius_m: float = 1.0  # the current goal's frontier: the one whose centre is this close
    # Stuck on the way to a frontier failed_area_max times within
    # failed_area_radius_m: give that frontier up (frontier mode). maze_bench
    # 2026-11-29, random arena 33: 'no progress' every ~15 s for 160 s,
    # alternating between one far goal and a frontier whose centre drifted
    # (3.8,-6.2) -> (4.0,-7.3) -> (3.0,-6.5), so its blacklist count (keyed
    # on the exact centre) never reached max_failures. 0 = off.
    failed_area_radius_m: float = 1.2
    failed_area_max: int = 2
    # Explorer._edge_of_reach: with no frontier reachable the normal way, fly
    # to the reachable cell nearest a frontier up to this far from it (once
    # per frontier) before calling the map complete. 0 = off.
    edge_reach_radius_m: float = 4.0
    # Wall memory: a planning cell that was once a confident wall (/map value
    # >= wall_memory_at) stays a wall for planning, clearance and repulsion
    # until the map shows ALL of it clearly free (< wall_forget_below).
    # Cartographer without loop closure lets submaps drift ~0.1 m / 2-3 deg
    # apart, and the newer submap's rays then carve a thin wall seen earlier
    # from its other side out of the /map (Gazebo annex5 run 081801,
    # 2026-11-26: row-0 south wall 72 -> 38, the path went through it, wall
    # hit at 379 s). The arena is static: a wall that was solid stays. 0 = off.
    wall_memory_at: int = 65
    wall_forget_below: int = 15
    # Exploration strategy: "frontier" (free-space frontiers, A* over the
    # clearance grid) or "grid" (the rulebook's 1 m modular grid: cells,
    # open/wall/unknown cell edges, paths through cell centres -- GridExplorer).
    explore_mode: str = "frontier"
    grid_cell_m: float = 1.0  # rulebook: modular 1 m grid, 1 m corridors, 2x2 m rooms
    grid_min_wall_cells: int = 30  # occupied map cells needed before the lattice phase is estimated
    grid_rot_search_deg: float = 4.0  # +- search around the entry heading for the grid's rotation
    grid_info_weight: float = 0.6  # metres of path one unknown cell edge is worth
    grid_hysteresis_m: float = 1.0  # stay with the current target unless another is this much better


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
    # Push away from the LIVE LiDAR scan instead of the mapped walls when a
    # fresh scan is there: the scan is relative to the drone, so SLAM drift
    # (0.2-0.3 m in Gazebo annex5 grid run 140048, 2026-11-26: props touched
    # a corridor wall at 416 s while the map said it was centred) can't move
    # it. One point per scan_sector_deg sector (the closest), so the push
    # sums about as many points as the map's 0.1 m wall cells. Returns
    # closer than scan_min_range_m (or the scan's own range_min, whichever is
    # larger) are ignored. 0.15, BELOW scan_stop_m on purpose: with 0.3-0.4 the
    # scan stop went blind exactly inside its own 0.40 m keep-out (review
    # 2026-12-04). The drone's own frame/guards are masked by angle in the
    # LiDAR driver (NIDAR_LIDAR_SELF_MASK), not by range.
    scan_repulsion: bool = True
    scan_min_range_m: float = 0.15
    scan_sector_deg: float = 5.0
    scan_max_age_s: float = 0.5
    # Scan guard: the step from the drone to its setpoint may not take it
    # closer than scan_stop_m to any live LiDAR return -- only the part of the
    # step TOWARDS a return is cut, so a wall ahead stops the drone while a
    # side wall only makes it slide along (and away from) it. A last-line
    # guard when the map is wrong (Gazebo annex5 grid run 142326, 2026-11-26:
    # SLAM slipped 1.3 m, the plan ran the drone head-on into a wall end).
    # 2026-11-28: the old version cut the WHOLE step for any return within
    # 0.30 m of the line of travel; 0.39 m from a side wall with a short,
    # slightly angled carrot that froze the drone in the corridor for good
    # (Gazebo annex5 grid run 162248: return stall at (14, 5)).
    # 0.40, not 0.45 (2026-11-29): a 1 m corridor leaves ~0.46 m each side,
    # so 0.45 cut the step at every centimetre off-centre and the average
    # speed fell from 0.37 to 0.21 m/s (annex5 runs 160131 vs 165033); 0.40
    # still keeps the 0.34 m prop radius plus 6 cm.
    scan_stop_m: float = 0.40
    # Momentum: the drone keeps moving for a moment after its setpoint turns
    # (it comes into a corner at ~0.4 m/s). Where it will be scan_lead_s from
    # now (current velocity) may not be closer than scan_stop_m to a return
    # either: the setpoint is pushed away from it by the shortfall (at most
    # scan_lead_push_max_m). Gazebo annex5 run 20261129_024816 t=593: flying
    # south, the step turned west past a wall end; the straight step kept
    # 0.43 m but the southward momentum carried the props to 0.29 m.
    scan_lead_s: float = 0.5
    scan_lead_push_max_m: float = 0.3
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
    # Brief pauses for a clean LiDAR scan (kp, 2026-11-25: 'fly through the
    # square centres, pause briefly at turns/junctions and at the frontier
    # square, flow on straight runs'). 0 = no pause (frontier mode's default).
    corner_dwell_s: float = 0.0  # at each sharp turn, once the drone is at the corner
    goal_dwell_s: float = 0.0  # at the end of the path before reporting 'reached'
    dwell_reach_m: float = 0.2  # how close to a dwell point counts as 'at' it


@dataclass(frozen=True)
class EntryPose:
    """Where the mission started, in the map frame. `yaw` = the direction
    into the arena (the drone is placed facing into it)."""

    x: float
    y: float
    yaw: float
    # The arena's corner beside the entry gap (detect_entry_corner): +1 = to
    # the left of the entry heading, -1 = right, 0 = not known. corner_edge_m
    # = how far that side's arena wall is from the start (side distance).
    corner_side: int = 0
    corner_edge_m: float = math.inf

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
    side = entry.side(x, y)
    if a < cfg.entry_funnel_depth_m and abs(side) > cfg.entry_funnel_halfwidth_m:
        return False
    if entry.corner_side and a < cfg.corner_block_depth_m             and entry.corner_side * side > entry.corner_edge_m + cfg.corner_block_margin_m:
        return False
    return math.hypot(x - entry.x, y - entry.y) <= cfg.max_range_m


def detect_entry_corner(grid: "PlanningGrid", entry: "EntryPose", cfg: "ExploreConfig") -> Optional[Tuple[int, float]]:
    """(corner_side, corner_edge_m) of the arena corner beside the entry gap,
    or None while unsure.

    From the launch spot just outside the gap the LiDAR sees the arena's
    entry (south) wall running sideways from the gap on the ARENA side; on
    the corner side that wall ends at the gap and the arena's side wall runs
    straight ahead from there. So: probe a band beside the gap (side
    corner_probe_near..far, a little ahead of the start) on both sides; the
    arena side must show a wall in most of it, the corner side in little of
    it. Then the corner side wall = the nearest wall, sideways, just past the
    entry wall line on the corner side."""
    if cfg.corner_block_depth_m <= 0:
        return None
    step = grid.res / 2  # half a cell: every cell along a probe line gets sampled
    ce, se = math.cos(entry.yaw), math.sin(entry.yaw)

    def occ(a: float, s: float) -> bool:
        x = entry.x + a * ce - s * se
        y = entry.y + a * se + s * ce
        c = grid.cell((x, y))
        return grid.inside(c) and bool(grid.occupied[c[1] * grid.width + c[0]])

    aheads = [0.1 + k * step for k in range(int(1.2 / step) + 1)]
    n_bins = int((cfg.corner_probe_far_m - cfg.corner_probe_near_m) / step) + 1
    frac, hit_aheads = {}, {}
    for sign in (1, -1):
        hits, ah = 0, []
        for k in range(n_bins):
            s = sign * (cfg.corner_probe_near_m + k * step)
            first = next((a for a in aheads if occ(a, s)), None)
            if first is not None:
                hits += 1
                ah.append(first)
        frac[sign] = hits / n_bins
        hit_aheads[sign] = sorted(ah)
    for arena_side in (1, -1):
        corner = -arena_side
        if frac[arena_side] >= cfg.corner_wall_min_frac and frac[corner] <= cfg.corner_open_max_frac:
            wall_a = hit_aheads[arena_side][len(hit_aheads[arena_side]) // 2]  # entry wall line (median)
            side_aheads = [wall_a + 0.3 + k * step for k in range(int(1.0 / step) + 1)]
            d = 0.2
            while d <= cfg.corner_edge_max_m + 1e-9:
                if sum(occ(a, corner * d) for a in side_aheads) >= 0.5 * len(side_aheads):
                    return corner, round(d, 3)
                d += step
            return None
    return None


# --------------------------------------------------------------------------- grid


class WallMemory:
    """Planning cells that were confident walls in an earlier /map, keyed on
    a fixed world lattice (the /map origin moves as the map grows). See
    ExploreConfig.wall_memory_at."""

    def __init__(self) -> None:
        self.cells: set = set()
        self.res: Optional[float] = None

    def _key(self, x: float, y: float) -> Tuple[int, int]:
        return (math.floor(x / self.res + 1e-6), math.floor(y / self.res + 1e-6))

    def apply(self, grid: "PlanningGrid", occupied: bytearray, peak: bytearray, cfg: ExploreConfig) -> int:
        """`peak[i]` = 1 + the highest /map value in planning cell i (0 =
        unknown). Learn this map's confident walls, then mark remembered walls
        the map no longer shows (unless now clearly free) as occupied.
        Returns how many cells were added back."""
        if self.res is None or abs(self.res - grid.res) > 1e-9:
            self.cells, self.res = set(), grid.res
        w = grid.width
        for i in range(w * grid.height):
            if peak[i] > cfg.wall_memory_at:
                self.cells.add(self._key(*grid.center((i % w, i // w))))
        added = 0
        forget = []
        for key in self.cells:
            c = (math.floor(((key[0] + 0.5) * self.res - grid.origin[0]) / grid.res),
                 math.floor(((key[1] + 0.5) * self.res - grid.origin[1]) / grid.res))
            if not grid.inside(c):
                continue
            i = c[1] * w + c[0]
            if occupied[i]:
                continue
            if 0 < peak[i] <= cfg.wall_forget_below:
                forget.append(key)  # every part of it seen clearly free: really gone
                continue
            occupied[i] = 1
            peak[i] = max(peak[i], cfg.wall_memory_at + 1)  # counts as a solid wall
            added += 1
        for key in forget:
            self.cells.discard(key)
        return added


class PlanningGrid:
    """The /map dict (frontier_detector's shape: info.resolution/width/height/
    origin.position, row-major data, -1 unknown, 0..100 occupancy) reduced
    to a traversable/blocked grid for A*."""

    def __init__(self, grid: dict, cfg: ExploreConfig, entry: Optional[EntryPose] = None,
                 wall_memory: Optional["WallMemory"] = None) -> None:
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
        peak = bytearray(n)  # 1 + the highest /map value among the source cells (0 = all unknown)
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
                if v >= peak[i]:
                    peak[i] = v + 1
        self.remembered = 0  # walls kept from earlier maps that this /map no longer shows
        self.peak = peak
        if wall_memory is not None and cfg.wall_memory_at > 0:
            self.remembered = wall_memory.apply(self, occupied, peak, cfg)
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

    def with_blocked(self, points: Sequence[Point], radius_m: float, keep: Optional[Point] = None,
                     keep_radius_m: float = 0.0) -> "PlanningGrid":
        """A copy with every cell within radius_m of `points` blocked (a spot
        the drone could not get past), except within keep_radius_m of `keep`
        (the drone itself, so its start cell stays usable)."""
        out = copy.copy(self)
        blocked = bytearray(self.blocked)
        reach = math.ceil(radius_m / self.res)
        for p in points:
            c0 = self.cell(p)
            for dr in range(-reach, reach + 1):
                for dc in range(-reach, reach + 1):
                    c = (c0[0] + dc, c0[1] + dr)
                    if not self.inside(c):
                        continue
                    q = self.center(c)
                    if math.hypot(q[0] - p[0], q[1] - p[1]) > radius_m:
                        continue
                    if keep is not None and math.hypot(q[0] - keep[0], q[1] - keep[1]) <= keep_radius_m:
                        continue
                    blocked[c[1] * self.width + c[0]] = 1
        out.blocked = blocked
        return out

    def with_trail(self, trail: Sequence[Point], radius_m: float) -> "PlanningGrid":
        """A copy where every cell within radius_m of the flown track `trail`
        (consecutive points joined) is traversable: the drone has been there,
        so a wall the map now draws across it is a map artefact (drift, a
        wall drawn twice) -- Gazebo annex5 run 20261128_204733 found 'no path
        back to the entry' 1 m from the entry column it had flown up."""
        out = copy.copy(self)
        blocked = bytearray(self.blocked)
        reach = math.ceil(radius_m / self.res)
        step = self.res / 2
        for a, b in zip(trail, trail[1:] if len(trail) > 1 else trail):
            n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
            for k in range(n + 1):
                p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                c0 = self.cell(p)
                for dr in range(-reach, reach + 1):
                    for dc in range(-reach, reach + 1):
                        c = (c0[0] + dc, c0[1] + dr)
                        if self.inside(c):
                            q = self.center(c)
                            i = c[1] * self.width + c[0]
                            # a wall the map shows NOW stays: freeing it let
                            # A* cut a wall corner the track passed close to
                            if not self.occupied[i] and math.hypot(q[0] - p[0], q[1] - p[1]) <= radius_m:
                                blocked[i] = 0
        out.blocked = blocked
        return out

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

    def distances_from(self, p: Point, snap_m: float) -> Dict[Cell, float]:
        """reachable_from with the flying distance (m) to every cell
        (Dijkstra with A*'s moves, no clearance cost)."""
        s = self.nearest_free(p, snap_m)
        if s is None:
            return {}
        start = self.cell(s)
        dist: Dict[Cell, float] = {start: math.hypot(s[0] - p[0], s[1] - p[1])}
        heap = [(dist[start], start)]
        while heap:
            d, cur = heapq.heappop(heap)
            if d > dist.get(cur, math.inf):
                continue
            for dc, dr, step in _MOVES:
                nxt = (cur[0] + dc, cur[1] + dr)
                if not self.free(nxt):
                    continue
                if dc and dr and not (self.free((cur[0] + dc, cur[1])) and self.free((cur[0], cur[1] + dr))):
                    continue
                nd = d + step * self.res
                if nd < dist.get(nxt, math.inf):
                    dist[nxt] = nd
                    heapq.heappush(heap, (nd, nxt))
        return dist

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
    dwell_at: List[Point] = field(default_factory=list)  # extra pause points (grid mode: junctions)


@dataclass
class Explorer:
    cfg: ExploreConfig
    visited: Dict[Tuple[int, int], int] = field(default_factory=dict)
    blacklist: Dict[Tuple[float, float], int] = field(default_factory=dict)
    goal: Optional[Point] = None
    frontier_count: int = 0
    reached: List[Point] = field(default_factory=list)
    failed_at: List[Point] = field(default_factory=list)  # goals given up on (follower stuck)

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
        self.failed_at.append(goal)
        if self.goal == goal:
            self.goal = None

    def _given_up(self, x: float, y: float) -> bool:
        """The drone got stuck going for a frontier here failed_area_max times
        (the blacklist alone keys on the frontier's exact centre, which moves
        a little with every map, so a stuck frontier never collected its
        max_failures)."""
        c = self.cfg
        if c.failed_area_max <= 0:
            return False
        near = sum(1 for fx, fy in self.failed_at if math.hypot(x - fx, y - fy) < c.failed_area_radius_m)
        return near >= c.failed_area_max

    def _by_path_distance(self, scored, grid: PlanningGrid, dist: Dict[Cell, float], pose: Point):
        """Re-cost each target with the flying distance to the reachable cell
        nearest it (within approach_radius_m) instead of the straight line;
        unreachable ones keep their cost + a large penalty (tried last)."""
        c = self.cfg
        reach = math.ceil(c.approach_radius_m / grid.res)
        out = []
        for t in scored:
            c0 = grid.cell((t.x, t.y))
            best = None
            for dr in range(-reach, reach + 1, 2):
                for dc in range(-reach, reach + 1, 2):
                    k = (c0[0] + dc, c0[1] + dr)
                    if k in dist:
                        q = grid.center(k)
                        off = math.hypot(q[0] - t.x, q[1] - t.y)
                        if off <= c.approach_radius_m:
                            v = dist[k] + off
                            if best is None or v < best:
                                best = v
            if best is None:
                out.append(replace(t, cost=t.cost + 1000.0))
                continue
            out.append(replace(t, cost=t.cost - t.distance + best, distance=best))
        out.sort(key=lambda t: t.cost)
        return out

    def forgive(self) -> None:
        """Forget failures and 'already looked at' goals: a second chance
        before the map is called complete. Strikes piled up on frontiers that
        were only unreachable for a while and the mission went home at 30 %
        seen with three good frontiers left (Gazebo annex5 run 20261128_213442)."""
        self.blacklist.clear()
        self.reached.clear()
        self.failed_at.clear()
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
            and not self._given_up(f.x, f.y)
        ]
        self.frontier_count = len(frontiers)
        scored = score_candidates(
            frontiers, pose=pose, current_goal=self.goal, visited=self.visited, blacklist=self.blacklist,
            min_goal_distance=c.min_goal_distance_m, info_weight=c.info_weight,
            hysteresis_bonus=c.hysteresis_bonus, visit_cell_size=c.visit_cell_m,
            visit_weight=c.visit_weight, visit_radius=c.visit_radius_m, max_failures=c.max_failures,
        )
        # Rank by FLYING distance, not straight-line: in a maze a frontier
        # 2 m away through a wall can be 12 m round, and as the drone moved
        # the straight-line order flipped -- it ping-ponged between two goals
        # for minutes (Gazebo annex5 run 20261128_211327, 2026-11-29).
        reachable = grid.distances_from(pose, c.snap_radius_m)
        scored = self._by_path_distance(scored, grid, reachable, pose)
        # local-first (apply_sweep_radius), the far ones only as fallbacks
        near = apply_sweep_radius(scored, c.sweep_radius_m)
        scored = near + [t for t in scored if t not in near]
        kept = self._keep_goal(grid, reachable, frontiers, pose)
        tried = unreachable = 0
        seen = set()
        for target in scored:
            key = (round(target.x, 2), round(target.y, 2))
            if key in seen:
                continue
            seen.add(key)
            if tried >= c.max_goal_attempts or unreachable >= c.max_unreachable_checks:
                break
            goal = (target.x, target.y)
            approach = _nearest_reachable(grid, reachable, goal, c.approach_radius_m)
            if approach is None:
                # unreachable NOW (map not sure yet / drift, or the hall beyond
                # the arena's outer wall): skip this round, no strike (F5
                # 20261128_213442), and it does not use up one of the
                # max_goal_attempts path plans (maze_bench 2026-11-29)
                unreachable += 1
                continue
            tried += 1
            if math.hypot(approach[0] - pose[0], approach[1] - pose[1]) < c.min_goal_distance_m:
                # already as close as the map allows: looked at from here
                self.reached.append(goal)
                continue
            path = plan_path(grid, pose, approach, c.snap_radius_m)
            if path is None or len(path) < 2:
                # unreachable NOW (map not sure yet / drift): skip this round, no strike (F5 20261128_213442)
                continue
            if kept is not None and path_length(path) + c.goal_switch_margin_m > path_length(kept.path):
                return self._commit(kept)  # not clearly shorter: stay with the current goal
            return self._commit(Choice(goal=goal, path=path, frontier_count=len(frontiers)))
        if kept is not None:
            return self._commit(kept)
        edge = self._edge_of_reach(grid, reachable, frontiers, pose, entry)
        if edge is not None:
            return self._commit(edge)
        self.goal = None
        return None

    def _edge_of_reach(self, grid: PlanningGrid, reachable: Dict[Cell, None], frontiers, pose: Point,
                       entry: EntryPose) -> Optional[Choice]:
        """Last resort before 'nothing reachable': a frontier the map shows but
        no reachable cell within approach_radius_m can see (a bend seen only
        at a grazing angle is still unknown/too narrow on the map) -- fly to
        the reachable cell closest to it, within edge_reach_radius_m, so the
        LiDAR gets a proper look. Each frontier once (it is marked reached on
        arrival). maze_bench 2026-11-29, random arena 65: 'map complete' at
        41 s with 7 % seen, the rest of the maze behind such a bend."""
        c = self.cfg
        if c.edge_reach_radius_m <= 0 or not reachable:
            return None
        cells = [grid.center(k) for k in reachable]
        options = []
        for f in frontiers:
            if any(math.hypot(f.x - rx, f.y - ry) < c.reached_radius_m for rx, ry in self.reached):
                continue
            if entry.corner_side and entry.corner_side * entry.side(f.x, f.y) > entry.corner_edge_m + 0.5:
                continue  # the hall beyond the arena's corner side wall
            q = min(cells, key=lambda p: (p[0] - f.x) ** 2 + (p[1] - f.y) ** 2)
            d = math.hypot(q[0] - f.x, q[1] - f.y)
            if d <= c.edge_reach_radius_m and math.hypot(q[0] - pose[0], q[1] - pose[1]) >= c.min_goal_distance_m:
                options.append((d, (f.x, f.y), q))
        for _, goal, q in sorted(options)[:c.max_goal_attempts]:
            path = plan_path(grid, pose, q, c.snap_radius_m)
            if path is not None and len(path) >= 2:
                return Choice(goal=goal, path=path, frontier_count=len(frontiers))
            self.reached.append(goal)  # can't get there either: don't try it again
        return None

    def _commit(self, choice: Choice) -> Choice:
        self.goal = choice.goal
        return choice

    def _keep_goal(self, grid: PlanningGrid, reachable: Dict[Cell, None], frontiers, pose: Point) -> Optional[Choice]:
        """The current goal as a Choice (goal = its frontier's centre now, which
        moves as the map grows), if commitment is on and that frontier is
        still there, not blacklisted and reachable; else None."""
        c = self.cfg
        if c.goal_switch_margin_m is None or self.goal is None:
            return None
        gx, gy = self.goal
        near = [f for f in frontiers if math.hypot(f.x - gx, f.y - gy) <= c.goal_keep_radius_m]
        if not near:
            return None
        f = min(near, key=lambda f: math.hypot(f.x - gx, f.y - gy))
        if is_blacklisted(self.blacklist, f.x, f.y, c.max_failures):
            return None
        goal = (f.x, f.y)
        approach = _nearest_reachable(grid, reachable, goal, c.approach_radius_m)
        if approach is None or math.hypot(approach[0] - pose[0], approach[1] - pose[1]) < c.min_goal_distance_m:
            return None
        path = plan_path(grid, pose, approach, c.snap_radius_m)
        if path is None or len(path) < 2:
            return None
        return Choice(goal=goal, path=path, frontier_count=len(frontiers))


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
        self._pauses = True
        self._yaw: Optional[float] = None
        self._yaw_at: Optional[float] = None
        self._progress: deque = deque()
        self._dwell_at: List[Point] = []
        self._dwelt: set = set()  # rounded points already paused at (kept across replans)
        self._dwell_until: Optional[float] = None
        self._dwell_point: Optional[Point] = None

    def set_path(self, path: Sequence[Point], now: float, dwell_at: Optional[Sequence[Point]] = None,
                 pauses: bool = True) -> None:
        """New or replanned path. The stuck window is NOT reset here: a
        replan every few seconds must not hide that the drone isn't moving
        (only clear() resets it). `dwell_at`: extra points to pause at."""
        self.path = list(path)
        self._index = 0
        self._dwell_at = list(dwell_at or [])
        self._pauses = pauses  # False: no scan pauses (the way home: nothing left to look at)
        if not self._progress:
            self._progress.append((now, self.path[0]))

    def clear(self) -> None:
        self.path = []
        self._progress.clear()
        self._dwelt.clear()
        self._dwell_at = []
        self._dwell_until = None
        self._dwell_point = None

    def point_ahead(self, pose: Point, distance: float) -> Optional[Point]:
        """The point `distance` m further along the current path from pose."""
        if len(self.path) < 2:
            return None
        i = min(self._index, len(self.path) - 2)
        return _point_along(self.path, i, pose, distance)

    def _dwell(self, now: float, point: Point, seconds: float) -> bool:
        """Start (or continue) a pause at `point`; True while paused."""
        key = (round(point[0], 1), round(point[1], 1))
        if self._dwell_until is not None:
            if now < self._dwell_until:
                return True
            self._dwell_until = None
            self._dwell_point = None
            return False
        if seconds <= 0 or key in self._dwelt:
            return False
        self._dwelt.add(key)
        self._dwell_until = now + seconds
        self._dwell_point = point
        return True

    def _hold(self, now: float, pose: Point) -> FollowCommand:
        # a pause is progress: keep the stuck window from counting it
        self._progress.clear()
        self._progress.append((now, pose))
        return FollowCommand(self._dwell_point, self._yaw, False, False, 0.0)

    def _path_clearance(self, pose: Point, distance: float, clear: Callable[[Point, Point], float]) -> float:
        """Least wall clearance along the path itself, from pose's projection
        to `distance` m further (sampled in 0.1 m legs)."""
        worst = math.inf
        prev = _point_along(self.path, self._index, pose, 0.0)
        d = 0.0
        while d < distance - 1e-9:
            d = min(distance, d + 0.1)
            q = _point_along(self.path, self._index, pose, d)
            if q == prev:
                break
            worst = min(worst, clear(prev, q))
            prev = q
        return worst

    def step(self, now: float, pose: Point, yaw: float, walls: Sequence[Point],
             clear: Optional[Callable[[Point, Point], float]] = None) -> FollowCommand:
        """`clear(a, b)`: the smallest wall clearance along the straight line
        a -> b (PlanningGrid.segment_clearance); None = no line-of-sight check."""
        c = self.cfg
        if self._yaw is None:
            self._yaw = yaw
        if not self.path:
            return FollowCommand(pose, self._yaw, True, False, 0.0)
        if self._dwell_until is not None and now < self._dwell_until:
            return self._hold(now, pose)
        if self._dwell_until is not None:  # pause over
            self._dwell_until = None
            self._dwell_point = None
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
            if self._pauses and self._dwell(now, end, c.goal_dwell_s):
                return self._hold(now, pose)
            return FollowCommand(end, self._yaw, True, False, 0.0)
        # pauses at sharp corners / given points the drone has just reached
        if c.corner_dwell_s > 0 and self._pauses:
            for v in self._dwell_at + _sharp_corners(self.path, c):
                if math.hypot(v[0] - pose[0], v[1] - pose[1]) <= c.dwell_reach_m and self._dwell(now, v, c.corner_dwell_s):
                    return self._hold(now, pose)
        carrot = _point_along(self.path, self._index, pose, c.lookahead_m)
        corner = _next_corner(self.path, self._index, pose, c)
        if corner is not None:
            carrot = corner
        need = c.los_clearance_m
        if clear is not None:
            # never ask the straight line for more room than the path itself
            # has: where the map's corridor is narrow (thick or doubled walls)
            # the planned path runs at ~hard clearance, and a 0.36 m demand
            # pulled the carrot back to ~0.13 m -- a crawl (annex5 run 162248)
            need = min(need, self._path_clearance(pose, c.lookahead_m, clear) - 0.02)
        if clear is not None and clear(pose, carrot) < need:
            # pull the carrot back along the path until it is in sight
            dist = min(c.lookahead_m, math.hypot(carrot[0] - pose[0], carrot[1] - pose[1]))
            while dist > c.los_min_carrot_m:
                dist *= 0.7
                carrot = _point_along(self.path, self._index, pose, dist)
                if clear(pose, carrot) >= need:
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
        if clear is not None and (px or py) and clear(pose, target) < need:
            target = carrot  # the push itself would take it out of sight
        if c.yaw_mode != "hold" and math.hypot(carrot[0] - pose[0], carrot[1] - pose[1]) >= c.yaw_min_step_m:
            want = math.atan2(carrot[1] - pose[1], carrot[0] - pose[0])
            dt = 0.0 if self._yaw_at is None else max(0.0, now - self._yaw_at)
            step = c.yaw_rate_max_rps * dt
            turn = wrap(want - self._yaw)
            self._yaw = wrap(self._yaw + max(-step, min(step, turn)))
        self._yaw_at = now
        # stuck: stayed within stuck_min_move_m of where it was stuck_window_s
        # ago for the whole window. (Was: only where it ENDS UP -- a drone
        # that flew 1 m into a dead end and back, or turned round for a new
        # goal, was called stuck and its goal given up: maze_bench 2026-11-29,
        # random arena 22, two inside frontiers dropped that way -> 'map
        # complete' at 18 % seen.)
        self._progress.append((now, pose))
        while self._progress and now - self._progress[0][0] > c.stuck_window_s:
            self._progress.popleft()
        oldest_t, oldest_p = self._progress[0]
        stuck = (
            now - oldest_t >= c.stuck_window_s * 0.95
            and all(math.hypot(p[0] - oldest_p[0], p[1] - oldest_p[1]) < c.stuck_min_move_m
                    for _, p in self._progress)
        )
        return FollowCommand(target, self._yaw, False, stuck, remaining)


def scan_sector_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                       min_range: float, max_range: float, sector_deg: float) -> List[Point]:
    """LaserScan -> the closest valid return per sector, as (x, y) in the
    LiDAR frame."""
    best: Dict[int, Tuple[float, float]] = {}
    width = math.radians(sector_deg)
    for k, r in enumerate(ranges):
        if not (min_range <= r <= max_range) or math.isnan(r) or math.isinf(r):
            continue
        a = angle_min + k * angle_increment
        s = int(math.floor(wrap(a) / width))
        if s not in best or r < best[s][0]:
            best[s] = (r, a)
    return [(r * math.cos(a), r * math.sin(a)) for r, a in best.values()]


def lead_keepout(predicted: Point, target: Point, points: Sequence[Point], keepout_m: float,
                 push_max_m: float) -> Point:
    """`target` pushed away from every point closer than keepout_m to
    `predicted` (where the drone's momentum takes it), by the shortfall
    (summed, then capped at push_max_m): a setpoint behind the drone's
    motion brakes it before it carries into the wall."""
    px = py = 0.0
    for qx, qy in points:
        dx, dy = predicted[0] - qx, predicted[1] - qy
        d = math.hypot(dx, dy)
        if 1e-6 < d < keepout_m:
            px += dx / d * (keepout_m - d)
            py += dy / d * (keepout_m - d)
    n = math.hypot(px, py)
    if n < 1e-9:
        return target
    if n > push_max_m:
        px, py = px * push_max_m / n, py * push_max_m / n
    return (target[0] + px, target[1] + py)


def scan_slide(pose: Point, target: Point, points: Sequence[Point], keepout_m: float, passes: int = 2) -> Point:
    """`target` with the part of the step pose -> target that would bring the
    drone (anywhere along the straight step) closer than keepout_m to any of
    `points` (map frame) removed. Only
    the component towards a point is cut (never more than the step has), so
    the step never gets longer: head-on it stops keepout_m short, along a
    wall it keeps going and edges away from it."""
    vx, vy = target[0] - pose[0], target[1] - pose[1]
    if math.hypot(vx, vy) < 1e-6:
        return target
    pts = sorted(points, key=lambda q: (q[0] - pose[0]) ** 2 + (q[1] - pose[1]) ** 2)
    for _ in range(passes):
        changed = False
        for qx, qy in pts:
            wx, wy = qx - pose[0], qy - pose[1]
            d = math.hypot(wx, wy)
            if d < 1e-6 or d > keepout_m + math.hypot(vx, vy):
                continue
            # closest approach of the straight step to the point (not only
            # its end: a step round a wall end can pass the tip mid-way --
            # Gazebo annex5 run 20261128_203740, props clipped the tip at
            # (13.5, 1.5) with the step's end 0.4 m clear)
            vv = vx * vx + vy * vy
            u = 0.0 if vv < 1e-12 else max(0.0, min(1.0, (wx * vx + wy * vy) / vv))
            if math.hypot(wx - u * vx, wy - u * vy) >= keepout_m - 1e-9:
                continue  # the whole step stays clear of this point
            nx, ny = wx / d, wy / d
            toward = vx * nx + vy * ny
            excess = toward - max(0.0, d - keepout_m)
            if excess > 1e-9:
                vx -= excess * nx
                vy -= excess * ny
                changed = True
        if not changed:
            break
    return (pose[0] + vx, pose[1] + vy)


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


def _sharp_corners(path: Sequence[Point], c: FollowConfig) -> List[Point]:
    """Interior path vertices where the path turns by more than corner_turn_deg."""
    out = []
    for i in range(1, len(path) - 1):
        v = path[i]
        back = _offset_along(path, i, -c.corner_window_m)
        ahead = _offset_along(path, i, c.corner_window_m)
        a_in = math.atan2(v[1] - back[1], v[0] - back[0])
        a_out = math.atan2(ahead[1] - v[1], ahead[0] - v[0])
        if abs(wrap(a_out - a_in)) > math.radians(c.corner_turn_deg):
            out.append(v)
    return out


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
    "PathFollower", "PlanningGrid", "WallMemory", "scan_sector_points", "scan_slide", "trail_path", "normalize_grid", "path_length", "plan_path", "wrap",
]


# ------------------------------------------------------------------ grid explorer
#
# kp's question (2026-11-25): explore "square by square". The rulebook arena is
# a modular 1 m grid (1 m corridors, 2x2 m rooms), so the explored space can be
# reduced to 1 m cells with walls on their edges. GridExplorer infers that grid
# from the SLAM map (rotation and phase from where the walls are), classifies
# every cell edge as open / wall / unknown, and sends the drone along open edges
# through cell centres to the nearest cell that still has unknown edges. The
# PathFollower flies the centre-to-centre polyline (it slows at corners), and
# every replan picks the next cell, so straight runs flow and turns are clean.

OPEN, WALL, UNKNOWN = 1, 2, 0
# A cell edge only counts as a WALL (explored, never visited) where the map is
# clearly a wall (>= 55, the radio/GCS arena-grid threshold). Cartographer
# leaves 'not sure' cells at exactly 50 (= ExploreConfig.occupied_at, still
# avoided by the planner): in Gazebo annex5 grid run 153100 (2026-11-26) a
# line of 50s across the only way on (x 13.5, y 6.5-7.5) was taken for a wall
# and the maze was declared 'complete' at 29 %. Now that edge stays UNKNOWN,
# so the drone goes and looks.
GRID_WALL_AT = 55
_EDGE_DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))


@dataclass(frozen=True)
class Lattice:
    """Cell (i, j) centre = origin + i * axis_a + j * axis_s; axis_a points
    into the arena (the entry heading, corrected by the walls' rotation)."""

    ox: float
    oy: float
    yaw: float
    cell_m: float = 1.0

    def centre(self, c: Tuple[int, int]) -> Point:
        ca, sa = math.cos(self.yaw), math.sin(self.yaw)
        a, s = c[0] * self.cell_m, c[1] * self.cell_m
        return (self.ox + a * ca - s * sa, self.oy + a * sa + s * ca)

    def coords(self, p: Point) -> Tuple[float, float]:
        ca, sa = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = p[0] - self.ox, p[1] - self.oy
        return ((dx * ca + dy * sa) / self.cell_m, (-dx * sa + dy * ca) / self.cell_m)

    def index(self, p: Point) -> Tuple[int, int]:
        a, s = self.coords(p)
        return (int(math.floor(a + 0.5)), int(math.floor(s + 0.5)))


def _circ_peak(values: Sequence[float], bins: int = 40) -> Tuple[float, float]:
    """Peak (0..1) and its height in a circular histogram of values mod 1
    (3-bin smoothing), refined to the circular mean of the values within
    +-0.15 of the peak bin (map cells are 0.1 m: a 1-cell-thick wall puts
    its samples on both sides of the true line)."""
    h = [0.0] * bins
    for v in values:
        h[int((v % 1.0) * bins) % bins] += 1.0
    sm = [h[(k - 1) % bins] + 2 * h[k] + h[(k + 1) % bins] for k in range(bins)]
    k = max(range(bins), key=lambda i: sm[i])
    centre = (k + 0.5) / bins
    sx = sy = 0.0
    for v in values:
        d = ((v - centre + 0.5) % 1.0) - 0.5
        if abs(d) <= 0.15:
            sx += math.cos(2 * math.pi * v)
            sy += math.sin(2 * math.pi * v)
    peak = centre if sx == 0 and sy == 0 else (math.atan2(sy, sx) / (2 * math.pi)) % 1.0
    return (peak, sm[k])


def infer_lattice(grid: "PlanningGrid", entry: EntryPose, cfg: ExploreConfig) -> Lattice:
    """The 1 m grid in the map frame. Walls sit on cell boundaries, so the
    wall cells' coordinates along both grid axes cluster at one phase (mod 1 m);
    cell centres are half a cell from it. Rotation: the entry heading +- a few
    degrees, whichever makes the clusters sharpest. Without enough walls yet:
    centres on the entry pose (the drone is placed facing into the entry)."""
    cell = cfg.grid_cell_m
    walls = []
    for i in range(grid.width * grid.height):
        if grid.occupied[i]:
            x, y = grid.center((i % grid.width, i // grid.width))
            if entry.ahead(x, y) > -0.5 and math.hypot(x - entry.x, y - entry.y) < cfg.max_range_m:
                walls.append((x - entry.x, y - entry.y))
    if len(walls) < cfg.grid_min_wall_cells:
        return Lattice(entry.x, entry.y, entry.yaw, cell)
    # Dither each wall cell over its own square (seeded: same map -> same
    # grid): map cells sit on a 0.1 m raster aligned with the map axes, which
    # otherwise makes the un-rotated candidate look sharpest whatever the
    # walls' real rotation (synthetic 3 deg test, 2026-11-25).
    rng = random.Random(0)
    per = max(1, min(4, 6000 // len(walls)))
    stride = max(1, len(walls) // 6000)
    half = grid.res / 2
    pts = [(x + rng.uniform(-half, half), y + rng.uniform(-half, half)) for x, y in walls[::stride] for _ in range(per)]
    best = None
    steps = max(0, int(round(cfg.grid_rot_search_deg)))
    for k in sorted(range(-steps, steps + 1), key=abs):  # ties keep the entry heading
        yaw = entry.yaw + math.radians(k)
        ca, sa = math.cos(yaw), math.sin(yaw)
        a_vals = [(dx * ca + dy * sa) / cell for dx, dy in pts]
        s_vals = [(-dx * sa + dy * ca) / cell for dx, dy in pts]
        pa, ha = _circ_peak(a_vals)
        ps, hs = _circ_peak(s_vals)
        score = ha + hs
        if best is None or score > best[0]:
            best = (score, yaw, pa, ps)
    _, yaw, pa, ps = best
    # centres = boundary phase + 0.5; cell (0, 0) = the centre nearest the entry pose
    ca0 = (pa + 0.5) % 1.0
    cs0 = (ps + 0.5) % 1.0
    a0 = ca0 if ca0 <= 0.5 else ca0 - 1.0
    s0 = cs0 if cs0 <= 0.5 else cs0 - 1.0
    ca, sa = math.cos(yaw), math.sin(yaw)
    ox = entry.x + (a0 * ca - s0 * sa) * cell
    oy = entry.y + (a0 * sa + s0 * ca) * cell
    return Lattice(ox, oy, yaw, cell)


def classify_edge(grid: "PlanningGrid", lat: Lattice, c: Tuple[int, int], d: Tuple[int, int]) -> int:
    """OPEN: the centre-to-centre segment is traversable (free, clear of
    walls by the hard clearance, in bounds). WALL: wall cells across the shared
    boundary (thick, ragged Cartographer walls included). Otherwise UNKNOWN."""
    p = lat.centre(c)
    q = lat.centre((c[0] + d[0], c[1] + d[1]))
    n = 20
    all_free = True
    for k in range(n + 1):
        x = p[0] + (q[0] - p[0]) * k / n
        y = p[1] + (q[1] - p[1]) * k / n
        cc = grid.cell((x, y))
        if not grid.free(cc):
            all_free = False
            break
    if all_free:
        return OPEN
    # wall test: sample a band across the boundary midpoint
    mx, my = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
    ux, uy = (q[0] - p[0]) / lat.cell_m, (q[1] - p[1]) / lat.cell_m
    vx, vy = -uy, ux
    rows_hit = 0
    half = 0.35 * lat.cell_m
    t = -half
    while t <= half + 1e-9:
        hit = False
        for w in (-0.15, -0.05, 0.05, 0.15):
            x = mx + vx * t + ux * w
            y = my + vy * t + uy * w
            cc = grid.cell((x, y))
            k = cc[1] * grid.width + cc[0]
            if grid.inside(cc) and grid.occupied[k] and grid.peak[k] > GRID_WALL_AT:
                hit = True
                break
        rows_hit += hit
        t += 0.1
    return WALL if rows_hit >= 3 else UNKNOWN


@dataclass
class GridExplorer:
    """Same interface as Explorer (record_pose, arrived, fail, choose, goal,
    frontier_count), selected with ExploreConfig.explore_mode = "grid"."""

    cfg: ExploreConfig
    goal: Optional[Point] = None
    frontier_count: int = 0
    reached: List[Point] = field(default_factory=list)
    failures: Dict[Tuple[int, int], int] = field(default_factory=dict)
    lattice: Optional[Lattice] = None
    edges: Dict[Tuple[Tuple[int, int], Tuple[int, int]], int] = field(default_factory=dict)

    def record_pose(self, x: float, y: float) -> None:
        pass

    def arrived(self, goal: Point) -> None:
        self.reached.append(goal)
        if self.goal == goal:
            self.goal = None

    def fail(self, goal: Point) -> None:
        if self.lattice is not None:
            k = self.lattice.index(goal)
            self.failures[k] = self.failures.get(k, 0) + 1
        if self.goal == goal:
            self.goal = None

    def forgive(self) -> None:
        self.failures.clear()
        self.reached.clear()
        self.goal = None

    def _in_arena(self, entry: EntryPose, c: Tuple[int, int]) -> bool:
        x, y = self.lattice.centre(c)
        return in_bounds(entry, x, y, self.cfg)

    def _edge(self, grid: "PlanningGrid", c: Tuple[int, int], d: Tuple[int, int]) -> int:
        key = (c, d)
        v = self.edges.get(key)
        if v is None:
            v = classify_edge(grid, self.lattice, c, d)
            self.edges[key] = v
        return v

    def choose(self, grid_dict: dict, pose: Point, entry: EntryPose, grid: Optional[PlanningGrid] = None) -> Optional[Choice]:
        c = self.cfg
        grid = grid or PlanningGrid(grid_dict, c, entry)
        self.lattice = infer_lattice(grid, entry, c)
        self.edges = {}
        start = self.lattice.index(pose)
        # BFS over open edges from the drone's cell
        dist = {start: 0}
        prev: Dict[Tuple[int, int], Tuple[int, int]] = {}
        queue = [start]
        if not grid.free(grid.cell(self.lattice.centre(start))):
            # the drone's own square isn't traversable on the map (e.g. the
            # launch spot outside the entry, not 'seen free' any more; real
            # Gazebo maps 2026-11-25): start from the neighbours it can fly to
            for d in _EDGE_DIRS:
                nb = (start[0] + d[0], start[1] + d[1])
                if (self._in_arena(entry, nb) and grid.free(grid.cell(self.lattice.centre(nb)))
                        and self._edge(grid, start, d) != WALL and grid.sees(pose, self.lattice.centre(nb))):
                    dist[nb] = 1
                    prev[nb] = start
                    queue.append(nb)
        head = 0
        limit = int(2 * c.max_range_m / c.grid_cell_m) + 2
        while head < len(queue):
            cur = queue[head]
            head += 1
            for d in _EDGE_DIRS:
                nxt = (cur[0] + d[0], cur[1] + d[1])
                if nxt in dist or abs(nxt[0] - start[0]) > limit or abs(nxt[1] - start[1]) > limit:
                    continue
                if not self._in_arena(entry, nxt):
                    continue
                if self._edge(grid, cur, d) == OPEN:
                    dist[nxt] = dist[cur] + 1
                    prev[nxt] = cur
                    queue.append(nxt)
        # candidates: reachable cells with an unknown edge into the arena
        cands = []
        for cell_ in queue:
            unknown = 0
            for d in _EDGE_DIRS:
                nb = (cell_[0] + d[0], cell_[1] + d[1])
                if not self._in_arena(entry, nb):
                    continue
                nx, ny = self.lattice.centre(nb)
                if entry.ahead(nx, ny) < c.entry_funnel_depth_m:
                    continue  # the launch spot outside the entry: nothing to explore there
                if self._edge(grid, cell_, d) == UNKNOWN:
                    unknown += 1
            if unknown == 0:
                continue
            centre = self.lattice.centre(cell_)
            if any(math.hypot(centre[0] - rx, centre[1] - ry) < 0.5 * c.grid_cell_m for rx, ry in self.reached):
                continue
            if self.failures.get(cell_, 0) >= c.max_failures:
                continue
            if dist[cell_] == 0:
                # the drone's own cell: whatever it can see from here it has seen
                self.reached.append(centre)
                continue
            cost = dist[cell_] * c.grid_cell_m - c.grid_info_weight * unknown
            if self.goal is not None and math.hypot(centre[0] - self.goal[0], centre[1] - self.goal[1]) < 0.5 * c.grid_cell_m:
                cost -= c.grid_hysteresis_m
            cands.append((cost, cell_))
        self.frontier_count = len(cands)
        if not cands:
            self.goal = None
            return None
        cands.sort()
        target = cands[0][1]
        chain = [target]
        while chain[-1] != start:
            chain.append(prev[chain[-1]])
        chain.reverse()
        path = [pose] + [self.lattice.centre(k) for k in chain[1:]]
        # junctions on the way (3+ open edges): brief scan pause there
        junctions = []
        for k in chain[1:-1]:
            n_open = sum(1 for d in _EDGE_DIRS if self._in_arena(entry, (k[0] + d[0], k[1] + d[1])) and self._edge(grid, k, d) == OPEN)
            if n_open >= 3:
                junctions.append(self.lattice.centre(k))
        # drop collinear centres so the follower sees straight runs as one leg
        merged = [path[0]]
        for k in range(1, len(path) - 1):
            a, b, q = merged[-1], path[k], path[k + 1]
            cross = (b[0] - a[0]) * (q[1] - b[1]) - (b[1] - a[1]) * (q[0] - b[0])
            if abs(cross) > 1e-6:
                merged.append(b)
        merged.append(path[-1])
        goal = self.lattice.centre(target)
        self.goal = goal
        return Choice(goal=goal, path=merged, frontier_count=len(cands), dwell_at=junctions)


class GridThenFrontierExplorer:
    """Grid mode with a safety net: when the 1 m grid sees nothing left
    (GridExplorer.choose -> None) the frontier Explorer is asked too, and only
    when both have nothing is the map 'complete'. The grid's edge test can be
    fooled by a drifted/doubled wall and close every way on (Gazebo annex5
    grid runs 153100 and 20261128_152646: 'map complete' at 29 % and 63 % seen
    with frontiers left)."""

    def __init__(self, cfg: ExploreConfig) -> None:
        self.grid = GridExplorer(cfg)
        self.frontier = Explorer(cfg)
        self.active = self.grid
        self.fallbacks = 0  # choices the frontier explorer made

    @property
    def goal(self) -> Optional[Point]:
        return self.active.goal

    @goal.setter
    def goal(self, value: Optional[Point]) -> None:
        self.grid.goal = value
        self.frontier.goal = value

    @property
    def frontier_count(self) -> int:
        return self.active.frontier_count

    def forgive(self) -> None:
        self.grid.forgive()
        self.frontier.forgive()

    def record_pose(self, x: float, y: float) -> None:
        self.grid.record_pose(x, y)
        self.frontier.record_pose(x, y)

    def arrived(self, goal: Point) -> None:
        self.active.arrived(goal)

    def fail(self, goal: Point) -> None:
        self.active.fail(goal)

    def choose(self, grid_dict: dict, pose: Point, entry: EntryPose, grid: Optional[PlanningGrid] = None) -> Optional[Choice]:
        if self.active is self.frontier and self.frontier.goal is not None:
            # Once the frontier explorer has a goal, fly it until it is
            # reached / given up: the grid's edge test flickers near drifted
            # walls (a near goal one replan, nothing the next), and switching
            # every 5 s between that and a 15 m frontier left the drone in
            # place for ~3 min (Gazebo annex5 grid run 20261129_064349).
            choice = self.frontier.choose(grid_dict, pose, entry, grid)
            if choice is not None:
                return choice
        choice = self.grid.choose(grid_dict, pose, entry, grid)
        if choice is not None:
            self.active = self.grid
            self.frontier.goal = None
            return choice
        choice = self.frontier.choose(grid_dict, pose, entry, grid)
        if choice is not None:
            self.active = self.frontier
            self.fallbacks += 1
        return choice


def trail_path(trail: Sequence[Point], start: Point, link_m: float = 0.6) -> Optional[List[Point]]:
    """The shortest way from `start` back to trail[0] (the entry) along the
    flown track: consecutive points are joined, and so are points closer
    than link_m (where the track crossed itself). Dijkstra over the track
    points; None without a track. The last resort for the way home: every
    leg of it has been flown."""
    if not trail:
        return None
    n = len(trail)
    cell = link_m
    buckets: Dict[Tuple[int, int], List[int]] = {}
    for i, (x, y) in enumerate(trail):
        buckets.setdefault((math.floor(x / cell), math.floor(y / cell)), []).append(i)
    nearest = min(range(n), key=lambda i: (trail[i][0] - start[0]) ** 2 + (trail[i][1] - start[1]) ** 2)
    dist = {nearest: 0.0}
    prev: Dict[int, int] = {}
    heap = [(0.0, nearest)]
    done = set()
    while heap:
        d, i = heapq.heappop(heap)
        if i in done:
            continue
        done.add(i)
        if i == 0:
            break
        x, y = trail[i]
        nbrs = [j for j in (i - 1, i + 1) if 0 <= j < n]
        bx, by = math.floor(x / cell), math.floor(y / cell)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for j in buckets.get((bx + dx, by + dy), ()):
                    if j != i and math.hypot(trail[j][0] - x, trail[j][1] - y) <= link_m:
                        nbrs.append(j)
        for j in nbrs:
            nd = d + math.hypot(trail[j][0] - x, trail[j][1] - y)
            if nd < dist.get(j, math.inf):
                dist[j] = nd
                prev[j] = i
                heapq.heappush(heap, (nd, j))
    if 0 not in dist:
        return None
    chain = [0]
    while chain[-1] != nearest:
        chain.append(prev[chain[-1]])
    chain.reverse()
    return [start] + [trail[i] for i in chain]
