"""Maze-variant bench for the Main Mission -- pure Python, no ROS, no Gazebo.

Flies the REAL main_mission_logic.MainMission (frontier or grid explore mode)
through random AirMouse arenas from sim/tools/gen_maze.py (and the Annexure 5
reference arena as a baseline) in the 2D closed-loop sim (sim2d.Sim2D), with:
  - the real drone's flight config (mission.py CONFIG: 0.3 m/s cruise,
    hard 0.30 / soft 0.60 m clearance, dynamic turn-back inside a 15 min
    flight limit, 23 m geofence);
  - a 2D LiDAR mapped to 12 m (RPLIDAR A2 / Cartographer max_range) and the
    live scan (closest return per 5 deg sector, < 0.3 m ignored) that drives
    the scan push and scan stop, like mission.py's /scan;
  - optical-flow scale error + drift, SLAM lag and SLAM pose noise, all
    seeded per run;
  - Cartographer-like ragged walls (sim2d wall_grow_p).

Per run it reports: 1 m cells seen / visited, rooms seen / entered, flight
time against the 15 min bonus and 30 min limit, returned to the entry,
stuck and goal ping-pong events, and the closest the drone's centre came to
a wall (contact below 0.34 m = AirMouse radius with guards).

    python missions/main_mission/maze_bench.py --seeds 100 --out results.json
    python missions/main_mission/maze_bench.py --one 17 --mode grid   # one run, ASCII picture
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import random
import re
import sys
import time
from typing import Dict, List, Optional, Tuple

_HERE = os.path.dirname(os.path.abspath(__file__))
_TOOLS = os.path.join(_HERE, "..", "..", "sim", "tools")
for p in (_HERE, _TOOLS):
    if p not in sys.path:
        sys.path.insert(0, p)
try:
    import nidar_autonomy  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(_HERE, "..", "..", "onboard-autonomy", "nidar_autonomy"))

import numpy as np  # noqa: E402

import gen_maze  # noqa: E402
import make_annex5_world as m5  # noqa: E402
import sim2d  # noqa: E402
from explore_logic import ExploreConfig, FollowConfig, scan_sector_points  # noqa: E402
from main_mission_logic import COMPLETE, MainConfig, Perception  # noqa: E402

DRONE_RADIUS_M = 0.34  # AirMouse 450 mm frame + 9 in props + guards

# mission.py CONFIG (the real drone), minus the battery limits the sim has no use for
REAL_CONFIG = MainConfig(
    takeoff_altitude_m=1.0,
    cruise_speed_mps=0.3,
    flight_limit_s=900.0,  # be home by 15 min (feature/main-mission 7e193a0, battery ~20 min)
    turnback_margin_s=90.0,
    return_speed_mps=0.18,  # mission.py CONFIG (2b7bf62: from the G12 measured return; 0.12 before)
    geofence_m=23.0,  # mission.py CONFIG (20.0 before 2026-11-28)
    explore=ExploreConfig(hard_clearance_m=0.30, soft_clearance_m=0.60),
    follow=FollowConfig(lookahead_m=0.5, yaw_mode="hold"),
)


def with_explore_mode(config: MainConfig, mode: str) -> MainConfig:
    """Copy of mission.with_explore_mode (mission.py needs rclpy)."""
    if mode == "frontier":
        return config
    explore = dataclasses.replace(config.explore, explore_mode=mode)
    follow = dataclasses.replace(config.follow, corner_dwell_s=0.7, goal_dwell_s=0.7)
    return dataclasses.replace(config, explore=explore, follow=follow)


# ----------------------------------------------------------------------- arena


def load_annex5() -> dict:
    maze = m5.load()
    maze.setdefault("blocked", [])
    maze["seed"] = "annex5"
    maze["algo"] = "reference"
    return maze


def walls_of(maze: dict) -> List[sim2d.Rect]:
    return [(x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2) for x, y, sx, sy in m5.wall_boxes(maze)]


def frames_of(maze: dict):
    """(bounds, arena) world boxes for Sim2D: bounds = arena + 2 m + the hall
    south of the entry; arena = inside the outer walls (coverage box)."""
    x0, y1 = m5.to_world(maze, 0, 0)
    x1, y0 = m5.to_world(maze, maze["cols"], maze["rows"])
    return (x0 - 2.0, -4.0, x1 + 2.0, y1 + 2.0), (x0 + 0.1, y0 + 0.1, x1 - 0.1, y1 - 0.1)


class MazeSim(sim2d.Sim2D):
    """Sim2D + the live scan (scan_points) + SLAM pose noise + a fast map build."""

    SCAN_RANGE_M = 1.5  # only near returns matter to the push / stop (repulsion 0.6 m, stop 0.45 m past a 0.5 m carrot)

    def __init__(self, walls, rng: random.Random, pose_noise_m: float = 0.03, pose_noise_rad: float = 0.01,
                 **kw) -> None:
        super().__init__(walls, **kw)
        self.rng = rng
        self.pose_noise_m = pose_noise_m
        self.pose_noise_rad = pose_noise_rad
        self._lut = None

    # Same values as Sim2D._build_map, vectorised (the map frame is a fixed
    # rotation of the world grid, so the cell lookup is computed once).
    def _build_map(self) -> dict:
        if self._lut is None:
            corners = [self.world_to_map(x, y, 0)[:2] for x in (self.BOUNDS[0], self.BOUNDS[2]) for y in (self.BOUNDS[1], self.BOUNDS[3])]
            mx0 = min(p[0] for p in corners)
            my0 = min(p[1] for p in corners)
            mw = round((max(p[0] for p in corners) - mx0) / self.RES)
            mh = round((max(p[1] for p in corners) - my0) / self.RES)
            idx = np.full(mw * mh, -1, dtype=np.int64)
            hh = np.zeros(mw * mh, dtype=np.int64)
            for r in range(mh):
                for c in range(mw):
                    wx, wy = self.map_to_world(mx0 + (c + 0.5) * self.RES, my0 + (r + 0.5) * self.RES)
                    wc, wr = self._col(wx), self._row(wy)
                    if 0 <= wc < self.w and 0 <= wr < self.h:
                        idx[r * mw + c] = wr * self.w + wc
                        hh[r * mw + c] = (wc * 7 + wr * 13) % 10
            valid = idx >= 0
            grow = np.zeros(mw * mh, dtype=bool)
            if self.wall_grow_p > 0:
                for i in np.nonzero(valid)[0]:
                    k = int(idx[i])
                    wc, wr = k % self.w, k // self.w
                    grow[i] = ((wc * 73856093) ^ (wr * 19349663)) % 1000 / 1000.0 < self.wall_grow_p
            self._lut = (mx0, my0, mw, mh, idx, valid, hh, grow)
        mx0, my0, mw, mh, idx, valid, hh, grow = self._lut
        known = np.frombuffer(bytes(self.known), dtype=np.uint8)
        hits = np.frombuffer(bytes(self.free_hits), dtype=np.uint8)
        safe = np.where(valid, idx, 0)
        kv = np.where(valid, known[safe], 255)
        fh = hits[safe]
        data = np.full(mw * mh, -1, dtype=np.int64)
        free = kv == 0
        data[free] = np.where(fh[free] >= 2, 10 + hh[free], 48 + hh[free] % 2)
        wall = kv == 100
        data[wall] = 55 + 2 * hh[wall]
        if self.wall_grow_p > 0:
            g = data.reshape(mh, mw)
            solid = g >= 55
            near = np.zeros_like(solid)
            near[1:, :] |= solid[:-1, :]
            near[:-1, :] |= solid[1:, :]
            near[:, 1:] |= solid[:, :-1]
            near[:, :-1] |= solid[:, 1:]
            flip = (g >= 0) & (g < 50) & near & grow.reshape(mh, mw)
            g = np.where(flip, 60, g)
            data = g.reshape(-1)
        return {"info": {"resolution": self.RES, "width": mw, "height": mh,
                         "origin": {"position": {"x": mx0, "y": my0}}}, "data": data.tolist()}

    def _occ_np(self) -> np.ndarray:
        if getattr(self, "_occ_arr", None) is None:
            self._occ_arr = np.frombuffer(bytes(self.occ), dtype=np.uint8).astype(bool)
        return self._occ_arr

    def _march(self, n_rays: int, step: float, max_d: float, strict: bool):
        """Cells along n_rays rays from the drone (vectorised Sim2D ray march):
        (distances, flat cell index per sample, inside-grid mask, wall mask),
        n_rays x n_steps. strict: march while d < max_d, else d <= max_d."""
        n_steps = int(math.floor(max_d / step + 1e-9)) + (0 if strict and abs(max_d / step - round(max_d / step)) < 1e-9 else 1)
        d = np.arange(n_steps) * step
        a = self.yaw + np.arange(n_rays) * 2 * math.pi / n_rays
        px = self.x + np.cos(a)[:, None] * d[None, :]
        py = self.y + np.sin(a)[:, None] * d[None, :]
        c = np.floor((px - self.BOUNDS[0]) / self.RES).astype(np.int64)
        r = np.floor((py - self.BOUNDS[1]) / self.RES).astype(np.int64)
        inside = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        idx = np.where(inside, r * self.w + c, 0)
        wall = ~inside | self._occ_np()[idx]
        return d, idx, inside, wall

    def _scan_points(self) -> Tuple[Tuple[float, float], ...]:
        # the live /scan near the drone: 144 rays, 5 cm steps (vectorised; same
        # ranges as stepping Sim2D._wall along each ray, to float rounding)
        n = 144
        d, idx, inside, wall = self._march(n, 0.05, self.SCAN_RANGE_M, strict=False)
        anyw = wall.any(axis=1)
        first = wall.argmax(axis=1)
        ranges = [float(d[first[k]]) if anyw[k] else math.inf for k in range(n)]
        f = REAL_CONFIG.follow
        return tuple(scan_sector_points(ranges, 0.0, 2 * math.pi / n, f.scan_min_range_m, 12.0, f.scan_sector_deg))

    def perception(self) -> Perception:
        p = super().perception()
        pose = p.slam_pose
        if pose is not None and self.pose_noise_m > 0:
            pose = (pose[0] + self.rng.gauss(0, self.pose_noise_m), pose[1] + self.rng.gauss(0, self.pose_noise_m),
                    pose[2] + self.rng.gauss(0, self.pose_noise_rad))
        return Perception(p.map_grid, p.map_age_s, pose, p.slam_age_s, self._scan_points(), 0.1)


# ------------------------------------------------------------ fast PlanningGrid
# The bench is CPU-bound on explore_logic.PlanningGrid.__init__ (pure-Python
# loops over every map cell, run on every new /map). fast_planning_grid_init
# builds the SAME fields with numpy (test_maze_bench.py checks them equal on
# real bench maps, with wall memory and entry limits); maze_bench patches it in
# for its own runs only (use_fast_planning_grid). The drone keeps the original.

def fast_planning_grid_init(self, grid: dict, cfg: ExploreConfig, entry=None, wall_memory=None) -> None:
    info = grid["info"]
    self.src_res = float(info["resolution"])
    src_w, src_h = int(info["width"]), int(info["height"])
    self.origin = (float(info["origin"]["position"]["x"]), float(info["origin"]["position"]["y"]))
    factor = max(1, int(round(cfg.plan_res_m / self.src_res)))
    self.res = self.src_res * factor
    self.width = math.ceil(src_w / factor)
    self.height = math.ceil(src_h / factor)
    w, h = self.width, self.height
    n = w * h
    data = np.asarray(grid["data"], dtype=np.int64).reshape(src_h, src_w)
    crow = (np.arange(src_h) // factor)[:, None]
    ccol = (np.arange(src_w) // factor)[None, :]
    idx = (crow * w + ccol).ravel()
    v = data.ravel()
    occ = np.zeros(n, dtype=bool)
    occ[idx[v >= cfg.occupied_at]] = True
    fr = np.zeros(n, dtype=bool)
    fr[idx[(v >= 0) & (v < cfg.free_below) & (v < cfg.occupied_at)]] = True
    pk = np.zeros(n, dtype=np.int64)
    np.maximum.at(pk, idx, v + 1)
    occupied, free, peak = bytearray(occ.astype(np.uint8).tobytes()), bytearray(fr.astype(np.uint8).tobytes()), \
        bytearray(np.clip(pk, 0, 255).astype(np.uint8).tobytes())
    self.remembered = 0
    self.peak = peak
    if wall_memory is not None and cfg.wall_memory_at > 0:
        self.remembered = wall_memory.apply(self, occupied, peak, cfg)
    self.occupied = occupied
    self.seen_free = free
    hard = cfg.hard_clearance_m
    soft = max(cfg.soft_clearance_m, hard)
    reach = math.ceil(soft / self.res)
    occ2 = np.frombuffer(bytes(occupied), dtype=np.uint8).astype(bool).reshape(h, w)
    clear = np.full((h, w), np.inf)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            d = math.hypot(dc, dr) * self.res
            if d >= soft:
                continue
            # wall at (r0, c0) -> cell (r0 + dr, c0 + dc) gets d
            src = occ2[max(0, -dr):h - max(0, dr), max(0, -dc):w - max(0, dc)]
            dst = clear[max(0, dr):h - max(0, -dr), max(0, dc):w - max(0, -dc)]
            np.minimum(dst, np.where(src, d, np.inf), out=dst)
    clearance = clear.ravel().tolist()
    self.clearance = clearance
    blk = occ2.ravel() | ~fr | (clear.ravel() < hard - 1e-9)
    band = soft - hard
    self.cost = [
        1.0 + cfg.soft_weight * ((soft - d) / band) ** 2 if band > 0 and d < soft else 1.0
        for d in clearance
    ]
    if entry is not None:
        from explore_logic import in_bounds
        cols = np.arange(n) % w
        rows = np.arange(n) // w
        xs = self.origin[0] + (cols + 0.5) * self.res
        ys = self.origin[1] + (rows + 0.5) * self.res
        ce, se = math.cos(entry.yaw), math.sin(entry.yaw)
        a = (xs - entry.x) * ce + (ys - entry.y) * se
        side = -(xs - entry.x) * se + (ys - entry.y) * ce
        out = (a < -cfg.behind_start_m) | ((a < cfg.entry_funnel_depth_m) & (np.abs(side) > cfg.entry_funnel_halfwidth_m)) \
            | (np.hypot(xs - entry.x, ys - entry.y) > cfg.max_range_m)
        corner = getattr(entry, "corner_side", 0)
        if corner:
            lim = entry.corner_edge_m + cfg.corner_block_margin_m
            out |= (a < cfg.corner_block_depth_m) & (corner * side > lim)
        # numpy and math may round the last bit differently: decide cells right
        # at a limit with the original in_bounds
        edge = (np.abs(a + cfg.behind_start_m) < 1e-6) | (np.abs(a - cfg.entry_funnel_depth_m) < 1e-6) \
            | (np.abs(np.abs(side) - cfg.entry_funnel_halfwidth_m) < 1e-6) \
            | (np.abs(np.hypot(xs - entry.x, ys - entry.y) - cfg.max_range_m) < 1e-6)
        if corner:
            edge |= (np.abs(a - cfg.corner_block_depth_m) < 1e-6) | (np.abs(corner * side - lim) < 1e-6)
        for i in np.nonzero(edge & ~blk)[0]:
            out[i] = not in_bounds(entry, float(xs[i]), float(ys[i]), cfg)
        blk = blk | out
    self.blocked = bytearray(blk.astype(np.uint8).tobytes())


def use_fast_planning_grid(on: bool = True) -> None:
    import explore_logic
    if not hasattr(explore_logic.PlanningGrid, "_slow_init"):
        explore_logic.PlanningGrid._slow_init = explore_logic.PlanningGrid.__init__
    explore_logic.PlanningGrid.__init__ = fast_planning_grid_init if on else explore_logic.PlanningGrid._slow_init


# --------------------------------------------------------------------- one run


def _cell_of(maze: dict, x: float, y: float) -> Tuple[int, int]:
    ox, oy = m5.to_world(maze, 0, 0)
    return math.floor(x - ox), math.floor(oy - y)


def run_one(maze: dict, mode: str, run_seed: int, config: Optional[MainConfig] = None,
            wall_grow_p: float = 0.2, noise: bool = True, picture: bool = False, fast_grid: bool = True) -> dict:
    use_fast_planning_grid(fast_grid)
    rng = random.Random(run_seed)
    bounds, arena = frames_of(maze)
    if noise:
        flow_scale = rng.uniform(0.85, 1.25)
        drift = (rng.uniform(-0.005, 0.005), rng.uniform(-0.005, 0.005))
    else:
        flow_scale, drift = 1.0, (0.0, 0.0)
    sim = MazeSim(walls_of(maze), rng, pose_noise_m=0.03 if noise else 0.0, pose_noise_rad=0.01 if noise else 0.0,
                  bounds=bounds, arena=arena, lidar_range_m=12.0, body_radius_m=DRONE_RADIUS_M,
                  flow_scale=flow_scale, drift_mps=drift, wall_grow_p=wall_grow_p)
    cfg = with_explore_mode(config or REAL_CONFIG, mode)
    track: List[Tuple[float, float]] = []
    t0 = time.time()
    res = sim2d.run(cfg, sim=sim, track=track, max_time_s=2100.0)
    wall_s = time.time() - t0

    cols, rows = maze["cols"], maze["rows"]
    reach = gen_maze.reachable_cells(maze)
    ox, oy = m5.to_world(maze, 0, 0)

    def cell_seen_frac(c: int, r: int) -> float:
        free = seen = 0
        x0, y0 = ox + c + 0.06, oy - r - 1 + 0.06
        for row in range(sim._row(y0), sim._row(y0 + 0.88) + 1):
            for col in range(sim._col(x0), sim._col(x0 + 0.88) + 1):
                i = row * sim.w + col
                if not sim.occ[i]:
                    free += 1
                    seen += sim.known[i] == 0
        return seen / free if free else 1.0

    seen_cells = {c for c in reach if cell_seen_frac(*c) >= 0.5}
    visited = set()
    for x, y in track:
        c = _cell_of(maze, x, y)
        if c in reach:
            visited.add(c)
    rooms_seen, rooms_entered = [], []
    for name, (c, r) in maze["rooms"].items():
        cells = [(c + dx, r + dy) for dx in (0, 1) for dy in (0, 1)]
        if sum(cell_seen_frac(*k) for k in cells) / 4 >= 0.8:
            rooms_seen.append(name)
        # entered = the drone's centre got 0.3 m past the room's walls
        x0, x1 = ox + c + 0.3, ox + c + 2 - 0.3
        y1, y0 = oy - r - 0.3, oy - r - 2 + 0.3
        if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in track):
            rooms_entered.append(name)

    log = res.log
    goals = []
    for line in log:
        m = re.search(r"exploring: goal \(([-\d.]+), ([-\d.]+)\)", line)
        if m:
            goals.append((float(m.group(1)), float(m.group(2))))
    pingpong = sum(1 for i in range(2, len(goals))
                   if math.hypot(goals[i][0] - goals[i - 2][0], goals[i][1] - goals[i - 2][1]) < 0.5)
    stuck = sum("no progress" in line for line in log)
    ret_line = next((line for line in log if "returning to the entry" in line), None)
    ret_t = float(ret_line.split("s", 1)[0]) if ret_line else None
    ret_reason = None
    if ret_line:
        m = re.search(r"returning: (.*) -- returning to the entry", ret_line)
        ret_reason = m.group(1) if m else ret_line
    land_line = next((line for line in log if " landing:" in line or "landing" in line.split(":", 1)[0]), None)
    landing_t = None
    for line in log:
        if line.split("s", 1)[1].strip().startswith("landing:"):
            landing_t = float(line.split("s", 1)[0])
            break
    del land_line
    takeoff_t = next((float(line.split("s", 1)[0]) for line in log if "taking off" in line), 0.0)
    dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(track, track[1:]))
    # left the arena: how far the drone's centre got outside the arena box
    # (the launch area south of the entry gap, within 1 m of the start, is
    # where it starts and lands -- not "outside")
    ax0, ay0, ax1, ay1 = arena
    out_m = 0.0
    for x, y in track:
        if math.hypot(x - sim.start[0], y - sim.start[1]) < 1.0:
            continue
        out_m = max(out_m, ax0 - x, x - ax1, ay0 - y, y - ay1)
    returned = res.state == COMPLETE and res.landing_error_m is not None and res.landing_error_m < 0.5
    out = {
        "maze": maze["seed"], "size": f"{cols}x{rows}", "algo": maze.get("algo"), "mode": mode,
        "state": res.state, "detail": res.detail,
        "flight_s": round(res.sim_time_s - takeoff_t, 1),
        "explore_s": round((ret_t if ret_t is not None else (landing_t or res.sim_time_s)) - takeoff_t, 1),
        "return_s": round((landing_t or res.sim_time_s) - ret_t, 1) if ret_t is not None else None,
        "return_reason": ret_reason,
        "returned": returned, "landing_error_m": res.landing_error_m,
        "cells": len(reach), "seen_pct": round(100 * len(seen_cells) / len(reach), 1),
        "visited_pct": round(100 * len(visited) / len(reach), 1),
        "rooms_seen": len(rooms_seen), "rooms_entered": len(rooms_entered), "rooms": len(maze["rooms"]),
        "unseen_rooms": sorted(set(maze["rooms"]) - set(rooms_seen)),
        "stuck": stuck, "pingpong": pingpong, "goals": len(goals),
        "min_clear_m": round(res.min_clearance_m, 3), "contact": res.min_clearance_m < DRONE_RADIUS_M,
        "outside_m": round(max(0.0, out_m), 2), "left_arena": out_m > 0.3,
        "dist_m": round(dist, 1), "flow_scale": round(flow_scale, 3), "wall_s": round(wall_s, 1),
        "unseen_cells": sorted(list(c) for c in reach - seen_cells),
        "log_tail": log[-6:],
    }
    if picture:
        out["picture"] = sim.ascii_map(track)
        out["log"] = log
    return out


def _job(args):
    kind, key, mode, run_seed, cfg_name = args
    if kind == "annex5":
        maze = load_annex5()
    else:
        seed, cols, rows = key
        maze = gen_maze.generate(seed, cols, rows)
    try:
        return run_one(maze, mode, run_seed, CONFIGS[cfg_name]())
    except Exception as e:  # keep the sweep going; report the crash
        import traceback
        return {"maze": maze["seed"], "mode": mode, "state": "harness-error", "error": traceback.format_exc()[-800:]}


CONFIGS = {
    "real": lambda: REAL_CONFIG,
    # the rulebook's full 30 min instead of the 15 min plan (battery ~20 min)
    "real30": lambda: dataclasses.replace(REAL_CONFIG, flight_limit_s=1800.0, turnback_margin_s=150.0),
    # the turn-back estimate matched to how fast THIS bench flies home (~0.25 m/s
    # at 0.3 cruise, 2026-11-29 sweep; Gazebo measured ~0.36 x cruise, hence
    # the real 0.12): what coverage the 15 min would give once the real return
    # speed is measured and the estimate is right
    "cal": lambda: dataclasses.replace(REAL_CONFIG, return_speed_mps=0.25),
    # before the geofence fix
    "geofence20": lambda: dataclasses.replace(REAL_CONFIG, geofence_m=20.0),
}

SIZES = [(15, 15)] * 6 + [(12, 15), (15, 12), (10, 10), (12, 12)]  # mostly 15x15, some smaller / non-square


def sweep_jobs(n_seeds: int, modes=("frontier", "grid"), cfg_name: str = "real", first_seed: int = 1):
    jobs = []
    for mode in modes:
        jobs.append(("annex5", None, mode, 0, cfg_name))
        for s in range(first_seed, first_seed + n_seeds):
            cols, rows = SIZES[s % len(SIZES)]
            jobs.append(("gen", (s, cols, rows), mode, 1000 + s, cfg_name))
    return jobs


# Pass/fail (kp's team, 2026-11-28 final): battery ~20 min, so the whole
# mission must be done in ~15 min; getting home matters most, then coverage.
# PASS = seen >= 80 % AND back and landed at the entry AND flight <= 15 min.
PASS_SEEN_PCT = 80.0
PASS_FLIGHT_S = 900.0


def home_in_time(r: dict) -> bool:
    return bool(r.get("returned")) and r.get("flight_s", 1e9) <= PASS_FLIGHT_S


def passed(r: dict) -> bool:
    return home_in_time(r) and r.get("seen_pct", 0) >= PASS_SEEN_PCT


def summarize(results: List[dict], label: str = "") -> str:
    """Markdown table rows per mode (+ the Annexure 5 baseline per mode)."""
    lines = []
    for mode in sorted({r["mode"] for r in results}):
        for name, rs in (("annex5", [r for r in results if r["mode"] == mode and r["maze"] == "annex5"]),
                         ("random", [r for r in results if r["mode"] == mode and r["maze"] != "annex5"])):
            ok = [r for r in rs if r.get("state") != "harness-error"]
            if not ok:
                continue
            n = len(ok)

            def avg(k):
                return sum(r[k] for r in ok) / n

            pct = lambda f: 100.0 * sum(1 for r in ok if f(r)) / n  # noqa: E731
            lines.append(
                f"| {label} | {mode} | {name} ({n}) | **{pct(passed):.0f}%** "
                f"| {pct(home_in_time):.0f}% | {pct(lambda r: r['returned']):.0f}% "
                f"| {avg('seen_pct'):.1f} | {pct(lambda r: r['seen_pct'] >= PASS_SEEN_PCT):.0f}% | {avg('visited_pct'):.1f} "
                f"| {sum(r['rooms_seen'] for r in ok) / n:.2f}/6 | {pct(lambda r: r['rooms_seen'] == r['rooms']):.0f}% "
                f"| {avg('flight_s') / 60:.1f} / {max(r['flight_s'] for r in ok) / 60:.1f} "
                f"| {pct(lambda r: (r['return_reason'] or '').startswith('no reachable')):.0f}% "
                f"| {avg('stuck'):.1f} | {avg('pingpong'):.1f} | {min(r['min_clear_m'] for r in ok):.2f} "
                f"| {pct(lambda r: r['contact']):.0f}% | {pct(lambda r: r.get('left_arena', False)):.0f}% | {len(rs) - n} |")
    return "\n".join(lines)


TABLE_HEAD = ("| Run | Mode | Arenas | PASS | Home + landed <= 15 min | Home + landed (any time) | Seen % | Seen >= 80% | Visited % | Rooms seen "
              "| All 6 rooms seen | Flight min avg / max | Ended 'map complete' | Stuck/run | Ping-pong/run "
              "| Min wall m | Contact <0.34 | Left arena | Errors |\n"
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=100)
    ap.add_argument("--first-seed", type=int, default=1)
    ap.add_argument("--modes", default="frontier,grid")
    ap.add_argument("--config", default="real", choices=sorted(CONFIGS))
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--out", default="maze_bench.json")
    ap.add_argument("--one", help="one run: a seed number or 'annex5'")
    ap.add_argument("--mode", default="frontier")
    ap.add_argument("--size", default=None, help="CxR for --one (default: the sweep's size for that seed)")
    ap.add_argument("--report", nargs="+", help="print the summary table of these result files (label=path)")
    args = ap.parse_args()
    if args.report:
        print(TABLE_HEAD)
        for item in args.report:
            label, _, path = item.rpartition("=")
            print(summarize(json.load(open(path, encoding="utf-8")), label or os.path.basename(path)))
        return
    if args.one:
        if args.one == "annex5":
            maze = load_annex5()
            rs = 0
        else:
            s = int(args.one)
            cols, rows = map(int, args.size.split("x")) if args.size else SIZES[s % len(SIZES)]
            maze = gen_maze.generate(s, cols, rows)
            rs = 1000 + s
            print(gen_maze.ascii(maze))
        r = run_one(maze, args.mode, rs, CONFIGS[args.config](), picture=True)
        print("\n".join(r.pop("log")))
        print(r.pop("picture"))
        print(json.dumps(r, indent=1))
        return
    from multiprocessing import Pool
    jobs = sweep_jobs(args.seeds, tuple(args.modes.split(",")), cfg_name=args.config, first_seed=args.first_seed)
    results = []
    t0 = time.time()
    with Pool(args.workers) as pool:
        for k, r in enumerate(pool.imap_unordered(_job, jobs), 1):
            results.append(r)
            if k % 10 == 0 or k == len(jobs):
                print(f"{k}/{len(jobs)} done, {time.time() - t0:.0f} s", flush=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(results, fh, indent=0)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
