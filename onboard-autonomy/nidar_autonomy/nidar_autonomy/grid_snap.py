"""SLAM drift from the arena's 1 m grid ("grid snapping") -- pure Python, no rclpy.

The maze's walls stand on 1 m grid lines (Annexure 2 §3) and arena_grid's
Alignment says where those lines are in the map frame (fitted to every wall
the map holds, so mostly to walls mapped before any drift). Over a 10-15 min
flight Cartographer's pose drifts 0.1-0.6 m; the live scan, put into the map
with the drifted pose, then shows the walls around the drone off the grid
lines by that drift. GridSnap measures it every scan:

1. Wall points: scan points whose neighbours on both sides are close and
   in line with them along one arena axis (within AXIS_TOL_DEG): a straight
   wall, not a corner, a leg or noise.
2. Yaw: the median angle of those runs against the arena axes (bounded
   to MAX_YAW_DEG); the points are turned back about the drone by it.
3. Offset: per axis, how far the wall points sit off the nearest grid line
   (modulo 1 m, wall face corrected to the wall centre), the robust mean of
   the inliers. Used only with enough points (MIN_POINTS) and most of them
   on one offset (MIN_INLIER_FRACTION): walls that don't fit a 1 m grid
   (the rulebook says the real arena may vary) give no estimate, and the
   correction stays where it was (zero if it never fitted).
4. Filter: the drift estimate moves towards each accepted measurement by at
   most MAX_STEP_M per scan, a measurement far from it (> JUMP_M) must repeat
   JUMP_CONFIRM times first, and it never exceeds MAX_DRIFT_M (1.5 m per
   axis: tracked past half a cell). No jumps.

drift = (dx, dy) in the map frame: where the SLAM frame puts things minus
where they really are (on the grid). corrected(x, y) = (x - dx, y - dy) is
the pose on the arena grid; to_slam(x, y) = (x + dx, y + dy) is where the
SLAM pose will be when the drone is really at (x, y) -- e.g. the entry.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .arena_grid import Alignment


@dataclass(frozen=True)
class SnapConfig:
    max_range_m: float = 4.0  # farther points magnify a yaw error
    neighbour_m: float = 0.2  # scan neighbours further apart than this: not one wall
    run_half: int = 4  # a wall point needs this many contiguous neighbours on each side
    straight_m: float = 0.03  # ... all within this of the chord through the run's ends
    axis_tol_deg: float = 8.0
    min_points: int = 25  # wall points per axis for an estimate
    inlier_m: float = 0.08
    min_inlier_fraction: float = 0.6
    min_line_points: int = 8  # inliers on each of at least two grid lines 1+ m apart:
    # one wall fits any grid offset; two parallel walls a whole number of metres
    # apart are what says this IS a 1 m grid
    wall_half_thickness_m: float = 0.04  # the LiDAR sees the face; grid lines run through the centre
    max_yaw_deg: float = 3.0
    # Not 0.45: the estimate follows the drift past half a cell by tracking it
    # continuously (each measurement is taken nearest the current estimate);
    # Gazebo annex5 run 20261129_070906 slipped 1.15 m on the way home and the
    # 0.45 clamp turned that into a whole-cell error. A sudden slip of more
    # than half a cell still aliases: arena_grid.best_cell_shift checks the cell.
    max_drift_m: float = 1.5
    max_step_m: float = 0.02  # per accepted scan (10 Hz: 0.2 m/s)
    gain: float = 0.3
    jump_m: float = 0.2
    jump_confirm: int = 5
    min_support: int = 300  # alignment fitted to at least this many wall cells


def _wrap1(x: float) -> float:
    """x modulo 1 m, in [-0.5, 0.5)."""
    return (x + 0.5) % 1.0 - 0.5


def _wrap_deg90(a: float) -> float:
    """angle in degrees modulo 90, in [-45, 45)."""
    return (a + 45.0) % 90.0 - 45.0


@dataclass(frozen=True)
class SnapMeasurement:
    """One scan's evidence (in the arena frame): offset of the walls across u
    (on u = const lines) and across v, None where there was too little or it
    didn't fit the grid; yaw in rad; point counts."""

    du: Optional[float]
    dv: Optional[float]
    yaw: Optional[float]
    n_u: int
    n_v: int


def measure(al: Alignment, pose: Tuple[float, float, float], points: Sequence[Tuple[float, float]],
            cfg: SnapConfig = SnapConfig()) -> SnapMeasurement:
    """points: the scan in the LiDAR frame, in scan order (x forward, y left);
    pose: the LiDAR's SLAM pose (x, y, yaw) in the map frame."""
    px, py, pyaw = pose
    c, s = math.cos(pyaw), math.sin(pyaw)
    pts = []
    for bx, by in points:
        if bx * bx + by * by <= cfg.max_range_m ** 2:
            pts.append((px + c * bx - s * by, py + s * bx + c * by))
        else:
            pts.append(None)
    theta_deg = math.degrees(al.theta_rad)
    runs: List[Tuple[int, float, Tuple[float, float]]] = []  # (axis, deviation deg, point)
    nb2 = cfg.neighbour_m ** 2
    k = cfg.run_half
    # contiguous[i]: point i and i + 1 both valid and close
    contiguous = [
        pts[i] is not None and pts[i + 1] is not None
        and (pts[i + 1][0] - pts[i][0]) ** 2 + (pts[i + 1][1] - pts[i][1]) ** 2 <= nb2
        for i in range(len(pts) - 1)
    ]
    for i in range(k, len(pts) - k):
        if not all(contiguous[i - k:i + k]):
            continue
        a, p, b = pts[i - k], pts[i], pts[i + k]
        ex, ey = b[0] - a[0], b[1] - a[1]
        n = math.hypot(ex, ey)
        if n < 1e-6 or abs((p[0] - a[0]) * ey - (p[1] - a[1]) * ex) / n > cfg.straight_m:
            continue  # a corner, not a straight wall
        ang = math.degrees(math.atan2(ey, ex)) - theta_deg
        dev = _wrap_deg90(ang)
        if abs(dev) > cfg.axis_tol_deg:
            continue
        # a run along u (ang ~ 0 / 180): a wall on a v = const line, and vice versa
        a180 = ang % 180.0
        along_u = a180 < 45.0 or a180 >= 135.0
        runs.append((1 if along_u else 0, dev, p))
    if not runs:
        return SnapMeasurement(None, None, None, 0, 0)
    devs = sorted(d for _, d, _ in runs)
    yaw_deg = devs[len(devs) // 2]
    yaw_deg = max(-cfg.max_yaw_deg, min(cfg.max_yaw_deg, yaw_deg))
    yaw = math.radians(yaw_deg)
    cy, sy = math.cos(-yaw), math.sin(-yaw)
    du_u, dv_v = al.to_arena(px, py)  # the drone in the arena frame
    res: Tuple[list, list] = ([], [])  # (offset off the nearest line, that line's index)
    for axis, _, (x, y) in runs:
        # turn back about the drone by the measured yaw
        rx, ry = x - px, y - py
        x2, y2 = px + cy * rx - sy * ry, py + sy * rx + cy * ry
        u, v = al.to_arena(x2, y2)
        if axis == 0:  # wall on u = const: offset across u
            face = cfg.wall_half_thickness_m if u > du_u else -cfg.wall_half_thickness_m
            res[0].append((_wrap1(u + face - al.offset_u), round(u + face - al.offset_u)))
        else:
            face = cfg.wall_half_thickness_m if v > dv_v else -cfg.wall_half_thickness_m
            res[1].append((_wrap1(v + face - al.offset_v), round(v + face - al.offset_v)))
    return SnapMeasurement(_offset(res[0], cfg), _offset(res[1], cfg), yaw, len(res[0]), len(res[1]))


def _offset(r: list, cfg: SnapConfig) -> Optional[float]:
    if len(r) < cfg.min_points:
        return None
    sx = sum(math.cos(2 * math.pi * x) for x, _ in r)
    sy = sum(math.sin(2 * math.pi * x) for x, _ in r)
    m = math.atan2(sy, sx) / (2 * math.pi)
    inl = [m + _wrap1(x - m) for x, _ in r if abs(_wrap1(x - m)) <= cfg.inlier_m]
    if len(inl) < cfg.min_inlier_fraction * len(r):
        return None  # the walls don't sit on one grid offset: no 1 m grid here
    lines: dict = {}
    for x, line in r:
        if abs(_wrap1(x - m)) <= cfg.inlier_m:
            lines[line] = lines.get(line, 0) + 1
    if sum(1 for n in lines.values() if n >= cfg.min_line_points) < 2:
        return None  # one wall alone says nothing about a grid
    return _wrap1(sum(inl) / len(inl))


class GridSnap:
    """The filtered drift (see the module docstring). update() per scan."""

    def __init__(self, cfg: SnapConfig = SnapConfig()) -> None:
        self.cfg = cfg
        self.du = 0.0  # drift across u / v, arena frame
        self.dv = 0.0
        self.yaw = 0.0
        self.accepted = 0  # scans that moved the estimate
        self._theta: Optional[float] = None
        self._pending = [0, 0]  # jump confirmations per axis

    @property
    def drift(self) -> Tuple[float, float]:
        """(dx, dy) in the map frame."""
        if self._theta is None:
            return 0.0, 0.0
        c, s = math.cos(self._theta), math.sin(self._theta)
        return self.du * c - self.dv * s, self.du * s + self.dv * c

    def corrected(self, x: float, y: float) -> Tuple[float, float]:
        dx, dy = self.drift
        return x - dx, y - dy

    def to_slam(self, x: float, y: float) -> Tuple[float, float]:
        dx, dy = self.drift
        return x + dx, y + dy

    def update(self, al: Optional[Alignment], pose: Tuple[float, float, float],
               points: Sequence[Tuple[float, float]]) -> Optional[SnapMeasurement]:
        if al is None or al.support < self.cfg.min_support:
            return None
        if self._theta is not None and abs(al.theta_rad - self._theta) > math.radians(5):
            # the alignment turned a lot (a new fit): what was measured is meaningless now
            self.du = self.dv = 0.0
            self._pending = [0, 0]
        self._theta = al.theta_rad
        m = measure(al, pose, points, self.cfg)
        moved = False
        for axis, meas in ((0, m.du), (1, m.dv)):
            if meas is None:
                self._pending[axis] = 0
                continue
            cur = self.du if axis == 0 else self.dv
            target = cur + _wrap1(meas - cur)  # the measurement nearest the estimate (modulo 1 m)
            if abs(target - cur) > self.cfg.jump_m:
                self._pending[axis] += 1
                if self._pending[axis] < self.cfg.jump_confirm:
                    continue
            else:
                self._pending[axis] = 0
            step = max(-self.cfg.max_step_m, min(self.cfg.max_step_m, self.cfg.gain * (target - cur)))
            new = max(-self.cfg.max_drift_m, min(self.cfg.max_drift_m, cur + step))
            if axis == 0:
                self.du = new
            else:
                self.dv = new
            moved = True
        if m.yaw is not None:
            self.yaw += 0.1 * (m.yaw - self.yaw)
        if moved:
            self.accepted += 1
        return m


def scan_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                range_min: float, range_max: float) -> List[Tuple[float, float]]:
    """A LaserScan as (x, y) in the LiDAR frame, in scan order; invalid
    ranges become far-away points (they break wall runs, as gaps should)."""
    out = []
    for i, r in enumerate(ranges):
        if not (range_min <= r <= range_max) or math.isinf(r) or math.isnan(r):
            out.append((1e6, 1e6))
            continue
        a = angle_min + i * angle_increment
        out.append((r * math.cos(a), r * math.sin(a)))
    return out
