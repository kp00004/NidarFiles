#!/usr/bin/env python3
"""Offline replay of grid snapping (nidar_autonomy.grid_snap) on a recorded
annex5 run: how far the SLAM pose was from the truth, and how far the
grid-snapped pose was, over the flight.

    python sim/tools/replay_grid_snap.py RUN_DIR [RUN_DIR ...] [--png OUT.png]

Inputs: RUN/main_mission_sim.log (DBG lines: t, slam=x,y,yaw), RUN/run.csv
(Gazebo truth), RUN/maps/*.json (the /map snapshots: the arena alignment as
the drone had it then). Scans were not recorded: each one is ray-cast from
the TRUE pose against the annex5 walls (8 cm panels, 360 rays, 0.3-12 m, 1 cm
noise) -- the scan the LiDAR saw -- and handed to GridSnap with the SLAM
pose, exactly as the drone does. The map frame is tied to the world by a
rigid fit of SLAM vs truth over the first 60 s airborne (drift ~0 then).
Needs numpy.
"""
import argparse
import bisect
import csv
import glob
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "onboard-autonomy", "nidar_autonomy"))

from nidar_autonomy import arena_grid as ag  # noqa: E402
from nidar_autonomy.grid_snap import GridSnap  # noqa: E402
import score_run as sr  # noqa: E402

DBG = re.compile(r"DBG t=([\d.]+) state=(\S+) slam=([-\d.]+),([-\d.]+),([-\d.]+)")
HALF = 0.04


def faces(maze):
    """Wall panels as their 4 sides (segments), world frame."""
    out = []
    for x0, y0, x1, y1 in maze.segments:
        dx, dy = x1 - x0, y1 - y0
        n = math.hypot(dx, dy)
        ux, uy = dx / n, dy / n
        nx, ny = -uy * HALF, ux * HALF
        a = (x0 - ux * HALF, y0 - uy * HALF)
        b = (x1 + ux * HALF, y1 + uy * HALF)
        c1 = [(a[0] + nx, a[1] + ny), (b[0] + nx, b[1] + ny), (b[0] - nx, b[1] - ny), (a[0] - nx, a[1] - ny)]
        for i in range(4):
            out.append((*c1[i], *c1[(i + 1) % 4]))
    return np.array(out)


def raycast(segs, ox, oy, yaw, n=360, rmin=0.3, rmax=12.0, rng=None):
    ang = np.arange(n) * (2 * math.pi / n) - math.pi
    dx, dy = np.cos(ang + yaw), np.sin(ang + yaw)
    px, py, qx, qy = segs[:, 0], segs[:, 1], segs[:, 2], segs[:, 3]
    ex, ey = qx - px, qy - py
    # o + t d = p + s e
    den = dx[:, None] * ey[None, :] - dy[:, None] * ex[None, :]
    wx, wy = px[None, :] - ox, py[None, :] - oy
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (wx * ey[None, :] - wy * ex[None, :]) / den
        s = (wx * dy[:, None] - wy * dx[:, None]) / den
    ok = (np.abs(den) > 1e-12) & (t > 0) & (s >= 0) & (s <= 1)
    t = np.where(ok, t, np.inf).min(axis=1)
    if rng is not None:
        t = t + rng.normal(0, 0.01, t.shape)
    pts = []
    for a, r in zip(ang, t):
        if rmin <= r <= rmax:
            pts.append((r * math.cos(a), r * math.sin(a)))
        else:
            pts.append((1e6, 1e6))
    return pts


def rigid_fit(A, B):
    """B ~ R A + t (2D), least squares."""
    A, B = np.asarray(A), np.asarray(B)
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return R, cb - R @ ca, th


def replay(run, step_s=0.5):
    maze = sr.load_annex5()
    segs = faces(maze)
    truth = [(float(r["t"]), float(r["x"]), float(r["y"]), float(r["z"]), float(r["yaw"]))
             for r in csv.DictReader(open(os.path.join(run, "run.csv")))]
    tt = [r[0] for r in truth]
    z0 = truth[0][3]
    slam = []
    for line in open(os.path.join(run, "main_mission_sim.log"), errors="replace"):
        m = DBG.search(line)
        if m:
            slam.append((float(m.group(1)), float(m.group(3)), float(m.group(4)), float(m.group(5))))

    def truth_at(t):
        i = min(max(bisect.bisect_left(tt, t), 0), len(tt) - 1)
        return truth[i]

    air = [(s, truth_at(s[0])) for s in slam if truth_at(s[0])[3] > z0 + 0.3]
    if not air:
        raise SystemExit(f"{run}: never airborne")
    t_air = air[0][0][0]
    early = [(s, g) for s, g in air if s[0] - t_air <= 60.0]
    R, tr, th = rigid_fit([(s[1], s[2]) for s, _ in early], [(g[1], g[2]) for _, g in early])
    Rinv = R.T

    maps = []
    al = None
    for p in sorted(glob.glob(os.path.join(run, "maps", "*.json"))):
        g = json.load(open(p))
        i = g["info"]
        m = ag.OccupancyMap(g["data"], i["width"], i["height"], i["resolution"],
                            i["origin"]["position"]["x"], i["origin"]["position"]["y"])
        a = ag.estimate_alignment(m, near=al)
        if a is not None:
            al = a
            maps.append((g["stamp"], al))
    mt = [m[0] for m in maps]

    snap = GridSnap()
    rng = np.random.default_rng(1)
    rows = []
    last = -1e9
    for (t, sx, sy, syaw), g in air:
        if t - last < step_s:
            continue
        last = t
        k = bisect.bisect_right(mt, t) - 1
        if k < 0:
            continue
        al = maps[k][1]
        pts = raycast(segs, g[1], g[2], g[4], rng=rng)
        snap.update(al, (sx, sy, syaw), pts)
        # truth in the map frame
        tx, ty = Rinv @ (np.array([g[1], g[2]]) - tr)
        cx, cy = snap.corrected(sx, sy)
        rows.append((t, math.hypot(sx - tx, sy - ty), math.hypot(cx - tx, cy - ty)))
    return rows


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("runs", nargs="+")
    p.add_argument("--png")
    args = p.parse_args(argv)
    allr = {}
    for run in args.runs:
        name = os.path.basename(run.rstrip("/\\"))
        rows = replay(run)
        allr[name] = rows
        e0 = np.array([r[1] for r in rows])
        e1 = np.array([r[2] for r in rows])
        last = rows[-20:]
        print(f"{name}: SLAM pose error mean {e0.mean():.3f} / p95 {np.percentile(e0, 95):.3f} / max {e0.max():.3f} m;"
              f" snapped mean {e1.mean():.3f} / p95 {np.percentile(e1, 95):.3f} / max {e1.max():.3f} m;"
              f" last 10 s: {np.mean([r[1] for r in last]):.3f} -> {np.mean([r[2] for r in last]):.3f} m", flush=True)
    if args.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(len(allr), 1, figsize=(9, 2.4 * len(allr)), dpi=100, squeeze=False)
        for ax, (name, rows) in zip(axes[:, 0], allr.items()):
            t = [r[0] for r in rows]
            ax.plot(t, [r[1] for r in rows], color="#e0457b", lw=1, label="SLAM pose error")
            ax.plot(t, [r[2] for r in rows], color="#2a7de1", lw=1, label="grid-snapped")
            ax.set_ylabel("m")
            ax.set_title(name, fontsize=9)
            ax.legend(fontsize=7, loc="upper left")
        axes[-1, 0].set_xlabel("sim time (s)")
        fig.tight_layout()
        fig.savefig(args.png)
        print("wrote", args.png)


if __name__ == "__main__":
    main()
