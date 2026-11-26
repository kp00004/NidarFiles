#!/usr/bin/env python3
"""Replay the explore planner on a /map captured by record_maps.py (the REAL
Gazebo + Cartographer map) and show what it sees:

    python3 sim/tools/replay_map.py RUN_DIR/maps/map_XXXX.json [--hard 0.36 --soft 0.6] [--box 6]

Prints how many known-free cells the hard clearance blocks, the frontiers and
which are reachable, and an ASCII map around the entry (map frame: the drone
started at (0, 0) facing +x):
    #  wall (>= occupied_at)   x  free but blocked by hard clearance
    .  traversable             ~  traversable, inside the soft band (costs more)
    F  frontier cell centre    E  entry / start      (blank = unknown)
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "missions", "main_mission"))

from explore_logic import EntryPose, ExploreConfig, PlanningGrid, astar, detect_frontiers, normalize_grid  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--hard", type=float)
    ap.add_argument("--soft", type=float)
    ap.add_argument("--box", type=float, default=6.0, help="half-size of the ASCII window (m)")
    a = ap.parse_args()
    grid = json.load(open(a.map))
    kw = {}
    if a.hard is not None:
        kw["hard_clearance_m"] = a.hard
    if a.soft is not None:
        kw["soft_clearance_m"] = a.soft
    cfg = ExploreConfig(**kw)
    entry = EntryPose(0.0, 0.0, 0.0)
    pg = PlanningGrid(grid, cfg, entry)
    n = pg.width * pg.height
    known_free = sum(1 for i in range(n) if pg.blocked[i] == 0 or (pg.clearance[i] < cfg.hard_clearance_m and pg.clearance[i] > 0))
    blocked_by_clear = sum(1 for i in range(n) if 0 < pg.clearance[i] < cfg.hard_clearance_m)
    print(f"map {grid['info']['width']}x{grid['info']['height']} @ {grid['info']['resolution']} m; "
          f"plan grid {pg.width}x{pg.height} @ {pg.res} m; hard {cfg.hard_clearance_m} soft {cfg.soft_clearance_m}")
    print(f"traversable cells {sum(1 for b in pg.blocked if not b)}, blocked by hard clearance {blocked_by_clear}")
    start = pg.cell((0.0, 0.0))
    fronts = [f for f in detect_frontiers(normalize_grid(grid, cfg)) if f.cell_count >= cfg.min_frontier_cells]
    small = [f for f in detect_frontiers(normalize_grid(grid, cfg)) if f.cell_count < cfg.min_frontier_cells]
    print(f"frontiers >= {cfg.min_frontier_cells} cells: {len(fronts)} (smaller, dropped: {len(small)})")
    fcells = set()
    for f in fronts:
        c = pg.cell((f.x, f.y))
        fcells.add(c)
        path = astar(pg, start, c) if pg.free(start) and pg.free(c) else None
        print(f"  frontier ({f.x:5.2f},{f.y:5.2f}) {f.cell_count:3d} cells  free={pg.free(c)} clearance={pg.clearance[c[1]*pg.width+c[0]] if 0<=c[0]<pg.width and 0<=c[1]<pg.height else 'n/a'}  path={'yes' if path else 'NO'}")
    print(f"start cell free: {pg.free(start)}")
    # ascii window
    step = max(pg.res, 0.1)
    rows = []
    y = a.box
    while y >= -a.box:
        line = []
        x = -1.0
        while x <= 2 * a.box:
            c = pg.cell((x, y))
            if not (0 <= c[0] < pg.width and 0 <= c[1] < pg.height):
                ch = " "
            else:
                i = c[1] * pg.width + c[0]
                v = pg.normalized[i] if hasattr(pg, "normalized") else None
                if abs(x) < step / 2 + 1e-9 and abs(y) < step / 2 + 1e-9:
                    ch = "E"
                elif c in fcells:
                    ch = "F"
                elif pg.occupied[i]:
                    ch = "#"
                elif not pg.free(c):
                    ch = "x" if 0 < pg.clearance[i] < cfg.hard_clearance_m else " "
                else:
                    ch = "~" if pg.cost[i] > 1.0 else "."
            line.append(ch)
            x += step * 2
        rows.append("".join(line))
        y -= step * 2
    print("\n".join(rows))


if __name__ == "__main__":
    main()
