#!/usr/bin/env python3
"""How many of the maze's true walls the 1 m arena grid shows at the end of a
recorded annex5 run, replaying the run's /map snapshots (record_maps.py,
RUN/maps/*.json) through onboard-autonomy's arena_grid exactly as the radio
node does, with and without the sticky-wall memory (arena_grid.EdgeMemory).

    python sim/tools/eval_arena_walls.py RUN_DIR [RUN_DIR ...] [--png OUT.png]

Per run and variant: true walls shown as WALL in the final grid (of the 231
annex5 walls, and of those the grid ever showed), walls lost (WALL earlier,
not at the end), false walls (WALL where the maze has none).

Variants: raw (the map alone, +-0.15 m band), shifted (+ a wall line up to
SHIFTED_BAND_M off the grid line, off on the drone), sticky (+ EdgeMemory:
what the radio node and the mission run), sticky+shifted. For fly-through the drone's TRUE track (RUN/
run.csv, Gazebo) is turned into the map frame through the final grid; the
real drone feeds its SLAM pose.

The arena grid's frame is matched to the world by the take-off cell (grid
(0, 0) = the cell of the start point) and the 90-degree turn that puts the
most raw WALL edges on true walls (Cartographer's map frame can start turned).
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "onboard-autonomy", "nidar_autonomy"))

from nidar_autonomy import arena_grid as ag  # noqa: E402
import make_annex5_world as m5  # noqa: E402

VARIANTS = ("raw", "shifted", "sticky", "sticky+shifted")


def truth_edges(path=os.path.join(HERE, "..", "worlds", "annex5_maze.json")):
    """World keys (orient, round(2 x), round(2 y)) of the true walls and of
    every edge of the arena grid."""
    maze = m5.load(path)
    ox, oyn = m5.origin(maze)
    c = maze["cell_m"]
    walls = {("v", round(2 * (ox + i * c)), round(2 * (oyn - (r + 0.5) * c))) for i, r in maze["v_edges"]}
    walls |= {("h", round(2 * (ox + (i + 0.5) * c)), round(2 * (oyn - r * c))) for i, r in maze["h_edges"]}
    arena = {("v", round(2 * (ox + i * c)), round(2 * (oyn - (r + 0.5) * c)))
             for i in range(maze["cols"] + 1) for r in range(maze["rows"])}
    arena |= {("h", round(2 * (ox + (i + 0.5) * c)), round(2 * (oyn - r * c)))
              for i in range(maze["cols"]) for r in range(maze["rows"] + 1)}
    return walls, arena


def _rot(k, a, b):
    for _ in range(k % 4):
        a, b = -b, a
    return a, b


def grid_edges(grid):
    """{(orient, mid_col, mid_row): state}, midpoints entry-relative in
    cells, the entry cell's centre at (0.5, 0.5)."""
    out = {}
    for r in range(grid.rows):
        for k in range(grid.cols + 1):
            out[("v", grid.col0 + k, grid.row0 + r + 0.5)] = grid.v_edges[r][k]
    for k in range(grid.rows + 1):
        for c in range(grid.cols):
            out[("h", grid.col0 + c + 0.5, grid.row0 + k)] = grid.h_edges[k][c]
    return out


def to_world(edges, k, x0=0.0, y0=0.0):
    out = {}
    for (o, a, b), s in edges.items():
        x, y = _rot(k, a - 0.5, b - 0.5)
        if k % 2:
            o = "h" if o == "v" else "v"
        out[(o, round(2 * (x + x0)), round(2 * (y + y0)))] = s
    return out


def load_maps(run):
    maps = []
    for p in sorted(glob.glob(os.path.join(run, "maps", "*.json"))):
        g = json.load(open(p))
        i = g["info"]
        m = ag.OccupancyMap(g["data"], i["width"], i["height"], i["resolution"],
                            i["origin"]["position"]["x"], i["origin"]["position"]["y"])
        maps.append((g["stamp"], m))
    return maps


def replay(maps, variant, track=None):
    """Grids after each snapshot. track(stamp_from, stamp_to, alignment, grid)
    -> map-frame poses flown in between (sticky variants)."""
    saved = ag.SHIFTED_WALL_MIN
    ag.SHIFTED_WALL_MIN = 6 if "shifted" in variant else ag.EDGE_SAMPLES + 1
    try:
        mem = ag.EdgeMemory() if variant.startswith("sticky") else None
        al, grids, prev_t, prev_grid = None, [], None, None
        for t, m in maps:
            a = ag.estimate_alignment(m, near=al)
            if a is None:
                continue
            al = a
            if mem is not None and track is not None and prev_grid is not None:
                for x, y in track(prev_t, t, al, prev_grid):
                    mem.add_pose(x, y)
            g = ag.build_grid(m, al, memory=mem)
            if g is not None:
                grids.append((t, g))
                prev_t, prev_grid = t, g
        return grids
    finally:
        ag.SHIFTED_WALL_MIN = saved


def fit_turn(grid, walls, x0, y0):
    edges = grid_edges(grid)
    return max(range(4), key=lambda k: sum(
        1 for e, s in to_world(edges, k, x0, y0).items() if s == ag.WALL and e in walls))


def true_track(run, k, x0, y0):
    rows = list(csv.DictReader(open(os.path.join(run, "run.csv"))))
    pts = [(float(r["t"]), float(r["x"]), float(r["y"])) for r in rows]

    def track(t0, t1, al, grid):
        out = []
        last = None
        for t, x, y in pts:
            if t0 < t <= t1 and (last is None or t - last >= 0.2):  # 5 Hz, as the node
                last = t
                # world -> entry-relative cells -> arena (u, v) -> map
                a, b = _rot(-k, x - x0, y - y0)
                u = a + 0.5 + grid.entry_u + al.offset_u
                v = b + 0.5 + grid.entry_v + al.offset_v
                out.append(al.to_map(u, v))
        return out

    return track


def score(grids, walls, arena, k, x0, y0):
    final = to_world(grid_edges(grids[-1][1]), k, x0, y0)
    shown = {e for e, s in final.items() if s == ag.WALL}
    ever = set()
    for _, g in grids:
        ever |= {e for e, s in to_world(grid_edges(g), k, x0, y0).items() if s == ag.WALL}
    return {
        "true_walls": len(walls),
        "final_true": len(shown & walls),
        "ever_true": len(ever & walls),
        "lost": len((ever & walls) - shown),
        "false_final": len(shown - walls),
        "false_in_arena": len((shown - walls) & arena),
        "open_true_final": sum(1 for e, s in final.items() if s == ag.OPEN and e in arena and e not in walls),
        "open_wrong_final": sum(1 for e, s in final.items() if s == ag.OPEN and e in walls),
    }, final


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("runs", nargs="+")
    p.add_argument("--png", help="before/after picture of the runs (raw vs sticky, what the drone runs)")
    p.add_argument("--json", help="write the numbers here")
    args = p.parse_args(argv)
    walls, arena = truth_edges()
    x0 = y0 = 0.0  # the start point is the entry cell's centre (make_annex5_world)
    results, finals = {}, {}
    for run in args.runs:
        name = os.path.basename(run.rstrip("/\\"))
        maps = load_maps(run)
        raw = replay(maps, "raw")
        k = fit_turn(raw[-1][1], walls, x0, y0)
        track = true_track(run, k, x0, y0) if os.path.exists(os.path.join(run, "run.csv")) else None
        results[name] = {}
        for var in VARIANTS:
            grids = raw if var == "raw" else replay(maps, var, track)
            s, final = score(grids, walls, arena, k, x0, y0)
            results[name][var] = s
            finals[(name, var)] = final
            print(f"{name} {var:15s} true walls shown {s['final_true']:3d}/{s['true_walls']} "
                  f"({100 * s['final_true'] / s['true_walls']:.1f}%), ever shown {s['ever_true']}, "
                  f"lost {s['lost']:2d}, false {s['false_final']} (in arena {s['false_in_arena']}), "
                  f"open ok {s['open_true_final']}, open on a wall {s['open_wrong_final']}", flush=True)
    if args.json:
        json.dump(results, open(args.json, "w"), indent=1)
    if args.png:
        draw(args.png, finals, results, walls)


def draw(out, finals, results, walls):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = list(results)
    fig, axes = plt.subplots(len(names), 2, figsize=(10, 5 * len(names)), dpi=100, squeeze=False)
    for i, name in enumerate(names):
        for j, var in enumerate(("raw", "sticky")):
            ax = axes[i][j]
            final = finals[(name, var)]
            for (o, a, b) in walls:
                x, y = a / 2, b / 2
                seg = ((x, x), (y - 0.5, y + 0.5)) if o == "v" else ((x - 0.5, x + 0.5), (y, y))
                ax.plot(*seg, color="#e8c3d3", lw=5, solid_capstyle="butt", zorder=1)
            for (o, a, b), s in final.items():
                if s != ag.WALL:
                    continue
                x, y = a / 2, b / 2
                seg = ((x, x), (y - 0.5, y + 0.5)) if o == "v" else ((x - 0.5, x + 0.5), (y, y))
                ax.plot(*seg, color="#222222" if (o, a, b) in walls else "#e03030", lw=1.8, zorder=2)
            missing = [e for e in walls if final.get(e) != ag.WALL]
            for (o, a, b) in missing:
                x, y = a / 2, b / 2
                seg = ((x, x), (y - 0.5, y + 0.5)) if o == "v" else ((x - 0.5, x + 0.5), (y, y))
                ax.plot(*seg, color="#3a86ff", lw=1.2, ls=(0, (2, 2)), zorder=2)
            s = results[name][var]
            ax.set_title(f"{name} {var}: {s['final_true']}/{s['true_walls']} walls, "
                         f"lost {s['lost']}, false {s['false_final']}", fontsize=9)
            ax.set_aspect("equal")
            ax.set_xlim(-1.5, 15.5)
            ax.set_ylim(-0.5, 16.5)
            ax.set_xticks([])
            ax.set_yticks([])
    fig.suptitle("Final 1 m arena grid vs annex5 truth.  pink = true wall, black = grid WALL on a true wall, "
                 "red = false WALL, blue dashed = true wall not shown", fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.985))
    fig.savefig(out, bbox_inches="tight")
    print("wrote", out)


if __name__ == "__main__":
    main()
