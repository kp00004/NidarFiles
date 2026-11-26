#!/usr/bin/env python3
"""Records and scores a Main Mission (Sim) flight against the maze it flew.

Ground truth comes from Gazebo itself (the drone's real pose, not the EKF or
SLAM estimate), so the score says what the drone actually did:

  visited      1 m cells of the arena the drone's centre passed through (airborne)
  seen (~)     cells with a clear line of sight within --sight m of the flight
               path (a rough stand-in for what the LiDAR could map)
  clearance    the closest the drone's centre came to a wall face, and where
  returned     whether it ended within 0.5 m (horizontal) of where it took off
  flight time  first lift-off to the last time it was airborne; max height

Record during a run (in WSL, while the sim is up; Ctrl+C or --duration ends it,
--auto-stop ends it 5 s after the drone is back on the ground):

    python3 sim/tools/score_run.py --record run.csv --maze annex5 --auto-stop

Score a saved run again later (any machine, no Gazebo needed):

    python3 sim/tools/score_run.py --csv run.csv --maze annex5

--maze annex5 reads sim/worlds/annex5_maze.json (the rulebook reference arena);
--maze nidar_sim reads the wall boxes of sim/worlds/nidar_sim.sdf. A JSON with
the numbers is written next to the CSV (run.score.json).
"""
import argparse
import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(HERE, "..", "worlds")
sys.path.insert(0, HERE)

DRONE = "nidar_drone"                       # entity name (make_sim_world.py)
WORLD = "nidar_main_mission"                # world name (make_sim_world.py)
TOPIC = f"/world/{WORLD}/dynamic_pose/info"
WALL_THICKNESS = 0.08                       # both worlds use 8 cm panels
AIRBORNE_M = 0.3                            # higher than this above the start height = flying
RETURN_TOL_M = 0.5


# ---------------------------------------------------------------- walls / grid
class Maze:
    """Wall segments (world metres, wall centre lines) plus a 1 m cell grid."""

    def __init__(self, name, segments, ox, oy_north, cols, rows, cell=1.0):
        self.name = name
        self.segments = segments            # [(x0, y0, x1, y1)]
        self.ox, self.oy_north = ox, oy_north
        self.cols, self.rows, self.cell = cols, rows, cell

    def cell_of(self, x, y):
        col = math.floor((x - self.ox) / self.cell)
        row = math.floor((self.oy_north - y) / self.cell)
        if 0 <= col < self.cols and 0 <= row < self.rows:
            return col, row
        return None

    def cell_centre(self, col, row):
        return self.ox + (col + 0.5) * self.cell, self.oy_north - (row + 0.5) * self.cell


def load_annex5(path=os.path.join(WORLDS, "annex5_maze.json")) -> Maze:
    import make_annex5_world as m5
    maze = m5.load(path)
    ox, oy_north = m5.origin(maze)
    c = maze["cell_m"]
    segs = []
    for i, r in maze["v_edges"]:            # vertical line i, beside row r
        x = ox + i * c
        segs.append((x, oy_north - r * c, x, oy_north - (r + 1) * c))
    for i, r in maze["h_edges"]:            # horizontal line r, beside col i
        y = oy_north - r * c
        segs.append((ox + i * c, y, ox + (i + 1) * c, y))
    return Maze("annex5", segs, ox, oy_north, maze["cols"], maze["rows"], c)


def load_sdf_walls(path=os.path.join(WORLDS, "nidar_sim.sdf"), name="nidar_sim") -> Maze:
    """Each box collision -> a segment along its long horizontal side."""
    root = ET.parse(path).getroot()
    segs = []
    for coll in root.iter("collision"):
        box = coll.find("./geometry/box/size")
        pose = coll.find("pose")
        if box is None or pose is None:
            continue
        sx, sy, _ = (float(v) for v in box.text.split())
        px, py, _, _, _, yaw = (float(v) for v in pose.text.split())
        half = max(sx, sy) / 2
        ang = yaw if sx >= sy else yaw + math.pi / 2
        dx, dy = half * math.cos(ang), half * math.sin(ang)
        segs.append((px - dx, py - dy, px + dx, py + dy))
    if not segs:
        raise SystemExit(f"no wall boxes found in {path}")
    xs = [v for s in segs for v in (s[0], s[2])]
    ys = [v for s in segs for v in (s[1], s[3])]
    ox, oy_north = math.floor(min(xs)), math.ceil(max(ys))
    cols, rows = math.ceil(max(xs)) - ox, oy_north - math.floor(min(ys))
    return Maze(name, segs, ox, oy_north, int(cols), int(rows))


def load_maze(name: str) -> Maze:
    if name == "annex5":
        return load_annex5()
    if name == "nidar_sim":
        return load_sdf_walls()
    if name.endswith(".json"):
        return load_annex5(name)
    return load_sdf_walls(name, os.path.basename(name))


def point_seg_dist(px, py, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def _ccw(ax, ay, bx, by, cx, cy):
    return (cy - ay) * (bx - ax) - (by - ay) * (cx - ax)


def segments_cross(a, b):
    """Proper or touching intersection of two segments."""
    (x1, y1, x2, y2), (x3, y3, x4, y4) = a, b
    d1 = _ccw(x3, y3, x4, y4, x1, y1)
    d2 = _ccw(x3, y3, x4, y4, x2, y2)
    d3 = _ccw(x1, y1, x2, y2, x3, y3)
    d4 = _ccw(x1, y1, x2, y2, x4, y4)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 and d2 and d3 and d4:
        return True
    eps = 1e-9
    for d, (px, py), (qx0, qy0, qx1, qy1) in (
        (d1, (x1, y1), (x3, y3, x4, y4)), (d2, (x2, y2), (x3, y3, x4, y4)),
        (d3, (x3, y3), (x1, y1, x2, y2)), (d4, (x4, y4), (x1, y1, x2, y2)),
    ):
        if abs(d) < eps and min(qx0, qx1) - eps <= px <= max(qx0, qx1) + eps \
                and min(qy0, qy1) - eps <= py <= max(qy0, qy1) + eps:
            return True
    return False


# ---------------------------------------------------------------- scoring
def score(rows, maze: Maze, sight_m=3.0):
    """rows: [(t, x, y, z)] in world metres / sim seconds."""
    if not rows:
        raise SystemExit("no pose samples")
    t0, x0, y0, z0 = rows[0]
    air = [r for r in rows if r[3] - z0 > AIRBORNE_M]
    out = {
        "maze": maze.name,
        "samples": len(rows),
        "start": [round(x0, 3), round(y0, 3)],
        "cells_total": maze.cols * maze.rows,
    }
    if not air:
        out.update(flew=False, visited_cells=0, seen_cells=0)
        return out
    t_up, t_down = air[0][0], air[-1][0]

    # clearance: the drone centre to the nearest wall face, over the airborne part
    best = (math.inf, None)
    for t, x, y, z in air:
        for s in maze.segments:
            d = point_seg_dist(x, y, *s) - WALL_THICKNESS / 2
            if d < best[0]:
                best = (d, (t, x, y))

    visited = {c for c in (maze.cell_of(x, y) for _, x, y, _ in air) if c}

    # line of sight: sample the path every 0.5 m, rays to cell centres within sight_m
    pts, last = [], None
    for _, x, y, _ in air:
        if last is None or math.hypot(x - last[0], y - last[1]) >= 0.5:
            pts.append((x, y))
            last = (x, y)
    seen = set(visited)
    centres = {(c, r): maze.cell_centre(c, r) for c in range(maze.cols) for r in range(maze.rows)}
    for px, py in pts:
        near = [s for s in maze.segments
                if min(s[0], s[2]) - sight_m <= px <= max(s[0], s[2]) + sight_m
                and min(s[1], s[3]) - sight_m <= py <= max(s[1], s[3]) + sight_m]
        for cell, (cx, cy) in centres.items():
            if cell in seen or math.hypot(cx - px, cy - py) > sight_m:
                continue
            ray = (px, py, cx, cy)
            if not any(segments_cross(ray, s) for s in near):
                seen.add(cell)

    tl, xl, yl, zl = rows[-1]
    path_len = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(air, air[1:]))
    out.update(
        flew=True,
        flight_time_s=round(t_down - t_up, 1),
        max_height_m=round(max(r[3] for r in air) - z0, 2),
        path_length_m=round(path_len, 1),
        visited_cells=len(visited),
        seen_cells=len(seen),
        visited_pct=round(100 * len(visited) / out["cells_total"], 1),
        seen_pct=round(100 * len(seen) / out["cells_total"], 1),
        min_wall_clearance_m=round(best[0], 3),
        min_clearance_at={"t": round(best[1][0], 1), "x": round(best[1][1], 2), "y": round(best[1][2], 2),
                          "cell": maze.cell_of(best[1][1], best[1][2])},
        end=[round(xl, 3), round(yl, 3)],
        returned=math.hypot(xl - x0, yl - y0) <= RETURN_TOL_M and (zl - z0) <= AIRBORNE_M,
        visited=sorted(visited),
    )
    return out


def summary(s) -> str:
    if not s.get("flew"):
        return f"[{s['maze']}] {s['samples']} samples -- the drone never left the ground (> {AIRBORNE_M} m)."
    cell = s["min_clearance_at"]["cell"]
    return "\n".join([
        f"[{s['maze']}] flight {s['flight_time_s']} s, path {s['path_length_m']} m, max height {s['max_height_m']} m",
        f"  visited   {s['visited_cells']}/{s['cells_total']} cells ({s['visited_pct']}%)",
        f"  seen (~)  {s['seen_cells']}/{s['cells_total']} cells ({s['seen_pct']}%)  [line of sight <= sight range]",
        f"  clearance {s['min_wall_clearance_m']:.2f} m centre-to-wall-face at t={s['min_clearance_at']['t']} s"
        f" ({s['min_clearance_at']['x']}, {s['min_clearance_at']['y']}) cell {cell}",
        f"  returned  {'yes' if s['returned'] else 'NO'} (ended at {s['end']}, started at {s['start']})",
    ])


# ---------------------------------------------------------------- recording
STAMP = re.compile(r"stamp\s*{\s*(?:sec:\s*(\d+))?\s*(?:nsec:\s*(\d+))?", re.S)
FIELD = lambda name: re.compile(rf"\b{name}:\s*(-?[\d.eE+-]+)")


def parse_message(text: str):
    """One `gz topic -e` Pose_V message -> (t, x, y, z, yaw) for the drone, or None.
    Protobuf text omits zero fields, so a missing x/y/z means 0."""
    m = STAMP.search(text)
    if not m:
        return None
    t = int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9
    i = text.find(f'name: "{DRONE}"')
    if i < 0:
        return None
    j = text.find("pose {", i)
    block = text[i: j if j > 0 else len(text)]
    pos = re.search(r"position\s*{([^}]*)}", block)
    ori = re.search(r"orientation\s*{([^}]*)}", block)
    val = lambda src, k: float(FIELD(k).search(src).group(1)) if src and FIELD(k).search(src) else 0.0
    p = pos.group(1) if pos else ""
    o = ori.group(1) if ori else ""
    x, y, z = val(p, "x"), val(p, "y"), val(p, "z")
    qx, qy, qz, qw = val(o, "x"), val(o, "y"), val(o, "z"), (val(o, "w") if "w:" in o else 1.0)
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return t, x, y, z, yaw


def record(path, duration=None, auto_stop=False, hz=10.0, topic=TOPIC):
    proc = subprocess.Popen(["gz", "topic", "-e", "-t", topic], stdout=subprocess.PIPE, text=True, bufsize=1)
    stop = {"now": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
    rows, buf, last_t, flew, landed_since = [], [], None, False, None
    print(f"recording {topic} ({DRONE}) -> {path}  (Ctrl+C to stop)", flush=True)

    def flush_msg():
        nonlocal last_t, flew, landed_since
        r = parse_message("".join(buf))
        buf.clear()
        if not r or (last_t is not None and r[0] - last_t < 1.0 / hz):
            return
        last_t = r[0]
        rows.append(r)
        z0 = rows[0][3]
        if r[3] - z0 > AIRBORNE_M:
            flew, landed_since = True, None
        elif flew and landed_since is None:
            landed_since = r[0]

    try:
        for line in proc.stdout:
            if line.startswith("header {") and buf:
                flush_msg()
            buf.append(line)
            t = rows[-1][0] if rows else 0
            if stop["now"] or (duration and rows and t - rows[0][0] >= duration):
                break
            if auto_stop and landed_since is not None and t - landed_since >= 5.0:
                print("landed for 5 s -- stopping", flush=True)
                break
    finally:
        proc.terminate()
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "x", "y", "z", "yaw"])
        w.writerows([[f"{v:.4f}" for v in r] for r in rows])
    print(f"wrote {len(rows)} samples", flush=True)
    return rows


def read_csv(path):
    with open(path, newline="") as fh:
        return [(float(r["t"]), float(r["x"]), float(r["y"]), float(r["z"])) for r in csv.DictReader(fh)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--record", metavar="CSV", help="record the drone pose from Gazebo, then score it")
    g.add_argument("--csv", metavar="CSV", help="score a recorded run")
    ap.add_argument("--maze", default="annex5", help="annex5 | nidar_sim | a maze .json | a world .sdf")
    ap.add_argument("--duration", type=float, help="stop recording after this many sim seconds")
    ap.add_argument("--auto-stop", action="store_true", help="stop 5 s after the drone lands")
    ap.add_argument("--sight", type=float, default=3.0, help="line-of-sight range for 'seen' cells (m)")
    ap.add_argument("--topic", default=TOPIC)
    a = ap.parse_args(argv)
    maze = load_maze(a.maze)
    if a.record:
        rows = [r[:4] for r in record(a.record, a.duration, a.auto_stop, topic=a.topic)]
        path = a.record
    else:
        rows, path = read_csv(a.csv), a.csv
    s = score(rows, maze, a.sight)
    print(summary(s))
    out = os.path.splitext(path)[0] + ".score.json"
    with open(out, "w") as fh:
        json.dump(s, fh, indent=1)
    print(f"scores: {out}")
    return s


if __name__ == "__main__":
    main()
