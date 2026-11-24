#!/usr/bin/env python3
"""Builds sim/worlds/nidar_annex5.sdf -- the NIDAR 2026-27 Rulebook Ver 2.2
Annexure 5 reference arena for AirMouse -- from sim/worlds/annex5_maze.json
(walls transcribed from the rulebook's top view, p.48).

The rulebook says the real arena layout is NOT disclosed and "may vary in
dimensions and shape"; this world is for practising on the reference layout,
not for hard-coding it.

Coordinates (same convention as nidar_sim.sdf / make_sim_world.py: ENU, the
drone spawns at the world origin facing +y into the maze):
  - the entry is the gap in the south wall of the bottom-left cell;
  - the origin is the middle of that gap, ENTRY_OUTSIDE_M south of the wall
    line, i.e. on the 2 ft x 2 ft launch area just outside the arena;
  - the arena spans x = -0.5 .. 14.5 m, y = 0.5 .. 15.5 m.

Survivors (S1..S6): their positions stay in the JSON, but by default the
world has NO survivor models -- the 0.2 m orange cylinders were solid
obstacles inside the 2 m rooms and the drone hit S1 (Gazebo run
20261124_073845-annex5: centre 0.50 m from S1's axis, then crash disarm).
Pass --survivors to add them back (to be replaced later by human/dummy-sized
obstacles once flight is clean).

    python3 sim/tools/make_annex5_world.py               # write the SDF
    python3 sim/tools/make_annex5_world.py --png out.png # also draw a check image (needs Pillow)
"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "worlds", "annex5_maze.json")
OUT = os.path.join(HERE, "..", "worlds", "nidar_annex5.sdf")
WORLD_TEMPLATE = os.path.join(HERE, "..", "worlds", "nidar_sim.sdf")  # header (physics, light, ground) reused

WALL_THICKNESS = 0.08   # same panels as nidar_sim.sdf
WALL_HEIGHT = 2.5
ENTRY_OUTSIDE_M = 0.5   # drone starts this far outside the entry gap (on the launch area)
SURVIVOR_RADIUS = 0.2
SURVIVOR_HEIGHT = 1.7


def load(path: str = DATA) -> dict:
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)


def origin(maze: dict) -> tuple:
    """World position of grid point (col 0, north line 0), so that the middle of
    the entry gap sits at x = 0 and the south wall line at y = ENTRY_OUTSIDE_M."""
    c = maze["cell_m"]
    e = maze["entry"]
    ox = -(e["col"] + 0.5) * c
    oy_south = ENTRY_OUTSIDE_M                     # y of the south grid line (row index = rows)
    return ox, oy_south + maze["rows"] * c         # y of the north grid line


def to_world(maze: dict, col: float, row: float) -> tuple:
    """Grid coordinates (col east, row south, both in cells) -> world (x, y) metres."""
    ox, oy_north = origin(maze)
    c = maze["cell_m"]
    return ox + col * c, oy_north - row * c


def merge_runs(edges, vertical: bool):
    """Collinear adjacent edges -> (line, start, end) runs, fewer SDF boxes."""
    runs = []
    for line, idx in sorted(((e[0], e[1]) if vertical else (e[1], e[0]) for e in edges)):
        if runs and runs[-1][0] == line and runs[-1][2] == idx:
            runs[-1][2] = idx + 1
        else:
            runs.append([line, idx, idx + 1])
    return runs


def wall_boxes(maze: dict):
    """(x, y, size_x, size_y) for every merged wall panel."""
    c = maze["cell_m"]
    boxes = []
    for i, r0, r1 in merge_runs(maze["v_edges"], vertical=True):
        x, y_top = to_world(maze, i, r0)
        _, y_bot = to_world(maze, i, r1)
        boxes.append((x, (y_top + y_bot) / 2, WALL_THICKNESS, (r1 - r0) * c))
    for r, i0, i1 in merge_runs(maze["h_edges"], vertical=False):
        x0, y = to_world(maze, i0, r)
        x1, _ = to_world(maze, i1, r)
        boxes.append(((x0 + x1) / 2, y, (i1 - i0) * c, WALL_THICKNESS))
    return boxes


MAT_WALL = """<material>
            <ambient>0.9 0.9 0.87 1</ambient>
            <diffuse>0.9 0.9 0.87 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>"""
MAT_SURVIVOR = """<material>
            <ambient>0.95 0.45 0.1 1</ambient>
            <diffuse>0.95 0.45 0.1 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>"""


def build_sdf(maze: dict, survivors: bool = False) -> str:
    tmpl = open(WORLD_TEMPLATE, encoding="utf-8").read()
    head = tmpl[tmpl.index("<sdf"):tmpl.index('<model name="maze">')]
    head = head.replace('<world name="nidar_sim">', '<world name="nidar_annex5">', 1)
    parts = []
    for k, (x, y, sx, sy) in enumerate(wall_boxes(maze)):
        geo = f"<geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>"
        pose = f"<pose>{x:.3f} {y:.3f} {WALL_HEIGHT / 2:.3f} 0 0 0</pose>"
        parts.append(f'        <collision name="c{k}">\n          {pose}\n          {geo}\n        </collision>\n'
                     f'        <visual name="v{k}">\n          {pose}\n          {geo}\n          {MAT_WALL}\n        </visual>\n')
    models = ['    <model name="maze">\n      <static>true</static>\n      <link name="walls">\n'
              + "".join(parts) + '      </link>\n      <pose>0 0 0 0 0 0</pose>\n    </model>\n']
    if survivors:
        for name, (col, row) in sorted(maze["survivors"].items()):
            x, y = to_world(maze, col, row)
            geo = f"<geometry><cylinder><radius>{SURVIVOR_RADIUS}</radius><length>{SURVIVOR_HEIGHT}</length></cylinder></geometry>"
            models.append(
                f'    <model name="survivor_{name}">\n      <static>true</static>\n'
                f'      <pose>{x:.3f} {y:.3f} {SURVIVOR_HEIGHT / 2:.3f} 0 0 0</pose>\n      <link name="body">\n'
                f'        <collision name="c">\n          {geo}\n        </collision>\n'
                f'        <visual name="v">\n          {geo}\n          {MAT_SURVIVOR}\n        </visual>\n'
                '      </link>\n    </model>\n')
    note = ("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<!-- NIDAR 2026-27 Rulebook Ver 2.2, Annexure 5: AirMouse reference arena (15 m x 15 m, 1 m grid,\n"
            "     six 2 m x 2 m rooms S1-S6 with survivors, one entry/exit in the south wall of the SW cell).\n"
            "     GENERATED by sim/tools/make_annex5_world.py from sim/worlds/annex5_maze.json; edit those, not this.\n"
            "     The drone spawns at (0, 0) on the launch area 0.5 m outside the entry, facing +y into the maze.\n"
            "     The rulebook says the real layout is undisclosed and may vary. -->\n")
    return note + head + "".join(models) + "  </world>\n</sdf>\n"


def draw_png(maze: dict, path: str, px: int = 40) -> None:
    """Top view with north up, like the rulebook figure (walls black, rooms green, survivors red)."""
    from PIL import Image, ImageDraw
    n = maze["cols"]
    pad = px
    img = Image.new("RGB", (n * px + 2 * pad, maze["rows"] * px + 2 * pad), "white")
    d = ImageDraw.Draw(img)
    for name, (col, row) in maze["rooms"].items():
        d.rectangle([pad + col * px, pad + row * px, pad + (col + 2) * px, pad + (row + 2) * px], fill=(214, 237, 212))
    for i, r in maze["v_edges"]:
        d.line([pad + i * px, pad + r * px, pad + i * px, pad + (r + 1) * px], fill="black", width=4)
    for i, r in maze["h_edges"]:
        d.line([pad + i * px, pad + r * px, pad + (i + 1) * px, pad + r * px], fill="black", width=4)
    for name, (col, row) in maze["survivors"].items():
        x, y = pad + col * px, pad + row * px
        d.ellipse([x - 6, y - 6, x + 6, y + 6], fill=(200, 40, 40))
        d.text((x + 8, y - 6), name, fill=(200, 40, 40))
    e = maze["entry"]
    d.rectangle([pad + e["col"] * px + 8, pad + (e["row"] + 1) * px + 6,
                 pad + (e["col"] + 1) * px - 8, pad + (e["row"] + 1) * px + px - 10], outline=(60, 160, 60), width=3)
    img.save(path)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("-o", "--out", default=OUT)
    ap.add_argument("--png", help="also draw a top-view check image here")
    ap.add_argument("--survivors", action="store_true", help="add the S1-S6 cylinders (solid obstacles)")
    args = ap.parse_args()
    maze = load()
    with open(args.out, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(build_sdf(maze, survivors=args.survivors))
    print("world:", os.path.abspath(args.out), f"({len(wall_boxes(maze))} wall panels)")
    if args.png:
        draw_png(maze, args.png)
        print("check image:", args.png)


if __name__ == "__main__":
    main()
