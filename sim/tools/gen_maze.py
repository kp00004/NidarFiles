#!/usr/bin/env python3
"""Random AirMouse arenas in the Annexure 5 JSON format (sim/worlds/annex5_maze.json),
for testing how the Main Mission's explore / return logic copes with layouts
other than the one reference arena. The rulebook says the real layout is
undisclosed and "may vary in dimensions and shape".

Every arena (seeded, so a seed always gives the same layout):
  - cols x rows cells of 1 m (15x15 by default; any size >= 6x6);
  - a dense maze: every cell is a 1 m corridor cell, built as a random
    spanning tree (depth-first = long winding corridors, Prim / Kruskal =
    many short dead ends), then a few extra openings for loops;
  - six 2 x 2 m rooms (no inner walls), each with exactly ONE 1 m doorway
    (rooms only as layout; nothing survivor-related is generated);
  - optionally a walled-off rectangular cut-out in one corner (an L-shaped
    arena; never the entry corner);
  - a single entry/exit gap in the south wall of the SW or SE corner cell
    (the launch area is just outside it, as in Annexure 5; any corner/side
    is the same up to rotating or mirroring the arena);
  - every non-blocked cell reachable from the entry.

Grid convention (same as annex5_maze.json): col 0..cols-1 west -> east, row
0..rows-1 north -> south. v_edges [i, r]: wall on vertical line i (0..cols)
beside row r. h_edges [i, r]: wall on horizontal line r (0..rows) beside col i.
Extra keys: "blocked" (cells of the cut-out), "seed", "algo", "doors".

    python3 sim/tools/gen_maze.py 7                    # print seed 7 as ASCII
    python3 sim/tools/gen_maze.py 7 --json m.json      # write the JSON
    python3 sim/tools/gen_maze.py 7 --sdf m.sdf        # Gazebo world (make_annex5_world format;
                                                       # world name stays nidar_annex5 so start_sim's
                                                       # annex5 topics work if dropped in its place)
"""
from __future__ import annotations

import argparse
import json
import os
import random
import sys
from typing import Dict, List, Optional, Set, Tuple

Cell = Tuple[int, int]  # (col, row)

ALGOS = ("dfs", "prim", "kruskal")


def _neighbours(c: Cell, cols: int, rows: int):
    x, y = c
    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        n = (x + d[0], y + d[1])
        if 0 <= n[0] < cols and 0 <= n[1] < rows:
            yield n


def _edge(a: Cell, b: Cell) -> Tuple[Cell, Cell]:
    return (a, b) if a < b else (b, a)


def _connected(cells: Set[Cell], cols: int, rows: int) -> bool:
    if not cells:
        return False
    start = next(iter(cells))
    seen, todo = {start}, [start]
    while todo:
        c = todo.pop()
        for n in _neighbours(c, cols, rows):
            if n in cells and n not in seen:
                seen.add(n)
                todo.append(n)
    return len(seen) == len(cells)


def _place_rooms(rng: random.Random, cols: int, rows: int, n_rooms: int, forbidden: Set[Cell],
                 tries: int = 400) -> Optional[List[Cell]]:
    """Top-left cells of n_rooms 2x2 rooms, not overlapping each other or
    `forbidden`. First try with a 1-cell gap between rooms, then touching."""
    for gap in (1, 0):
        for _ in range(tries):
            rooms: List[Cell] = []
            taken: Set[Cell] = set()
            for _k in range(n_rooms):
                for _t in range(60):
                    c, r = rng.randrange(0, cols - 1), rng.randrange(0, rows - 1)
                    cells = {(c + dx, r + dy) for dx in (0, 1) for dy in (0, 1)}
                    halo = {(c + dx, r + dy) for dx in range(-gap, 2 + gap) for dy in range(-gap, 2 + gap)}
                    if cells & forbidden or halo & taken:
                        continue
                    rooms.append((c, r))
                    taken |= cells
                    break
                else:
                    break
            if len(rooms) == n_rooms:
                return rooms
    return None


def _spanning_tree(rng: random.Random, cells: Set[Cell], cols: int, rows: int, algo: str) -> Set[Tuple[Cell, Cell]]:
    """Open edges of a random spanning tree over `cells` (4-connected)."""
    open_edges: Set[Tuple[Cell, Cell]] = set()
    order = sorted(cells)
    if algo == "dfs":
        start = rng.choice(order)
        seen, stack = {start}, [start]
        while stack:
            c = stack[-1]
            nxt = [n for n in _neighbours(c, cols, rows) if n in cells and n not in seen]
            if not nxt:
                stack.pop()
                continue
            n = rng.choice(nxt)
            open_edges.add(_edge(c, n))
            seen.add(n)
            stack.append(n)
    elif algo == "prim":
        start = rng.choice(order)
        seen = {start}
        front = [(start, n) for n in _neighbours(start, cols, rows) if n in cells]
        while front:
            a, b = front.pop(rng.randrange(len(front)))
            if b in seen:
                continue
            seen.add(b)
            open_edges.add(_edge(a, b))
            front += [(b, n) for n in _neighbours(b, cols, rows) if n in cells and n not in seen]
    elif algo == "kruskal":
        parent = {c: c for c in cells}

        def find(c):
            while parent[c] != c:
                parent[c] = parent[parent[c]]
                c = parent[c]
            return c

        edges = sorted({_edge(c, n) for c in order for n in _neighbours(c, cols, rows) if n in cells})
        rng.shuffle(edges)
        for a, b in edges:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb
                open_edges.add((a, b))
    else:
        raise ValueError(f"unknown algo {algo}")
    return open_edges


def generate(seed: int, cols: int = 15, rows: int = 15, n_rooms: int = 6, algo: Optional[str] = None,
             loop_frac: Optional[float] = None, cutout: Optional[bool] = None) -> dict:
    """One random arena (see the module docstring)."""
    if cols < 6 or rows < 6:
        raise ValueError("arena must be at least 6 x 6 cells")
    rng = random.Random(seed)
    algo = algo or rng.choice(ALGOS)
    loop_frac = rng.uniform(0.03, 0.15) if loop_frac is None else loop_frac
    entry_col = rng.choice((0, cols - 1))
    entry: Cell = (entry_col, rows - 1)
    want_cutout = (rng.random() < 0.25) if cutout is None else cutout

    for _attempt in range(200):
        blocked: Set[Cell] = set()
        if want_cutout:
            bw, bh = rng.randint(2, max(2, cols // 4)), rng.randint(2, max(2, rows // 4))
            corners = [(0, 0), (cols - bw, 0), (0 if entry_col == cols - 1 else cols - bw, rows - bh)]
            bx, by = rng.choice(corners)
            blocked = {(bx + dx, by + dy) for dx in range(bw) for dy in range(bh)}
            if entry in blocked:
                continue
        # keep the entry cell and the cell in front of it corridor cells
        forbidden = blocked | {entry, (entry_col, rows - 2)}
        rooms = _place_rooms(rng, cols, rows, n_rooms, forbidden)
        if rooms is None:
            continue
        room_cells = {(c + dx, r + dy) for c, r in rooms for dx in (0, 1) for dy in (0, 1)}
        corridor = {(c, r) for c in range(cols) for r in range(rows)} - blocked - room_cells
        if not _connected(corridor, cols, rows):
            continue
        # every room needs a corridor cell next to it for its door
        doors: Dict[str, Tuple[Cell, Cell]] = {}
        ok = True
        for k, (c, r) in enumerate(rooms):
            cand = sorted(_edge(a, n) for a in ((c, r), (c + 1, r), (c, r + 1), (c + 1, r + 1))
                          for n in _neighbours(a, cols, rows) if n in corridor)
            if not cand:
                ok = False
                break
            doors[f"S{k + 1}"] = rng.choice(cand)
        if ok:
            break
    else:
        raise RuntimeError(f"could not lay out a {cols}x{rows} arena for seed {seed}")

    open_edges = _spanning_tree(rng, corridor, cols, rows, algo)
    # loops: open some of the remaining corridor-corridor walls
    walls_left = sorted({_edge(c, n) for c in corridor for n in _neighbours(c, cols, rows)
                         if n in corridor} - open_edges)
    for e in walls_left:
        if rng.random() < loop_frac:
            open_edges.add(e)
    # room interiors and their single doors
    for c, r in rooms:
        cells = [(c, r), (c + 1, r), (c, r + 1), (c + 1, r + 1)]
        for a in cells:
            for b in cells:
                if a < b and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1:
                    open_edges.add((a, b))
    open_edges |= set(doors.values())
    # the cut-out: one empty walled block (no inner walls)
    for a in blocked:
        for n in _neighbours(a, cols, rows):
            if n in blocked:
                open_edges.add(_edge(a, n))

    v_edges, h_edges = [], []
    for r in range(rows):
        for i in range(cols + 1):
            if i == 0 or i == cols or _edge((i - 1, r), (i, r)) not in open_edges:
                v_edges.append([i, r])
    for r in range(rows + 1):
        for i in range(cols):
            if r == rows and i == entry_col:
                continue  # the entry gap
            if r == 0 or r == rows or _edge((i, r - 1), (i, r)) not in open_edges:
                h_edges.append([i, r])
    return {
        "_doc": f"gen_maze.py seed {seed}: random {cols}x{rows} AirMouse arena (annex5_maze.json format)",
        "seed": seed, "algo": algo, "loop_frac": round(loop_frac, 3),
        "cell_m": 1.0, "cols": cols, "rows": rows,
        "entry": {"col": entry_col, "row": rows - 1, "side": "S"},
        "v_edges": v_edges, "h_edges": h_edges,
        "rooms": {f"S{k + 1}": [c, r] for k, (c, r) in enumerate(rooms)},
        "doors": {k: [list(a), list(b)] for k, (a, b) in doors.items()},
        "blocked": sorted([list(b) for b in blocked]),
    }


# ----------------------------------------------------------------------- queries


def open_between(maze: dict, a: Cell, b: Cell) -> bool:
    """True if there is no wall between 4-adjacent cells a and b."""
    V = maze.setdefault("_V", {tuple(e) for e in maze["v_edges"]})
    H = maze.setdefault("_H", {tuple(e) for e in maze["h_edges"]})
    (ac, ar), (bc, br) = a, b
    if ar == br:
        return (max(ac, bc), ar) not in V
    return (ac, max(ar, br)) not in H


def reachable_cells(maze: dict) -> Set[Cell]:
    cols, rows = maze["cols"], maze["rows"]
    start = (maze["entry"]["col"], maze["entry"]["row"])
    seen, todo = {start}, [start]
    while todo:
        c = todo.pop()
        for n in _neighbours(c, cols, rows):
            if n not in seen and open_between(maze, c, n):
                seen.add(n)
                todo.append(n)
    return seen


def room_doors(maze: dict, name: str) -> List[Tuple[Cell, Cell]]:
    """Openings from room `name` to cells outside it."""
    c, r = maze["rooms"][name]
    inside = {(c + dx, r + dy) for dx in (0, 1) for dy in (0, 1)}
    out = []
    for a in inside:
        for n in _neighbours(a, maze["cols"], maze["rows"]):
            if n not in inside and open_between(maze, a, n):
                out.append((a, n))
    return out


def dead_ends(maze: dict) -> int:
    """Corridor cells with a single opening (rooms and the cut-out excluded)."""
    room = {(c + dx, r + dy) for c, r in maze["rooms"].values() for dx in (0, 1) for dy in (0, 1)}
    blocked = {tuple(b) for b in maze.get("blocked", [])}
    n = 0
    for c in range(maze["cols"]):
        for r in range(maze["rows"]):
            if (c, r) in room or (c, r) in blocked:
                continue
            k = sum(open_between(maze, (c, r), x) for x in _neighbours((c, r), maze["cols"], maze["rows"]))
            n += k == 1
    return n


def ascii(maze: dict) -> str:
    cols, rows = maze["cols"], maze["rows"]
    V = {tuple(e) for e in maze["v_edges"]}
    H = {tuple(e) for e in maze["h_edges"]}
    room = {(c + dx, r + dy) for c, r in maze["rooms"].values() for dx in (0, 1) for dy in (0, 1)}
    blocked = {tuple(b) for b in maze.get("blocked", [])}
    lines = []
    for r in range(rows + 1):
        lines.append("+" + "+".join("--" if (i, r) in H else "  " for i in range(cols)) + "+")
        if r == rows:
            break
        row = ""
        for i in range(cols + 1):
            row += "|" if (i, r) in V else " "
            if i < cols:
                row += "##" if (i, r) in blocked else ("RR" if (i, r) in room else "  ")
        lines.append(row)
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("seed", type=int)
    ap.add_argument("--cols", type=int, default=15)
    ap.add_argument("--rows", type=int, default=15)
    ap.add_argument("--algo", choices=ALGOS)
    ap.add_argument("--json", help="write the arena JSON here")
    ap.add_argument("--sdf", help="write a Gazebo world here (make_annex5_world.build_sdf)")
    args = ap.parse_args()
    maze = generate(args.seed, args.cols, args.rows, algo=args.algo)
    print(ascii(maze))
    print(f"seed {maze['seed']} {maze['cols']}x{maze['rows']} algo={maze['algo']} loops={maze['loop_frac']} "
          f"dead_ends={dead_ends(maze)} blocked={len(maze['blocked'])}")
    clean = {k: v for k, v in maze.items() if not k.startswith("_V") and not k.startswith("_H")}
    if args.json:
        with open(args.json, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(clean, fh, indent=1)
    if args.sdf:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import make_annex5_world as m
        with open(args.sdf, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(m.build_sdf(clean).replace("Annexure 5: AirMouse reference arena",
                                                f"gen_maze.py seed {args.seed}: random AirMouse arena", 1))


if __name__ == "__main__":
    main()
