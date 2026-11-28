"""Checks on the random arena generator (sim/tools/gen_maze.py).

    python3 -m pytest sim/tools/test_gen_maze.py
"""
import os
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_maze as g  # noqa: E402
import make_annex5_world as m  # noqa: E402

CASES = [(s, c, r) for s in range(1, 25) for c, r in ((15, 15), (12, 15), (15, 12), (10, 10))]


@pytest.mark.parametrize("seed,cols,rows", CASES)
def test_arena_rules_hold(seed, cols, rows):
    maze = g.generate(seed, cols, rows)
    assert (maze["cols"], maze["rows"], maze["cell_m"]) == (cols, rows, 1.0)
    V = {tuple(e) for e in maze["v_edges"]}
    H = {tuple(e) for e in maze["h_edges"]}
    # closed outer boundary except one gap: the south wall of a bottom corner cell
    assert all((0, r) in V and (cols, r) in V for r in range(rows))
    assert all((i, 0) in H for i in range(cols))
    gaps = [i for i in range(cols) if (i, rows) not in H]
    assert gaps == [maze["entry"]["col"]] and gaps[0] in (0, cols - 1)
    # six open 2x2 rooms, each with exactly one doorway, not overlapping
    assert len(maze["rooms"]) == 6
    cells = set()
    for name, (c, r) in maze["rooms"].items():
        inside = {(c + dx, r + dy) for dx in (0, 1) for dy in (0, 1)}
        assert not inside & cells
        cells |= inside
        assert (c + 1, r) not in V and (c + 1, r + 1) not in V and (c, r + 1) not in H and (c + 1, r + 1) not in H
        assert len(g.room_doors(maze, name)) == 1, name
    # everything but the cut-out reachable from the entry
    blocked = {tuple(b) for b in maze["blocked"]}
    assert g.reachable_cells(maze) == {(c, r) for c in range(cols) for r in range(rows)} - blocked
    assert not blocked & cells


def test_same_seed_same_arena_and_variety():
    assert g.generate(5) == g.generate(5)
    assert g.generate(5)["v_edges"] != g.generate(6)["v_edges"]
    algos = {g.generate(s)["algo"] for s in range(1, 30)}
    assert algos == set(g.ALGOS)
    assert any(g.generate(s)["blocked"] for s in range(1, 30))  # some L-shaped arenas


def test_mazes_have_dead_ends_and_loops():
    maze = g.generate(3, algo="prim", loop_frac=0.1)
    assert g.dead_ends(maze) >= 10
    # a loop: more openings than a tree over the non-room cells needs
    cols, rows = maze["cols"], maze["rows"]
    opens = sum(g.open_between(maze, (c, r), (c + 1, r)) for c in range(cols - 1) for r in range(rows)) + \
        sum(g.open_between(maze, (c, r), (c, r + 1)) for c in range(cols) for r in range(rows - 1))
    assert opens > cols * rows - 1


def test_no_survivor_data_and_sdf_builds():
    maze = g.generate(11)
    assert "survivors" not in maze
    world = ET.fromstring(m.build_sdf(maze)).find("world")
    assert [mm for mm in world.findall("model") if mm.get("name") == "maze"]
    assert not [mm for mm in world.findall("model") if mm.get("name", "").startswith("survivor_")]
