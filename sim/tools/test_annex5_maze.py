"""Checks on the Annexure 5 reference arena (sim/worlds/annex5_maze.json) and the
world generated from it (sim/worlds/nidar_annex5.sdf).

    python3 -m pytest sim/tools/test_annex5_maze.py
"""
import os
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_annex5_world as m  # noqa: E402

MAZE = m.load()
N = MAZE["cols"]
V = {tuple(e) for e in MAZE["v_edges"]}
H = {tuple(e) for e in MAZE["h_edges"]}


def test_grid_is_15_by_15_of_1m():
    assert (MAZE["cols"], MAZE["rows"], MAZE["cell_m"]) == (15, 15, 1.0)
    assert all(0 <= i <= N and 0 <= r < N for i, r in V)
    assert all(0 <= i < N and 0 <= r <= N for i, r in H)


def test_outer_boundary_closed_except_the_entry_gap():
    e = MAZE["entry"]
    assert (e["col"], e["row"], e["side"]) == (0, 14, "S")
    assert all((i, 0) in H for i in range(N)), "north wall open"
    assert all((0, r) in V for r in range(N)), "west wall open"
    assert all((N, r) in V for r in range(N)), "east wall open"
    south_gaps = [i for i in range(N) if (i, N) not in H]
    assert south_gaps == [e["col"]], f"south wall gaps {south_gaps}"


def test_six_open_2x2_rooms_with_one_survivor_each():
    assert sorted(MAZE["rooms"]) == ["S1", "S2", "S3", "S4", "S5", "S6"]
    for name, (c, r) in MAZE["rooms"].items():
        # no wall inside the room: between its two columns and between its two rows
        assert (c + 1, r) not in V and (c + 1, r + 1) not in V, name
        assert (c, r + 1) not in H and (c + 1, r + 1) not in H, name
        sc, sr = MAZE["survivors"][name]
        assert c <= sc <= c + 2 and r <= sr <= r + 2, f"{name} survivor outside its room"


def test_every_cell_reachable_from_the_entry():
    start = (MAZE["entry"]["col"], MAZE["entry"]["row"])
    seen, todo = {start}, [start]
    while todo:
        c, r = todo.pop()
        steps = [((c - 1, r), (c, r) not in V), ((c + 1, r), (c + 1, r) not in V),
                 ((c, r - 1), (c, r) not in H), ((c, r + 1), (c, r + 1) not in H)]
        for (nc, nr), open_ in steps:
            if open_ and 0 <= nc < N and 0 <= nr < N and (nc, nr) not in seen:
                seen.add((nc, nr))
                todo.append((nc, nr))
    assert len(seen) == N * N, f"{N * N - len(seen)} cells unreachable"


def test_generated_sdf_is_current_and_15m():
    path = os.path.join(os.path.dirname(m.OUT), "nidar_annex5.sdf")
    assert open(path, encoding="utf-8").read() == m.build_sdf(MAZE), \
        "nidar_annex5.sdf is stale: run python3 sim/tools/make_annex5_world.py"
    world = ET.parse(path).getroot().find("world")
    walls = [mm for mm in world.findall("model") if mm.get("name") == "maze"][0].find("link").findall("collision")
    xs, ys = [], []
    for c in walls:
        x, y = map(float, c.find("pose").text.split()[:2])
        sx, sy = map(float, c.find("geometry/box/size").text.split()[:2])
        xs += [x - sx / 2, x + sx / 2]
        ys += [y - sy / 2, y + sy / 2]
    assert abs((max(xs) - min(xs)) - (15 + m.WALL_THICKNESS)) < 1e-6
    assert abs((max(ys) - min(ys)) - (15 + m.WALL_THICKNESS)) < 1e-6
    # the drone spawns at the origin, outside the arena, in front of the gap
    assert min(ys) > 0 and abs(min(xs) + 0.5 + m.WALL_THICKNESS / 2) < 1e-6
    # default world: no survivor models (they were solid obstacles the drone hit)
    assert len([mm for mm in world.findall("model") if mm.get("name", "").startswith("survivor_")]) == 0
    with_s = ET.fromstring(m.build_sdf(m.load(), survivors=True)).find("world")
    assert len([mm for mm in with_s.findall("model") if mm.get("name", "").startswith("survivor_")]) == 6
