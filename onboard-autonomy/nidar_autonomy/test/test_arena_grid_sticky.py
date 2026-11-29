"""Sticky arena walls (arena_grid.EdgeMemory) and the drift-shifted wall read.

On a revisit SLAM has drifted 0.1-0.3 m and Cartographer fades a wall it
mapped clearly the first time (free-space hits through the old position),
or redraws it a little off the grid line. 2026-11-28 annex5 runs 224658,
231057, 234046, 215112, 211327: 3-20 of the ~230 walls lost from the final
arena grid; every faded one read clear free across the whole band.
"""
import math

import pytest

from nidar_autonomy.arena_grid import (
    OPEN,
    WALL,
    Alignment,
    EdgeMemory,
    build_grid,
    estimate_alignment,
)
from test_arena_grid import maze_walls, render

FADED = ("v", 3, 3)  # west side of the room cell (3, 3)


def grids(maps, memory, al=None):
    out = []
    for m in maps:
        al = estimate_alignment(m, near=al)
        out.append(build_grid(m, al, memory=memory))
    return out, al


def to_map(a, b, theta_deg=0.0, start=(0.4, 0.6)):
    """Arena coords -> map frame (render()'s transform, inverted)."""
    th = math.radians(theta_deg)
    u, v = a - start[0], b - start[1]
    return u * math.cos(th) - v * math.sin(th), u * math.sin(th) + v * math.cos(th)


def west(grid, col, row):
    return grid.cell_walls(col, row)[3]


@pytest.fixture(scope="module")
def maps():
    walls = maze_walls()
    return render(walls, 5.0), render(walls - {FADED}, 5.0)


def test_faded_wall_is_lost_without_memory(maps):
    full, faded = maps
    (g1, g2), _ = grids([full, faded], None)
    assert west(g1, 3, 3) == WALL
    assert west(g2, 3, 3) == OPEN  # what the GCS showed before


def test_wall_stays_after_fade(maps):
    full, faded = maps
    mem = EdgeMemory()
    gs, _ = grids([full] * 3 + [faded] * 5, mem)
    assert all(west(g, 3, 3) == WALL for g in gs)
    # the rest of the maze is untouched (the door at (3, 2)'s west stays open)
    assert west(gs[-1], 3, 2) == OPEN


def test_wall_seen_too_few_times_is_not_sticky(maps):
    full, faded = maps
    gs, _ = grids([full] + [faded], EdgeMemory())
    assert west(gs[-1], 3, 3) == OPEN


def test_fly_through_opens_a_sticky_wall(maps):
    full, faded = maps
    mem = EdgeMemory()
    _, al = grids([full] * 3, mem)
    # the drone flies from the middle of (2, 3) to the middle of (3, 3)
    for i in range(11):
        mem.add_pose(*to_map(2.5 + i * 0.1, 3.5, 5.0))
    (g,), _ = grids([faded], mem, al)
    assert west(g, 3, 3) == OPEN


def test_flying_near_a_wall_does_not_open_it(maps):
    full, faded = maps
    mem = EdgeMemory()
    _, al = grids([full] * 3, mem)
    # up to 0.2 m past the line (drift) and back: never well inside (3, 3)
    for a in (2.5, 2.7, 2.9, 3.1, 3.2, 3.1, 2.9, 2.5):
        mem.add_pose(*to_map(a, 3.5, 5.0))
    (g,), _ = grids([faded], mem, al)
    assert west(g, 3, 3) == WALL


def test_repeated_clear_open_reopens_only_when_enabled(maps):
    full, faded = maps
    off, on = EdgeMemory(), EdgeMemory(open_updates=3)
    gs_off, _ = grids([full] * 3 + [faded] * 6, off)
    gs_on, _ = grids([full] * 3 + [faded] * 6, on)
    assert all(west(g, 3, 3) == WALL for g in gs_off)
    assert [west(g, 3, 3) for g in gs_on[3:]] == [WALL, WALL, OPEN, OPEN, OPEN, OPEN]  # 3 clear updates


@pytest.mark.parametrize("shift", [(-0.3, 0.0), (0.45, 0.2), (0.0, -0.35)])
def test_sticky_wall_stays_on_its_edge_when_the_alignment_moves(shift):
    """The map content moves against the map frame (loop closure / drift
    correction): the grid lines' offsets change (here up to 0.45 m), the
    remembered wall must follow onto the same physical edge."""
    walls = maze_walls()
    mem = EdgeMemory()
    gs, al = grids([render(walls, 5.0)] * 3, mem)
    start2 = (0.4 + shift[0], 0.6 + shift[1])
    moved = render(walls - {FADED}, 6.0, start=start2)
    al2 = estimate_alignment(moved, near=al)
    assert (al2.offset_u, al2.offset_v) != pytest.approx((al.offset_u, al.offset_v), abs=0.1)
    g = build_grid(moved, al2, memory=mem)
    assert g.cell_of(0.0, 0.0) == (0, 0)
    assert west(g, 3, 3) == WALL
    # nothing else got stuck onto a wrong edge
    for col in range(6):
        for row in range(5):
            n, e, s, w = g.cell_walls(col, row)
            assert (w == WALL) == (("v", col, row) in walls - {FADED} or (col, row) == (3, 3))
            assert (s == WALL) == (("h", col, row) in walls)


def test_grid_line_offset_wrap_keeps_the_wall():
    """Offsets jitter across 0/1 (same physical lines, indices shift by one)."""
    mem = EdgeMemory()
    a = Alignment(0.0, 0.99, 0.5, 1000)
    b = Alignment(0.0, 0.01, 0.5, 1000)
    mem.begin(a)
    key = ("v", 2, 0)  # line u = 2.99
    for _ in range(3):
        mem.edge(key, (10, 0, 0, 0))
    mem.begin(b)  # line u = 2.99 is now index 3 (3.01)
    assert mem.is_sticky(("v", 3, 0))
    assert not mem.is_sticky(key)
    assert mem.edge(("v", 3, 0), (0, 10, 10, 0)) == WALL


def test_wall_redrawn_off_the_line_counts_when_the_shifted_read_is_on(monkeypatch):
    """A wall drawn 0.3 m off its grid line (revisit after drift) is that
    edge's wall, not open -- with the shifted read on (off by default)."""
    import nidar_autonomy.arena_grid as agm

    monkeypatch.setattr(agm, "SHIFTED_WALL_MIN", 6)
    walls = maze_walls()
    al = estimate_alignment(render(walls, 0.0))
    shifted = render(walls - {FADED}, 0.0)
    # draw the faded wall 0.3 m east of its line, along the middle of the edge
    res = shifted.resolution
    data = list(shifted.data)
    for i in range(int(0.8 / res)):
        x, y = to_map(3.3, 3.1 + i * res)
        c, r = math.floor((x - shifted.origin_x) / res), math.floor((y - shifted.origin_y) / res)
        data[r * shifted.width + c] = 100
    m = type(shifted)(data, shifted.width, shifted.height, res, shifted.origin_x, shifted.origin_y)
    g = build_grid(m, al)
    assert west(g, 3, 3) == WALL
    assert west(g, 4, 3) == OPEN  # 0.7 m from the next line: not its wall


# -- the way through the grid (the mission's drift-free way home) ---------------

from nidar_autonomy.arena_grid import clearance_fn, route, wall_segments  # noqa: E402


def test_route_follows_open_edges_to_the_entry(maps):
    full, _ = maps
    gs, _ = grids([full], None)
    g = gs[0]
    start = to_map(4.5, 3.5, 5.0)  # inside the 2 x 2 room
    goal = to_map(0.4, 0.6, 5.0)  # the take-off point, cell (0, 0)
    path = route(g, start, goal)
    assert path is not None and path[0] == start and path[-1] == goal
    # every leg crosses only OPEN edges: never closer than ~0.4 m to a non-open edge face
    clear = clearance_fn(wall_segments(g), start, radius=20.0)
    for a, b in zip(path[1:-1], path[2:-1]):
        assert clear(a, b) >= 0.4
    # the corners are cell centres
    for p in path[1:-1]:
        col, row = g.cell_of(*p)
        cx, cy = to_map(col + 0.5, row + 0.5, 5.0)
        assert math.hypot(p[0] - cx, p[1] - cy) < 0.05


def test_route_none_when_walled_off(maps):
    full, _ = maps
    gs, _ = grids([full], None)
    g = gs[0]
    assert route(g, to_map(0.5, 0.5, 5.0), to_map(40.0, 40.0, 5.0)) is None


def _scan_from(walls, a, b, theta_deg, yaw, reach=2.5):
    """Wall points (arena coords) within reach of arena point (a, b), as
    LiDAR-frame returns for a LiDAR at map heading yaw (no occlusion)."""
    th = math.radians(theta_deg)
    pts = []
    for o, i, j in walls:
        for k in range(10):
            t = (k + 0.5) / 10
            pa, pb = (i, j + t) if o == "v" else (i + t, j)
            if math.hypot(pa - a, pb - b) > reach:
                continue
            # arena offset -> map frame -> LiDAR frame
            da, db = pa - a, pb - b
            mx, my = da * math.cos(th) - db * math.sin(th), da * math.sin(th) + db * math.cos(th)
            pts.append((mx * math.cos(-yaw) - my * math.sin(-yaw), mx * math.sin(-yaw) + my * math.cos(-yaw)))
    return pts


def test_cell_shift_finds_the_cell_the_scan_fits(maps):
    """Drift past half a cell (run 20261129_070906, 1.15 m): the corrected pose
    sits one cell off; the live scan against the grid's walls says which."""
    from nidar_autonomy.arena_grid import best_cell_shift

    full, _ = maps
    gs, _ = grids([full], None)
    g = gs[0]
    walls = maze_walls()
    true_cell = (0.5, 2.5)  # the corridor up column 0
    scan = _scan_from(walls, *true_cell, 5.0, 0.3)
    claimed = to_map(1.5, 2.5, 5.0)  # one cell east, through the corridor wall
    shift, n_best, n_zero = best_cell_shift(g, claimed, 0.3, scan)
    assert shift == (-1, 0) and n_best >= 1.5 * n_zero
    right = to_map(*true_cell, 5.0)
    assert best_cell_shift(g, right, 0.3, scan)[0] == (0, 0)
