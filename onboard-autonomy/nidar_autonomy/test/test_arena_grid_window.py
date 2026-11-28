"""Which cells the 1 m arena grid covers (build_grid's window).

The arena (<= 15 x 15 m, entry at a corner, layout unknown) can lie on any
side of the take-off point in the SLAM map frame: Cartographer's frame
starts wherever the drone's heading (IMU) or the odometry (flow, ~1.2 rad
off in the sim) puts it. The grid must hold every mapped arena cell and the
take-off cell, whatever the rotation and whichever corner the entry is at,
and must not be pulled away by map cells outside the arena (Cartographer's
undecided 50s, stray rays out of the entry).

Regression: 2026-11-28 sim run 152646 (flow-odometry SLAM, frame turned
~1.2 rad): a wedge of undecided cells 10 m behind the start line made the
old window 17 x 20 with 10 empty rows behind the entry and the far 6 maze
rows outside the grid.
"""
import math
import random

import pytest

from nidar_autonomy.arena_grid import MAX_CELLS, OPEN, WALL, OccupancyMap, build_grid, estimate_alignment

CORNERS = ("SW", "SE", "NW", "NE")


def arena_walls(cols, rows, corner, seed=3):
    """Edge walls in arena cells: ("v", i, j) = west side of cell (i, j),
    ("h", i, j) = south side. Perimeter closed except the entry gap at the
    given corner (south side for S*, north side for N*), plus random inner
    walls."""
    walls = set()
    for j in range(rows):
        walls.add(("v", 0, j))
        walls.add(("v", cols, j))
    for i in range(cols):
        walls.add(("h", i, 0))
        walls.add(("h", i, rows))
    ei = 0 if corner.endswith("W") else cols - 1
    walls.discard(("h", ei, 0) if corner.startswith("S") else ("h", ei, rows))
    rng = random.Random(seed)
    for i in range(1, cols):
        for j in range(rows):
            if rng.random() < 0.3:
                walls.add(("v", i, j))
    for i in range(cols):
        for j in range(1, rows):
            if rng.random() < 0.3:
                walls.add(("h", i, j))
    return walls


def entry_cell(cols, rows, corner):
    return (0 if corner.endswith("W") else cols - 1, 0 if corner.startswith("S") else rows - 1)


def start_point(cols, rows, corner):
    """Take-off point: in the launch box just outside the entry gap (as in
    the sim), a little off the cell centre."""
    i, j = entry_cell(cols, rows, corner)
    return (i + 0.45, -0.4 if corner.startswith("S") else rows + 0.4)


def render(cols, rows, corner, theta_deg, res=0.1, explored=None, wedge=False, stray=False, seed=3):
    """Fine OccupancyGrid as Cartographer would publish it: map origin = the
    take-off point, map axes turned theta_deg from the arena's.
    explored: arena cells seen (default all). wedge: a 10 m fan of undecided
    (50) cells behind the start line. stray: free rays out of the entry, far
    behind the start line and along the outside of the arena."""
    walls = arena_walls(cols, rows, corner, seed)
    sa, sb = start_point(cols, rows, corner)
    th = math.radians(theta_deg)
    c, s = math.cos(th), math.sin(th)
    out = -1.0 if corner.startswith("S") else 1.0  # arena b direction away from the arena
    # map extent: arena + 13 m around, in the map frame
    pts = []
    for a in (-13.0, cols + 13.0):
        for b in (-13.0, rows + 13.0):
            da, db = a - sa, b - sb
            pts.append((da * c - db * s, da * s + db * c))
    ox = math.floor(min(p[0] for p in pts))
    oy = math.floor(min(p[1] for p in pts))
    w = int((max(p[0] for p in pts) - ox) / res) + 1
    h = int((max(p[1] for p in pts) - oy) / res) + 1
    data = [-1] * (w * h)

    def seen(i, j):
        return explored is None or (i, j) in explored

    half = 0.05 + res / 2
    ei, ej = entry_cell(cols, rows, corner)
    for r in range(h):
        y = oy + (r + 0.5) * res
        for k in range(w):
            x = ox + (k + 0.5) * res
            a = x * c + y * s + sa
            b = -x * s + y * c + sb
            i, j = math.floor(a), math.floor(b)
            val = -1
            ga, gb = round(a), round(b)
            if -0.2 < a < cols + 0.2 and -0.2 < b < rows + 0.2:
                if abs(a - ga) <= half and ("v", ga, j) in walls and (seen(ga, j) or seen(ga - 1, j)):
                    val = 100
                if abs(b - gb) <= half and ("h", i, gb) in walls and (seen(i, gb) or seen(i, gb - 1)):
                    val = 100
            if val < 0 and 0 <= a < cols and 0 <= b < rows and seen(i, j):
                val = 0
            if val < 0 and i == ei and (j == -1 if out < 0 else j == rows):
                val = 0  # the launch box in front of the entry
            behind = (b - sb) * out  # metres behind the start line
            if val < 0 and wedge and 0.6 < behind < 10.0 and abs(a - sa) < behind * 0.8:
                val = 50  # Cartographer's undecided cells
            if val < 0 and stray and 0.6 < behind < 12.0 and abs(a - sa) < 0.06:
                val = 0  # a ray straight back out of the entry
            if val < 0 and stray and 0.6 < behind < 1.0 and -9.0 < a - sa < 9.0:
                val = 0  # rays along the outside of the start wall
            data[r * w + k] = val
    return OccupancyMap(data, w, h, res, ox, oy), walls


def to_map(cols, rows, corner, theta_deg, a, b):
    sa, sb = start_point(cols, rows, corner)
    th = math.radians(theta_deg)
    da, db = a - sa, b - sb
    return da * math.cos(th) - db * math.sin(th), da * math.sin(th) + db * math.cos(th)


def edge_at(grid, x, y):
    """State of the grid edge nearest map point (x, y), or None outside the grid."""
    al = grid.alignment
    u, v = al.to_arena(x, y)
    fu, fv = u - al.offset_u, v - al.offset_v
    if abs(fu - round(fu)) < abs(fv - round(fv)):  # on a u = const line: a v_edge
        k = round(fu) - grid.entry_u - grid.col0
        r = math.floor(fv) - grid.entry_v - grid.row0
        if 0 <= r < grid.rows and 0 <= k <= grid.cols:
            return grid.v_edges[r][k]
        return None
    k = round(fv) - grid.entry_v - grid.row0
    c = math.floor(fu) - grid.entry_u - grid.col0
    if 0 <= k <= grid.rows and 0 <= c < grid.cols:
        return grid.h_edges[k][c]
    return None


def check(grid, walls, cols, rows, corner, theta_deg, cells):
    assert grid is not None
    assert grid.cell_of(0.0, 0.0) == (0, 0)
    assert grid.cell_walls(0, 0) is not None  # the take-off cell is in the grid
    for i, j in cells:
        x, y = to_map(cols, rows, corner, theta_deg, i + 0.5, j + 0.5)
        col, row = grid.cell_of(x, y)
        assert grid.cell_walls(col, row) is not None, ("cell dropped", (i, j))
        for edge, (a, b) in (
            (("v", i, j), (i, j + 0.5)),
            (("v", i + 1, j), (i + 1, j + 0.5)),
            (("h", i, j), (i + 0.5, j)),
            (("h", i, j + 1), (i + 0.5, j + 1)),
        ):
            want = WALL if edge in walls else OPEN
            if want == OPEN and (edge[0] == "v" and edge[1] in (0, cols) or edge[0] == "h" and edge[2] in (0, rows)):
                continue  # the entry gap: open only where the launch box is mapped
            if cells is not None and want == OPEN:
                other = (i - 1, j) if edge == ("v", i, j) else (i + 1, j) if edge[0] == "v" else (i, j - 1) if edge == ("h", i, j) else (i, j + 1)
                if other not in cells:
                    continue  # frontier: unknown is fine
            assert edge_at(grid, *to_map(cols, rows, corner, theta_deg, a, b)) == want, (edge, (i, j))


def all_cells(cols, rows):
    return {(i, j) for i in range(cols) for j in range(rows)}


@pytest.mark.parametrize("corner", CORNERS)
@pytest.mark.parametrize("theta_deg", [0.0, 90.0, 180.0, 270.0, 23.0, -67.0, 141.0, 68.75])
def test_every_cell_in_grid_any_rotation_any_entry_corner(theta_deg, corner):
    cols, rows = 7, 5
    m, walls = render(cols, rows, corner, theta_deg)
    grid = build_grid(m, estimate_alignment(m))
    check(grid, walls, cols, rows, corner, theta_deg, all_cells(cols, rows))
    # tight: the arena plus the launch-box row, no empty rows or columns
    assert sorted((grid.cols, grid.rows)) == sorted((cols, rows + 1))


@pytest.mark.parametrize("corner", CORNERS)
@pytest.mark.parametrize("theta_deg", [68.75, 200.0])
def test_full_size_arena_with_wedge_and_stray_rays_behind_the_start(theta_deg, corner):
    """The 2026-11-28 sim case and worse: 15 x 15 arena, undecided wedge and
    free rays up to 12 m behind the start line and 9 m to the sides. The
    grid must hold the whole arena (old code: only the 9 rows nearest the
    entry, plus 10 empty rows behind it)."""
    cols = rows = 15
    m, walls = render(cols, rows, corner, theta_deg, wedge=True, stray=True)
    grid = build_grid(m, estimate_alignment(m))
    assert grid.cols <= MAX_CELLS and grid.rows <= MAX_CELLS
    check(grid, walls, cols, rows, corner, theta_deg, all_cells(cols, rows))


def test_undecided_cells_do_not_grow_the_grid():
    cols, rows = 7, 5
    m, walls = render(cols, rows, "SW", 68.75, wedge=True)
    grid = build_grid(m, estimate_alignment(m))
    check(grid, walls, cols, rows, "SW", 68.75, all_cells(cols, rows))
    assert sorted((grid.cols, grid.rows)) == [6, 7]


@pytest.mark.parametrize("corner", CORNERS)
@pytest.mark.parametrize("theta_deg", [0.0, 180.0, -110.0])
def test_partial_map_grows_from_the_entry(theta_deg, corner):
    """Early in the flight only the cells near the entry are mapped: the grid
    covers exactly those (plus the launch box), on the arena's side."""
    cols, rows = 7, 6
    ei, ej = entry_cell(cols, rows, corner)
    seen = {(i, j) for i in range(cols) for j in range(rows) if abs(i - ei) <= 2 and abs(j - ej) <= 1}
    m, walls = render(cols, rows, corner, theta_deg, explored=seen)
    grid = build_grid(m, estimate_alignment(m))
    check(grid, walls, cols, rows, corner, theta_deg, seen)
    assert sorted((grid.cols, grid.rows)) == sorted((3, 3))
    # an unseen far cell is not in the grid
    x, y = to_map(cols, rows, corner, theta_deg, (cols - 1 - ei) + 0.5, (rows - 1 - ej) + 0.5)
    assert grid.cell_walls(*grid.cell_of(x, y)) is None


def test_nothing_known_gives_no_grid():
    m = OccupancyMap([-1] * 400 + [50] * 400, 40, 20, 0.1, -2.0, -1.0)
    from nidar_autonomy.arena_grid import Alignment

    assert build_grid(m, Alignment(0.0, 0.5, 0.5)) is None
