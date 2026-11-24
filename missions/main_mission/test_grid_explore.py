"""Grid-centre exploration (ExploreConfig.explore_mode = "grid"): lattice
inference, cell-edge classification and GridExplorer.choose on synthetic
Cartographer-like maps (0.05 m cells, -1 unknown, 0 free, 100 wall)."""
import math

import pytest

from explore_logic import (
    OPEN,
    UNKNOWN,
    WALL,
    EntryPose,
    ExploreConfig,
    GridExplorer,
    Lattice,
    PlanningGrid,
    classify_edge,
    infer_lattice,
)

RES = 0.05


def make_map(x0, y0, x1, y1, free_boxes, walls, thick=0.10, rot_deg=0.0, shift=(0.0, 0.0)):
    """Map over [x0,x1]x[y0,y1]; free_boxes / walls are axis-aligned boxes in
    the 'arena frame', rotated by rot_deg and shifted before rasterising.
    Walls are line segments ((ax, ay), (bx, by)) drawn `thick` wide."""
    w, h = round((x1 - x0) / RES), round((y1 - y0) / RES)
    data = [-1] * (w * h)
    ca, sa = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))

    def to_arena(x, y):  # inverse of rotate+shift
        x, y = x - shift[0], y - shift[1]
        return (x * ca + y * sa, -x * sa + y * ca)

    for r in range(h):
        for c in range(w):
            x, y = to_arena(x0 + (c + 0.5) * RES, y0 + (r + 0.5) * RES)
            v = -1
            for (bx0, by0, bx1, by1) in free_boxes:
                if bx0 <= x <= bx1 and by0 <= y <= by1:
                    v = 0
            for (a, b) in walls:
                # distance from (x, y) to segment a-b
                dx, dy = b[0] - a[0], b[1] - a[1]
                L2 = dx * dx + dy * dy
                t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / L2))
                if math.hypot(x - a[0] - t * dx, y - a[1] - t * dy) <= thick / 2:
                    v = 100
            data[r * w + c] = v
    return {"info": {"resolution": RES, "width": w, "height": h, "origin": {"position": {"x": x0, "y": y0}}}, "data": data}


CFG = ExploreConfig(explore_mode="grid", hard_clearance_m=0.30, soft_clearance_m=0.60, grid_min_wall_cells=10)
ENTRY = EntryPose(0.0, 0.0, 0.0)  # drone at (0, 0) facing +x, half a cell outside the entry


def corridor_map(thick=0.10, rot_deg=0.0, shift=(0.0, 0.0)):
    """Entry at x = 0.5 (gap y -0.5..0.5), then a 1 m corridor along +x to
    x = 5.5 with a dead end; the hall behind the drone is free."""
    free = [(-1.0, -1.5, 0.5, 1.5), (0.5, -0.5, 5.5, 0.5)]
    walls = [((0.5, -1.5), (0.5, -0.5)), ((0.5, 0.5), (0.5, 1.5)),
             ((0.5, -0.5), (5.5, -0.5)), ((0.5, 0.5), (5.5, 0.5)), ((5.5, -0.5), (5.5, 0.5))]
    return make_map(-1.5, -2.0, 6.5, 2.0, free, walls, thick, rot_deg, shift)


def grid_of(m, entry=ENTRY):
    return PlanningGrid(m, CFG, entry)


@pytest.mark.parametrize("thick", [0.10, 0.20])
def test_lattice_and_edges_in_a_1m_corridor(thick):
    m = corridor_map(thick)
    g = grid_of(m)
    lat = infer_lattice(g, ENTRY, CFG)
    # centres on integer x along the corridor, y = 0
    assert lat.index((3.0, 0.0)) == (3, 0)
    c3 = lat.centre((3, 0))
    assert abs(c3[0] - 3.0) < 0.12 and abs(c3[1]) < 0.12
    assert classify_edge(g, lat, (0, 0), (1, 0)) == OPEN  # through the entry gap
    assert classify_edge(g, lat, (2, 0), (1, 0)) == OPEN  # along the corridor
    assert classify_edge(g, lat, (2, 0), (0, 1)) == WALL  # corridor side wall
    assert classify_edge(g, lat, (5, 0), (1, 0)) == WALL  # dead end


def test_lattice_recovers_a_shifted_rotated_grid():
    m = corridor_map(0.15, rot_deg=3.0, shift=(0.0, 0.25))
    g = grid_of(m)
    lat = infer_lattice(g, ENTRY, CFG)
    assert abs(math.degrees(lat.yaw) - 3.0) <= 1.01
    # the corridor centre line is at y ~ 0.25 + x * tan(3 deg)
    cx, cy = lat.centre(lat.index((3.0, 0.4)))
    assert abs(cy - (0.25 + cx * math.tan(math.radians(3.0)))) < 0.12


def test_unknown_edge_and_choice_goes_down_the_corridor():
    # only the first 2.5 m of the corridor is seen: the rest is unknown
    free = [(-1.0, -1.5, 0.5, 1.5), (0.5, -0.5, 2.5, 0.5)]
    walls = [((0.5, -1.5), (0.5, -0.5)), ((0.5, 0.5), (0.5, 1.5)), ((0.5, -0.5), (2.5, -0.5)), ((0.5, 0.5), (2.5, 0.5))]
    m = make_map(-1.5, -2.0, 6.5, 2.0, free, walls)
    g = grid_of(m)
    lat = infer_lattice(g, ENTRY, CFG)
    assert classify_edge(g, lat, (2, 0), (1, 0)) == UNKNOWN
    ex = GridExplorer(CFG)
    ch = ex.choose(m, (0.0, 0.0), ENTRY, g)
    assert ch is not None
    assert lat.index(ch.goal) == (2, 0)  # the last open cell before the unknown
    # straight run: drone -> first centre -> goal at most (collinear centres merged)
    assert len(ch.path) <= 3 and ch.path[-1] == ch.goal
    assert abs(ch.goal[1]) < 0.06  # on the corridor's centre line


def test_room_2x2_interior_edges_open_and_entry_funnel():
    # entry corridor 1 m, then a 2x2 room x 1.5..3.5, y -0.5..1.5 (door on its west side at y -0.5..0.5)
    free = [(-1.0, -1.5, 0.5, 1.5), (0.5, -0.5, 1.5, 0.5), (1.5, -0.5, 3.5, 1.5)]
    walls = [((0.5, -1.5), (0.5, -0.5)), ((0.5, 0.5), (0.5, 1.5)),
             ((0.5, -0.5), (1.5, -0.5)), ((0.5, 0.5), (1.5, 0.5)), ((1.5, 0.5), (1.5, 1.5)),
             ((1.5, -0.5), (3.5, -0.5)), ((1.5, 1.5), (3.5, 1.5)), ((3.5, -0.5), (3.5, 1.5))]
    m = make_map(-1.5, -2.0, 4.5, 2.5, free, walls)
    g = grid_of(m)
    lat = infer_lattice(g, ENTRY, CFG)
    for c, d in [((2, 0), (1, 0)), ((2, 0), (0, 1)), ((3, 1), (-1, 0)), ((3, 1), (0, -1))]:
        assert classify_edge(g, lat, c, d) == OPEN, (c, d)
    assert classify_edge(g, lat, (1, 0), (0, 1)) == WALL
    ex = GridExplorer(CFG)
    ex.choose(m, (0.0, 0.0), ENTRY, g)
    # the hall cells beside the drone are outside the entry funnel
    assert not ex._in_arena(ENTRY, (0, 1)) and not ex._in_arena(ENTRY, (0, -1))
    assert ex._in_arena(ENTRY, (1, 0))


def test_fully_known_maze_has_no_target():
    m = corridor_map(0.10)
    g = grid_of(m)
    ex = GridExplorer(CFG)
    assert ex.choose(m, (0.0, 0.0), ENTRY, g) is None


def test_lattice_without_walls_defaults_to_the_entry_pose():
    m = make_map(-1.0, -1.0, 1.0, 1.0, [(-1.0, -1.0, 1.0, 1.0)], [])
    lat = infer_lattice(grid_of(m), EntryPose(0.2, 0.1, 0.5), CFG)
    assert lat == Lattice(0.2, 0.1, 0.5, 1.0)
