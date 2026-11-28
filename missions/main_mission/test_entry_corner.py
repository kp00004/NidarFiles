"""Entry corner (arena side wall beside the entry gap), frontier attempts and
given-up frontier areas -- explore_logic.py (maze_bench 2026-11-29)."""
import math

from explore_logic import (
    EntryPose, ExploreConfig, Explorer, PlanningGrid, detect_entry_corner, in_bounds, plan_path,
)
from test_explore_logic import grid_from_rows

RES = 0.1
X0, Y0 = -4.0, -2.0  # map origin
W, H = 120, 100  # 12 m x 10 m


def _map(walls, unknown=()):
    """Known-free hall with wall rectangles (x0, y0, x1, y1) in metres."""
    rows = []
    for r in range(H):
        y = Y0 + (H - 1 - r + 0.5) * RES
        line = []
        for col in range(W):
            x = X0 + (col + 0.5) * RES
            if any(a <= x <= c and b <= y <= d for a, b, c, d in walls):
                line.append("#")
            elif any(a <= x <= c and b <= y <= d for a, b, c, d in unknown):
                line.append("?")
            else:
                line.append(".")
        rows.append("".join(line))
    return grid_from_rows(rows, res=RES, origin=(X0, Y0))


# Entry gap x -0.5..0.5 in the south wall (y = 0.5) at the arena's SW corner:
# the south wall runs EAST from the gap, the west side wall runs NORTH from
# x = -0.5. The drone starts at (0, 0) facing +y: west = its LEFT (side +).
SOUTH_EAST = (0.42, 0.41, 7.0, 0.54)
WEST = (-0.54, 0.41, -0.41, 8.0)  # to the map edge (a closed arena)
SW_CORNER = _map([SOUTH_EAST, WEST])
SE_CORNER = _map([(-7.0, 0.41, -0.42, 0.59), (0.41, 0.41, 0.59, 8.0)])  # mirrored
ENTRY = EntryPose(0.0, 0.0, math.pi / 2)
CFG = ExploreConfig(hard_clearance_m=0.3)


def _corner(grid_dict, entry=ENTRY, cfg=CFG):
    return detect_entry_corner(PlanningGrid(grid_dict, cfg, entry), entry, cfg)


def test_sw_corner_is_on_the_left():
    side, edge = _corner(SW_CORNER)
    assert side == 1
    assert 0.35 <= edge <= 0.55  # the west wall's face, 0.45-0.5 m to the left


def test_se_corner_is_on_the_right():
    side, edge = _corner(SE_CORNER)
    assert side == -1
    assert 0.35 <= edge <= 0.55


def test_unsure_when_both_sides_show_a_wall_line():
    # a hall wall right beside the gap on the corner side too: can't tell
    both = _map([SOUTH_EAST, WEST, (-7.0, 0.41, -0.71, 0.59)])
    assert _corner(both) is None


def test_unsure_without_walls_or_when_off():
    assert _corner(_map([])) is None
    off = ExploreConfig(hard_clearance_m=0.3, corner_block_depth_m=0.0)
    assert _corner(SW_CORNER, cfg=off) is None


def test_unsure_without_the_corner_side_wall():
    # south wall on one side, nothing on the other, but no side wall near the gap
    assert _corner(_map([SOUTH_EAST])) is None


def test_in_bounds_cuts_the_hall_beside_the_corner_wall():
    entry = EntryPose(0.0, 0.0, math.pi / 2, corner_side=1, corner_edge_m=0.5)
    assert not in_bounds(entry, -1.0, 2.0, CFG)  # outside the west wall, 2 m ahead
    assert in_bounds(entry, -0.2, 2.0, CFG)  # inside the arena by the west wall
    assert in_bounds(entry, 3.0, 2.0, CFG)  # the arena side
    assert in_bounds(entry, -1.0, CFG.corner_block_depth_m + 0.5, CFG)  # beyond the depth: unchanged
    assert in_bounds(EntryPose(0.0, 0.0, math.pi / 2), -1.0, 2.0, CFG)  # corner unknown: unchanged


def test_no_path_round_the_corner_wall_once_known():
    # the old funnel (+-0.8 m up to 0.7 m ahead) let the drone round the
    # west wall's end and fly up the hall outside the arena
    goal = (-1.1, 3.0)
    before = PlanningGrid(SW_CORNER, CFG, ENTRY)
    assert plan_path(before, (0.0, 0.0), goal, 0.3) is not None
    side, edge = _corner(SW_CORNER)
    known = EntryPose(0.0, 0.0, math.pi / 2, corner_side=side, corner_edge_m=edge)
    after = PlanningGrid(SW_CORNER, CFG, known)
    assert plan_path(after, (0.0, 0.0), goal, 0.3) is None
    assert plan_path(after, (0.0, 0.0), (3.0, 3.0), 0.3) is not None  # into the arena still fine


def test_unseeable_frontiers_do_not_use_up_the_attempts():
    # drone in a corridor (y 0..1) that ends in unknown at x > 6; just across
    # its north wall, little known-free pockets border unknown: frontiers
    # closer in a straight line, but no reachable cell can see them
    walls = [(-4.0, -0.19, 8.0, -0.01), (-4.0, 1.01, 8.0, 1.19), (-4.0, -0.19, -3.81, 1.19)]
    unknown = [(6.01, -0.01, 8.0, 1.01), (-3.8, 1.2, 8.0, 8.0), (-4.0, -2.0, 8.0, -0.2)]
    pockets = [(x + 0.01, 1.21, x + 0.69, 1.59) for x in (0.0, 1.0, 2.0)]
    rows_map = _map(walls, unknown)
    data = rows_map["data"]
    for a, b, c, d in pockets:  # carve known-free pockets out of the unknown
        for r in range(H):
            y = Y0 + (r + 0.5) * RES
            for col in range(W):
                x = X0 + (col + 0.5) * RES
                if a <= x <= c and b <= y <= d:
                    data[r * W + col] = 0
    cfg = ExploreConfig(hard_clearance_m=0.3, max_goal_attempts=1, sweep_radius_m=20.0, approach_radius_m=1.0)
    entry = EntryPose(-3.0, 0.5, 0.0)
    choice = Explorer(cfg).choose(rows_map, (0.5, 0.5), entry)
    assert choice is not None
    assert choice.goal[0] > 5.0  # the corridor's open end, not a pocket behind the wall


def test_frontier_given_up_after_repeated_stuck_nearby():
    ex = Explorer(ExploreConfig())
    ex.fail((4.0, -7.3))
    assert not ex._given_up(3.8, -6.6)
    ex.fail((3.8, -6.2))  # the same frontier, its centre moved
    assert ex._given_up(3.8, -6.6)
    assert not ex._given_up(8.8, -10.0)
    off = Explorer(ExploreConfig(failed_area_max=0))
    off.fail((1.0, 1.0)); off.fail((1.0, 1.0))
    assert not off._given_up(1.0, 1.0)


# a 1 m corridor (y 0..1) from x 0 to 2, then a 0.4 m slot (too narrow to
# plan through) to x 3, unknown beyond: the frontier is in the slot's mouth
_WIDE = "#" + "." * 20 + "#" * 39
_SLOT = "#" + "." * 30 + "?" * 29
END_CORRIDOR = grid_from_rows(["#" * 60] + [_WIDE] * 3 + [_SLOT] * 4 + [_WIDE] * 3 + ["#" * 60], origin=(-0.1, -0.1))


def test_edge_of_reach_before_map_complete():
    # approach_radius_m tiny: the normal choice can't find a cell near the frontier
    cfg = ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, approach_radius_m=0.05)
    ex = Explorer(cfg)
    choice = ex.choose(END_CORRIDOR, (0.5, 0.4), EntryPose(0.5, 0.4, 0.0))
    assert choice is not None
    assert choice.path[-1][0] > 1.2  # flies to the end of what it can reach, towards the frontier
    ex.arrived(choice.goal)  # looked at from there: not again
    again = ex.choose(END_CORRIDOR, choice.path[-1], EntryPose(0.5, 0.4, 0.0))
    assert again is None or math.hypot(again.goal[0] - choice.goal[0], again.goal[1] - choice.goal[1]) > 0.5


def test_edge_of_reach_off():
    cfg = ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, approach_radius_m=0.05, edge_reach_radius_m=0.0)
    assert Explorer(cfg).choose(END_CORRIDOR, (0.5, 0.4), EntryPose(0.5, 0.4, 0.0)) is None


def test_out_and_back_is_not_stuck_but_hovering_is():
    from explore_logic import FollowConfig, PathFollower
    f = PathFollower(FollowConfig(stuck_window_s=10.0, stuck_min_move_m=0.4))
    f.set_path([(0.0, 0.0), (5.0, 0.0)], 0.0)
    cmd = None
    for t in range(13):  # 1.2 m out and back (a dead end / a new goal behind it)
        x = 0.2 * t if t <= 6 else 0.2 * (12 - t)
        cmd = f.step(float(t), (x, 0.0), 0.0, [])
    assert not cmd.stuck
    for t in range(13, 26):  # then hovering on the spot
        cmd = f.step(float(t), (0.05 * (t % 2), 0.0), 0.0, [])
    assert cmd.stuck
