"""Unit tests for explore_logic.py: planning grid, path, follower."""
import math

import pytest

from explore_logic import (
    EntryPose, ExploreConfig, Explorer, FollowConfig, PathFollower, PlanningGrid, WallMemory, plan_path,
    scan_slide,
)


def grid_from_rows(rows, res=0.1, origin=(0.0, 0.0)):
    """rows[0] is the TOP row as drawn; '#' wall, '.' free, '?' unknown."""
    h, w = len(rows), len(rows[0])
    data = []
    for r in range(h):
        line = rows[h - 1 - r]
        data += [100 if ch == "#" else 0 if ch == "." else -1 for ch in line]
    return {"info": {"resolution": res, "width": w, "height": h,
                     "origin": {"position": {"x": origin[0], "y": origin[1]}}}, "data": data}


CORRIDOR = grid_from_rows(["#" * 30] + ["#" + "." * 28 + "#"] * 10 + ["#" * 30])  # 1 m wide corridor


class TestPlanningGrid:
    def test_inflation_keeps_the_middle_of_a_1m_corridor(self):
        g = PlanningGrid(CORRIDOR, ExploreConfig(hard_clearance_m=0.3))
        mid_row = 6  # y = 0.65 m, middle of the corridor
        assert g.free((15, mid_row))
        assert not g.free((15, 2))  # 0.2 m from the wall line: inside the inflation
        assert not g.free((15, 10))

    def test_airmouse_clearance_still_fits_a_1m_corridor(self):
        # 450 mm frame + 9 in props + guards: radius ~0.34-0.36 m (real CONFIG uses 0.30 + the scan keep-out, mission.py)
        g = PlanningGrid(CORRIDOR, ExploreConfig(hard_clearance_m=0.36))
        free_rows = [r for r in range(g.height) if g.free((15, r))]
        assert free_rows, "0.36 m hard clearance closed a 1 m corridor"
        assert all(4 <= r <= 7 for r in free_rows)  # only the middle strip

    def test_too_much_clearance_closes_the_corridor(self):
        g = PlanningGrid(CORRIDOR, ExploreConfig(hard_clearance_m=0.6))
        assert not any(g.free((15, r)) for r in range(g.height))

    def test_unknown_is_blocked(self):
        g = PlanningGrid(grid_from_rows(["....", "????", "...."]), ExploreConfig(hard_clearance_m=0.0))
        assert not g.free((1, 1))
        assert g.free((1, 0))

    def test_behind_the_start_line_is_blocked(self):
        open_ = grid_from_rows(["." * 40] * 40, origin=(-2.0, -2.0))
        entry = EntryPose(0.0, 0.0, math.pi / 2)  # facing +y: "behind" = y < 0
        g = PlanningGrid(open_, ExploreConfig(hard_clearance_m=0.0, behind_start_m=0.5), entry)
        assert g.free(g.cell((0.0, -0.4)))
        assert not g.free(g.cell((0.0, -0.8)))
        assert g.free(g.cell((0.0, 1.5)))

    def test_plan_path_through_corridor(self):
        g = PlanningGrid(CORRIDOR, ExploreConfig(hard_clearance_m=0.3))
        path = plan_path(g, (0.5, 0.6), (2.5, 0.6), 1.0)
        assert path is not None
        assert path[0] == (0.5, 0.6)
        assert all(0.4 <= y <= 0.8 for _, y in path[1:])


class TestExplorer:
    def test_picks_a_frontier_and_blacklists_unreachable_ones(self):
        rows = ["#" * 30] + ["#" + "." * 18 + "?" * 10 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3))
        choice = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        assert choice is not None
        assert choice.goal[0] > 1.5  # the unknown end of the corridor
        assert choice.path[-1][0] > 1.2

    def test_nothing_to_explore_in_a_closed_room(self):
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3))
        assert ex.choose(CORRIDOR, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0)) is None


class TestGoalCommitment:
    # 1 m corridor, unknown at both ends; the drone at x = 2.4 is ~1.7 m
    # (path) from the left frontier and ~3.1 m from the right one, its goal.
    ROWS = ["#" * 62] + ["#" + "?" * 5 + "." * 50 + "?" * 5 + "#"] * 10 + ["#" * 62]
    POSE = (2.4, 0.6)

    def _choose(self, margin, goal=(5.65, 0.6), blacklist_goal=False):
        cfg = ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, hysteresis_bonus=0.0,
                            goal_switch_margin_m=margin, behind_start_m=10.0)
        ex = Explorer(cfg)
        ex.goal = goal
        if blacklist_goal:
            for _ in range(cfg.max_failures):
                ex.fail(goal)
            ex.goal = goal
        return ex, ex.choose(grid_from_rows(self.ROWS), self.POSE, EntryPose(*self.POSE, 0.0))

    def test_keeps_the_current_goal_unless_a_path_is_clearly_shorter(self):
        ex, choice = self._choose(1.5)
        assert choice.goal[0] > 5.0 and ex.goal == choice.goal  # stays with the right end
        _, choice = self._choose(0.5)
        assert choice.goal[0] < 1.0  # 1.4 m shorter > 0.5 m margin: switch

    def test_off_is_the_old_policy(self):
        _, choice = self._choose(None)
        assert choice.goal[0] < 1.0

    def test_blacklisted_or_vanished_goal_is_not_kept(self):
        _, choice = self._choose(1.5, goal=(5.55, 0.6), blacklist_goal=True)
        assert choice.goal[0] < 1.0
        _, choice = self._choose(1.5, goal=(3.5, 0.6))  # no frontier there any more
        assert choice.goal[0] < 1.0


class TestFollower:
    def test_carrot_is_lookahead_along_the_path(self):
        f = PathFollower(FollowConfig(lookahead_m=0.6, repulsion_radius_m=0.0))
        f.set_path([(0.0, 0.0), (3.0, 0.0)], 0.0)
        cmd = f.step(0.0, (1.0, 0.0), 0.0, [])
        assert cmd.target == pytest.approx((1.6, 0.0))
        assert not cmd.reached

    def test_carrot_waits_at_the_corner_then_turns(self):
        f = PathFollower(FollowConfig(lookahead_m=1.0, repulsion_radius_m=0.0))
        f.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)], 0.0)
        cmd = f.step(0.0, (0.5, 0.0), 0.0, [])
        assert cmd.target == pytest.approx((1.0, 0.0))  # no cutting inside the 90 deg turn
        cmd = f.step(0.5, (0.85, 0.0), 0.0, [])  # within corner_reach_m: go round it
        assert cmd.target == pytest.approx((1.0, 0.85))
        assert cmd.yaw == pytest.approx(math.radians(15))  # turns gradually (<= 30 deg/s)
        for t in range(2, 12):
            cmd = f.step(0.5 * t, (0.85, 0.0), 0.0, [])
        assert cmd.yaw == pytest.approx(math.atan2(0.85, 0.15))  # then holds the travel direction

    def test_yaw_hold_keeps_the_heading_round_a_corner(self):
        f = PathFollower(FollowConfig(lookahead_m=1.0, repulsion_radius_m=0.0, yaw_mode="hold"))
        f.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)], 0.0)
        f.step(0.0, (0.5, 0.0), 0.3, [])
        for t in range(1, 12):
            cmd = f.step(0.5 * t, (0.85, 0.0), 0.3, [])
        assert cmd.target == pytest.approx((1.0, 0.85))  # still goes round the corner
        assert cmd.yaw == pytest.approx(0.3)  # without turning the nose

    def test_stair_steps_are_not_corners(self):
        """A* 45 deg jogs (0.1 m) are not sharp turns: the carrot runs on."""
        f = PathFollower(FollowConfig(lookahead_m=0.6, repulsion_radius_m=0.0))
        path = [(0.0, 0.0), (0.5, 0.0), (0.6, 0.1), (1.5, 0.1)]
        f.set_path(path, 0.0)
        cmd = f.step(0.0, (0.2, 0.0), 0.0, [])
        assert cmd.target[0] > 0.7

    def test_reached_at_the_end(self):
        f = PathFollower(FollowConfig())
        f.set_path([(0.0, 0.0), (1.0, 0.0)], 0.0)
        assert f.step(0.0, (0.9, 0.0), 0.0, []).reached

    def test_wall_pushes_the_setpoint_away(self):
        f = PathFollower(FollowConfig(lookahead_m=0.6))
        f.set_path([(0.0, 0.0), (3.0, 0.0)], 0.0)
        cmd = f.step(0.0, (1.0, 0.0), 0.0, [(1.0, 0.3)])  # wall 0.3 m to the left
        assert cmd.target[1] < 0.0

    def test_stuck_after_no_progress(self):
        f = PathFollower(FollowConfig(stuck_window_s=10.0, stuck_min_move_m=0.4))
        f.set_path([(0.0, 0.0), (5.0, 0.0)], 0.0)
        stuck = False
        for t in range(12):
            f.set_path([(0.0, 0.0), (5.0, 0.0)], float(t))  # replans must not hide it
            stuck = f.step(float(t), (0.1, 0.0), 0.0, []).stuck
        assert stuck

    def test_not_stuck_while_moving(self):
        f = PathFollower(FollowConfig(stuck_window_s=10.0))
        f.set_path([(0.0, 0.0), (10.0, 0.0)], 0.0)
        for t in range(12):
            cmd = f.step(float(t), (0.4 * t, 0.0), 0.0, [])
        assert not cmd.stuck


class TestCartographerValues:
    def test_frontiers_found_on_probability_values(self):
        """Cartographer never writes exactly 0 for free space: a corridor
        of 12s next to unknown must still have a frontier."""
        rows = ["#" * 30] + ["#" + "." * 18 + "?" * 10 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        grid["data"] = [12 if v == 0 else (70 if v == 100 else v) for v in grid["data"]]
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3))
        choice = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        assert choice is not None and choice.goal[0] > 1.5

    def test_reached_frontier_is_not_chosen_again(self):
        rows = ["#" * 30] + ["#" + "." * 18 + "?" * 10 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3))
        first = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        ex.arrived((first.goal[0] + 0.2, first.goal[1] - 0.1))  # jittered: still the same spot
        assert ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0)) is None


# --------------------------------------------------------------------------- 1 m corridors
# Rulebook Annexure 5: 1 m corridors and a 1 m entry gap. A wall drawn in the
# map is one 0.1 m cell; "1 m wide" = 10 free cells between the wall cells.

AIRMOUSE = ExploreConfig(hard_clearance_m=0.36, soft_clearance_m=0.60)
LONG_CORRIDOR = grid_from_rows(["#" * 60] + ["#" + "." * 58 + "#"] * 10 + ["#" * 60])  # 1 m x 5.8 m
CENTRE_Y = 0.6  # wall cell centres at y = 0.05 and 1.15


def _samples(path, step=0.05):
    """Points every `step` m along the path."""
    pts = []
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        pts += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
    return pts + [path[-1]]


def _with_doorway(gap_cells):
    """2 m room above a 1 m corridor; the wall between has a gap of
    `gap_cells` free cells (0.1 m each), centred at x = 2.0 m."""
    w = 40
    rows = ["#" * w] + ["#" + "." * (w - 2) + "#"] * 20  # room: 2 m tall
    left = (w - gap_cells) // 2
    rows += ["#" * left + "." * gap_cells + "#" * (w - left - gap_cells)]  # the dividing wall
    rows += ["#" + "." * (w - 2) + "#"] * 10 + ["#" * w]  # corridor: 1 m tall
    return grid_from_rows(rows)


class TestCorridors:
    def test_clean_1m_corridor_is_flown_down_the_middle(self):
        g = PlanningGrid(LONG_CORRIDOR, AIRMOUSE)
        path = plan_path(g, (0.5, 0.45), (5.5, 0.75), 1.0)  # start/goal off-centre on purpose
        assert path is not None, "hard clearance closed a clean 1 m corridor"
        straight = [p for p in _samples(path) if 1.2 <= p[0] <= 4.8]
        assert straight
        assert max(abs(y - CENTRE_Y) for _, y in straight) <= 0.1

    def test_1m_corridor_with_noisy_walls_is_still_open(self):
        import random
        rng = random.Random(7)
        rows = [list(r) for r in ["#" * 60] + ["#" + "." * 58 + "#"] * 10 + ["#" * 60]]
        for col in range(1, 59):  # Cartographer thickens a wall by a cell here and there
            if rng.random() < 0.5:
                rows[1][col] = "#"  # top wall one cell into the corridor
            if rng.random() < 0.5:
                rows[10][col] = "#"  # bottom wall one cell into the corridor
        g = PlanningGrid(grid_from_rows(["".join(r) for r in rows]), AIRMOUSE)
        path = plan_path(g, (0.5, 0.6), (5.5, 0.6), 1.0)
        assert path is not None, "a one-cell-thicker wall closed the 1 m corridor"
        assert path[-1][0] > 5.2

    def test_0_6m_gap_is_not_flyable(self):
        g = PlanningGrid(_with_doorway(6), AIRMOUSE)  # 0.6 m between the wall cells
        assert plan_path(g, (2.0, 0.6), (2.0, 2.2), 0.3) is None

    def test_1m_doorway_into_a_2x2_room_is_reachable(self):
        g = PlanningGrid(_with_doorway(10), AIRMOUSE)
        path = plan_path(g, (0.6, 0.6), (2.0, 2.2), 0.3)
        assert path is not None, "a 1 m doorway into the room was blocked"
        assert math.hypot(path[-1][0] - 2.0, path[-1][1] - 2.2) < 0.3
        # through the doorway, near its middle (x = 2.0 m)
        door = [p for p in _samples(path) if 1.05 <= p[1] <= 1.25]
        assert door and all(abs(x - 2.0) <= 0.15 for x, _ in door)

    def test_entry_gap_snaps_from_outside(self):
        """The drone starts 0.5 m outside the 1 m entry gap (Annexure 5):
        its start snaps onto the open cells and a path goes in."""
        g = PlanningGrid(_with_doorway(10), AIRMOUSE)
        path = plan_path(g, (2.0, 0.85), (2.0, 2.2), 1.0)  # 0.35 m short of the gap, in the 'no fly' band
        assert path is not None


# --------------------------------------------------------------------------- 2026-11-25 overnight fixes

class TestEntryFunnel:
    def test_hall_beside_the_entry_is_out_of_bounds(self):
        # The drone starts in the launch box just OUTSIDE the entry gap: the
        # strip beside it along the arena's outer wall is the hall, not the
        # arena (2D sim: it explored that first, 2 % coverage).
        open_ = grid_from_rows(["." * 60] * 40, origin=(-3.0, -1.0))
        entry = EntryPose(0.0, 0.0, math.pi / 2)  # facing +y
        cfg = ExploreConfig(hard_clearance_m=0.0, entry_funnel_depth_m=0.7, entry_funnel_halfwidth_m=0.8)
        g = PlanningGrid(open_, cfg, entry)
        assert g.free(g.cell((0.3, 0.3)))  # in the funnel, through the gap
        assert not g.free(g.cell((2.0, 0.3)))  # beside the entry: hall
        assert not g.free(g.cell((-2.0, 0.0)))
        assert g.free(g.cell((2.0, 1.5)))  # past the entry wall: arena


class TestApproachGoal:
    def test_frontier_behind_a_not_sure_strip_is_approached(self):
        # free | unknown strip | free pocket | unknown: the frontier's nearest
        # free cell is the disconnected pocket. The explorer must fly to the
        # reachable side of the strip, not blacklist the frontier.
        row = "#" + "." * 14 + "?" * 4 + "." * 6 + "?" * 14 + "#"
        rows = ["#" * len(row)] + [row] * 10 + ["#" * len(row)]
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, approach_radius_m=2.5))
        choice = ex.choose(grid_from_rows(rows), (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        assert choice is not None
        assert choice.path[-1][0] < 1.6  # stops on the reachable side of the strip
        assert not ex.blacklist


class TestLineOfSight:
    def test_carrot_behind_a_wall_end_is_pulled_back(self):
        # U-turn round the end of a wall: 1 m corridors either side of a wall
        # that stops 1 m short of the far wall. A 0.6 m carrot past the turn
        # would sit behind the wall end; the straight line to it must not be used.
        rows = (["#" * 32]
                + ["#" + "." * 30 + "#"] * 10
                + ["#" + "." * 20 + "#" * 11] * 1
                + ["#" + "." * 30 + "#"] * 10
                + ["#" * 32])
        g = PlanningGrid(grid_from_rows(rows), ExploreConfig(hard_clearance_m=0.36, soft_clearance_m=0.6))
        path = plan_path(g, (2.6, 0.6), (2.6, 1.7), 1.0)  # lower corridor -> round the wall end -> upper
        assert path is not None
        f = PathFollower(FollowConfig(lookahead_m=1.2, corner_turn_deg=170.0))  # corners off: LOS alone
        f.set_path(path, 0.0)
        pose = (1.9, 0.6)  # just before the wall end, lower corridor
        cmd = f.step(0.0, pose, 0.0, [], g.segment_clearance)
        assert g.segment_clearance(pose, cmd.target) >= 0.36


class TestWallMemory:
    """Gazebo annex5 run 081801: SLAM drift carved a mapped wall out of the
    /map (72 -> 38) and the path went through it."""

    @staticmethod
    def _with(rows_value, base=CORRIDOR, row=0):
        g = {"info": base["info"], "data": list(base["data"])}
        w = g["info"]["width"]
        for c in range(1, w - 1):
            g["data"][row * w + c] = rows_value
        return g

    def test_carved_wall_is_kept(self):
        cfg = ExploreConfig(hard_clearance_m=0.3)
        mem = WallMemory()
        PlanningGrid(CORRIDOR, cfg, None, mem)  # bottom wall seen solid (100)
        carved = self._with(38)  # later map: bottom wall eroded to "free-ish"
        assert not PlanningGrid(carved, cfg).occupied[15]  # without memory: gone
        g = PlanningGrid(carved, cfg, None, mem)
        assert g.occupied[15] and g.remembered > 0
        assert not g.free((15, 2))  # still inflated next to the wall

    def test_clearly_free_forgets(self):
        cfg = ExploreConfig(hard_clearance_m=0.3)
        mem = WallMemory()
        PlanningGrid(CORRIDOR, cfg, None, mem)
        g = PlanningGrid(self._with(5), cfg, None, mem)
        assert not g.occupied[15]
        g2 = PlanningGrid(self._with(38), cfg, None, mem)
        assert not g2.occupied[15]  # forgotten for good once seen clearly free

    def test_unknown_does_not_forget(self):
        cfg = ExploreConfig(hard_clearance_m=0.3)
        mem = WallMemory()
        PlanningGrid(CORRIDOR, cfg, None, mem)
        g = PlanningGrid(self._with(-1), cfg, None, mem)
        assert g.occupied[15]

    def test_survives_map_growth(self):
        cfg = ExploreConfig(hard_clearance_m=0.3)
        mem = WallMemory()
        PlanningGrid(CORRIDOR, cfg, None, mem)
        # same world, the map grew by 5 cells to the left/bottom (origin moves)
        rows = ["#" * 30] + ["#" + "." * 28 + "#"] * 10 + ["#" + "." * 28 + "#"]
        rows = [("?" * 5) + r for r in rows] + ["?" * 35] * 5
        grown = grid_from_rows(rows, origin=(-0.5, -0.5))
        w = grown["info"]["width"]
        for c in range(6, 34):
            grown["data"][5 * w + c] = 38  # old bottom wall row (world y 0.05), carved
        g = PlanningGrid(grown, cfg, None, mem)
        # the old bottom wall (world y 0.05) is now carved but remembered
        assert g.occupied[g.cell((1.5, 0.05))[1] * g.width + g.cell((1.5, 0.05))[0]]

    def test_off_by_config(self):
        cfg = ExploreConfig(hard_clearance_m=0.3, wall_memory_at=0)
        mem = WallMemory()
        PlanningGrid(CORRIDOR, cfg, None, mem)
        assert not PlanningGrid(self._with(38), cfg, None, mem).occupied[15]


class TestScanSectors:
    def test_closest_per_sector(self):
        from explore_logic import scan_sector_points
        # 720 beams, a wall 0.4 m to the left (y = +0.4), nothing else
        n = 720
        inc = 2 * math.pi / n
        ranges = []
        for k in range(n):
            a = -math.pi + k * inc
            s = math.sin(a)
            ranges.append(0.4 / s if s > 0.05 else float("inf"))
        pts = scan_sector_points(ranges, -math.pi, inc, 0.2, 12.0, 5.0)
        assert 30 <= len(pts) <= 72
        assert all(abs(y - 0.4) < 1e-6 for _, y in pts)
        near = [p for p in pts if math.hypot(*p) < 0.6]
        assert 10 <= len(near) <= 30  # about as many points as 0.1 m map wall cells

    def test_ignores_too_close_and_invalid(self):
        from explore_logic import scan_sector_points
        pts = scan_sector_points([0.1, float("nan"), 0.0, 13.0, 1.0], 0.0, 0.01, 0.2, 12.0, 5.0)
        assert pts == [(1.0 * math.cos(0.04), 1.0 * math.sin(0.04))]


class TestScanSlide:
    """The live-scan guard on each step (FollowConfig.scan_stop_m)."""

    def test_wall_ahead_stops_the_step_short(self):
        t = scan_slide((0.0, 0.0), (0.6, 0.0), [(0.7, 0.0), (0.7, 0.1), (0.7, -0.1)], 0.45)
        assert t[0] == pytest.approx(0.25, abs=0.02) and abs(t[1]) < 0.05

    def test_already_too_close_ahead_does_not_move_closer(self):
        t = scan_slide((0.0, 0.0), (0.6, 0.0), [(0.3, 0.0)], 0.45)
        assert t[0] <= 1e-9

    def test_side_wall_lets_it_slide_along_and_away(self):
        # 0.39 m from a wall on the left, step nearly parallel and slightly towards it
        wall = [(x / 10, 0.39) for x in range(-5, 12)]
        t = scan_slide((0.0, 0.0), (0.55, 0.03), wall, 0.45)
        assert t[0] > 0.3  # still makes progress along the corridor
        assert t[1] <= 0.03  # and does not get closer to the wall

    def test_g7_return_stall_short_angled_step_still_moves(self):
        # annex5 run 162248: 0.39-0.41 m from the east wall, a 0.13 m carrot
        # 15 deg towards it -- the old stop cut the whole step every tick
        wall = [(0.4, y / 10) for y in range(-8, 5)]
        t = scan_slide((0.0, 0.0), (0.034, -0.126), wall, 0.45)
        assert math.hypot(*t) > 0.1

    def test_centred_in_a_1m_corridor_nothing_changes(self):
        walls = [(x / 10, 0.46) for x in range(-5, 12)] + [(x / 10, -0.46) for x in range(-5, 12)]
        assert scan_slide((0.0, 0.0), (0.6, 0.0), walls, 0.45) == pytest.approx((0.6, 0.0))

    def test_step_round_a_wall_end_keeps_off_the_tip(self):
        # tip 0.3 m ahead, 0.3 m to the side: the step's END is 0.42 m from it
        # but the step passes 0.3 m from it on the way
        tip = (0.3, 0.3)
        t = scan_slide((0.0, 0.0), (0.6, 0.0), [tip], 0.40)
        vx, vy = t
        vv = vx * vx + vy * vy
        u = max(0.0, min(1.0, (tip[0] * vx + tip[1] * vy) / vv))
        assert math.hypot(tip[0] - u * vx, tip[1] - u * vy) >= 0.40 - 1e-6
        assert vx > 0.2  # still moves on, away from the tip

    def test_never_lengthens_the_step(self):
        import random
        rng = random.Random(1)
        for _ in range(200):
            pts = [(rng.uniform(-1, 1), rng.uniform(-1, 1)) for _ in range(8)]
            tgt = (rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6))
            t = scan_slide((0.0, 0.0), tgt, pts, 0.45)
            assert math.hypot(*t) <= math.hypot(*tgt) + 1e-9


class TestRerouteHelpers:
    def test_with_blocked_blocks_a_disc_but_keeps_the_drone(self):
        g = PlanningGrid(CORRIDOR, ExploreConfig(hard_clearance_m=0.3))
        assert g.free(g.cell((1.5, 0.6)))
        b = g.with_blocked([(1.5, 0.6)], 0.3, keep=(1.3, 0.6), keep_radius_m=0.15)
        assert not b.free(b.cell((1.55, 0.6)))
        assert b.free(b.cell((1.3, 0.6)))
        assert g.free(g.cell((1.5, 0.6)))  # the original is untouched
        assert plan_path(b, (0.5, 0.65), (2.5, 0.65), 1.0) is None

    def test_point_ahead_along_the_path(self):
        f = PathFollower(FollowConfig())
        f.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], 0.0)
        assert f.point_ahead((0.2, 0.0), 0.5) == pytest.approx((0.7, 0.0))
        assert f.point_ahead((0.8, 0.0), 0.5) == pytest.approx((1.0, 0.3))


class TestGridThenFrontier:
    def test_frontier_explorer_takes_over_when_the_grid_sees_nothing(self):
        from explore_logic import GridThenFrontierExplorer
        rows = ["#" * 30] + ["#" + "." * 18 + "?" * 10 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        ex = GridThenFrontierExplorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, explore_mode="grid"))
        ex.grid.choose = lambda *a, **k: None  # the grid's edges all read 'closed' (doubled walls)
        choice = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        assert choice is not None and choice.goal[0] > 1.5
        assert ex.active is ex.frontier and ex.fallbacks == 1 and ex.goal == choice.goal
        ex.arrived(choice.goal)
        assert ex.goal is None and choice.goal in ex.frontier.reached

    def test_keeps_the_frontier_goal_while_the_grid_flickers(self):
        """Run 20261129_064349: grid goal / nothing / grid goal ... every
        replan, the frontier explorer's 15 m goal picked in between -- the
        drone stayed put for ~3 min. A frontier goal is flown till reached."""
        from explore_logic import Choice, GridThenFrontierExplorer
        rows = ["#" * 30] + ["#" + "." * 18 + "?" * 10 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        ex = GridThenFrontierExplorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, explore_mode="grid"))
        near = Choice(goal=(0.9, 0.6), path=[(0.5, 0.6), (0.9, 0.6)], frontier_count=2)
        flicker = iter([None, near, None, near])
        ex.grid.choose = lambda *a, **k: next(flicker)
        first = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        assert ex.active is ex.frontier
        for _ in range(3):
            again = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
            assert again.goal == first.goal
        ex.arrived(first.goal)  # reached: the grid's turn again
        assert ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0)) == near

    def test_complete_only_when_both_see_nothing(self):
        from explore_logic import GridThenFrontierExplorer
        ex = GridThenFrontierExplorer(ExploreConfig(hard_clearance_m=0.3, explore_mode="grid"))
        assert ex.choose(CORRIDOR, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0)) is None


class TestPauses:
    def test_corner_pause_only_when_pauses_are_on(self):
        cfg = FollowConfig(corner_dwell_s=0.7, goal_dwell_s=0.7)
        path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
        f = PathFollower(cfg)
        f.set_path(path, 0.0)
        assert f.step(0.0, (1.0, 0.05), 0.0, []).target is None or f._dwell_until is not None
        home = PathFollower(cfg)
        home.set_path(path, 0.0, pauses=False)
        cmd = home.step(0.0, (1.0, 0.05), 0.0, [])
        assert home._dwell_until is None and cmd.target[1] > 0.1  # carries on round the corner


class TestFrontierByFlyingDistance:
    def test_prefers_the_frontier_that_is_nearer_to_fly_to(self):
        w = 60
        top = ["#" + "?" * 3 + "." * (w - 5) + "#"] * 9
        divider = ["#" * 45 + "." * 14 + "#"] * 2
        bottom = ["#" + "." * (w - 10) + "?" * 8 + "#"] * 9
        rows = ["#" * w] + top + divider + bottom + ["#" * w]
        grid = grid_from_rows(rows)
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, sweep_radius_m=50.0))
        choice = ex.choose(grid, (0.8, 0.5), EntryPose(0.8, 0.5, 0.0))
        assert choice is not None
        # the unknown strip above the divider is ~1.2 m away in a straight
        # line but ~10 m to fly; the one at the end of this corridor ~4.5 m
        assert choice.goal[0] > 4.0 and choice.goal[1] < 1.0


class TestSecondChance:
    def test_forgive_brings_back_struck_out_frontiers(self):
        rows = ["#" * 30] + ["#" + "." * 18 + "?" * 10 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3))
        first = ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0))
        for _ in range(5):
            ex.fail(first.goal)  # struck out (stuck there several times)
        assert ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0)) is None
        ex.forgive()
        assert ex.choose(grid, (0.5, 0.6), EntryPose(0.5, 0.6, 0.0)) is not None

    def test_unreachable_for_now_is_no_strike(self):
        # frontier behind an unknown band: no approach cell now
        rows = ["#" * 30] + ["#" + "." * 8 + "?" * 20 + "#"] * 10 + ["#" * 30]
        grid = grid_from_rows(rows)
        ex = Explorer(ExploreConfig(hard_clearance_m=0.3, min_frontier_cells=3, approach_radius_m=0.2))
        for _ in range(4):
            ex.choose(grid, (0.4, 0.6), EntryPose(0.4, 0.6, 0.0))
        assert not ex.blacklist


class TestLeadKeepout:
    """Momentum: where the drone will be in scan_lead_s must keep scan_stop_m
    from the returns too (annex5 run 20261129_024816, t=593: 0.29 m)."""

    def test_no_push_when_the_predicted_spot_is_clear(self):
        from explore_logic import lead_keepout
        pts = [(0.0, -0.46), (0.0, 0.46)]  # a 1 m corridor's walls beside the drone
        assert lead_keepout((0.2, 0.0), (0.6, 0.0), pts, 0.40, 0.3) == (0.6, 0.0)

    def test_pushes_the_setpoint_away_from_where_momentum_goes(self):
        from explore_logic import lead_keepout, scan_slide
        # drone at (0, 0) moving south at 0.4 m/s; the setpoint turns west past
        # a wall end at (-0.3, -0.45). The straight step keeps the keep-out ...
        tip = [(-0.3, -0.45)]
        target = scan_slide((0.0, 0.0), (-0.54, 0.0), tip, 0.40)
        assert target == pytest.approx((-0.54, 0.0))
        # ... but 0.5 s of south-westward motion lands 0.28 m from the tip: push north-east
        ahead = (-0.1, -0.25)
        out = lead_keepout(ahead, target, tip, 0.40, 0.3)
        assert out[1] > 0.05 and out[0] > target[0]
        assert math.hypot(out[0] - target[0], out[1] - target[1]) <= 0.3 + 1e-9

    def test_push_is_capped(self):
        from explore_logic import lead_keepout
        out = lead_keepout((0.0, 0.0), (1.0, 0.0), [(0.05, 0.0), (0.0, 0.05)], 0.40, 0.3)
        assert math.hypot(out[0] - 1.0, out[1]) == pytest.approx(0.3)
