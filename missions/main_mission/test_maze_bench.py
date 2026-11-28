"""The maze bench's numpy PlanningGrid builds exactly what explore_logic's
does (the bench patches it in for speed; the drone runs the original)."""
import dataclasses
import math

import pytest

np = pytest.importorskip("numpy")

import maze_bench as mb  # noqa: E402  (puts sim/tools on the path)
import gen_maze  # noqa: E402
import explore_logic as el  # noqa: E402
from main_mission_logic import MainMission  # noqa: E402


def _maps_from_a_short_run(seed=3, mode="frontier"):
    maze = gen_maze.generate(seed, 12, 12)
    maps = []
    orig = MainMission._planning_grid

    def spy(self, map_grid):
        if not maps or maps[-1][0] is not map_grid:
            maps.append((map_grid, self._entry))
        return orig(self, map_grid)

    MainMission._planning_grid = spy
    mb.use_fast_planning_grid(True)  # only to get the maps quickly; compared below
    try:
        cfg = dataclasses.replace(mb.REAL_CONFIG, flight_limit_s=None, explore_budget_s=150.0)
        mb.run_one(maze, mode, 7, cfg)
    finally:
        MainMission._planning_grid = orig
        mb.use_fast_planning_grid(False)
    return maps


@pytest.mark.parametrize("mode", ["frontier", "grid"])
def test_fast_grid_equals_the_original(mode):
    maps = _maps_from_a_short_run(mode=mode)
    assert len(maps) > 20
    cfg = el.ExploreConfig(hard_clearance_m=0.30, soft_clearance_m=0.60)
    mem_slow, mem_fast = el.WallMemory(), el.WallMemory()
    slow_init = el.PlanningGrid._slow_init
    for k, (m, entry) in enumerate(maps[::3]):
        a = el.PlanningGrid.__new__(el.PlanningGrid)
        slow_init(a, m, cfg, entry, mem_slow)
        b = el.PlanningGrid.__new__(el.PlanningGrid)
        mb.fast_planning_grid_init(b, m, cfg, entry, mem_fast)
        for f in ("res", "width", "height", "origin", "remembered", "peak", "occupied", "seen_free", "blocked"):
            assert getattr(a, f) == getattr(b, f), (k, f)
        assert a.clearance == b.clearance and a.cost == b.cost, k
        assert mem_slow.cells == mem_fast.cells
