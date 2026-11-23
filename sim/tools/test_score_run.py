"""score_run.py maths on a synthetic flight up the Annexure 5 entry corridor.

World convention (make_annex5_world.py): the entry gap is the middle of the
south wall of cell (col 0, row 14) at x = 0, y = 0.5; the drone takes off at
the origin, 0.5 m outside. Cell (0, 14) is centred at (0, 1), cell (0, 13) at
(0, 2); a wall closes the north side of (0, 13) at y = 2.5, and walls run along
x = -0.5 (outer) and x = +0.5 beside row 14.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_run as sr  # noqa: E402

Z0 = 0.195


def flight(points, z=1.0, dt=0.1):
    """Ground at the start, climb, fly through points, land back at the start."""
    rows, t = [], 0.0
    rows.append((t, 0.0, 0.0, Z0))
    for x, y in points:
        t += dt
        rows.append((t, x, y, z))
    t += dt
    rows.append((t, 0.0, 0.0, Z0))
    return rows


def straight(y_end, step=0.05):
    n = int(round(y_end / step))
    path = [(0.0, i * step) for i in range(n + 1)]
    return path + path[::-1]


def test_maze_geometry():
    m = sr.load_annex5()
    assert (m.cols, m.rows) == (15, 15)
    assert m.cell_of(0.0, 1.0) == (0, 14)
    assert m.cell_of(0.0, 2.0) == (0, 13)
    assert m.cell_of(0.0, 0.0) is None            # the launch area is outside the arena
    assert m.cell_centre(0, 14) == (0.0, 1.0)


def test_straight_up_the_entry_corridor():
    m = sr.load_annex5()
    s = sr.score(flight(straight(2.0)), m)
    assert s["flew"]
    assert set(map(tuple, s["visited"])) == {(0, 14), (0, 13)}
    # centre line of a 1 m corridor: 0.5 m to the wall centre line, minus half the 8 cm panel
    assert math.isclose(s["min_wall_clearance_m"], 0.5 - sr.WALL_THICKNESS / 2, abs_tol=1e-6)
    assert s["returned"]
    assert s["seen_cells"] >= s["visited_cells"]


def test_hugging_a_wall_is_reported():
    m = sr.load_annex5()
    path = [(0.0, 0.3), (0.0, 0.8), (0.3, 1.0), (0.0, 1.2)] + [(0.0, 0.3)]
    s = sr.score(flight(path), m)
    # (0.3, 1.0) is 0.2 m from the wall at x = 0.5 -> 0.16 m to its face
    assert math.isclose(s["min_wall_clearance_m"], 0.16, abs_tol=1e-6)
    assert s["min_clearance_at"]["cell"] == (0, 14)


def test_never_left_the_ground():
    m = sr.load_annex5()
    s = sr.score([(0.0, 0.0, 0.0, Z0), (5.0, 0.01, 0.0, Z0 + 0.1)], m)
    assert not s["flew"] and s["visited_cells"] == 0


def test_not_returning_is_flagged():
    m = sr.load_annex5()
    rows = flight(straight(2.0))[:-1] + [(99.0, 0.0, 2.0, Z0)]   # lands in cell (0, 13)
    assert not sr.score(rows, m)["returned"]


def test_parse_gz_message():
    msg = """header {
  stamp {
    sec: 149
    nsec: 209000000
  }
}
pose {
  name: "nidar_drone"
  id: 232
  position {
    x: 0.5
    z: 1.25
  }
  orientation {
    z: 0.70710678
    w: 0.70710678
  }
}
pose {
  name: "iris_with_standoffs"
  position {
    x: 9
  }
}
"""
    t, x, y, z, yaw = sr.parse_message(msg)
    assert math.isclose(t, 149.209)
    assert (x, y, z) == (0.5, 0.0, 1.25)                # missing y = 0 (protobuf text)
    assert math.isclose(yaw, math.pi / 2, abs_tol=1e-6)


def test_nidar_sim_walls_load():
    m = sr.load_sdf_walls()
    assert len(m.segments) >= 10
