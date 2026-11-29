"""Grid snapping: SLAM drift measured from the live scan against the 1 m grid."""
import math
import random

import pytest

from nidar_autonomy.arena_grid import Alignment
from nidar_autonomy.grid_snap import GridSnap, SnapConfig, measure, scan_points

HALF = 0.04  # 8 cm panels, as the sim


def maze_segments():
    """A 6 x 5 maze (walls on integer lines, arena frame): outer box plus a
    few inner walls."""
    segs = [(0, 0, 6, 0), (6, 0, 6, 5), (6, 5, 0, 5), (0, 5, 0, 0),
            (1, 0, 1, 4), (3, 2, 5, 2), (3, 4, 5, 4), (3, 3, 3, 4), (5, 2, 5, 4), (1, 3, 3, 3)]
    faces = []
    for x0, y0, x1, y1 in segs:
        if x0 == x1:
            lo, hi = sorted((y0, y1))
            faces += [(x0 - HALF, lo - HALF, x0 - HALF, hi + HALF), (x0 + HALF, lo - HALF, x0 + HALF, hi + HALF)]
        else:
            lo, hi = sorted((x0, x1))
            faces += [(lo - HALF, y0 - HALF, hi + HALF, y0 - HALF), (lo - HALF, y0 + HALF, hi + HALF, y0 + HALF)]
    return faces


SEGS = maze_segments()


def scan_at(x, y, yaw, n=360, noise=0.01, seed=0, segs=SEGS):
    """Ranges seen from the TRUE pose (arena frame = map frame here)."""
    rng = random.Random(seed)
    ranges = []
    for i in range(n):
        a = -math.pi + i * 2 * math.pi / n
        dx, dy = math.cos(a + yaw), math.sin(a + yaw)
        best = math.inf
        for px, py, qx, qy in segs:
            ex, ey = qx - px, qy - py
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            wx, wy = px - x, py - y
            t = (wx * ey - wy * ex) / den
            s = (wx * dy - wy * dx) / den
            if t > 0 and 0 <= s <= 1:
                best = min(best, t)
        ranges.append(best + rng.gauss(0, noise) if best < 12 else math.inf)
    return scan_points(ranges, -math.pi, 2 * math.pi / n, 0.15, 12.0)


AL = Alignment(0.0, 0.0, 0.0, 1000)
TRUE = (2.5, 1.5, 0.3)  # in the corridor-ish middle


def run(snap, drift, scans=150, true=TRUE, al=AL, segs=SEGS):
    x, y, yaw = true
    pts = scan_at(x, y, yaw, segs=segs)
    for _ in range(scans):
        snap.update(al, (x + drift[0], y + drift[1], yaw), pts)


@pytest.mark.parametrize("drift", [(0.0, 0.0), (0.25, -0.15), (-0.35, 0.3)])
def test_measure_sees_the_drift(drift):
    x, y, yaw = TRUE
    m = measure(AL, (x + drift[0], y + drift[1], yaw), scan_at(x, y, yaw))
    assert m.du == pytest.approx(drift[0], abs=0.03)
    assert m.dv == pytest.approx(drift[1], abs=0.03)


def test_snap_converges_and_corrects_the_pose():
    snap = GridSnap()
    drift = (0.3, -0.2)
    run(snap, drift)
    assert snap.drift == pytest.approx(drift, abs=0.03)
    cx, cy = snap.corrected(TRUE[0] + drift[0], TRUE[1] + drift[1])
    assert (cx, cy) == pytest.approx(TRUE[:2], abs=0.03)
    # the entry (true (0.5, -0.4)) is where the SLAM pose will read entry + drift
    assert snap.to_slam(0.5, -0.4) == pytest.approx((0.8, -0.6), abs=0.03)


def test_rotated_arena_frame():
    th = math.radians(17.0)
    al = Alignment(th, 0.3, 0.7, 1000)
    # map frame: arena point (u, v) -> map R(th)(u + 0.3 ... ) -- build the scan
    # in the arena frame and turn both pose and drift into the map frame
    x, y, yaw = TRUE
    pts = scan_at(x, y, yaw)
    du, dv = 0.2, 0.1
    u, v = x + 0.3 + du, y + 0.7 + dv  # lines at offset 0.3 / 0.7
    mx, my = al.to_map(u, v)
    snap = GridSnap()
    for _ in range(150):
        snap.update(al, (mx, my, yaw + th), pts)
    assert (snap.du, snap.dv) == pytest.approx((du, dv), abs=0.03)


def test_bounded_steps_no_jumps():
    snap = GridSnap()
    x, y, yaw = TRUE
    pts = scan_at(x, y, yaw)
    last = (0.0, 0.0)
    for _ in range(100):
        snap.update(AL, (x + 0.15, y, yaw), pts)
        d = snap.drift
        assert abs(d[0] - last[0]) <= snap.cfg.max_step_m + 1e-9
        last = d
    assert snap.drift[0] == pytest.approx(0.15, abs=0.02)


def test_far_measurement_needs_confirmation():
    snap = GridSnap(SnapConfig(jump_confirm=5))
    x, y, yaw = TRUE
    pts = scan_at(x, y, yaw)
    for _ in range(4):  # a single burst far off: ignored
        snap.update(AL, (x + 0.35, y, yaw), pts)
    assert snap.drift[0] == 0.0
    for _ in range(200):
        snap.update(AL, (x + 0.35, y, yaw), pts)
    assert snap.drift[0] == pytest.approx(0.35, abs=0.03)


def test_bounded_total():
    snap = GridSnap(SnapConfig(max_drift_m=0.2))
    run(snap, (0.4, 0.0))
    assert abs(snap.drift[0]) <= 0.2 + 1e-9


def test_walls_off_the_grid_give_no_correction():
    """The arena may not be a 1 m grid (rulebook: it may vary): a 1.2 m
    grid -> no estimate anywhere, the correction stays at zero."""
    segs = []
    for k in range(9):
        o = k * 1.2 + 0.1
        segs.append((o - HALF, -1.0, o - HALF, 10.0))
        segs.append((-1.0, o - HALF, 10.0, o - HALF))
    snap = GridSnap()
    for xx, yy in ((2.2, 2.1), (3.1, 1.9), (1.4, 3.6), (4.3, 4.9), (5.5, 3.0), (6.8, 6.7)):
        pts = scan_at(xx, yy, 0.0, segs=segs)
        for _ in range(30):
            snap.update(AL, (xx, yy, 0.0), pts)
    assert snap.drift == (0.0, 0.0)


def test_no_alignment_or_weak_alignment_does_nothing():
    snap = GridSnap()
    pts = scan_at(*TRUE)
    assert snap.update(None, TRUE, pts) is None
    assert snap.update(Alignment(0.0, 0.0, 0.0, 50), TRUE, pts) is None
    assert snap.drift == (0.0, 0.0)


def test_yaw_drift_is_removed_before_the_offsets():
    x, y, yaw = TRUE
    pts = scan_at(x, y, yaw)
    m = measure(AL, (x + 0.2, y - 0.1, yaw + math.radians(2.0)), pts)
    assert math.degrees(m.yaw) == pytest.approx(2.0, abs=0.5)
    assert m.du == pytest.approx(0.2, abs=0.05)
    assert m.dv == pytest.approx(-0.1, abs=0.05)
