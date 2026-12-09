"""Unit tests for main_mission_logic.py -- pure decision logic, no ROS, no
vehicle. The full explore/return flight is covered by test_sim2d.py.

Run from D:\\NidarFiles:  python -m pytest missions/main_mission -q
"""
import math

import pytest

from dataclasses import replace

from main_mission_logic import (
    ABORTED, ARMING, COMPLETE, EXPLORING, FAILED, GUIDED, LAND, LANDING, PILOT_OVERRIDE,
    RETURNING, SETTING_GUIDED, TAKING_OFF, Action, MainConfig, MainMission, Perception, explore_mode_for_start,
)
from nidar_autonomy.vehicle_snapshot import VehicleSnapshot

CFG = MainConfig(takeoff_altitude_m=1.0, low_battery_v=14.5, critical_battery_v=14.0, explore_budget_s=100.0)


def open_room(size=60):
    """10 cm map of an open 6 m room with walls round it, all seen."""
    data = []
    for r in range(size):
        for c in range(size):
            data.append(100 if r in (0, size - 1) or c in (0, size - 1) else 0)
    return {"info": {"resolution": 0.1, "width": size, "height": size,
                     "origin": {"position": {"x": -3.0, "y": -3.0}}}, "data": data}


ROOM = open_room()


def seen(pose=(0.0, 0.0, 0.0), age=0.1, grid=ROOM, map_age=0.5):
    return Perception(grid, map_age, pose, age)


def snap(mode="STABILIZE", armed=False, pos=(0.0, 0.0, 0.0), connected=True, volts=16.0, yaw=0.0, pos_age=0.1):
    return VehicleSnapshot(connected, 0.2, armed, mode, pos, pos_age, volts, 0.5, 0.5, yaw)


def airborne(cfg=CFG):
    """Drive a mission to EXPLORING at t=3; returns the mission."""
    m = MainMission(cfg)
    assert m.start(0, snap(), seen()) == [Action("set_mode", GUIDED)]
    assert m.tick(0.5, snap(mode=GUIDED), seen()) == [Action("arm")]
    assert m.on_result(1.0, "arm", True, "ok") == [Action("takeoff", 1.0)]
    assert m.on_result(1.1, "takeoff", True, "ok") == []
    assert m.tick(2.0, snap(mode=GUIDED, armed=True, pos=(0, 0, 0.4)), seen()) == []
    assert m.state == TAKING_OFF
    actions = m.tick(3.0, snap(mode=GUIDED, armed=True, pos=(0, 0, 0.95)), seen())
    assert m.state == EXPLORING
    assert actions[0] == Action("set_speed", min(CFG.cruise_speed_mps, CFG.calibration_speed_mps))
    assert actions[1].kind == "goto"
    return m


def flying(mode=GUIDED, pos=(0.0, 0.0, 1.0), **kw):
    return snap(mode=mode, armed=True, pos=pos, **kw)


class TestPreflight:
    def test_needs_map_and_slam_pose(self):
        m = MainMission(CFG)
        assert m.start(0, snap(), Perception()) == []
        assert m.state == FAILED
        assert "SLAM map" in m.detail and "SLAM pose" in m.detail

    def test_stale_slam_pose_refused(self):
        m = MainMission(CFG)
        m.start(0, snap(), seen(age=5.0))
        assert m.state == FAILED

    def test_armed_vehicle_refused(self):
        m = MainMission(CFG)
        m.start(0, snap(armed=True), seen())
        assert m.state == FAILED

    def test_low_battery_refused(self):
        m = MainMission(MainConfig(min_battery_voltage_v=15.0))
        m.start(0, snap(volts=14.8), seen())
        assert m.state == FAILED and "battery" in m.detail

    def test_already_guided_goes_straight_to_arm(self):
        m = MainMission(CFG)
        assert m.start(0, snap(mode=GUIDED), seen()) == [Action("arm")]
        assert m.state == ARMING


class TestFlight:
    def test_takeoff_records_entry_and_explores(self):
        m = airborne()
        assert m.status(3.0)["state"] == EXPLORING
        assert m.status(3.0)["distance_to_entry_m"] == 0.0
        assert m.detail.endswith("exploring (frontier mode)")
        assert m._goal_source() == ""  # frontier mode: one explorer, nothing to tell apart

    def test_grid_mode_goal_lines_say_which_explorer_chose(self):
        m = MainMission(replace(CFG, explore=replace(CFG.explore, explore_mode="grid")))
        assert m._goal_source() == ", via grid"
        m._explorer.active = m._explorer.frontier
        assert m._goal_source() == ", via frontier"

    def test_goto_targets_cruise_altitude(self):
        m = airborne()
        actions = m.tick(3.2, flying(), seen())
        assert actions and actions[-1].kind == "goto"
        assert actions[-1].value[2] == pytest.approx(1.0)

    def test_open_room_is_mapped_so_returns_and_lands_at_entry(self):
        m = airborne()
        t = 3.0
        for _ in range(3 * 20):  # no frontier in a fully seen room: 3 tries, ~1 s apart
            t += 1.0
            m.tick(t, flying(), seen())
            if m.state == LANDING:
                break
        assert m.state == LANDING
        assert m._outcome == COMPLETE
        m.tick(t + 5, snap(mode=LAND, armed=False), seen())
        assert m.state == COMPLETE

    def test_map_complete_needs_three_tries_a_second_apart(self):
        m = airborne()
        for i in range(15):  # tries at 3.1 and 4.1 s only
            m.tick(3.0 + 0.1 * (i + 1), flying(), seen())
        assert m.state == EXPLORING
        for i in range(10):  # third try at 5.1 s
            m.tick(4.6 + 0.1 * i, flying(), seen())
        assert m.state in (RETURNING, LANDING)

    def test_time_budget_starts_return(self):
        m = airborne()
        m.tick(3.0 + CFG.explore_budget_s + 1, flying(pos=(2.0, 0.0, 1.0)), seen(pose=(2.0, 0.0, 0.0)))
        assert m.state == RETURNING
        assert "time budget" in m.detail

    def test_geofence_starts_return(self):
        m = airborne(MainConfig(geofence_m=1.5))
        m.tick(4.0, flying(pos=(2.0, 0.0, 1.0)), seen(pose=(2.0, 0.0, 0.0)))
        assert m.state == RETURNING
        assert "geofence" in m.detail

    def test_low_battery_returns_critical_lands(self):
        m = airborne()
        m.tick(4.0, flying(pos=(2.0, 0, 1.0), volts=14.3), seen(pose=(2.0, 0.0, 0.0)))
        assert m.state == EXPLORING  # one low sample: a sag, not yet a return
        m.tick(4.0 + CFG.low_battery_hold_s, flying(pos=(2.0, 0, 1.0), volts=14.3), seen(pose=(2.0, 0.0, 0.0)))
        assert m.state == RETURNING
        assert m.tick(5.0, flying(volts=13.9), seen()) == [Action("set_mode", LAND)]
        assert m.state == LANDING and m._outcome == FAILED

    def test_a_short_battery_sag_does_not_send_it_home(self):
        m = airborne()
        m.tick(4.0, flying(pos=(2.0, 0, 1.0), volts=14.3), seen(pose=(2.0, 0.0, 0.0)))
        m.tick(5.0, flying(pos=(2.0, 0, 1.0), volts=15.0), seen(pose=(2.0, 0.0, 0.0)))
        m.tick(4.0 + CFG.low_battery_hold_s + 0.5, flying(pos=(2.0, 0, 1.0), volts=14.3), seen(pose=(2.0, 0.0, 0.0)))
        assert "low battery" not in m.detail  # (the tiny test room may call itself mapped -- not the battery)

    def test_returning_lands_at_the_entry(self):
        m = airborne()
        m.tick(3.0 + CFG.explore_budget_s + 1, flying(pos=(2.0, 0.0, 1.0)), seen(pose=(2.0, 0.0, 0.0)))
        assert m.state == RETURNING
        actions = m.tick(3.0 + CFG.explore_budget_s + 2, flying(pos=(0.1, 0.1, 1.0)), seen(pose=(0.1, 0.1, 0.0)))
        assert actions == [Action("set_mode", LAND)]
        assert m._outcome == COMPLETE


class TestSafety:
    def test_recall_while_exploring_flies_home(self):
        m = airborne()
        m.recall(4.0, flying(pos=(2.0, 0.0, 1.0)))
        assert m.state == RETURNING
        assert "RECALL" in m.detail
        actions = m.tick(5.0, flying(pos=(0.1, 0.1, 1.0)), seen(pose=(0.1, 0.1, 0.0)))
        assert actions == [Action("set_mode", LAND)]
        assert m._outcome == COMPLETE

    def test_recall_before_arming_is_an_abort(self):
        m = MainMission(CFG)
        m.start(0, snap(mode=GUIDED), seen())
        assert m.recall(0.5, snap(mode=GUIDED)) == [Action("disarm")]
        assert m.state == ABORTED

    def test_radio_loss_while_exploring_flies_home(self):
        m = airborne()
        quiet = Perception(ROOM, 0.5, (2.0, 0.0, 0.0), 0.1, radio_age_s=CFG.radio_loss_return_s + 1)
        m.tick(4.0, flying(pos=(2.0, 0.0, 1.0)), quiet)
        assert m.state == RETURNING
        assert "radio link" in m.detail

    def test_radio_quiet_for_a_moment_or_unknown_keeps_exploring(self):
        m = airborne()
        m.tick(3.2, flying(pos=(0.5, 0.0, 1.0)), Perception(ROOM, 0.5, (0.5, 0.0, 0.0), 0.1, radio_age_s=3.0))
        assert m.state == EXPLORING
        m.tick(3.4, flying(pos=(0.5, 0.0, 1.0)), Perception(ROOM, 0.5, (0.5, 0.0, 0.0), 0.1, radio_age_s=None))
        assert m.state == EXPLORING

    def test_abort_in_flight_lands_where_it_is(self):
        m = airborne()
        assert m.abort(4.0, flying()) == [Action("set_mode", LAND)]
        assert m.state == LANDING
        m.tick(8.0, snap(mode=LAND, armed=False), seen())
        assert m.state == ABORTED

    def test_abort_while_arming_disarms(self):
        m = MainMission(CFG)
        m.start(0, snap(mode=GUIDED), seen())
        assert m.abort(0.5, snap(mode=GUIDED)) == [Action("disarm")]
        assert m.state == ABORTED

    def test_slam_lost_holds_then_lands(self):
        m = airborne()
        hold = m.tick(4.0, flying(), seen(age=9.0))
        assert m.state == EXPLORING and "holding" in m.detail
        assert hold and hold[0].kind == "goto"
        assert m.tick(4.0 + CFG.slam_lost_land_s + 0.5, flying(), seen(age=9.0)) == [Action("set_mode", LAND)]
        assert m.state == LANDING

    def test_lidar_quiet_holds_then_lands(self):
        """A dead LiDAR with a still-fresh SLAM TF (Cartographer extrapolates)
        must not hover until critical battery (review 2026-12-09)."""
        m = airborne()
        quiet = Perception(ROOM, 0.5, (0.0, 0.0, 0.0), 0.1, ((1.0, 0.0),), 2.0)
        m.tick(4.0, flying(), quiet)
        assert m.state == EXPLORING
        assert m.tick(4.0 + CFG.scan_lost_land_s + 0.5, flying(), quiet) == [Action("set_mode", LAND)]
        assert m.state == LANDING and "LiDAR" in m.detail

    def test_lidar_back_before_timeout_keeps_exploring(self):
        m = airborne()
        m.tick(4.0, flying(), Perception(ROOM, 0.5, (0.0, 0.0, 0.0), 0.1, ((1.0, 0.0),), 2.0))
        m.tick(5.0, flying(), Perception(ROOM, 0.5, (0.0, 0.0, 0.0), 0.1, ((1.0, 0.0),), 0.1))
        m.tick(4.0 + CFG.scan_lost_land_s + 1.0, flying(), Perception(ROOM, 0.5, (0.0, 0.0, 0.0), 0.1, ((1.0, 0.0),), 0.1))
        assert m.state in (EXPLORING, RETURNING) and "LiDAR" not in m.detail

    def test_no_lidar_setup_never_lands_for_scan(self):
        m = airborne()
        m.tick(4.0, flying(), seen())
        m.tick(4.0 + CFG.scan_lost_land_s + 1.0, flying(), seen())
        assert m.state == EXPLORING

    def test_slam_recovers_before_timeout(self):
        m = airborne()
        m.tick(4.0, flying(), seen(age=9.0))
        m.tick(5.0, flying(), seen())
        assert m.state == EXPLORING
        m.tick(4.0 + CFG.slam_lost_land_s + 1, flying(), seen())
        assert m.state == EXPLORING

    def test_pilot_mode_switch_stops_commanding(self):
        m = airborne()
        assert m.tick(4.0, flying(mode="LOITER"), seen()) == []
        assert m.state == PILOT_OVERRIDE

    def test_fcu_land_failsafe_followed(self):
        m = airborne()
        assert m.tick(4.0, flying(mode=LAND), seen()) == []
        assert m.state == LANDING and m._outcome == FAILED

    def test_link_loss_lands(self):
        m = airborne()
        assert m.tick(4.0, flying(connected=False), seen()) == [Action("set_mode", LAND)]

    def test_stale_local_position_lands(self):
        m = airborne()
        assert m.tick(4.0, flying(pos_age=3.0), seen()) == [Action("set_mode", LAND)]

    def test_too_high_lands(self):
        m = airborne()
        assert m.tick(4.0, flying(pos=(0, 0, 1.0 + CFG.max_altitude_margin_m + 0.1)), seen()) == [Action("set_mode", LAND)]

    def test_internal_error_in_flight_lands(self):
        m = airborne()
        assert m.internal_error(4.0, "boom") == [Action("set_mode", LAND)]
        assert m._outcome == FAILED

    def test_takeoff_rejected_lands(self):
        m = MainMission(CFG)
        m.start(0, snap(mode=GUIDED), seen())
        m.on_result(1.0, "arm", True, "ok")
        assert m.on_result(1.1, "takeoff", False, "denied") == [Action("set_mode", LAND)]

    def test_no_slam_pose_at_altitude_lands(self):
        m = MainMission(CFG)
        m.start(0, snap(mode=GUIDED), seen())
        m.on_result(1.0, "arm", True, "ok")
        m.on_result(1.1, "takeoff", True, "ok")
        assert m.tick(3.0, flying(pos=(0, 0, 0.95)), seen(age=9.0)) == [Action("set_mode", LAND)]


class TestFrames:
    def test_lasting_jump_between_frames_restarts_the_transform(self):
        """Map frame suddenly rotated 90 deg from local and shifted (e.g. a
        SLAM loop closure) and it stays that way: taken over after
        transform_jump_confirm_s, not averaged in over many seconds."""
        m = airborne()
        # vehicle at local (5, 5) heading +y (pi/2); SLAM says map (0, 0) heading 0.
        # The vehicle isn't turning: the jump is in the pose sources.
        m._last_local_yaw = (3.05, math.pi / 2)
        m.tick(3.1, flying(pos=(5.0, 5.0, 1.0), yaw=math.pi / 2), seen(pose=(0.0, 0.0, 0.0), age=0.0))
        assert m._transform.apply(1.0, 0.0, 0.0)[0] == pytest.approx(1.0, abs=0.01)  # not yet
        a = m.tick(3.1 + CFG.transform_jump_confirm_s + 0.1, flying(pos=(5.0, 5.0, 1.0), yaw=math.pi / 2), seen(pose=(0.0, 0.0, 0.0), age=0.0))
        x, y, yaw = m._transform.apply(1.0, 0.0, 0.0)  # 1 m ahead in the map
        assert (x, y) == pytest.approx((5.0, 6.0), abs=0.01)
        assert yaw == pytest.approx(math.pi / 2, abs=0.01)
        assert a and a[-1].kind == "goto"

    def test_short_disagreement_while_turning_is_ignored(self):
        """A fast turn: the lagging SLAM heading disagrees with the FCU's by
        40 deg for a moment. Must not touch the transform (the sim crash)."""
        m = airborne()
        before = (m._transform.x, m._transform.y, m._transform.yaw)
        for i in range(10):  # heading sweeping at ~60 deg/s, SLAM 40 deg behind
            yaw = 0.1 * i
            m.tick(3.1 + 0.1 * i, flying(yaw=yaw), seen(pose=(0.0, 0.0, yaw - math.radians(40))))
        assert (m._transform.x, m._transform.y, m._transform.yaw) == pytest.approx(before, abs=1e-6)

    def test_small_drift_is_smoothed(self):
        m = airborne(MainConfig(exploration_done_cycles=10_000))  # keep flying
        m.tick(3.1, flying(pos=(0.2, 0.0, 1.0)), seen(age=0.0))  # EKF 0.2 m off the map
        assert m._transform.x == pytest.approx(0.2 * CFG.transform_smoothing, abs=0.005)  # a fraction of it per sample
        for t in range(200):
            m.tick(3.2 + t * 0.1, flying(pos=(0.2, 0.0, 1.0)), seen(age=0.0))
        assert m._transform.x == pytest.approx(0.2, abs=0.01)


class TestFreshMap:
    def test_no_free_space_yet_waits_instead_of_finishing(self):
        """A fresh Cartographer map: everything seen still 'not sure' (here
        unknown). Must hold, not call the map complete and land."""
        m = airborne()
        blank = {"info": ROOM["info"], "data": [-1] * len(ROOM["data"])}
        for i in range(20):
            m.tick(3.1 + i, flying(), seen(grid=blank))
        assert m.state == EXPLORING and "waiting for the map" in m.detail
        m.tick(3.1 + CFG.map_ready_timeout_s + 2, flying(), seen(grid=blank))
        assert m.state == LANDING and m._outcome == FAILED

    def test_already_at_the_entry_lands_complete_without_a_path(self):
        m = airborne()
        blank = {"info": ROOM["info"], "data": [-1] * len(ROOM["data"])}
        m.tick(3.0 + CFG.explore_budget_s + 1, flying(), seen(grid=blank))
        assert m.state == RETURNING
        assert m.tick(3.0 + CFG.explore_budget_s + 2, flying(), seen(grid=blank)) == [Action("set_mode", LAND)]
        assert m._outcome == COMPLETE


class TestSlamLag:
    def test_lagged_slam_pose_is_matched_with_the_fcu_pose_of_that_moment(self):
        """Flying +x at 0.5 m/s with the SLAM pose 0.6 s old: the frames are
        in fact identical, so the transform must stay ~0 (matching the
        newest FCU pose would make it 0.3 m off)."""
        m = airborne(MainConfig(exploration_done_cycles=10_000))
        t = 3.0
        for i in range(200):
            t += 0.1
            x_now = 0.05 * i
            m.tick(t, flying(pos=(x_now, 0.0, 1.0)), seen(pose=(x_now - 0.3, 0.0, 0.0), age=0.6))
        assert abs(m._transform.x) < 0.05 and abs(m._transform.y) < 0.05


class TestSimilarityTransform:
    """Optical flow over-reads distance (~25 % in SITL): the map->local
    transform fits that scale, so setpoints stay right far from where the
    offset was learnt (2026-11-25)."""

    def _feed(self, tr, scale, yaw, off, pts):
        c, s = math.cos(yaw), math.sin(yaw)
        for k, (mx, my) in enumerate(pts):
            lx = scale * (c * mx - s * my) + off[0]
            ly = scale * (s * mx + c * my) + off[1]
            tr.update(k * 0.2, mx, my, 0.3, lx, ly, 0.3 + yaw)

    def test_learns_the_flow_scale(self):
        from main_mission_logic import SimilarityTransform2D
        tr = SimilarityTransform2D(smoothing=0.3, window_s=8.0, min_spread_m=0.5, scale_smoothing=0.2)
        pts = [(0.1 * k, 0.05 * k) for k in range(40)]  # 4 m along a line, 0.2 s apart
        self._feed(tr, 1.25, 0.4, (2.0, -1.0), pts)
        assert tr.scale == pytest.approx(1.25, abs=0.03)
        # a far setpoint lands where the FCU really is for that map point
        lx, ly, _ = tr.apply(5.0, 2.0, 0.0)
        c, s = math.cos(0.4), math.sin(0.4)
        assert lx == pytest.approx(1.25 * (c * 5.0 - s * 2.0) + 2.0, abs=0.15)
        assert ly == pytest.approx(1.25 * (s * 5.0 + c * 2.0) - 1.0, abs=0.15)

    def test_inverse_round_trip(self):
        from main_mission_logic import SimilarityTransform2D
        tr = SimilarityTransform2D(smoothing=0.3)
        tr.yaw, tr.x, tr.y, tr.scale, tr.initialized = 0.7, 1.5, -2.0, 1.2, True
        mx, my, myaw = tr.inverse(*tr.apply(3.0, -1.0, 0.2))
        assert (mx, my, myaw) == pytest.approx((3.0, -1.0, 0.2), abs=1e-9)

    def test_no_scale_from_a_hover(self):
        from main_mission_logic import SimilarityTransform2D
        tr = SimilarityTransform2D(smoothing=0.3, min_spread_m=0.5)
        self._feed(tr, 1.25, 0.0, (0.0, 0.0), [(0.01 * (k % 3), 0.0) for k in range(30)])
        assert tr.scale == 1.0  # a few cm of jitter says nothing about scale


def test_near_walls_prefers_a_fresh_scan():
    from main_mission_logic import MainConfig, MainMission, Perception
    from explore_logic import PlanningGrid, ExploreConfig
    m = MainMission(MainConfig())
    open_ = {"info": {"resolution": 0.1, "width": 40, "height": 40,
                      "origin": {"position": {"x": -2.0, "y": -2.0}}}, "data": [0] * 1600}
    grid = PlanningGrid(open_, ExploreConfig())
    seen = Perception(scan_points=((0.0, 0.4), (3.0, 0.0)), scan_age_s=0.1)
    # drone at (1, 1) facing +y: the LiDAR's +y (left) is the map's -x
    pts = m._near_walls(seen, 1.0, 1.0, math.pi / 2, grid)
    assert len(pts) == 1 and abs(pts[0][0] - 0.6) < 1e-9 and abs(pts[0][1] - 1.0) < 1e-9
    stale = Perception(scan_points=((0.0, 0.4),), scan_age_s=2.0)
    assert m._near_walls(stale, 1.0, 1.0, 0.0, grid) == []  # map has no walls


def test_scan_stop_shortens_a_step_into_a_wall():
    from main_mission_logic import MainConfig, MainMission, Perception
    m = MainMission(MainConfig())
    # wall straight ahead (+x in the LiDAR frame) at 0.7 m, side walls 0.46 m
    seen = Perception(scan_points=((0.7, 0.0), (0.7, 0.1), (0.0, 0.46), (0.3, -0.46)), scan_age_s=0.1)
    tx, ty = m._scan_stop(seen, 0.0, 0.0, 0.0, (0.6, 0.0))
    assert abs(tx - (0.7 - m.config.follow.scan_stop_m)) < 1e-9 and ty == 0.0
    # no step: nothing to cut
    assert m._scan_stop(seen, 0.0, 0.0, 0.0, (0.0, -0.0)) == (0.0, -0.0)
    t = m._scan_stop(Perception(scan_points=((0.0, 0.46),), scan_age_s=0.1), 0.0, 0.0, 0.0, (0.6, 0.0))
    assert t == (0.6, 0.0)
    # rotated: drone facing +y, wall 0.7 m ahead of the LiDAR = map +y
    t = m._scan_stop(seen, 1.0, 1.0, math.pi / 2, (1.0, 1.6))
    assert abs(t[1] - (1.7 - m.config.follow.scan_stop_m)) < 1e-9
    # stale scan: the guard is blind -- hold where it is (review 2026-12-04;
    # it used to fly the full step on)
    assert m._scan_stop(Perception(scan_points=((0.7, 0.0),), scan_age_s=3.0), 0, 0, 0, (0.6, 0.0)) == (0, 0)
    # no LiDAR at all (scan never seen): unchanged
    assert m._scan_stop(Perception(), 0, 0, 0, (0.6, 0.0)) == (0.6, 0.0)


def pillar_room():
    """8 m room (origin -4, -4), a 1 x 2.4 m pillar east of the entry: two
    ways round it, north and south."""
    size = 80
    data = []
    for r in range(size):
        y = -4.0 + (r + 0.5) * 0.1
        for c in range(size):
            x = -4.0 + (c + 0.5) * 0.1
            wall = r in (0, size - 1) or c in (0, size - 1) or (1.6 <= x <= 2.6 and -1.2 <= y <= 1.2)
            data.append(100 if wall else 0)
    return {"info": {"resolution": 0.1, "width": size, "height": size,
                     "origin": {"position": {"x": -4.0, "y": -4.0}}}, "data": data}


def _returning_from(grid, pos, cfg):
    m = MainMission(cfg)
    sn = lambda **kw: snap(**kw)  # noqa: E731
    m.start(0, sn(), seen(grid=grid))
    m.tick(0.5, sn(mode=GUIDED), seen(grid=grid))
    m.on_result(1.0, "arm", True, "ok")
    m.on_result(1.1, "takeoff", True, "ok")
    m.tick(3.0, snap(mode=GUIDED, armed=True, pos=(0, 0, 0.95)), seen(grid=grid))
    assert m.state == EXPLORING
    t = 3.0 + cfg.explore_budget_s + 1
    m.tick(t, flying(pos=(pos[0], pos[1], 1.0)), seen(pose=(pos[0], pos[1], 0.0), grid=grid))
    assert m.state == RETURNING
    return m, t


class TestReturnStall:
    """Gazebo annex5 grid run 162248: the way home froze beside a wall for
    150 s, replanning the same path each time."""

    def test_blocked_return_tries_the_other_way_round(self):
        grid = pillar_room()
        m, t = _returning_from(grid, (3.4, 0.0), CFG)
        pose = (3.4, 0.0, 0.0)
        first = None
        for _ in range(400):  # the drone never moves (blocked)
            t += 0.1
            m.tick(t, flying(pos=(3.4, 0.0, 1.0)), seen(pose=pose, grid=grid))
            if first is None and m._follower.path:
                first = [p[1] for p in m._follower.path]
            if "another route" in m.detail:
                break
        assert "another route" in m.detail, m.detail
        assert m.state == RETURNING
        side = lambda ys: max(ys, key=abs)  # noqa: E731
        now = [p[1] for p in m._follower.path]
        assert side(first) * side(now) < 0  # round the pillar the other way
        assert m._return_avoid  # the blocked spot is remembered for the next replans
        m.tick(t + CFG.replan_period_s + 0.1, flying(pos=(3.4, 0.0, 1.0)), seen(pose=pose, grid=grid))
        assert side([p[1] for p in m._follower.path]) == pytest.approx(side(now), abs=0.6)

    def test_progress_is_not_a_stall(self):
        grid = pillar_room()
        m, t = _returning_from(grid, (3.4, 0.0), CFG)
        # closing in at 0.05 m/s (one 3 s replan shows a way 4 m shorter), then circling
        for k in range(200):
            left = 20.0 - 0.05 * k - (4.0 if 100 <= k < 103 else 0.0)
            assert not m._return_stalled(t + k, left), k
        flat = 20.0 - 0.05 * 199
        stalled_at = None
        for k in range(200, 400):
            if m._return_stalled(t + k, flat + 0.2 * math.sin(k)):
                stalled_at = k
                break
        assert stalled_at is not None and 270 <= stalled_at <= 300  # ~90 s after the last metre of progress

    def test_blocked_return_keeps_trying_past_its_time(self):
        grid = pillar_room()
        cfg = replace(CFG, return_timeout_s=60.0)
        m, t = _returning_from(grid, (3.4, 0.0), cfg)
        t_end = t + 400
        while t < t_end:
            t += 0.25
            m.tick(t, flying(pos=(3.4, 0.0, 1.0)), seen(pose=(3.4, 0.0, 0.0), grid=grid))
        assert m.state == RETURNING  # never lands in the maze for time
        assert m._return_overtime
        assert m._return_cycles >= 1  # the alternatives started over
        assert any(a.kind == "goto" for a in m.tick(t + 0.25, flying(pos=(3.4, 0.0, 1.0)),
                                                     seen(pose=(3.4, 0.0, 0.0), grid=grid)))

    def test_over_time_return_still_lands_at_the_entry(self):
        grid = pillar_room()
        cfg = replace(CFG, return_timeout_s=10.0)
        m, t = _returning_from(grid, (3.4, 0.0), cfg)
        for _ in range(200):  # 50 s, well past the 10 s expectation
            t += 0.25
            m.tick(t, flying(pos=(3.4, 0.0, 1.0)), seen(pose=(3.4, 0.0, 0.0), grid=grid))
        assert m.state == RETURNING and m._return_overtime
        m.tick(t + 0.25, flying(pos=(0.1, 0.0, 1.0)), seen(pose=(0.1, 0.0, 0.0), grid=grid))
        assert m.state == LANDING and m._outcome == COMPLETE


class TestTurnBack:
    """Dynamic turn-back: explore while time_left - margin > factor * est_return."""

    CFG_T = MainConfig(flight_limit_s=400.0, turnback_margin_s=50.0, turnback_factor=1.5,
                       return_speed_mps=0.5, return_allowance_s=10.0, return_timeout_s=30.0,
                       land_reserve_s=20.0)

    def test_turns_back_when_the_way_home_needs_the_time_left(self):
        m = airborne(self.CFG_T)  # START at t=0
        # 2.5 m home on the open room map: est = 2.5 / 0.5 + 10 = 15 s -> turn at 400 - 50 - 22.5
        assert m._turnback_reason(300.0, (2.5, 0.0), ROOM) is None
        assert m._est_return_s == pytest.approx(15.0, abs=0.6)
        m._est_return_at = -math.inf
        reason = m._turnback_reason(330.0, (2.5, 0.0), ROOM)
        assert reason is not None and "turn back" in reason

    def test_further_from_home_turns_back_earlier(self):
        near, far = airborne(self.CFG_T), airborne(self.CFG_T)
        def first_turn(m, pose):
            for t in range(100, 400, 5):
                m._est_return_at = -math.inf
                if m._turnback_reason(float(t), pose, ROOM):
                    return t
        assert first_turn(far, (2.5, 2.5)) < first_turn(near, (1.0, 0.0))

    def test_tick_starts_the_return_and_sets_a_scaled_deadline(self):
        m = airborne(self.CFG_T)
        m.tick(335.0, flying(pos=(2.5, 0.0, 1.0)), seen(pose=(2.5, 0.0, 0.0)))
        assert m.state == RETURNING and "turn back" in m.detail
        # deadline = max(30, 1.5 * 15) = 30 s, inside the 400 - 20 s reserve
        assert m._return_deadline == pytest.approx(335.0 + 30.0, abs=1.0)

    def test_expected_return_time_never_passes_the_flight_limit_and_is_only_a_warning(self):
        cfg = replace(self.CFG_T, return_timeout_s=200.0)
        m = airborne(cfg)
        m.tick(340.0, flying(pos=(2.5, 0.0, 1.0)), seen(pose=(2.5, 0.0, 0.0)))
        assert m.state == RETURNING
        assert m._return_deadline == pytest.approx(400.0 - 20.0)
        m.tick(381.0, flying(pos=(2.5, 0.0, 1.0)), seen(pose=(2.5, 0.0, 0.0)))
        assert m.state == RETURNING and "still flying to the entry" in m.detail

    def test_no_limit_no_turn_back(self):
        m = airborne(replace(self.CFG_T, flight_limit_s=None))
        assert m._turnback_reason(10000.0, (2.5, 0.0), ROOM) is None
        assert m.status(10000.0)["turnback_at_s"] is None

    def test_status_gives_the_predicted_turn_back_second_for_the_gcs_timeline(self):
        m = airborne(self.CFG_T)
        assert m.status(3.0)["turnback_at_s"] is None  # no return estimate yet
        m._turnback_reason(300.0, (2.5, 0.0), ROOM)
        # 400 - 50 - 1.5 * est(~15 s)
        assert m.status(300.0)["turnback_at_s"] == pytest.approx(400.0 - 50.0 - 1.5 * m._est_return_s, abs=0.1)
        assert m.status(300.0)["mission_elapsed_s"] == pytest.approx(300.0)
        m.tick(335.0, flying(pos=(2.5, 0.0, 1.0)), seen(pose=(2.5, 0.0, 0.0)))
        assert m.state == RETURNING and m.status(336.0)["turnback_at_s"] is None


def _mission_py_config_values(name):
    """Keyword values of MainConfig(...) assigned to `name` in mission.py (it
    imports rclpy, so it is read with ast instead of imported)."""
    import ast
    import os
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mission.py"), encoding="utf-8").read()
    for node in ast.parse(src).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == name for t in node.targets):
            return {k.arg: ast.literal_eval(k.value) for k in node.value.keywords
                    if isinstance(k.value, ast.Constant)}
    raise AssertionError(f"{name} not found in mission.py")


@pytest.mark.parametrize("name", ["CONFIG", "CONFIG_SIM"])
def test_geofence_covers_the_whole_arena(name):
    # rulebook arena <= 15 x 15 m, entry at a corner, launch box just outside
    # it: the far corner is ~21.2 m + ~0.5 m away. A smaller geofence ends the
    # exploration early in far-corner rooms (maze_bench.py, 2026-11-28).
    assert _mission_py_config_values(name)["geofence_m"] >= 15 * math.sqrt(2) + 1.0


def phantom_wall_room():
    """The open 6 m room with a wall drawn right across it at x = 1.5 (a map
    artefact: the drone flew through there)."""
    g = open_room()
    data = list(g["data"])
    for r in range(60):
        for c in range(60):
            if 44 <= c <= 45:  # x = 1.4 .. 1.6
                data[r * 60 + c] = 100
    return {"info": g["info"], "data": data}


class TestReturnAlongTheTrack:
    def test_phantom_wall_on_the_way_home_uses_the_flown_track(self):
        grid = phantom_wall_room()
        m, t = _returning_from(ROOM, (2.5, 0.0), CFG)  # flew out over the clean map
        m._trail = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (2.0, 0.0), (2.5, 0.0)]
        m._follower.clear()
        m._last_plan = -math.inf
        m.tick(t + 0.1, flying(pos=(2.5, 0.0, 1.0)), seen(pose=(2.5, 0.0, 0.0), grid=grid))
        assert m.state == RETURNING, m.detail
        assert m._follower.path and min(p[0] for p in m._follower.path) < 0.5
        assert "flown track" in m.detail

    def test_trail_path_takes_the_shortcut_where_the_track_crossed(self):
        from explore_logic import trail_path
        # out east along y=0, a loop north and back down to (2, 0.1)
        trail = [(x * 0.5, 0.0) for x in range(7)] + [(3.0, 1.0), (2.0, 1.0), (2.0, 0.1)]
        path = trail_path(trail, (2.0, 0.15))
        assert path[-1] == (0.0, 0.0)
        assert max(p[1] for p in path) < 0.2  # straight back along y=0, not round the loop
        assert trail_path([], (1.0, 1.0)) is None

    def test_with_trail_opens_the_flown_corridor_only(self):
        from explore_logic import ExploreConfig, PlanningGrid, plan_path
        # the phantom wall with a 0.4 m gap at y = 0: too narrow for the
        # planner's clearance, but the drone flew through it
        g0 = phantom_wall_room()
        data = list(g0["data"])
        for r in range(28, 32):  # y = -0.2 .. 0.2
            for c in (44, 45):
                data[r * 60 + c] = 0
        g = PlanningGrid({"info": g0["info"], "data": data}, ExploreConfig(hard_clearance_m=0.3))
        assert plan_path(g, (2.5, 0.0), (0.0, 0.0), 1.0) is None
        t = g.with_trail([(0.0, 0.0), (2.5, 0.0)], 0.25)
        assert plan_path(t, (2.5, 0.0), (0.0, 0.0), 1.0) is not None
        assert not t.free(t.cell((1.5, 1.5)))  # the rest of the phantom wall stays
        # a wall the map shows now is never opened, even on the track
        solid = PlanningGrid(phantom_wall_room(), ExploreConfig(hard_clearance_m=0.3))
        assert plan_path(solid.with_trail([(0.0, 0.0), (2.5, 0.0)], 0.25), (2.5, 0.0), (0.0, 0.0), 1.0) is None

    def test_stalled_return_falls_back_to_flying_the_track(self):
        m, t = _returning_from(ROOM, (2.5, 0.0), CFG)
        m._trail = [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (2.5, 0.0)]
        m._return_reroutes = CFG.return_max_reroutes
        m._reroute_return(t, m._planning_grid(ROOM), ROOM, (2.5, 0.0))
        assert m._return_track_only and "flown track" in m.detail
        assert m._follower.path[-1] == (0.0, 0.0) and (1.0, 1.0) in m._follower.path


class TestGridSnapHome:
    """Grid snapping (Perception.drift): the way home flies to where the
    entry really is -- the recorded entry + the SLAM drift -- not to where
    the drifted SLAM frame puts it (run 20261129_003547 landed 0.59 m off)."""

    def _drifted(self, drift, pose):
        return Perception(ROOM, 0.5, pose, 0.1, None, None, drift)

    def test_does_not_land_at_the_drifted_entry(self):
        m = airborne()
        t = 3.0 + CFG.explore_budget_s + 1
        m.tick(t, flying(pos=(2.0, 0.0, 1.0)), self._drifted((0.5, 0.0), (2.0, 0.0, 0.0)))
        assert m.state == RETURNING
        # the SLAM pose reads the recorded entry, but the drone is really 0.5 m off it
        m.tick(t + 1, flying(pos=(0.0, 0.0, 1.0)), self._drifted((0.5, 0.0), (0.0, 0.0, 0.0)))
        assert m.state == RETURNING
        assert m.status(t + 1)["distance_to_entry_m"] == pytest.approx(0.5)
        # where the SLAM pose reads entry + drift, it is really at the entry: land
        actions = m.tick(t + 2, flying(pos=(0.5, 0.0, 1.0)), self._drifted((0.5, 0.0), (0.5, 0.0, 0.0)))
        assert actions == [Action("set_mode", LAND)]

    def test_drift_is_bounded(self):
        m = airborne(MainConfig(max_drift_correction_m=0.3))
        m.tick(4.0, flying(), self._drifted((3.0, 4.0), (0.0, 0.0, 0.0)))
        assert m._home() == pytest.approx((0.18, 0.24))

    def test_off_means_the_recorded_entry(self):
        m = airborne(MainConfig(max_drift_correction_m=0.0))
        m.tick(4.0, flying(), self._drifted((0.4, 0.0), (0.0, 0.0, 0.0)))
        assert m._home() == (0.0, 0.0)


class TestArenaReturn:
    """The way home through the 1 m arena grid, flown drift-corrected."""

    @staticmethod
    def corridor():
        from nidar_autonomy.arena_grid import OPEN, WALL, Alignment, ArenaGrid
        al = Alignment(0.0, 0.5, 0.5, 1000)  # cell (0, r) centred on (0, r)
        v = [[WALL, WALL] for _ in range(4)]
        h = [[WALL], [OPEN], [OPEN], [OPEN], [WALL]]
        return ArenaGrid(al, -1, -1, 0, 0, 1, 4, v, h)

    def _seen(self, pose, drift, arena):
        return Perception(ROOM, 0.5, pose, 0.1, None, None, drift, arena)

    def test_flies_the_grid_shifted_by_the_drift_and_lands_at_the_real_entry(self):
        m = airborne()
        arena = self.corridor()
        t = 3.0 + CFG.explore_budget_s + 1
        drift = (0.3, 0.0)
        m.tick(t, flying(pos=(0.3, 3.0, 1.0)), self._seen((0.3, 3.0, 0.0), drift, arena))
        assert m.state == RETURNING
        acts = m.tick(t + 0.5, flying(pos=(0.3, 3.0, 1.0)), self._seen((0.3, 3.0, 0.0), drift, arena))
        assert "arena grid" in m.detail
        goto = [a for a in acts if a.kind == "goto"][-1]
        # down the corridor's middle in the SLAM frame: x = 0 + drift
        assert goto.value[0] == pytest.approx(0.3, abs=0.05)
        assert goto.value[1] < 3.0
        # SLAM pose reads the recorded entry: really 0.3 m off -> not yet
        m.tick(t + 1, flying(pos=(0.0, 0.0, 1.0)), self._seen((0.0, 0.0, 0.0), (0.5, 0.0), arena))
        assert m.state == RETURNING
        acts = m.tick(t + 1.5, flying(pos=(0.5, 0.1, 1.0)), self._seen((0.5, 0.1, 0.0), (0.5, 0.0), arena))
        assert acts == [Action("set_mode", LAND)]

    def test_no_open_way_falls_back_to_the_map(self):
        from nidar_autonomy.arena_grid import WALL
        m = airborne()
        arena = self.corridor()
        arena.h_edges[2][0] = WALL  # the corridor is walled off
        t = 3.0 + CFG.explore_budget_s + 1
        m.tick(t, flying(pos=(0.0, 3.0, 1.0)), self._seen((0.0, 3.0, 0.0), (0.0, 0.0), arena))
        m.tick(t + 0.5, flying(pos=(0.0, 3.0, 1.0)), self._seen((0.0, 3.0, 0.0), (0.0, 0.0), arena))
        assert m.state == RETURNING
        assert "arena grid" not in m.detail

    @staticmethod
    def _wrong_cell(drift_x):
        """Arena with a hall (column 0) beside a corridor (column 1); the drone
        is really in cell (1, 1) (map (1, 1)) and the scan sees its W, E, S
        walls. drift_x = the drift estimate along x (1.0 = a whole cell off)."""
        from nidar_autonomy.arena_grid import OPEN, WALL, Alignment, ArenaGrid
        al = Alignment(0.0, 0.5, 0.5, 1000)
        W, O = WALL, OPEN
        v = [[O, W, W], [O, W, W], [O, W, W], [O, O, W]]
        h = [[O, W], [O, W], [O, O], [O, O], [W, W]]
        arena = ArenaGrid(al, -1, -1, 0, 0, 2, 4, v, h)
        scan = [(-0.5, -0.45 + 0.1 * k) for k in range(10)]
        scan += [(0.5, -1.45 + 0.1 * k) for k in range(40)]
        scan += [(-0.45 + 0.1 * k, -0.5) for k in range(10)]

        def seen_(t_):
            return Perception(ROOM, 0.5, (1.0, 1.0, 0.0), 0.1, tuple(scan), 0.1, (drift_x, 0.0), arena)
        return seen_

    def test_scan_moves_the_pose_to_the_cell_it_fits(self):
        """Drift estimate a whole cell off (run 20261129_070906): after the way
        through the grid got stuck, the live scan fits the neighbouring cell's
        walls -> the pose moves there. While flying fine: no check at all (run
        20261201_065411 made 6 wrong shifts and landed 3 m off)."""
        seen_ = self._wrong_cell(1.0)
        m = airborne()
        t = 3.0 + CFG.explore_budget_s + 1
        for dt in (0.0, 0.5, 4.0, 8.0):
            m.tick(t + dt, flying(pos=(1.0, 1.0, 1.0)), seen_(t + dt))
        assert m.state == RETURNING
        assert m._cell_shift == (0, 0)
        # the way through the grid got stuck -> a few checks are due
        m._cell_checks_left = CFG.cell_shift_checks
        m._arena_mode = False
        m.tick(t + 9.0, flying(pos=(1.0, 1.0, 1.0)), seen_(t + 9.0))
        assert m._cell_shift == (0, 0)  # once is not enough
        m.tick(t + 13.0, flying(pos=(1.0, 1.0, 1.0)), seen_(t + 13.0))
        assert m._cell_shift == (1, 0)
        assert m._cell_checks_left == 0
        assert "cell(s) over" in m.detail or "arena grid" in m.detail

    def test_whole_cell_shift_is_capped_at_one_cell(self):
        """Already moved one cell: a second one along the same axis is refused."""
        seen_ = self._wrong_cell(2.0)  # corrected pose (with the 1-cell shift) still one cell west
        m = airborne()
        t = 3.0 + CFG.explore_budget_s + 1
        m.tick(t, flying(pos=(1.0, 1.0, 1.0)), seen_(t))
        m._cell_shift = (1, 0)
        m._shift_vec = (1.0, 0.0)
        m._cell_checks_left = CFG.cell_shift_checks
        m._arena_mode = False
        for dt in (1.0, 5.0, 9.0, 13.0):
            m.tick(t + dt, flying(pos=(1.0, 1.0, 1.0)), seen_(t + dt))
        assert m._cell_shift == (1, 0)


class TestExploreModeChoice:
    """GCS dropdown -> radio START param5 -> mission selection -> start(config)."""

    def test_precedence_start_choice_over_the_node_default(self):
        assert explore_mode_for_start("grid", "frontier") == "grid"
        assert explore_mode_for_start("frontier", "grid") == "frontier"
        assert explore_mode_for_start(None, "grid") == "grid"  # no choice in the START: NIDAR_EXPLORE/default
        assert explore_mode_for_start("spiral", "frontier") == "frontier"  # unknown: the default

    def test_idle_line_tells_the_gcs_the_default(self):
        assert MainMission(CFG).detail == "waiting for START (default explore: frontier)"

    def test_start_flies_the_given_config_and_keeps_it_for_the_run(self):
        m = MainMission(CFG)
        grid = replace(CFG, explore=replace(CFG.explore, explore_mode="grid"))
        m.start(0, snap(), seen(), config=grid)
        assert m.config.explore.explore_mode == "grid" and m._goal_source() == ", via grid"

    def test_a_start_while_running_changes_nothing(self):
        m = airborne()
        grid = replace(CFG, explore=replace(CFG.explore, explore_mode="grid"))
        assert m.start(5.0, flying(), seen(), config=grid) == []
        assert m.state == EXPLORING and m.config.explore.explore_mode == "frontier"


def test_entry_is_the_launch_spot_not_where_the_climb_drifted():
    from main_mission_logic import MainConfig, MainMission
    m = MainMission(MainConfig())
    m.start(0, snap(mode=GUIDED), seen(pose=(0.0, 0.0, 0.0)))
    m.on_result(1.0, "arm", True, "ok")
    m.on_result(1.1, "takeoff", True, "ok")
    # climbed, drifted 0.3 m sideways on the way up
    m.tick(3.0, snap(mode=GUIDED, armed=True, pos=(0.3, 0, 0.95)), seen(pose=(0.3, 0.0, 0.0)))
    assert m.state == EXPLORING
    assert (m._entry.x, m._entry.y) == (0.0, 0.0)
