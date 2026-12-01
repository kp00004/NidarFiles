"""EKF-SLAM bridge logic (vision_pose_bridge.py): frame conversion, jump
slewing, staleness and recovery. No ROS needed."""
import math

import pytest

from nidar_autonomy.vision_pose_bridge import (
    NO_POSE, OK, SLEWING, STALE, BridgeConfig, VisionPoseBridge, enu_pose_message_fields, ned_from_enu,
)

CFG = BridgeConfig()
DT = 1.0 / CFG.rate_hz


def run(bridge, poses, t0=0.0, scan_age=0.05):
    """Feed (x, y, yaw) poses one tick apart, fresh stamps; return outputs."""
    out = []
    for i, p in enumerate(poses):
        t = t0 + i * DT
        out.append(bridge.update(t, p, t, scan_age))
    return out


# -- frame conversion -----------------------------------------------------------

def test_pose_message_is_planar_enu_with_a_pure_yaw_quaternion():
    f = enu_pose_message_fields((1.0, 2.0, math.pi / 2))
    assert f["position"] == (1.0, 2.0, 0.0)
    x, y, z, w = f["orientation"]
    assert x == 0.0 and y == 0.0
    assert math.isclose(z, math.sin(math.pi / 4)) and math.isclose(w, math.cos(math.pi / 4))
    assert math.isclose(x * x + y * y + z * z + w * w, 1.0)


def test_enu_to_ned_matches_mavros():
    # ENU x (east) -> NED y (east); ENU yaw 0 (facing east) -> NED yaw +90 deg
    n = ned_from_enu((3.0, 1.0, 0.0))
    assert n[:2] == (1.0, 3.0) and math.isclose(n[2], math.pi / 2)
    # facing ENU +y (north) -> NED yaw 0
    assert math.isclose(ned_from_enu((0.0, 0.0, math.pi / 2))[2], 0.0, abs_tol=1e-12)


# -- normal flight --------------------------------------------------------------

def test_smooth_motion_passes_through_unchanged():
    b = VisionPoseBridge()
    poses = [(0.02 * i, 0.01 * i, 0.01 * i) for i in range(50)]  # 0.5 m/s
    out = run(b, poses)
    assert all(o.state == OK for o in out)
    for o, p in zip(out, poses):
        assert o.pose == pytest.approx(p)
    assert b.jumps == 0 and b.published == 50


def test_same_tf_sample_is_not_published_twice():
    b = VisionPoseBridge()
    assert b.update(0.0, (0, 0, 0), 0.0, 0.05).pose is not None
    again = b.update(0.04, (0, 0, 0), 0.0, 0.05)
    assert again.pose is None and b.published == 1


def test_fast_but_plausible_motion_is_not_a_jump():
    b = VisionPoseBridge()
    # 1.5 m/s for one 0.04 s step = 6 cm, plus margin: no jump
    out = run(b, [(0, 0, 0), (0.06, 0, 0), (0.12, 0, 0)])
    assert b.jumps == 0 and out[-1].state == OK


# -- jumps ------------------------------------------------------------------------

def test_position_jump_is_slewed_not_stepped():
    b = VisionPoseBridge()
    run(b, [(1.0, 1.0, 0.0)] * 5)
    t = 5 * DT
    out = b.update(t, (1.6, 1.0, 0.0), t, 0.05)  # SLAM moved 0.6 m in one tick
    assert b.jumps == 1 and out.state == SLEWING and "jump 0.60 m" in out.event
    assert out.pose == pytest.approx((1.0, 1.0, 0.0))  # published pose did not move
    # then it walks over at slew_mps
    poses = []
    for i in range(1, 200):
        ti = t + i * DT
        poses.append(b.update(ti, (1.6, 1.0, 0.0), ti, 0.05))
    steps = [abs(b2.pose[0] - b1.pose[0]) for b1, b2 in zip(poses, poses[1:])]
    assert max(steps) <= CFG.slew_mps * DT + 1e-9
    assert poses[-1].state == OK and poses[-1].pose == pytest.approx((1.6, 1.0, 0.0))
    # 0.6 m at 0.15 m/s = 4 s
    first_ok = next(i for i, o in enumerate(poses) if o.state == OK)
    assert first_ok * DT == pytest.approx(0.6 / CFG.slew_mps, abs=2 * DT)


def test_motion_during_a_slew_still_reaches_the_ekf():
    b = VisionPoseBridge()
    run(b, [(0.0, 0.0, 0.0)] * 3)
    t = 3 * DT
    b.update(t, (0.5, 0.0, 0.0), t, 0.05)  # jump +0.5 m in x
    before = b.update(t + DT, (0.5, 0.0, 0.0), t + DT, 0.05).pose
    after = b.update(t + 2 * DT, (0.5, 0.04, 0.0), t + 2 * DT, 0.05).pose  # real motion 4 cm in y
    assert after[1] - before[1] == pytest.approx(0.04)


def test_yaw_jump_is_slewed_and_wraps():
    b = VisionPoseBridge()
    run(b, [(0.0, 0.0, math.radians(178))] * 3)
    t = 3 * DT
    out = b.update(t, (0.0, 0.0, math.radians(-160)), t, 0.05)  # +22 deg across the +-180 seam
    assert b.jumps == 1 and out.state == SLEWING
    assert out.pose[2] == pytest.approx(math.radians(178))
    for i in range(1, 300):
        ti = t + i * DT
        out = b.update(ti, (0.0, 0.0, math.radians(-160)), ti, 0.05)
    assert out.state == OK and out.pose[2] == pytest.approx(math.radians(-160))


def test_fast_turn_is_not_a_yaw_jump():
    b = VisionPoseBridge()
    rate = math.radians(90)  # 90 deg/s, under max_yaw_rate
    run(b, [(0.0, 0.0, rate * i * DT) for i in range(20)])
    assert b.jumps == 0


# -- staleness ---------------------------------------------------------------------

def test_nothing_before_the_first_pose():
    b = VisionPoseBridge()
    out = b.update(0.0, None, None, None)
    assert out.pose is None and out.state == NO_POSE and out.event is None


def test_old_tf_is_stale():
    b = VisionPoseBridge()
    run(b, [(0, 0, 0)])
    out = b.update(1.0, (0, 0, 0), 0.3, 0.05)  # TF 0.7 s old
    assert out.pose is None and out.state == STALE and "not publishing" in out.event


def test_fresh_tf_but_no_scans_is_stale():
    """Cartographer extrapolates map -> laser after the LiDAR stops."""
    b = VisionPoseBridge()
    run(b, [(0, 0, 0)])
    out = b.update(0.1, (0.01, 0, 0), 0.1, scan_age_s=0.9)
    assert out.pose is None and out.state == STALE and "no LiDAR scan" in out.event
    assert b.update(0.2, (0.02, 0, 0), 0.2, None).state == STALE


def test_stale_event_logged_once_and_fallback_after_delay():
    b = VisionPoseBridge()
    run(b, [(0, 0, 0)])
    first = b.update(1.0, None, None, 0.05)
    second = b.update(1.5, None, None, 0.05)
    assert first.event and second.event is None
    assert not b.want_fallback_source(2.9)
    assert b.want_fallback_source(3.0)
    assert b.status(3.0)["stale_s"] == 2.0


def test_recovery_sends_raw_pose_and_clears_offset():
    b = VisionPoseBridge()
    run(b, [(0, 0, 0)] * 3)
    t = 3 * DT
    b.update(t, (0.8, 0, 0), t, 0.05)  # jump -> offset
    assert b.offset != (0.0, 0.0, 0.0)
    b.update(t + 1.0, None, None, 0.05)  # SLAM gone
    back = b.update(t + 3.0, (2.0, 1.0, 0.5), t + 3.0, 0.05)
    assert back.state == OK and back.pose == pytest.approx((2.0, 1.0, 0.5))
    assert "SLAM back" in back.event and b.resumes == 1
    assert not b.want_fallback_source(t + 3.0)


def test_status_fields():
    b = VisionPoseBridge()
    run(b, [(0, 0, 0)] * 2)
    b.update(2 * DT, (0.0, 0.5, 0.0), 2 * DT, 0.05)
    s = b.status(2 * DT)
    assert s["state"] == SLEWING and s["jumps"] == 1 and s["last_jump_m"] == 0.5
    assert s["offset_m"] == pytest.approx(0.5) and s["stale_s"] is None


def test_config_rejects_zero_rates():
    with pytest.raises(ValueError):
        BridgeConfig(slew_mps=0.0)
