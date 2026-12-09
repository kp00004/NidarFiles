"""The real drone's CONFIG in mission.py (read with ast: mission.py needs
rclpy) against README 7.5 and the drone's size (hardware checklist Phase 0)."""
import ast
import os
import re

from explore_logic import FollowConfig

_HERE = os.path.dirname(os.path.abspath(__file__))
README = os.path.join(_HERE, "..", "..", "README.md")
REAL_RADIUS_M = (0.34, 0.36)  # 450 mm frame + 9 in props + guards (measure in Phase 2)


def _config(name="CONFIG"):
    """Keyword values of MainConfig(...) assigned to `name`, nested calls
    (ExploreConfig/FollowConfig) as dicts of their constant keywords."""
    src = open(os.path.join(_HERE, "mission.py"), encoding="utf-8").read()

    def kw(call):
        out = {}
        for k in call.keywords:
            if isinstance(k.value, ast.Constant):
                out[k.arg] = k.value.value
            elif isinstance(k.value, ast.Call):
                out[k.arg] = kw(k.value)
        return out

    for node in ast.parse(src).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == name for t in node.targets):
            return kw(node.value)
    raise AssertionError(f"{name} not found in mission.py")


def _readme_number(label):
    text = open(README, encoding="utf-8").read()
    m = re.search(r"\*\*`" + re.escape(label) + r"` ([0-9.]+)\*\*", text)
    assert m, f"README no longer gives {label}"
    return float(m.group(1))


def test_readme_hard_clearance_matches_the_real_config():
    assert _readme_number("hard_clearance_m") == _config()["explore"]["hard_clearance_m"]


def test_readme_soft_clearance_matches_the_real_config():
    assert _readme_number("soft_clearance_m") == _config()["explore"]["soft_clearance_m"]


def test_readme_cruise_speed_matches_the_real_config():
    assert _readme_number("cruise_speed_mps") == _config()["cruise_speed_mps"]


def test_readme_scan_keep_out_matches_the_code():
    assert _readme_number("scan_stop_m") == FollowConfig().scan_stop_m


def test_first_maze_tests_fly_slow_and_low():
    c = _config()
    assert c["cruise_speed_mps"] == 0.2
    assert c["takeoff_altitude_m"] == 1.0


def test_return_estimate_is_not_faster_than_cruise():
    # a return estimate faster than the drone flies turns back too late
    c = _config()
    assert c["return_speed_mps"] <= 0.75 * c["cruise_speed_mps"]


def test_scan_keep_out_clears_the_real_radius_with_guards():
    # the planner's 0.30 is below the radius on purpose; the live keep-out
    # must cover the largest expected radius, and the scan must not ignore
    # returns out at the guards' range
    f = FollowConfig()
    assert f.scan_stop_m >= max(REAL_RADIUS_M) + 0.03
    assert f.scan_min_range_m < min(REAL_RADIUS_M)
    assert f.los_clearance_m >= _config()["explore"]["hard_clearance_m"]


def test_real_and_sim_plan_with_the_same_clearance():
    assert _config()["explore"] == _config("CONFIG_SIM")["explore"]


def _start_jetson_default(var):
    src = open(os.path.join(_HERE, "..", "..", "scripts", "jetson", "start_jetson.sh"), encoding="utf-8").read()
    m = re.search(var + r'="\$\{NIDAR_' + var + r':-([0-9.]+)\}"', src)
    assert m, f"start_jetson.sh no longer sets {var}"
    return float(m.group(1))


def test_real_lidar_sees_inside_the_scan_keep_out():
    # review 2026-12-04: range_min 0.4 == scan_stop_m 0.40 left the scan stop
    # blind exactly inside its keep-out. The LiDAR (and the mission's own
    # filter) must report walls well inside scan_stop_m; the drone's own
    # guards are masked by angle (NIDAR_LIDAR_SELF_MASK), not by range.
    f = FollowConfig()
    assert _start_jetson_default("LIDAR_MIN_RANGE_M") <= f.scan_stop_m - 0.15
    assert f.scan_min_range_m <= f.scan_stop_m - 0.15


def test_small_space_test_config_is_opt_in_and_tight():
    """NIDAR_TEST=1 (open-area practice, kp 2026-12-09): off by default, and
    only the space/time limits differ from CONFIG."""
    src = open(os.path.join(_HERE, "mission.py"), encoding="utf-8").read()
    assert 'os.environ.get("NIDAR_TEST", "0") == "1"' in src
    assert ("CONFIG_TEST = dataclasses.replace(CONFIG, geofence_m=5.0, "
            "explore_budget_s=90.0, flight_limit_s=300.0)") in src
