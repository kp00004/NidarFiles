"""Optional EKF-SLAM mode: param rules (flight_param_check ekf_slam=True),
the sim overlay agrees with them, and the default (flow-only) set is
untouched."""
import os

from nidar_autonomy.flight_param_check import evaluate, names, rules

from test_flight_param_check import GOOD

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
SIM_PARAMS = os.path.join(ROOT, "sim", "params")

SLAM_GOOD = dict(
    GOOD, EK3_SRC1_POSXY=6, EK3_SRC1_VELXY=5, EK3_SRC1_YAW=6, VISO_TYPE=1, VISO_DELAY_MS=50,
    VISO_POS_X=0.05, VISO_POS_Y=0.0, VISO_POS_Z=-0.1, EK3_SRC2_POSXY=0, EK3_SRC2_VELXY=5, EK3_SRC2_YAW=1,
)


def by_name(results):
    return {r.name: r for r in results}


def parm(path):
    out = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.split("#", 1)[0].strip()
            if line:
                k, v = line.split()
                out[k] = float(v)
    return out


def test_default_rules_unchanged_by_the_new_flag():
    assert names() == names(ekf_slam=False)
    assert set(names()) == set(GOOD)
    r = by_name(evaluate(GOOD, 1))
    assert all(x.ok for x in r.values())
    assert r["EK3_SRC1_POSXY"].expected == "0" and r["EK3_SRC1_YAW"].expected == "1"


def test_slam_rules_replace_the_flow_source_rules_once():
    n = names(ekf_slam=True)
    assert len(n) == len(set(n))
    assert set(n) == set(SLAM_GOOD)
    assert all(r.ok for r in evaluate(SLAM_GOOD, 1, ekf_slam=True))


def test_flow_params_fail_the_slam_check_and_are_fixable():
    r = by_name(evaluate(dict(GOOD, VISO_TYPE=0, VISO_DELAY_MS=10, VISO_POS_X=0, VISO_POS_Y=0, VISO_POS_Z=0,
                              EK3_SRC2_POSXY=0, EK3_SRC2_VELXY=0, EK3_SRC2_YAW=0), 1, ekf_slam=True))
    assert r["EK3_SRC1_POSXY"].fix == 6.0 and r["EK3_SRC1_YAW"].fix == 6.0 and r["VISO_TYPE"].fix == 1.0
    assert r["EK3_SRC1_VELXY"].ok  # flow velocity stays
    assert r["EK3_SRC2_VELXY"].fix == 5.0 and r["EK3_SRC2_YAW"].fix == 1.0


def test_slam_params_fail_the_default_check():
    r = by_name(evaluate(SLAM_GOOD, 1))
    assert not r["EK3_SRC1_POSXY"].ok and not r["EK3_SRC1_YAW"].ok


def test_lidar_offset_is_check_only():
    r = by_name(evaluate(dict(SLAM_GOOD, VISO_POS_X=1.0), 1, ekf_slam=True))["VISO_POS_X"]
    assert not r.ok and r.fix is None


def test_sim_overlay_matches_the_real_rules():
    overlay = parm(os.path.join(SIM_PARAMS, "nidar_sitl_ekfslam.parm"))
    base = parm(os.path.join(SIM_PARAMS, "nidar_sitl.parm"))
    merged = dict(GOOD, **{k: v for k, v in overlay.items()})
    results = by_name(evaluate(merged, 1, ekf_slam=True))
    for name in ("VISO_TYPE", "VISO_DELAY_MS", "VISO_POS_Z", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_YAW",
                 "EK3_SRC2_POSXY", "EK3_SRC2_VELXY", "EK3_SRC2_YAW"):
        assert results[name].ok, name
    # height source and rangefinder use stay as in the default sim
    assert overlay["EK3_SRC1_POSZ"] == base["EK3_SRC1_POSZ"] and "EK3_RNG_USE_HGT" not in overlay


def test_default_sim_params_are_still_flow_only():
    base = parm(os.path.join(SIM_PARAMS, "nidar_sitl.parm"))
    assert base["EK3_SRC1_POSXY"] == 0 and base["EK3_SRC1_VELXY"] == 5 and base["EK3_SRC1_YAW"] == 1
    assert base["EK3_RNG_USE_HGT"] == 70
    assert not any(k.startswith("VISO_") or k.startswith("EK3_SRC2") for k in base)


def test_rules_function_accepts_rc_with_slam():
    n = [r.name for r in rules(1, rc=True, ekf_slam=True)]
    assert "FLTMODE1" in n and "VISO_TYPE" in n
