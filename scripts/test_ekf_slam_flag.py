"""The optional EKF-SLAM switch (NIDAR_EKF_SLAM=1 / --ekf-slam) is plumbed
through start_sim.sh, run_scored.sh and start_jetson.sh, and is OFF by
default. No ROS / Gazebo: the scripts' own argument loops run in bash, the
rest is read as text.

Run from the NidarFiles root:  python -m pytest scripts -q
"""
import os
import re
import shutil
import subprocess

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
START_SIM = os.path.join(ROOT, "scripts", "sim", "start_sim.sh")
RUN_SCORED = os.path.join(ROOT, "scripts", "sim", "run_scored.sh")
START_JETSON = os.path.join(ROOT, "scripts", "jetson", "start_jetson.sh")


def _read(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


def _bash():
    bash = shutil.which("bash")
    if bash is None:
        pytest.skip("bash not available")
    return bash


def _run_block(script, start, end, args, env_flag=None, show="EKF_SLAM"):
    """Run the script's lines from `start` up to and including `end` (its
    option loop) with `args`; return the value of $show."""
    text = _read(script)
    i = text.index(start)
    j = text.index(end, i) + len(end)
    block = text[i:j] + f'\necho "${show}"'
    env = {k: v for k, v in os.environ.items() if k != "NIDAR_EKF_SLAM"}
    if env_flag is not None:
        env["NIDAR_EKF_SLAM"] = env_flag
    res = subprocess.run([_bash(), "-c", block, "_", *args], capture_output=True, text=True, env=env)
    assert res.returncode == 0, res.stderr
    return res.stdout.strip().splitlines()[-1]


@pytest.mark.parametrize("script", [START_SIM, RUN_SCORED, START_JETSON])
def test_scripts_parse(script):
    assert subprocess.run([_bash(), "-n", script]).returncode == 0


@pytest.mark.parametrize("args,env,want", [
    ([], None, "false"), ([], "0", "false"), ([], "1", "true"),
    (["--ekf-slam"], None, "true"), (["--world", "annex5", "--ekf-slam"], None, "true"),
])
def test_start_sim_switch(args, env, want):
    assert _run_block(START_SIM, "GUI=false", "\ndone", args, env) == want


@pytest.mark.parametrize("args,env,want", [
    ([], None, "false"), (["--ekf-slam"], None, "true"), ([], "1", "true"),
    (["--world", "annex5", "--explore", "grid", "--ekf-slam"], None, "true"),
])
def test_run_scored_switch(args, env, want):
    assert _run_block(RUN_SCORED, "EKF_SLAM=false", "\ndone", args, env) == want


def test_run_scored_header_and_passes_flag():
    s = _read(RUN_SCORED)
    assert "ekf=$EKF_MODE" in s and re.search(r"explore=\$EFFECTIVE_EXPLORE\s+ekf=\$EKF_MODE", s)
    assert re.search(r'\$EKF_SLAM && \{ EKF_MODE=slam; SIM_FLAGS=\(--ekf-slam\); \}', s)
    assert 'start_sim.sh" --world "$WORLD" "${SIM_FLAGS[@]}"' in s


@pytest.mark.parametrize("args,env,want", [([], None, "false"), (["--ekf-slam"], None, "true"), ([], "1", "true")])
def test_start_jetson_switch(args, env, want):
    assert _run_block(START_JETSON, "EKF_SLAM=false", "\ndone", args, env) == want


def test_overlay_and_bridge_only_in_slam_mode():
    s = _read(START_SIM)
    # overlay params + separate eeprom dir only inside the EKF_SLAM branch
    branch = s[s.index("if $EKF_SLAM; then\n  # overlay last"):]
    branch = branch[: branch.index("\nfi\n")]
    assert "nidar_sitl_ekfslam.parm" in branch and "sitl_ekfslam" in branch
    assert s.count("$NIDAR_DIR/sim/params/nidar_sitl_ekfslam.parm") == 1
    # default DEFAULTS line is exactly the flow-only set
    assert ('DEFAULTS="$ARDUPILOT/Tools/autotest/default_params/copter.parm,'
            '$ARDUPILOT/Tools/autotest/default_params/gazebo-iris.parm,$NIDAR_DIR/sim/params/nidar_sitl.parm"') in s
    assert 'SITL_DIR="$SIM_HOME/sitl"' in s
    bridge = s[s.index("if $EKF_SLAM; then\n  # before the mission"):]
    assert "vision_pose_bridge_node" in bridge[: bridge.index("\nfi\n")]
    assert len(re.findall(r"run vision_pose_bridge ", s)) == 1
    # started before the mission
    assert s.index("run vision_pose_bridge ") < s.index("run main_mission_sim ")
    j = _read(START_JETSON)
    assert len(re.findall(r"run vision_pose_bridge ", j)) == 1
    jb = j[j.index("if $EKF_SLAM; then\n  if $MAP"):]
    assert "run vision_pose_bridge " in jb[: jb.index("\nfi\n")]


def test_mission_reads_the_same_env():
    m = _read(os.path.join(ROOT, "missions", "main_mission", "mission.py"))
    assert 'os.environ.get("NIDAR_EKF_SLAM", "0") == "1"' in m
    for script in (START_SIM, START_JETSON):
        assert "export NIDAR_EKF_SLAM=1; else export NIDAR_EKF_SLAM=0" in _read(script)


def test_bridge_entry_point_registered():
    setup = _read(os.path.join(ROOT, "onboard-autonomy", "nidar_autonomy", "setup.py"))
    assert '"vision_pose_bridge_node = nidar_autonomy.vision_pose_bridge_node:main"' in setup
