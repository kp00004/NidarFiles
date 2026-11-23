#!/usr/bin/env python3
"""Builds the Main Mission (Sim) Gazebo files from two sources, so neither
is copied by hand:

  sim/worlds/nidar_sim.sdf   Rish's NIDAR test maze (walls unchanged)
  ardupilot_gazebo           ArduPilot's iris_with_ardupilot model (SITL link)

The drone is resized to AirMouse: FRAME_DIAGONAL_M (motor to opposite motor)
and PROP_DIAMETER_IN below. Change those two when the real frame/props change.

Writes into OUT_DIR (default ~/nidar_sim/generated):
  models/nidar_frame/        iris_with_standoffs resized: rotors and legs moved
                             in to FRAME_DIAGONAL_M, body mesh scaled to match,
                             props scaled to PROP_DIAMETER_IN
  models/nidar_iris_lidar/   iris_with_ardupilot on nidar_frame (lift-drag
                             blade elements scaled with the props)
                             + a 360 deg 2D LiDAR on top
                             (gz topic /scan, frame "laser" -- what the real
                             RPLIDAR A2 node publishes, so Cartographer runs
                             with the drone's own config) + a downward
                             rangefinder fed to SITL (like the MTF-01)
  worlds/nidar_main_mission.sdf
                             the maze + the systems ArduPilot/the LiDAR need,
                             1 kHz physics, the drone at the entry (0, 0)
                             facing north, into the maze

    python3 sim/tools/make_sim_world.py --ardupilot-gazebo ~/nidar_sim/ardupilot_gazebo
"""
import argparse
import math
import os
import re

# --- AirMouse geometry (kp, 2026-11-24): 450 mm frame, 9 inch props ---------
FRAME_DIAGONAL_M = 0.450  # motor centre to the opposite motor centre
PROP_DIAMETER_IN = 9.0  # change when the props change
# The mass stays the iris's 1.5 kg (+ LiDAR/rangefinder): AirMouse's AUW is
# not measured yet.

# Stock iris (ardupilot_gazebo): props of radius 0.12 m (the lift-drag blade
# element sits at 0.7 R = 0.084 m); rotors at (+-0.13, -+0.22) front and
# (+-0.13, -+0.20) back, ~494 mm diagonal.
IRIS_PROP_RADIUS_M = 0.12
PROP_RADIUS_M = PROP_DIAMETER_IN * 0.0254 / 2

HERE = os.path.dirname(os.path.abspath(__file__))
# --maze picks the walls; both files live in sim/worlds/
MAZES = {
    "nidar_sim": os.path.join(HERE, "..", "worlds", "nidar_sim.sdf"),      # Rish's 14 m test maze (default)
    "annex5": os.path.join(HERE, "..", "worlds", "nidar_annex5.sdf"),      # Rulebook v2.2 Annexure 5 reference arena
}
MAZE = MAZES["nidar_sim"]

# RPLIDAR A2-like: 360 deg, 0.5 deg steps, 10 Hz, 0.15-12 m.
LIDAR = """
    <link name="lidar_link">
      <pose>0 0 0.12 0 0 0</pose>
      <inertial>
        <mass>0.05</mass>
        <inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="lidar_visual">
        <geometry><cylinder><radius>0.035</radius><length>0.04</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="lidar" type="gpu_lidar">
        <topic>/scan</topic>
        <gz_frame_id>laser</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>1</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal><samples>720</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
            <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
          </scan>
          <range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
        </lidar>
      </sensor>
    </link>
    <joint name="lidar_joint" type="fixed">
      <parent>iris_with_standoffs::base_link</parent>
      <child>lidar_link</child>
    </joint>
    <link name="rangefinder_link">
      <pose>0 0 -0.05 0 1.5708 0</pose>
      <inertial>
        <mass>0.01</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <sensor name="rangefinder" type="gpu_lidar">
        <topic>/rangefinder</topic>
        <update_rate>20</update_rate>
        <always_on>1</always_on>
        <lidar>
          <scan>
            <horizontal><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></horizontal>
            <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
          </scan>
          <range><min>0.05</min><max>8.0</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
    </link>
    <joint name="rangefinder_joint" type="fixed">
      <parent>iris_with_standoffs::base_link</parent>
      <child>rangefinder_link</child>
    </joint>
"""

# Downward rangefinder (like the drone's MTF-01): the ArduPilotPlugin sends a
# listed range sensor to SITL as rng_1 (RNGFND1_TYPE 100, sim/params).
RANGE_TO_SITL = """
      <sensor>
        <type>range</type>
        <index>1</index>
        <topic>/rangefinder</topic>
      </sensor>
"""

SYSTEMS = """
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
"""

DRONE = """
    <include>
      <uri>model://nidar_iris_lidar</uri>
      <name>nidar_drone</name>
      <pose degrees="true">0 0 0.195 0 0 90</pose>
    </include>
"""


def _num(x: float) -> str:
    """Short decimal for SDF: 0.9109 not 0.91093210."""
    if x == 0:
        return "0"
    return f"{x:.4f}".rstrip("0").rstrip(".")


def rotor_xy(standoffs_text: str) -> dict:
    """{index: (x, y)} of the rotor_N links of iris_with_standoffs."""
    out = {}
    for m in re.finditer(r"<link name='rotor_(\d)'>\s*<pose>([-\d.]+) ([-\d.]+)", standoffs_text):
        out[int(m.group(1))] = (float(m.group(2)), float(m.group(3)))
    if sorted(out) != [0, 1, 2, 3]:
        raise SystemExit(f"expected rotor_0..3 in iris_with_standoffs, found {sorted(out)}")
    return out


def frame_scale(standoffs_text: str) -> float:
    """k that moves the iris rotors to FRAME_DIAGONAL_M (mean of the 0-1 and 2-3 diagonals)."""
    r = rotor_xy(standoffs_text)
    diag = (math.dist(r[0], r[1]) + math.dist(r[2], r[3])) / 2
    return FRAME_DIAGONAL_M / diag


def prop_scale() -> float:
    return PROP_RADIUS_M / IRIS_PROP_RADIUS_M


POSE_XY = re.compile(r"(<pose(?: [^>]*)?>)\s*([-\d.eE]+)\s+([-\d.eE]+)(\s[^<]*</pose>)")


def scale_frame(text: str, k: float, p: float) -> str:
    """iris_with_standoffs at FRAME_DIAGONAL_M with PROP_DIAMETER_IN props."""
    # every pose's x/y: rotor links and leg collisions/visuals (zeros stay zero)
    text = POSE_XY.sub(
        lambda m: f"{m.group(1)}{_num(float(m.group(2)) * k)} {_num(float(m.group(3)) * k)}{m.group(4)}", text
    )
    # body + collision meshes shrink in x/y with the arms
    for mesh in ("iris.dae", "iris_collision.stl"):
        text = re.sub(
            r"<mesh>(\s*)(<uri>model://iris_with_standoffs/meshes/" + re.escape(mesh) + "</uri>)",
            lambda m: f"<mesh>{m.group(1)}<scale>{_num(k)} {_num(k)} 1</scale>{m.group(1)}{m.group(2)}",
            text,
        )
    # props: mesh and collision disc
    text = re.sub(
        r"<scale>1 1 1</scale>(\s*<uri>model://iris_with_standoffs/meshes/iris_prop_c)",
        lambda m: f"<scale>{_num(p)} {_num(p)} 1</scale>{m.group(1)}",
        text,
    )
    return text.replace("<radius>0.1</radius>", f"<radius>{_num(0.1 * p)}</radius>")


def scale_thrust(text: str, p: float) -> str:
    """Thrust = the lift-drag blade elements: cp (0.7 R) moves with the prop
    radius and the blade area with its span, so thrust ~ area * (w * cp)^2 ~ p^3."""
    text = re.sub(r"<cp>([-\d.]+) 0 0</cp>", lambda m: f"<cp>{_num(float(m.group(1)) * p)} 0 0</cp>", text)
    return re.sub(r"<area>([\d.]+)</area>", lambda m: f"<area>{float(m.group(1)) * p:.6f}</area>", text)


def build_frame(ardupilot_gazebo: str, out_dir: str) -> tuple:
    """models/nidar_frame. The model keeps its name (iris_with_standoffs), so every
    iris_with_standoffs::... reference in the ArduPilot model still resolves."""
    src = os.path.join(ardupilot_gazebo, "models", "iris_with_standoffs", "model.sdf")
    text = open(src, encoding="utf-8").read()
    k, p = frame_scale(text), prop_scale()
    model_dir = os.path.join(out_dir, "models", "nidar_frame")
    os.makedirs(model_dir, exist_ok=True)
    with open(os.path.join(model_dir, "model.sdf"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(scale_frame(text, k, p))
    with open(os.path.join(model_dir, "model.config"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(
            '<?xml version="1.0"?>\n<model>\n  <name>NIDAR frame</name>\n  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n  <description>iris_with_standoffs resized to '
            f"{FRAME_DIAGONAL_M * 1000:.0f} mm, {PROP_DIAMETER_IN:g} inch props</description>\n</model>\n"
        )
    return model_dir, k, p


def build_model(ardupilot_gazebo: str, out_dir: str) -> str:
    _, k, p = build_frame(ardupilot_gazebo, out_dir)
    print(f"frame scale k={k:.4f}, prop scale p={p:.4f} (thrust per rpm x{p ** 3:.3f})")
    src = os.path.join(ardupilot_gazebo, "models", "iris_with_ardupilot", "model.sdf")
    text = open(src, encoding="utf-8").read()
    text = text.replace("<uri>model://iris_with_standoffs</uri>", "<uri>model://nidar_frame</uri>", 1)
    if "model://nidar_frame" not in text:
        raise SystemExit(f"no iris_with_standoffs include in {src}")
    text = scale_thrust(text, p)
    text = text.replace('<model name="iris_with_ardupilot">', '<model name="nidar_iris_lidar">', 1)
    if 'name="nidar_iris_lidar"' not in text:
        raise SystemExit(f"unexpected model name in {src}")
    i = text.rindex("</model>")
    text = text[:i] + LIDAR + text[i:]
    plugin = text.index('<plugin name="ArduPilotPlugin"')
    end = text.index("</plugin>", plugin)
    text = text[:end] + RANGE_TO_SITL + "    " + text[end:]
    model_dir = os.path.join(out_dir, "models", "nidar_iris_lidar")
    os.makedirs(model_dir, exist_ok=True)
    with open(os.path.join(model_dir, "model.sdf"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    with open(os.path.join(model_dir, "model.config"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(
            '<?xml version="1.0"?>\n<model>\n  <name>NIDAR iris + 2D LiDAR</name>\n  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n  <description>ArduPilot iris_with_ardupilot with a 360 deg '
            "2D LiDAR (Main Mission (Sim))</description>\n</model>\n"
        )
    return model_dir


def build_world(out_dir: str, maze: str = "nidar_sim") -> str:
    text = open(MAZES[maze], encoding="utf-8").read()
    text = re.sub(r'<world name="[^"]+">', '<world name="nidar_main_mission">', text, count=1)
    text = re.sub(r"\s*<physics type=\"ode\">.*?</physics>", SYSTEMS, text, count=1, flags=re.S)
    i = text.rindex("</world>")
    text = text[:i] + DRONE + "  " + text[i:]
    worlds = os.path.join(out_dir, "worlds")
    os.makedirs(worlds, exist_ok=True)
    path = os.path.join(worlds, "nidar_main_mission.sdf")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    return path


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ardupilot-gazebo", default=os.path.expanduser("~/nidar_sim/ardupilot_gazebo"))
    ap.add_argument("--out", default=os.path.expanduser("~/nidar_sim/generated"))
    ap.add_argument("--maze", choices=sorted(MAZES), default="nidar_sim",
                    help="walls: nidar_sim (default) or annex5 (rulebook reference arena)")
    args = ap.parse_args()
    print(
        f"drone: {FRAME_DIAGONAL_M * 1000:.0f} mm frame, {PROP_DIAMETER_IN:g} in props, "
        f"{(FRAME_DIAGONAL_M + 2 * PROP_RADIUS_M) * 1000:.0f} mm tip to tip"
    )
    print("model:", build_model(args.ardupilot_gazebo, args.out))
    print("world:", build_world(args.out, args.maze))


if __name__ == "__main__":
    main()
