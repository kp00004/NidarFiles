#!/usr/bin/env python3
"""NIDAR Main Mission -- ROS 2 node, runs on the Jetson (real drone) or on
the sim laptop (ArduPilot SITL + Gazebo, start_sim.sh).

    radio START (main_mission / main_mission_sim) -> radio_command_node
      -> /gcs/mission_select + /gcs/command -> command_node (validation)
      -> /nidar_autonomy/validated_command -> THIS NODE
      -> ArduCopterVehicle -> MAVROS -> Pixhawk 6X / ArduCopter SITL

    python3 missions/main_mission/mission.py          Main Mission (REAL DRONE)
    python3 missions/main_mission/mission.py --sim    Main Mission (Sim)

The two are the same code and the same decisions (main_mission_logic.py);
only CONFIG/CONFIG_SIM and the mission id differ. A guard keeps them
apart: the sim mission refuses START unless NIDAR_SIM=1 (set only by
start_sim.sh), the real one refuses START when NIDAR_SIM=1 -- so selecting
the wrong one in the GCS can never fly the drone with sim settings.

Inputs besides the FCU: /map (Cartographer's occupancy grid) and TF
map -> laser (the LiDAR's SLAM pose; NIDAR_BODY_FRAME to change). Like the
hover node, every callback is guarded: an unexpected exception lands the
vehicle instead of killing the node.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import sys
import threading
import time
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402

from explore_logic import ExploreConfig, FollowConfig, scan_sector_points  # noqa: E402
from main_mission_logic import (  # noqa: E402
    EXPLORE_MODES, TERMINAL_STATES, MainConfig, MainMission, Perception, explore_mode_for_start,
)
from nidar_autonomy.arena_grid import EdgeMemory, OccupancyMap, build_grid, estimate_alignment  # noqa: E402
from nidar_autonomy.ardupilot_vehicle import ArduCopterVehicle  # noqa: E402
from nidar_autonomy.grid_snap import GridSnap, scan_points  # noqa: E402
from nidar_autonomy.flight_command import FlightCommandClient  # noqa: E402
from nidar_autonomy.geometry import yaw_from_quaternion  # noqa: E402
from nidar_autonomy.mission_selection import MissionSelection  # noqa: E402
from nidar_autonomy.ros_conversions import occupancy_grid_msg_to_dict  # noqa: E402
from nidar_autonomy.topics import (  # noqa: E402
    MAIN_MISSION_SIM_STATUS_TOPIC,
    MAIN_MISSION_STATUS_TOPIC,
    MAP_TOPIC,
    MISSION_SELECT_TOPIC,
    RADIO_STATUS_TOPIC,
    VALIDATED_COMMAND_TOPIC,
)

# ---------------------------------------------------------------------------
# Flight parameters. Edit here.
# TODO(hardware): review every REAL value in the test space before the first
# flight (README section 7.5): altitude inside the rangefinder's range and
# well below the net; hard_clearance_m >= the drone's real radius with guards;
# battery limits for the flight pack. Start with a short flight_limit_s.
# ---------------------------------------------------------------------------
CONFIG = MainConfig(
    takeoff_altitude_m=1.0,
    # 0.2 m/s for the first real maze tests (hardware checklist Phase 4-5);
    # back to 0.3 (and return_speed_mps 0.18) for full-size practice (Phase 6).
    # The sim and maze_bench.py REAL_CONFIG were validated at 0.3.
    cruise_speed_mps=0.2,
    # Dynamic turn-back (main_mission_logic.MainConfig: flight_limit_s ...):
    # be home by 15 min -- explore while time_left - 60 s > 1.2 x (A* path
    # home / 0.18 m/s + 30 s), time_left = 900 s - time since START. Past 15
    # min it only warns and keeps flying to the entry (never lands in place
    # for time). FLAG for kp: team estimate ~20 min battery (kp 2026-11-28),
    # so 15 min leaves ~5 min reserve -- confirm by hovering a full pack.
    # return_speed_mps = 0.6 x cruise (the sim's return averaged 0.76 x
    # cruise): 0.12 at the 0.2 m/s test cruise (0.18 at 0.3). Too high a value
    # turns back too late; lower only turns back earlier. The 14.5 V low-battery
    # return and 14.0 V landing stay hard failsafes on top (critical battery
    # DOES land in place).
    flight_limit_s=900.0,
    # 1.2 x and 60 s, not 1.5 x and 90 s (review 2026-12-04): with 0.12 m/s
    # (already 0.6 x cruise) on top, 1.5/90 turned back with ~10 min left and
    # an actual return of ~3 min -- 52-57 % of annex5 mapped. 1.2/60 on the
    # annex5 2D bench: 65-66 %, home by ~10 min, same wall clearance.
    turnback_factor=1.2,
    turnback_margin_s=60.0,
    return_speed_mps=0.12,
    # Rulebook arena <= 15 x 15 m with the entry at a corner: its far corner
    # is ~21.2 m from the launch spot (more with the launch box outside the
    # gap). 20 m sent the drone home early from far-corner rooms (maze_bench.py
    # 2026-11-28: annex5 frontier returned on 'geofence' at 425 s).
    geofence_m=23.0,
    min_battery_voltage_v=14.7,  # 4S at rest (= BATT_ARM_VOLT)
    low_battery_v=14.5,  # -> return to the entry
    critical_battery_v=14.0,  # -> land where it is (BATT_CRT_VOLT also lands)
    # AirMouse: 450 mm frame + 9 in props = ~680 mm tip to tip, ~720 mm with
    # guards -> radius ~0.34-0.36 m. hard_clearance_m is measured to wall-CELL
    # centres (a 0.1 m cell holds the wall face somewhere inside it), so 0.30
    # is ~0.25-0.35 m to the face: LESS than the radius. It can't go higher:
    # real Cartographer corridors are drawn 0.7-0.9 m wide (thick walls, a
    # wall drawn twice by drifted submaps), and replaying the Gazebo annex5
    # maps (runs 160131/162248, 2026-11-28) with 0.33 cut the reachable area
    # from ~86 m2 to 19-62 m2 (0.38: nothing). The distance to the real wall
    # is kept by the live LiDAR instead (FollowConfig: scan push + the
    # scan_stop_m = 0.40 keep-out on every step, los_clearance_m 0.36), which
    # held min wall 0.34-0.36 m in every clean Gazebo annex5 run. Soft band to
    # 0.6 m: paths keep to the middle (test_explore_logic.py: TestCorridors).
    # (The old single `inflation_m` 0.30 -> "raise to ~0.38" note no longer
    # applies: this hard/soft pair replaced it, and 0.38 closes the corridors.)
    # TODO(hardware, Phase 2): measure the real radius with guards. 0.30 stays
    # unless it is > ~0.37 m: then raise FollowConfig.scan_stop_m (keep-out)
    # to radius + ~0.04 m first, not this. Keep README 7.5 the same
    # (test_real_config.py checks it).
    explore=ExploreConfig(hard_clearance_m=0.30, soft_clearance_m=0.60),
    follow=FollowConfig(lookahead_m=0.5, yaw_mode="hold"),
)

# Small-space practice (open area / mock maze, hardware checklist Phases 4-5):
# NIDAR_TEST=1 ./scripts/jetson/start_jetson.sh. Same as CONFIG except: 5 m
# geofence (the arena geofence is 23 m), 90 s of exploring, then home, and a
# 5 min flight limit for the dynamic turn-back. The Pixhawk fence (30 m, 2 m
# high) stays as the backstop. kp 2026-12-09: only an open area to test in.
TEST_MODE = os.environ.get("NIDAR_TEST", "0") == "1"
CONFIG_TEST = dataclasses.replace(CONFIG, geofence_m=5.0, explore_budget_s=90.0, flight_limit_s=300.0)

# ArduPilot SITL in the Gazebo maze (2 m corridors). The sim drone is the iris
# resized to AirMouse (sim/tools/make_sim_world.py: 450 mm, 9 in props, no
# guards) -> radius ~0.34 m: same clearances as the real drone, so the
# Annexure 5 maze (--world annex5, 1 m corridors) is flyable.
CONFIG_SIM = MainConfig(
    takeoff_altitude_m=1.0,
    cruise_speed_mps=0.5,
    # Whole mission (explore + home + land) inside ~15 min, getting home is
    # the main goal (kp's team 2026-11-28: battery ~20 min): no fixed explore
    # budget, dynamic turn-back -- explore while time_left - 90 s > 1.5 x
    # (A* path home / 0.3 m/s + 30 s), time_left = 900 s - time since START.
    # Past 15 min it only warns and keeps flying to the entry. 0.3 m/s:
    # annex5 run 20261128_215112 flew home 52 m in 136 s = 0.38 m/s at 0.5 m/s cruise
    # (0.18 m/s before the 0.40 keep-out + no return pauses). SITL's battery does not drain (no
    # SIM_BATT_CAP_AH), so time is the only limit in the sim.
    flight_limit_s=900.0,
    turnback_margin_s=90.0,
    return_speed_mps=0.3,
    geofence_m=25.0,  # Annexure 5 maze: its far corner is ~21.2 m from the entry
    min_battery_voltage_v=14.7,  # SITL battery is set to 4S in sim/params/nidar_sitl.parm
    low_battery_v=14.5,
    critical_battery_v=14.0,
    explore=ExploreConfig(hard_clearance_m=0.30, soft_clearance_m=0.60),  # as CONFIG (see there): wall distance comes from the live scan
    follow=FollowConfig(lookahead_m=0.6, yaw_mode="hold"),
    # Gazebo in WSL can run well below real time (software rendering of the
    # LiDAR): the mission clock is sim time (_mission_now below), but message ages
    # are measured in wall time, so messages arrive "late" -- looser limits.
    state_stale_s=10.0,
    position_stale_s=3.0,
    map_stale_s=15.0,
)

# Same EKF origin as the hover mission (no GPS indoors).
EKF_ORIGIN = (12.9165, 79.1325, 216.0)
BODY_FRAME = os.environ.get("NIDAR_BODY_FRAME", "laser")
SCAN_TOPIC = os.environ.get("NIDAR_SCAN_TOPIC", "/scan")  # the RPLIDAR / Gazebo LiDAR (frame = BODY_FRAME)
MAP_FRAME = "map"
# Grid snapping (nidar_autonomy.grid_snap): the SLAM drift measured from the
# live scan against the arena's 1 m grid; the way home flies to the real
# entry. NIDAR_GRID_SNAP=0 turns it off.
GRID_SNAP = os.environ.get("NIDAR_GRID_SNAP", "1") != "0"
GRID_SNAP_ALIGN_PERIOD_S = 3.0  # arena alignment + sticky arena grid refit from /map (worker thread)
GRID_SNAP_SCAN_PERIOD_S = 0.2  # scans used at most this often

_CONFLICTING_NODES = ("mission_state_node",)
_LAST_RESORT = " -- TAKE OVER ON THE RC TRANSMITTER"


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def with_explore_mode(config: MainConfig, mode: str) -> MainConfig:
    """`config` with explore_mode set; "grid" also turns on the brief scan
    pauses at turns, junctions and the frontier square (kp, 2026-11-25)."""
    if mode == "frontier":
        return config
    explore = dataclasses.replace(config.explore, explore_mode=mode)
    follow = dataclasses.replace(config.follow, corner_dwell_s=0.7, goal_dwell_s=0.7)
    return dataclasses.replace(config, explore=explore, follow=follow)


class MainMissionNode(Node):
    def __init__(self, sim: bool, explore_mode: str = "frontier") -> None:
        self._sim = sim
        self._mission_id = "main_mission_sim" if sim else "main_mission"
        super().__init__(f"{self._mission_id}_mission")
        # explore mode: the START's choice (GCS dropdown, radio param5) >
        # NIDAR_EXPLORE / --explore (explore_mode here) > frontier
        self._base_config = CONFIG_SIM if sim else (CONFIG_TEST if TEST_MODE else CONFIG)
        if TEST_MODE and not sim:
            self.get_logger().warning(f"[{_now()}] NIDAR_TEST=1: small-space TEST config "
                                      "(geofence 5 m, explore 90 s, flight limit 300 s) -- not for the arena")
        self._default_explore = explore_mode
        self._start_explore = None  # explore_mode of the latest mission selection
        self._config = with_explore_mode(self._base_config, explore_mode)
        self._lock = threading.RLock()
        self._mission = MainMission(self._config, self._mission_id)
        # The sim's /mavros/state can arrive seconds apart (slower than real
        # time): give ARM/DISARM longer to show up there. The drone keeps 2 s.
        flight = (
            FlightCommandClient(self, already_spinning=True, state_confirm_timeout_sec=10.0)
            if sim else FlightCommandClient(self, already_spinning=True)
        )
        self._vehicle = ArduCopterVehicle(self, flight)
        # one selection per START (TeamArdra failsafe, mission_selection.py)
        self._selection = MissionSelection()
        self._streams_requested = False
        self._last_logged = (self._mission.state, self._mission.detail)
        self._map = None  # (dict, monotonic receive time)
        self._scan = None  # (closest return per sector in the LiDAR frame, monotonic receive time)
        self._radio = None  # (GCS silence in s as radio_command_node reported it, monotonic receive time)
        self._grid_snap = GridSnap()
        self._snap_alignment = None
        self._edge_memory = EdgeMemory()  # sticky walls of the mission's own arena grid
        self._arena = None  # the latest sticky arena grid (the way home through it)
        # The grid fit starts again at every START (the radio node resets the
        # SLAM map first: new frame), searching near the drone's yaw then.
        self._align_prior = None
        self._align_gen = 0
        self._track_at = -1e9
        self._snap_scan_at = -1e9
        self._stop = threading.Event()
        if GRID_SNAP:
            threading.Thread(target=self._alignment_loop, daemon=True).start()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._guarded("map", self._on_map), map_qos)
        self.create_subscription(LaserScan, SCAN_TOPIC, self._guarded("scan", self._on_scan), qos_profile_sensor_data)
        self.create_subscription(String, MISSION_SELECT_TOPIC, self._guarded("selection", self._on_select), 10)
        self.create_subscription(String, VALIDATED_COMMAND_TOPIC, self._guarded("command", self._on_command), 10)
        self.create_subscription(String, RADIO_STATUS_TOPIC, self._guarded("radio status", self._on_radio_status), 10)
        status_topic = MAIN_MISSION_SIM_STATUS_TOPIC if sim else MAIN_MISSION_STATUS_TOPIC
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_timer(0.1, self._guarded("tick", self._tick))
        self.create_timer(0.5, self._guarded("status", self._publish_status))

        kind = "SIM (ArduPilot SITL)" if sim else "REAL FLIGHT"
        self.get_logger().warning(
            f"[{_now()}] {self._mission_id} ready ({kind}): takeoff {self._config.takeoff_altitude_m} m, "
            f"flight limit {self._config.flight_limit_s} s (dynamic turn-back), explore budget {self._config.explore_budget_s} s; waiting for radio START"
        )

    # -- inputs -------------------------------------------------------------

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = (occupancy_grid_msg_to_dict(msg), time.monotonic())

    def _on_radio_status(self, msg: String) -> None:
        try:
            age = json.loads(msg.data).get("last_rx_age_s")
        except (json.JSONDecodeError, TypeError, AttributeError):
            return
        if isinstance(age, (int, float)):
            self._radio = (float(age), time.monotonic())

    def _radio_age(self):
        """Seconds since the GCS was last heard: the radio node's figure plus
        the age of its report (a dead radio node counts as silence too).
        None until the first report: no radio status, no radio-loss action."""
        if self._radio is None:
            return None
        return self._radio[0] + (time.monotonic() - self._radio[1])

    def _on_scan(self, msg: LaserScan) -> None:
        f = self._config.follow
        pts = scan_sector_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                 max(f.scan_min_range_m, msg.range_min), msg.range_max, f.scan_sector_deg)
        self._scan = (tuple(pts), time.monotonic())
        al = self._snap_alignment
        now = time.monotonic()
        if GRID_SNAP and al is not None and now - self._snap_scan_at >= GRID_SNAP_SCAN_PERIOD_S:
            self._snap_scan_at = now
            try:
                tf = self._tf_buffer.lookup_transform(MAP_FRAME, BODY_FRAME, Time())
            except TransformException:
                return
            t, q = tf.transform.translation, tf.transform.rotation
            pose = (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
            with self._lock:
                self._grid_snap.update(al, pose, points)

    def _alignment_loop(self) -> None:
        """The arena grid's alignment for grid snapping, refit from the newest
        /map every few seconds off the ROS callbacks (~0.05-0.5 s of CPU)."""
        done = None
        while not self._stop.wait(GRID_SNAP_ALIGN_PERIOD_S):
            entry = self._map
            if entry is None or entry is done:
                continue
            done = entry
            gen = self._align_gen
            try:
                g = entry[0]
                i = g["info"]
                m = OccupancyMap(g["data"], int(i["width"]), int(i["height"]), float(i["resolution"]),
                                 float(i["origin"]["position"]["x"]), float(i["origin"]["position"]["y"]))
                al = estimate_alignment(m, near=self._snap_alignment, prior_rad=self._align_prior)
                if al is not None:
                    grid = build_grid(m, al, memory=self._edge_memory)
                    with self._lock:
                        if gen == self._align_gen:  # not from before a START
                            self._snap_alignment = al
                            self._arena = grid
            except Exception as exc:  # noqa: BLE001 -- never take the mission down
                self.get_logger().error(f"[{_now()}] grid snap alignment failed: {exc!r}")

    def _mission_now(self) -> float:
        """The mission's `now`: wall (monotonic) on the drone; sim seconds in
        the simulator, so timeouts and budgets keep their meaning when
        Gazebo runs slower than real time."""
        if self._sim:
            return self.get_clock().now().nanoseconds / 1e9
        return time.monotonic()

    def _perception(self) -> Perception:
        grid, map_age = (None, None) if self._map is None else (self._map[0], time.monotonic() - self._map[1])
        pose = age = None
        try:
            tf = self._tf_buffer.lookup_transform(MAP_FRAME, BODY_FRAME, Time())
        except TransformException:
            tf = None
        if tf is not None:
            t, q = tf.transform.translation, tf.transform.rotation
            pose = (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            stamp = Time.from_msg(tf.header.stamp)
            age = max(0.0, (self.get_clock().now() - stamp).nanoseconds / 1e9)
        scan, scan_age = (None, None) if self._scan is None else (self._scan[0], time.monotonic() - self._scan[1])
        drift = None
        if GRID_SNAP and self._grid_snap.accepted > 0:
            drift = self._grid_snap.drift
        if GRID_SNAP and pose is not None and time.monotonic() - self._track_at >= 0.2:
            self._track_at = time.monotonic()  # the drone's track for the sticky walls' fly-through
            self._edge_memory.add_pose(*self._grid_snap.corrected(pose[0], pose[1]))
        return Perception(grid, map_age, pose, age, scan, scan_age, drift, self._arena if GRID_SNAP else None,
                          self._radio_age())

    def _on_select(self, msg: String) -> None:
        try:
            selection = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warning(f"ignoring malformed mission selection {msg.data!r}")
            return
        if isinstance(selection, dict):
            self._selection.update(selection.get("mission_id"), time.monotonic())
            self._start_explore = selection.get("explore_mode")

    def _on_command(self, msg: String) -> None:
        now = self._mission_now()
        wall = time.monotonic()  # the mission selection is timed in wall time
        snap = self._vehicle.snapshot()
        with self._lock:
            if msg.data == "abort":
                self.get_logger().error(f"[{_now()}] ABORT received (state {self._mission.state})")
                self._run(self._mission.abort(now, snap))
                return
            if msg.data == "recall":
                self.get_logger().error(f"[{_now()}] RECALL received (state {self._mission.state})")
                self._run(self._mission.recall(now, snap))
                return
            if msg.data != "start":
                return
            for_us, problem = self._selection.take_for(self._mission_id, wall)
            requested, self._start_explore = self._start_explore, None  # one selection, one START
            if not for_us:
                return  # another mission's START: not ours, not a failure
            problem = problem or self._start_problem()
            if problem:
                self.get_logger().error(f"[{_now()}] START refused: {problem}")
                self._mission.reject_start(problem)
                self._log_change()
                return
            mode = explore_mode_for_start(requested, self._default_explore)
            self.get_logger().warning(
                f"[{_now()}] START received for {self._mission_id} (explore {mode}, "
                f"{'chosen in the START' if requested in EXPLORE_MODES else 'NIDAR_EXPLORE/default'})"
            )
            if self._mission.state in TERMINAL_STATES:
                self._config = with_explore_mode(self._base_config, mode)
            self._reset_grid_fit()
            self._run(self._mission.start(now, snap, self._perception(), config=self._config))

    def _reset_grid_fit(self) -> None:
        """New run: forget the last run's grid fit, sticky walls and drift
        (the map may be a fresh one), and fit around the drone's yaw now.
        Called with self._lock held."""
        self._align_gen += 1
        self._snap_alignment = None
        self._arena = None
        self._edge_memory = EdgeMemory()
        self._grid_snap = GridSnap()
        self._align_prior = None
        try:
            q = self._tf_buffer.lookup_transform(MAP_FRAME, BODY_FRAME, Time()).transform.rotation
            self._align_prior = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        except TransformException:
            pass

    def _start_problem(self):
        """Checks beyond the mission selection (already checked by take_for)."""
        in_sim = os.environ.get("NIDAR_SIM") == "1"
        if self._sim and not in_sim:
            return "Main Mission (Sim) only runs in the simulator (start_sim.sh) -- select Main Mission"
        if not self._sim and in_sim:
            return "this is the simulator -- select Main Mission (Sim)"
        running = [n for n in _CONFLICTING_NODES if n in self.get_node_names()]
        if running:
            return f"{', '.join(running)} is running and would arm independently -- stop it first"
        return None

    # -- loop -----------------------------------------------------------------

    def _tick(self) -> None:
        snap = self._vehicle.snapshot()
        if snap.fcu_connected and not self._streams_requested:
            self._vehicle.reset_link()
            self._vehicle.request_streams()
            self._streams_requested = True
        elif not snap.fcu_connected:
            self._streams_requested = False
        if snap.fcu_connected:
            self._vehicle.ensure_ekf_origin(*EKF_ORIGIN)
        with self._lock:
            seen = self._perception()
            self._run(self._mission.tick(self._mission_now(), snap, seen))
            if self._sim:
                self._debug_line(snap, seen)

    def _debug_line(self, snap, seen) -> None:
        """Sim only, 2 Hz: what the mission believes (SLAM pose, FCU local
        pose, map->local transform, last goto) -- compared against Gazebo
        truth by sim/tools/score_run.py runs."""
        now = self._mission_now()
        if now - getattr(self, "_dbg_last", -1e9) < 0.5:
            return
        self._dbg_last = now
        tr = self._mission._transform
        f = lambda v: "None" if v is None else ",".join(f"{a:.3f}" for a in v)  # noqa: E731
        local = None if snap.position is None or snap.yaw is None else (snap.position[0], snap.position[1], snap.yaw)
        self.get_logger().info(
            f"DBG t={now:.2f} state={self._mission.state} slam={f(seen.slam_pose)} local={f(local)} "
            f"tr={tr.x:.3f},{tr.y:.3f},{tr.yaw:.3f},{tr.scale:.3f},{int(tr.initialized)} goto={f(getattr(self, '_dbg_goto', None))} "
            f"scan={self._scan_summary(seen)} drift={f(seen.drift)}"
        )

    @staticmethod
    def _scan_summary(seen) -> str:
        """closest return (m) and bearing (deg, LiDAR frame) + returns within 0.6 m"""
        pts = seen.scan_points
        if not pts:
            return "None"
        x, y = min(pts, key=lambda p: p[0] * p[0] + p[1] * p[1])
        near = sum(1 for px, py in pts if px * px + py * py < 0.36)
        return f"{math.hypot(x, y):.2f}@{math.degrees(math.atan2(y, x)):.0f},{near}"

    def _run(self, actions) -> None:
        self._log_change()
        for action in actions:
            if action.kind == "goto":
                self._dbg_goto = action.value
                self._vehicle.goto(*action.value)  # every tick: not logged
                continue
            value = "" if action.value is None else action.value
            self.get_logger().warning(f"[{_now()}] action: {action.kind} {value}")
            done = lambda ok, detail, kind=action.kind: self._guarded(  # noqa: E731
                f"{kind} result", self._on_result
            )(kind, ok, detail)
            if action.kind == "set_mode":
                self._vehicle.set_mode(action.value, done)
            elif action.kind == "takeoff":
                self._vehicle.takeoff(action.value, done)
            elif action.kind == "set_speed":
                self._vehicle.set_speed(action.value, done)
            elif action.kind == "arm":
                self._vehicle.arm(done)
            elif action.kind == "disarm":
                self._vehicle.disarm(done)

    def _on_result(self, kind: str, ok: bool, detail: str) -> None:
        # Separate call sites per severity (rclpy raises otherwise).
        if ok:
            self.get_logger().info(f"[{_now()}] {kind} OK: {detail}")
        else:
            self.get_logger().error(f"[{_now()}] {kind} FAILED: {detail}")
        with self._lock:
            self._run(self._mission.on_result(self._mission_now(), kind, ok, detail))

    # -- crash safety net -------------------------------------------------------

    def _guarded(self, where: str, callback):
        def wrapper(*args):
            try:
                callback(*args)
            except Exception as exc:  # noqa: BLE001 -- last line of defence
                self.get_logger().error(
                    f"[{_now()}] INTERNAL ERROR in {where}: {exc!r}\n{traceback.format_exc()}"
                )
                try:
                    with self._lock:
                        actions = self._mission.internal_error(
                            self._mission_now(), f"internal error in {where}: {exc!r}"
                        )
                        self._run(actions)
                except Exception as exc2:  # noqa: BLE001
                    self.get_logger().error(
                        f"[{_now()}] could not make the vehicle safe after the error: {exc2!r}{_LAST_RESORT}"
                    )

        return wrapper

    def _log_change(self) -> None:
        current = (self._mission.state, self._mission.detail)
        if current != self._last_logged:
            self._last_logged = current
            self.get_logger().warning(f"[{_now()}] {self._mission_id}: {current[0]} -- {current[1]}")

    def _publish_status(self) -> None:
        with self._lock:
            status = self._mission.status(self._mission_now())
        status["vehicle"] = "sitl" if self._sim else "drone"
        self._status_pub.publish(String(data=json.dumps(status)))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--sim", action="store_true", help="Main Mission (Sim): ArduPilot SITL in Gazebo")
    parser.add_argument("--explore", choices=("frontier", "grid"), default=os.environ.get("NIDAR_EXPLORE", "frontier"),
                        help="exploration strategy (default frontier; env NIDAR_EXPLORE)")
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = MainMissionNode(sim=args.sim, explore_mode=args.explore)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
