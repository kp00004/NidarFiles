"""SLAM pose -> /mavros/vision_pose/pose for the Pixhawk's EKF (ExternalNav).

Only runs in the optional EKF-SLAM mode (NIDAR_EKF_SLAM=1, started by
start_sim.sh / start_jetson.sh --ekf-slam). The decisions (jump slewing,
staleness, recovery) are in vision_pose_bridge.py; this node only does
the ROS plumbing:

  TF map -> laser (Cartographer)  --+
  /scan (LiDAR alive?)              +-> VisionPoseBridge -> /mavros/vision_pose/pose
                                    |                       (PoseStamped, frame "map", ENU,
                                    |                        stamp = the SLAM pose's own time)
                                    +-> /vision_pose_bridge/status (JSON, 1 Hz)

The pose is the LiDAR's ("laser"), so the Pixhawk's VISO_POS_X/Y/Z must be
the LiDAR's position relative to the flight controller (FRD, metres) --
ArduPilot moves it to the IMU itself. Timestamps: the TF stamp is passed
through; MAVROS sends it as VISION_POSITION_ESTIMATE.usec and ArduPilot's
jitter correction maps it onto its own clock (VISO_DELAY_MS adds the
fixed SLAM lag on top). In the sim everything is on sim time (use_sim_time),
like SITL's own clock.

Parameters:
  map_frame / body_frame   "map" / "laser"
  rate_hz                  25.0 (ArduPilot wants 15-50 Hz ExternalNav)
  tf_stale_s, scan_stale_s 0.5 / 0.5
  jump_m, slew_mps         0.20 / 0.15 (see BridgeConfig)
  fallback_source          false. true: after fallback_after_s (2 s) of
                           stale SLAM, send MAV_CMD_SET_EKF_SOURCE_SET 2
                           (EK3_SRC2 = the default flow + compass set), and
                           back to set 1 once SLAM has been healthy 3 s.
                           Off by default: the compass indoors can disagree
                           with the SLAM heading by tens of degrees, and a
                           yaw reset mid-corridor is worse than a few
                           seconds on the gyros (the mission lands after
                           6 s without SLAM anyway).
"""

from __future__ import annotations

import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import yaw_from_quaternion
from .topics import SCAN_TOPIC, VISION_POSE_BRIDGE_STATUS_TOPIC, VISION_POSE_TOPIC
from .vision_pose_bridge import BridgeConfig, VisionPoseBridge, enu_pose_message_fields

MAV_CMD_SET_EKF_SOURCE_SET = 42007
RECOVER_TO_SET1_S = 3.0


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


class VisionPoseBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_pose_bridge_node")
        d = BridgeConfig()
        self._map_frame = self.declare_parameter("map_frame", "map").value
        self._body_frame = self.declare_parameter("body_frame", "laser").value
        config = BridgeConfig(
            rate_hz=float(self.declare_parameter("rate_hz", d.rate_hz).value),
            tf_stale_s=float(self.declare_parameter("tf_stale_s", d.tf_stale_s).value),
            scan_stale_s=float(self.declare_parameter("scan_stale_s", d.scan_stale_s).value),
            jump_m=float(self.declare_parameter("jump_m", d.jump_m).value),
            slew_mps=float(self.declare_parameter("slew_mps", d.slew_mps).value),
            fallback_after_s=float(self.declare_parameter("fallback_after_s", d.fallback_after_s).value),
        )
        self._fallback = bool(self.declare_parameter("fallback_source", False).value)
        self._bridge = VisionPoseBridge(config)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._scan_at = None  # node-clock seconds of the last scan
        self.create_subscription(LaserScan, SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)
        self._pub = self.create_publisher(PoseStamped, VISION_POSE_TOPIC, 10)
        self._status_pub = self.create_publisher(String, VISION_POSE_BRIDGE_STATUS_TOPIC, 10)
        self._source_set = 1
        self._healthy_since = None
        self._cmd = None
        if self._fallback:
            from mavros_msgs.srv import CommandLong
            self._cmd = self.create_client(CommandLong, "/mavros/cmd/command")
        self.create_timer(1.0 / config.rate_hz, self._tick)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().warning(
            f"[{_now()}] EKF-SLAM bridge: TF {self._map_frame} -> {self._body_frame} -> {VISION_POSE_TOPIC} "
            f"at {config.rate_hz:g} Hz (jump > {config.jump_m:g} m slewed at {config.slew_mps:g} m/s; "
            f"stale after {config.tf_stale_s:g} s TF / {config.scan_stale_s:g} s scan; "
            f"fallback to EKF source set 2: {'ON' if self._fallback else 'off'})"
        )

    def _clock_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_scan(self, _msg: LaserScan) -> None:
        self._scan_at = self._clock_s()

    def _tick(self) -> None:
        now = self._clock_s()
        pose = stamp = None
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._body_frame, Time())
        except TransformException:
            tf = None
        if tf is not None:
            t, q = tf.transform.translation, tf.transform.rotation
            pose = (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            stamp = Time.from_msg(tf.header.stamp).nanoseconds / 1e9
        scan_age = None if self._scan_at is None else max(0.0, now - self._scan_at)
        out = self._bridge.update(now, pose, stamp, scan_age)
        if out.event:
            self.get_logger().warning(f"[{_now()}] {out.event}")
        if out.pose is not None:
            msg = PoseStamped()
            msg.header.frame_id = self._map_frame
            msg.header.stamp = tf.header.stamp
            f = enu_pose_message_fields(out.pose)
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = f["position"]
            (msg.pose.orientation.x, msg.pose.orientation.y,
             msg.pose.orientation.z, msg.pose.orientation.w) = f["orientation"]
            self._pub.publish(msg)
        if self._fallback:
            self._manage_source(now, out.pose is not None)

    def _manage_source(self, now: float, healthy: bool) -> None:
        if healthy:
            self._healthy_since = self._healthy_since if self._healthy_since is not None else now
        else:
            self._healthy_since = None
        if self._source_set == 1 and self._bridge.want_fallback_source(now):
            self._set_source(2, "SLAM stale -> EKF source set 2 (optical flow + compass)")
        elif self._source_set == 2 and self._healthy_since is not None and now - self._healthy_since >= RECOVER_TO_SET1_S:
            self._set_source(1, "SLAM healthy again -> EKF source set 1 (ExternalNav)")

    def _set_source(self, source_set: int, why: str) -> None:
        from mavros_msgs.srv import CommandLong
        if not self._cmd.service_is_ready():
            self.get_logger().error(f"[{_now()}] {why}: /mavros/cmd/command not available")
            return
        req = CommandLong.Request()
        req.command = MAV_CMD_SET_EKF_SOURCE_SET
        req.param1 = float(source_set)
        self._cmd.call_async(req)
        self._source_set = source_set
        self.get_logger().warning(f"[{_now()}] {why}")

    def _publish_status(self) -> None:
        now = self._clock_s()
        status = self._bridge.status(now)
        status["ekf_source_set"] = self._source_set
        self._status_pub.publish(String(data=json.dumps(status)))


def main() -> None:
    rclpy.init()
    node = VisionPoseBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
