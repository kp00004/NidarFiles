#!/usr/bin/env python3
"""Sim only: republish the FCU odometry (/mavros/local_position/odom) on
/sim/odom stamped with the SIM clock, for Cartographer (nidar_2d_odom.lua).

MAVROS runs on wall time in the sim while Gazebo's /scan carries sim time;
Cartographer orders all sensor data by stamp, so wall-stamped odometry (far
"in the future") stalled its queue ("Queue waiting for data: (0, scan)") and
no /map came out (2026-11-26). Started by start_sim.sh with use_sim_time.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class OdomRestamp(Node):
    def __init__(self) -> None:
        super().__init__("odom_restamp")
        self._pub = self.create_publisher(Odometry, "/sim/odom", 50)
        self._last_ns = 0
        self.create_subscription(Odometry, "/mavros/local_position/odom", self._on_odom, qos_profile_sensor_data)

    def _on_odom(self, msg: Odometry) -> None:
        now = self.get_clock().now()
        # Cartographer aborts on two odometry samples with the same stamp
        # ("Check failed: data.time > ...", 2026-11-26): the sim clock ticks
        # coarser than MAVROS publishes, and is 0 before /clock arrives.
        if now.nanoseconds == 0 or now.nanoseconds <= self._last_ns:
            return
        self._last_ns = now.nanoseconds
        msg.header.stamp = now.to_msg()
        msg.child_frame_id = "base_link"
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = OdomRestamp()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
