#!/usr/bin/env python3
"""Save the live /map (Cartographer's occupancy grid) during a sim run, every
--period sim seconds, as JSON in the shape explore_logic.PlanningGrid takes
({"info": {resolution, width, height, origin: {position: {x, y}}}, "data": [...]}),
so the planner can be replayed offline on the REAL map Gazebo + Cartographer made.

    python3 sim/tools/record_maps.py OUT_DIR [--period 10]      (Ctrl+C / SIGINT stops)
"""
import argparse
import json
import os
import signal

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapSaver(Node):
    def __init__(self, out: str, period: float) -> None:
        super().__init__("record_maps", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.out, self.period, self.last = out, period, None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)

    def on_map(self, msg: OccupancyGrid) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and t - self.last < self.period:
            return
        self.last = t
        i = msg.info
        grid = {
            "stamp": t,
            "info": {"resolution": i.resolution, "width": i.width, "height": i.height,
                     "origin": {"position": {"x": i.origin.position.x, "y": i.origin.position.y}}},
            "data": list(msg.data),
        }
        path = os.path.join(self.out, f"map_{t:08.1f}.json")
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(grid, fh)
        self.get_logger().info(f"saved {path} ({i.width}x{i.height} @ {i.resolution} m)")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--period", type=float, default=10.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = MapSaver(a.out, a.period)
    signal.signal(signal.SIGTERM, lambda *_: rclpy.shutdown())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
