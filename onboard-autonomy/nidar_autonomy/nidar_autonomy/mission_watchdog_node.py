"""Mission watchdog node: LAND if the flying mission program goes silent.

See mission_watchdog_logic.py for the rule. Started by start_jetson.sh next
to the missions (also in --dry-run, where it never acts: nothing arms).
"""
from __future__ import annotations

import json
import time
from typing import Optional

import rclpy
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from rclpy.node import Node
from std_msgs.msg import String

from .mission_watchdog_logic import MissionWatchdog
from .topics import (
    FCU_STATE_TOPIC,
    HOVER_STATUS_TOPIC,
    MAIN_MISSION_STATUS_TOPIC,
    MOTOR_TEST_STATUS_TOPIC,
)

WATCHED = (HOVER_STATUS_TOPIC, MOTOR_TEST_STATUS_TOPIC, MAIN_MISSION_STATUS_TOPIC)


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


class MissionWatchdogNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_watchdog")
        self._dog = MissionWatchdog(stale_s=float(self.declare_parameter("stale_s", 2.5).value))
        self._armed: Optional[bool] = None
        self._mode: Optional[str] = None
        for topic in WATCHED:
            self.create_subscription(String, topic, lambda msg, t=topic: self._on_status(t, msg), 10)
        self.create_subscription(State, FCU_STATE_TOPIC, self._on_state, 10)
        self._set_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.create_timer(0.5, self._check)
        self.get_logger().warning(f"[{_now()}] mission watchdog: LAND if a flying mission is silent > {self._dog.stale_s} s")

    def _on_status(self, topic: str, msg: String) -> None:
        try:
            state = json.loads(msg.data).get("state")
        except (json.JSONDecodeError, TypeError, AttributeError):
            state = None
        self._dog.status(time.monotonic(), topic, state)

    def _on_state(self, msg: State) -> None:
        self._armed = bool(msg.armed) if msg.connected else None
        self._mode = msg.mode if msg.connected else None

    def _check(self) -> None:
        if not self._dog.check(time.monotonic(), self._armed, self._mode):
            return
        self.get_logger().error(f"[{_now()}] WATCHDOG: {self._dog.reason} -- requesting LAND")
        if self._set_mode.service_is_ready():
            self._set_mode.call_async(SetMode.Request(custom_mode="LAND"))
        else:
            self.get_logger().error(f"[{_now()}] WATCHDOG: /mavros/set_mode not available")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionWatchdogNode()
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
