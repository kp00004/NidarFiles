"""MTF-01 bridge node: MicoAir MTF-01 on a Jetson serial port -> Pixhawk.

Reads the sensor's MAVLink (OPTICAL_FLOW + DISTANCE_SENSOR) from
serial_port and publishes each message on /uas1/mavlink_sink; the MAVROS
router sends it to the Pixhawk over Ethernet, where FLOW_TYPE=5 /
RNGFND1_TYPE=10 use it exactly as if the sensor were on TELEM1.
Logic (parsing, CRC, re-framing) is in mtf01_bridge_logic.py.

Parameters:
  serial_port   default /dev/ttyTHS1 (Orin Nano 40-pin header: pin 8 TX ->
                sensor RX, pin 10 RX <- sensor TX, pin 2 5V, pin 6 GND)
  baud          default 115200 (MTF-01 Mav_APM default)

SAFETY: with this wiring the Jetson is in the Pixhawk's position chain. If
this node or the Jetson dies, flow stops, the EKF loses position, and only
Stabilize / AltHold remain -- the RC pilot must take over.

Started by start_jetson.sh when NIDAR_MTF01_PORT is set.
"""
from __future__ import annotations

import threading
import time
from typing import Optional

import rclpy
from mavros_msgs.msg import Mavlink
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .mtf01_bridge_logic import Mtf01Health, Mtf01Parser, ros_mavlink_fields
from .topics import FCU_RAW_MAVLINK_SINK_TOPIC

_REOPEN_S = 2.0
_REPORT_S = 5.0


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


class Mtf01BridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("mtf01_bridge")
        self._port = self.declare_parameter("serial_port", "/dev/ttyTHS1").value
        self._baud = int(self.declare_parameter("baud", 115200).value)
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(Mavlink, FCU_RAW_MAVLINK_SINK_TOPIC, qos)
        self._health = Mtf01Health()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self.create_timer(_REPORT_S, self._report)
        self.get_logger().info(
            f"[{_now()}] mtf01_bridge: {self._port} @ {self._baud} -> {FCU_RAW_MAVLINK_SINK_TOPIC}"
        )

    def _report(self) -> None:
        with self._lock:
            line = self._health.report(time.monotonic(), _REPORT_S)
            stale = self._health.stale(time.monotonic())
        log = self.get_logger().warning if stale else self.get_logger().info
        log(f"[{_now()}] {line}")

    def _publish(self, frame) -> None:
        msg = Mavlink()
        msg.header.stamp = self.get_clock().now().to_msg()
        for name, value in ros_mavlink_fields(frame).items():
            setattr(msg, name, value)
        self._pub.publish(msg)

    def _run(self) -> None:
        import serial

        warned = False
        while not self._stop.is_set():
            try:
                ser = serial.Serial(self._port, self._baud, timeout=0.05)
            except Exception as exc:  # noqa: BLE001 -- missing port / permissions
                if not warned:
                    self.get_logger().error(
                        f"[{_now()}] MTF-01 port not opened: {exc}; retrying every {_REOPEN_S:g} s"
                    )
                    warned = True
                self._stop.wait(_REOPEN_S)
                continue
            warned = False
            self.get_logger().info(f"[{_now()}] MTF-01 reading {self._port}")
            parser = Mtf01Parser()
            try:
                while not self._stop.is_set():
                    for frame in parser.feed(ser.read(256)):
                        with self._lock:
                            self._health.update(time.monotonic(), frame)
                        self._publish(frame)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"[{_now()}] MTF-01 read failed: {exc!r}; reopening")
            finally:
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass

    def destroy_node(self) -> bool:
        self._stop.set()
        self._thread.join(timeout=2.0)
        return super().destroy_node()


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = Mtf01BridgeNode()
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
