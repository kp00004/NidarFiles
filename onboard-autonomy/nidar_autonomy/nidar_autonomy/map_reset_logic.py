"""Waiting for a SLAM map reset (Cartographer restart) -- pure, no rclpy.

How a reset works on the Jetson (scripts/jetson/start_jetson.sh):
  1. radio_command_node creates the flag file (NIDAR_MAP_RESET_FLAG).
  2. start_jetson.sh's Cartographer loop sees it, stops cartographer_node +
     cartographer_occupancy_grid_node, waits for them to exit, DELETES the
     flag, and starts both again. The new map's frame (origin and heading)
     is the LiDAR's pose at that moment, i.e. the drone where it stands.
  3. This logic says "done" once the flag is gone AND a /map and a
     map->laser TF stamped after that have arrived, plus a short settle.

Stamps are ROS time in seconds; deadlines are monotonic seconds. A reset
that doesn't finish in time is reported as "timeout" (the caller cancels
the START and removes the flag itself, so a late restart can never happen
mid-flight).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

STOP_TIMEOUT_S = 8.0  # flag still there: no Cartographer loop is running
RESTART_TIMEOUT_S = 25.0  # flag gone but no new map yet
SETTLE_S = 1.5  # after the first new map: a few more scans in before START

WAITING = "waiting"
DONE = "done"
TIMEOUT = "timeout"


@dataclass
class _Pending:
    asked_mono: float
    payload: Any
    stopped_ros: Optional[float] = None  # ROS time the old Cartographer was gone
    stopped_mono: Optional[float] = None
    map_ok: bool = False
    tf_ok: bool = False
    ready_mono: Optional[float] = None
    why: str = ""


class MapResetWait:
    """One reset at a time; a new begin() replaces the old one."""

    def __init__(self, stop_timeout_s: float = STOP_TIMEOUT_S,
                 restart_timeout_s: float = RESTART_TIMEOUT_S, settle_s: float = SETTLE_S) -> None:
        self._stop_timeout_s = stop_timeout_s
        self._restart_timeout_s = restart_timeout_s
        self._settle_s = settle_s
        self._p: Optional[_Pending] = None

    @property
    def active(self) -> bool:
        return self._p is not None

    @property
    def payload(self) -> Any:
        return None if self._p is None else self._p.payload

    @property
    def why(self) -> str:
        return "" if self._p is None else self._p.why

    def begin(self, mono_now: float, payload: Any = None) -> None:
        """payload: what to do when done (e.g. the START to forward)."""
        self._p = _Pending(mono_now, payload)

    def cancel(self) -> Any:
        payload, self._p = self.payload, None
        return payload

    def poll(self, mono_now: float, ros_now: float, flag_present: bool,
             map_stamp: Optional[float], tf_stamp: Optional[float]) -> Optional[str]:
        """None when nothing is pending, else WAITING / DONE / TIMEOUT. After
        DONE or TIMEOUT the reset is over (payload: read it before, or use
        finish())."""
        p = self._p
        if p is None:
            return None
        if p.stopped_ros is None:
            if flag_present:
                if mono_now - p.asked_mono > self._stop_timeout_s:
                    p.why = "Cartographer did not restart (is the map running?)"
                    return TIMEOUT
                return WAITING
            p.stopped_ros, p.stopped_mono = ros_now, mono_now
        p.map_ok = p.map_ok or (map_stamp is not None and map_stamp >= p.stopped_ros)
        p.tf_ok = p.tf_ok or (tf_stamp is not None and tf_stamp >= p.stopped_ros)
        if p.map_ok and p.tf_ok:
            if p.ready_mono is None:
                p.ready_mono = mono_now
            if mono_now - p.ready_mono >= self._settle_s:
                return DONE
            return WAITING
        if mono_now - p.stopped_mono > self._restart_timeout_s:
            p.why = "no new map from Cartographer after the restart"
            return TIMEOUT
        return WAITING

    def finish(self) -> Any:
        """End the reset (after DONE / TIMEOUT); returns its payload."""
        return self.cancel()
