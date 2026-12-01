"""SLAM pose -> the Pixhawk's EKF (ExternalNav), pure logic -- the
optional "EKF-SLAM" mode (NIDAR_EKF_SLAM=1 / --ekf-slam), see
vision_pose_bridge_node.py for the ROS side.

The node samples Cartographer's map -> laser pose (~25 Hz) and publishes
it on /mavros/vision_pose/pose (ENU, ROS frame "map"); MAVROS turns it
into VISION_POSITION_ESTIMATE and ArduCopter's EKF3 fuses it as its
horizontal position (EK3_SRC1_POSXY = 6) and heading (EK3_SRC1_YAW = 6)
while optical flow keeps giving velocity (EK3_SRC1_VELXY = 5). The FCU's
local frame then IS the SLAM map frame (up to the LiDAR mount offset,
VISO_POS_*), so the mission's map -> local transform should settle at
identity instead of tracking flow drift.

What this class decides, each sample:

  * Jumps. Cartographer can move its pose suddenly (scan-match slips;
    loop closures if they are ever turned on). A position step larger
    than max_speed * dt + jump_m, or a heading step larger than
    max_yaw_rate * dt + jump_yaw, is NOT passed straight to the EKF (a
    step that size is an innovation the EKF either rejects or snaps to,
    and both upset GUIDED). The jump goes into an offset so the published
    pose stays continuous, and the offset is bled off at slew_mps /
    slew_yaw_rps -- the EKF is walked onto the new SLAM pose at a speed
    the position controller follows calmly. (MAVROS's vision_pose plugin
    has no way to set VISION_POSITION_ESTIMATE.reset_counter, so the
    "this is a reset" route ArduPilot offers is not available here.)

  * Staleness. Cartographer keeps publishing map -> laser on TF even
    after the scans stop (it extrapolates), so a fresh TF stamp alone does
    not prove SLAM is alive: the LiDAR scan age is checked too. Stale ->
    publish nothing. ArduPilot then times the ExternalNav position out and
    dead-reckons on optical flow velocity (EK3_SRC1_VELXY = 5 stays on) --
    i.e. the same flow-only behaviour as the default mode; heading holds
    on the gyros. Optionally (fallback_after_s) the node asks the EKF to
    switch to source set 2 (= today's flow + compass set) with
    MAV_CMD_SET_EKF_SOURCE_SET; off by default, see the node.

  * Recovery. When SLAM comes back after a stale spell the EKF has been
    dead-reckoning, so where it is now is unknown here: the offset is
    cleared and the raw SLAM pose is sent (EKF3 resets its position to
    ExternalNav when that source returns after a timeout); the mission's
    transform sees that as a confirmed jump and re-fits.

Pure Python: no rclpy, unit-tested (test/test_vision_pose_bridge.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from .geometry import wrap

Pose2D = Tuple[float, float, float]  # x, y (m, ENU map frame), yaw (rad, CCW from x)

OK = "ok"
SLEWING = "slewing"  # publishing, still walking the EKF onto a jumped SLAM pose
STALE = "stale"  # SLAM silent: nothing published
NO_POSE = "no_pose"  # no map -> laser yet


@dataclass(frozen=True)
class BridgeConfig:
    rate_hz: float = 25.0
    tf_stale_s: float = 0.5  # pose older than this = stale
    scan_stale_s: float = 0.5  # no LiDAR scan for this long = stale (TF alone is extrapolated)
    max_speed_mps: float = 1.5  # faster than the drone can move between samples ...
    jump_m: float = 0.20  # ... by more than this = a jump
    max_yaw_rate_rps: float = math.radians(120.0)
    jump_yaw_rad: float = math.radians(8.0)
    slew_mps: float = 0.15  # a jump is fed to the EKF at this speed
    slew_yaw_rps: float = math.radians(6.0)
    fallback_after_s: float = 2.0  # stale this long -> want EKF source set 2 (if the node enables it)

    def __post_init__(self) -> None:
        if self.rate_hz <= 0 or self.slew_mps <= 0 or self.slew_yaw_rps <= 0:
            raise ValueError("rate_hz, slew_mps and slew_yaw_rps must be > 0")


@dataclass(frozen=True)
class BridgeOutput:
    pose: Optional[Pose2D]  # what to publish now (None = publish nothing)
    stamp: Optional[float]  # its time (the SLAM pose's stamp, seconds)
    state: str
    event: Optional[str] = None  # one-line log message for a change (jump, stale, resumed)


class VisionPoseBridge:
    """One instance per node. Feed `update()` each timer tick."""

    def __init__(self, config: BridgeConfig = BridgeConfig()) -> None:
        self.config = config
        self.state = NO_POSE
        # published = slam + (ox, oy); published yaw = slam yaw + oyaw
        self.offset: Pose2D = (0.0, 0.0, 0.0)
        self._last_slam: Optional[Tuple[float, Pose2D]] = None  # (stamp, raw SLAM pose)
        self._last_pub: Optional[Tuple[float, Pose2D]] = None  # (stamp, published pose)
        self._stale_since: Optional[float] = None
        self.jumps = 0
        self.last_jump: Optional[Tuple[float, float]] = None  # (metres, degrees)
        self.published = 0
        self.resumes = 0

    # -- the decision ---------------------------------------------------------

    def update(self, now: float, slam: Optional[Pose2D], stamp: Optional[float],
               scan_age_s: Optional[float]) -> BridgeOutput:
        """`slam` = the latest map -> laser pose and its `stamp` (same clock
        as `now`); `scan_age_s` = seconds since the last LiDAR scan (None =
        never). Returns what to publish."""
        c = self.config
        if slam is None or stamp is None:
            return self._go_stale(now, NO_POSE if self._last_slam is None else STALE, "no SLAM pose")
        if now - stamp > c.tf_stale_s:
            return self._go_stale(now, STALE, f"SLAM pose {now - stamp:.1f} s old")
        if scan_age_s is None or scan_age_s > c.scan_stale_s:
            age = "never" if scan_age_s is None else f"{scan_age_s:.1f} s ago"
            return self._go_stale(now, STALE, f"no LiDAR scan (last {age})")
        if self._last_slam is not None and stamp <= self._last_slam[0]:
            return BridgeOutput(None, None, self.state)  # same TF sample again: nothing new

        event = None
        if self.state in (STALE, NO_POSE) or self._last_slam is None:
            if self._last_slam is not None:
                self.resumes += 1
                event = f"SLAM back after {now - (self._stale_since or now):.1f} s -- sending the raw pose (EKF re-aligns)"
            self.offset = (0.0, 0.0, 0.0)
        else:
            self._bleed(stamp - self._last_slam[0])  # the earlier offset first: a new jump starts in place
            event = self._check_jump(stamp, slam)
        self._stale_since = None
        self._last_slam = (stamp, slam)

        ox, oy, oyaw = self.offset
        pose = (slam[0] + ox, slam[1] + oy, wrap(slam[2] + oyaw))
        self.state = OK if self._offset_small() else SLEWING
        self._last_pub = (stamp, pose)
        self.published += 1
        return BridgeOutput(pose, stamp, self.state, event)

    def want_fallback_source(self, now: float) -> bool:
        """Stale long enough that the EKF should drop to source set 2."""
        return self._stale_since is not None and now - self._stale_since >= self.config.fallback_after_s

    def status(self, now: float) -> dict:
        ox, oy, oyaw = self.offset
        return {
            "state": self.state,
            "published": self.published,
            "jumps": self.jumps,
            "last_jump_m": None if self.last_jump is None else round(self.last_jump[0], 3),
            "last_jump_deg": None if self.last_jump is None else round(self.last_jump[1], 1),
            "offset_m": round(math.hypot(ox, oy), 3),
            "offset_deg": round(math.degrees(oyaw), 2),
            "resumes": self.resumes,
            "stale_s": None if self._stale_since is None else round(now - self._stale_since, 1),
        }

    # -- internals ----------------------------------------------------------------

    def _go_stale(self, now: float, state: str, why: str) -> BridgeOutput:
        event = None
        if self._stale_since is None:
            self._stale_since = now
            if self._last_slam is not None:
                event = f"SLAM stale ({why}) -- not publishing; the EKF dead-reckons on optical flow"
        self.state = state
        return BridgeOutput(None, None, state, event)

    def _check_jump(self, stamp: float, slam: Pose2D) -> Optional[str]:
        c = self.config
        then, prev = self._last_slam
        dt = max(stamp - then, 0.0)
        dx, dy = slam[0] - prev[0], slam[1] - prev[1]
        step = math.hypot(dx, dy)
        dyaw = wrap(slam[2] - prev[2])
        pos_jump = step > c.max_speed_mps * dt + c.jump_m
        yaw_jump = abs(dyaw) > c.max_yaw_rate_rps * dt + c.jump_yaw_rad
        if not (pos_jump or yaw_jump):
            return None
        # Keep the published pose where it was (no motion assumed across a
        # jump: < max_speed * dt, a few cm at 25 Hz) -- the whole step goes
        # into the offset and is bled off at the slew rate.
        _, last_pub = self._last_pub
        self.offset = (last_pub[0] - slam[0], last_pub[1] - slam[1], wrap(last_pub[2] - slam[2]))
        self.jumps += 1
        self.last_jump = (step, math.degrees(dyaw))
        return (f"SLAM jump {step:.2f} m / {math.degrees(dyaw):+.1f} deg in {dt:.2f} s -- "
                f"slewing the EKF onto it at {c.slew_mps:.2f} m/s, {math.degrees(c.slew_yaw_rps):.0f} deg/s")

    def _bleed(self, dt: float) -> None:
        if dt <= 0:
            return
        c = self.config
        ox, oy, oyaw = self.offset
        d = math.hypot(ox, oy)
        if d > 0:
            k = max(0.0, d - c.slew_mps * dt) / d
            ox, oy = ox * k, oy * k
        step = c.slew_yaw_rps * dt
        oyaw = 0.0 if abs(oyaw) <= step else oyaw - math.copysign(step, oyaw)
        self.offset = (ox, oy, oyaw)

    def _offset_small(self) -> bool:
        ox, oy, oyaw = self.offset
        return math.hypot(ox, oy) < 1e-3 and abs(oyaw) < 1e-4


def enu_pose_message_fields(pose: Pose2D, z: float = 0.0) -> dict:
    """geometry_msgs/Pose fields (ENU, as MAVROS's vision_pose plugin wants:
    it converts to NED itself) for a planar pose. z is not used by the EKF
    (height stays on baro/rangefinder: EK3_SRC1_POSZ = 1)."""
    x, y, yaw = pose
    return {
        "position": (x, y, z),
        "orientation": (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)),  # x, y, z, w
    }


def ned_from_enu(pose: Pose2D) -> Pose2D:
    """What ArduPilot ends up with (NED x north/forward, y east/right, yaw
    clockwise) for an ENU pose -- MAVROS's conversion, for tests and logs."""
    x, y, yaw = pose
    return (y, x, wrap(math.pi / 2.0 - yaw))


__all__ = [
    "BridgeConfig", "BridgeOutput", "VisionPoseBridge", "enu_pose_message_fields", "ned_from_enu",
    "OK", "SLEWING", "STALE", "NO_POSE",
]
