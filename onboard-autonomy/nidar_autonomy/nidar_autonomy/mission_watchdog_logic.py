"""Mission watchdog decisions (pure, no ROS): mission_watchdog_node.py.

The Pixhawk's own "Jetson silent -> LAND" failsafe (FS_GCS) watches the
MAVROS heartbeat, not the mission programs. If a mission program dies or
hangs while it is flying (a crash past its own exception guard, a deadlock,
the OOM killer), MAVROS keeps the heartbeat going and the drone would sit in
GUIDED at its last setpoint until the battery failsafe (review 2026-12-04).

So: every mission publishes its status at 2 Hz. A mission whose last status
said it was running (any state but the startable ones) and that has been
silent for longer than `stale_s` while the vehicle is armed in GUIDED gets a
LAND, repeated every `retry_s` until the vehicle is in LAND or disarmed.
Never anything else: no arming, no other mode, nothing on the ground.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

IDLE_STATES = frozenset({"idle", "complete", "aborted", "failed", "pilot_override", "unknown", ""})


@dataclass
class MissionWatchdog:
    stale_s: float = 2.5  # missions publish status every 0.5 s
    retry_s: float = 2.0
    _last: Dict[str, Tuple[float, str]] = field(default_factory=dict)  # topic -> (time, state)
    _last_land_at: Optional[float] = None
    reason: str = ""

    def status(self, now: float, topic: str, state: Optional[str]) -> None:
        self._last[topic] = (now, state or "")

    def check(self, now: float, armed: Optional[bool], mode: Optional[str]) -> bool:
        """True = request LAND now."""
        if armed is False:
            # on the ground: forget states of missions that stopped
            # publishing (killed mid-flight earlier), or they would LAND the
            # next flight right after take-off. Live ones re-report in 0.5 s.
            self._last = {t: v for t, v in self._last.items() if now - v[0] <= self.stale_s}
        if not armed or mode != "GUIDED":
            self._last_land_at = None
            return False
        silent = [
            (topic, state, now - at)
            for topic, (at, state) in self._last.items()
            if state not in IDLE_STATES and now - at > self.stale_s
        ]
        if not silent:
            return False
        if self._last_land_at is not None and now - self._last_land_at < self.retry_s:
            return False
        self._last_land_at = now
        topic, state, age = silent[0]
        self.reason = f"{topic} silent for {age:.1f} s while '{state}' (armed, GUIDED)"
        return True
