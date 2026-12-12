"""Flown-path history for the Map panel's trail (GET /api/track).

The backend hears every SLAM pose the Jetson sends (radio SLAM_POSE, the same
source /api/map's `robot` comes from), so it keeps the whole flight even when
no browser is open; a page opened mid-run fetches this and draws the full
trail. Display data only -- nothing here is ever sent to the drone.

Same rules as the frontend's flightTrail.ts: a point closer than
MIN_SPACING_M to the last kept one is skipped (hovering adds nothing), past
MAX_POINTS every second point is dropped (the start and the newest point are
always kept), and a new mission START (a new command nonce) starts a new track.
"""
from __future__ import annotations

import math
import threading
from typing import Optional

MIN_SPACING_M = 0.1
MAX_POINTS = 3000


def run_key_for(
    command: str, nonce: Optional[int], acked: Optional[bool], accepted: Optional[bool] = None
) -> Optional[str]:
    """The mission-run id the frontend uses (flightTrail.ts missionRunKey):
    "start:<nonce>" for a START the Jetson acknowledged, "reset_map:<nonce>"
    for a map reset it accepted (new SLAM frame: the old path no longer
    lines up), else None."""
    if nonce is None:
        return None
    if command == "reset_map":
        return f"reset_map:{nonce}" if accepted else None
    if command != "start" or acked is False:
        return None
    return f"start:{nonce}"


class FlightTrack:
    def __init__(self, min_spacing: float = MIN_SPACING_M, max_points: int = MAX_POINTS) -> None:
        self._lock = threading.Lock()
        self._min_spacing = min_spacing
        self._max_points = max_points
        self._points: list[tuple[float, float]] = []
        self._run_key: Optional[str] = None

    def append(self, x: float, y: float) -> bool:
        """Adds a map-frame position; False when skipped (too close / not finite)."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return False
        with self._lock:
            if self._points:
                lx, ly = self._points[-1]
                if math.hypot(x - lx, y - ly) < self._min_spacing:
                    return False
            self._points.append((x, y))
            if len(self._points) > self._max_points:
                newest = self._points[-1]
                thinned = self._points[::2]
                if thinned[-1] != newest:
                    thinned.append(newest)
                self._points = thinned
            return True

    def reset(self, run_key: Optional[str]) -> None:
        """A new mission run: forget the old track (no-op for the same run)."""
        with self._lock:
            if run_key is not None and run_key == self._run_key:
                return
            self._run_key = run_key
            self._points = []

    def clear(self) -> None:
        """New SLAM frame (map reset): forget the points, keep the run."""
        with self._lock:
            self._points = []

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "run_key": self._run_key,
                "points": [[x, y] for x, y in self._points],
                "min_spacing_m": self._min_spacing,
            }
