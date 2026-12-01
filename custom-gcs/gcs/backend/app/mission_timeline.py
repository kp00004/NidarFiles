"""Mission timeline for the GCS Timeline panel (GET /api/mission/timeline).

Built only from what already reaches the backend over the radio:

  - the Jetson HEARTBEAT's mission state   -> phase changes + the phase bar
  - the mission's `detail` STATUSTEXT line  -> what it is doing / why
  - NAMED_VALUE_FLOAT mm_elap / mm_turn     -> the mission's own clock (sim
    seconds in Gazebo) and the second it expects to turn back
  - the relayed FCU HEARTBEAT               -> armed / disarmed, mode changes

The backend keeps the log, so a browser opened mid-run (or reloaded) still
sees the whole run. Display data only -- nothing here goes to the drone.

Times are mission seconds since START: the Jetson's mm_elap when it arrives
(extrapolated between packets with the backend clock), else backend time
since the run began. Exploring goal lines are merged into one rolling event
(a count + the latest goal) so the list stays readable.
"""
from __future__ import annotations

import re
from typing import Callable, Optional

# The main mission's flight limit (missions/main_mission/mission.py
# flight_limit_s = 900: be home by 15 min). The panel's progress bar.
BUDGET_S = 900.0
MAX_EVENTS = 300
# mm_turn older than this is not shown (only sent while exploring)
TURN_STALE_S = 10.0

INACTIVE_STATES = frozenset({"idle", "complete", "aborted", "failed", "pilot_override", "unknown"})
END_STATES = frozenset({"complete", "aborted", "failed", "pilot_override"})

# mission state -> phase bar segment
STATE_PHASE = {
    "preflight": "preflight",
    "setting_guided": "preflight",
    "arming": "preflight",
    "taking_off": "takeoff",
    "hovering": "hover",
    "testing": "hover",
    "exploring": "explore",
    "returning": "return",
    "landing": "land",
    "complete": "done",
    "aborted": "done",
    "failed": "done",
    "pilot_override": "done",
}

STATE_LABEL = {
    "idle": "Idle -- waiting for START",
    "preflight": "Preflight checks",
    "setting_guided": "Switching to GUIDED",
    "arming": "Arming motors",
    "taking_off": "Taking off",
    "hovering": "Hovering",
    "testing": "Testing",
    "exploring": "Exploring the arena",
    "returning": "Returning to the entry",
    "landing": "Landing",
    "complete": "Mission complete",
    "aborted": "Mission aborted",
    "failed": "Mission failed",
    "pilot_override": "Pilot took control",
    "unknown": "Unknown state",
}

_STATE_LEVEL = {"complete": "good", "aborted": "failsafe", "failed": "failsafe", "pilot_override": "failsafe"}

_GOAL = re.compile(
    r"^exploring: goal \(([-\d.]+), ([-\d.]+)\), ([\d.]+) m, (\d+) frontier\(s\)(?:, via (\w+))?"
)
_NO_FRONTIER = re.compile(r"^no reachable frontier \((\d+)/(\d+)\)")
_CELL_SHIFT = re.compile(r"scan fits the arena grid \(([-\d]+), ([-\d]+)\) cell")
_DEFAULT_EXPLORE = re.compile(r"default explore: (\w+)")
# the Jetson's EKF source (idle line "..., ekf: flow|slam)"; optional EKF-SLAM mode)
_EKF_SOURCE = re.compile(r"\bekf: (flow|slam)\b")
_EXPLORE_MODE = re.compile(r"exploring \((\w+) mode\)")

_FAILSAFE_WORDS = ("lost", "fail", "abort", "kill", "pilot", "failsafe", "landing where it is", "disarm")
_WARN_WORDS = ("blocked", "stuck", "reject", "no path", "no progress", "over its expected", "not ", "ignored")


def classify_detail(text: str) -> Optional[dict]:
    """One mission detail line -> {"level", "text", "key", ...} for the
    event list (key: consecutive events with the same key merge into one),
    or None for lines not worth an event."""
    t = text.strip()
    if not t or t.startswith("waiting for START") or t.endswith("waiting for radio START"):
        return None
    m = _GOAL.match(t)
    if m:
        x, y, dist, n, via = m.groups()
        via_txt = f" (via {via})" if via else ""
        return {
            "level": "info",
            "key": "goal",
            "text": f"Exploring: goal ({x}, {y}), {dist} m away, {n} frontiers left{via_txt}",
            "doing": f"Flying to goal ({x}, {y}) -- {dist} m away, {n} frontiers left{via_txt}",
        }
    m = _NO_FRONTIER.match(t)
    if m:
        return {
            "level": "warn",
            "key": "no_frontier",
            "text": f"No reachable frontier -- holding ({m.group(1)}/{m.group(2)})",
            "doing": "Holding: no reachable frontier, looking again",
        }
    if t.startswith("waiting for the map"):
        return {"level": "info", "key": "map_wait", "text": "Waiting for the map to show free space",
                "doing": "Hovering until the map shows free space around it"}
    if "entry recorded, exploring" in t:
        mode = _EXPLORE_MODE.search(t)
        mode_txt = f" ({mode.group(1)} mode)" if mode else ""
        return {"level": "phase", "key": None, "text": f"At altitude, entry recorded -- exploring{mode_txt}",
                "explore_mode": mode.group(1) if mode else None,
                "doing": f"Starting to explore{mode_txt}"}
    if t.endswith("-- returning to the entry"):
        reason = t[: -len("-- returning to the entry")].strip()
        return {"level": "turn", "key": None, "text": f"Turn back: {reason}", "turn_reason": reason,
                "doing": f"Turning back ({reason})"}
    if "home through the 1 m arena grid" in t:
        return {"level": "info", "key": None, "text": "Way home: through the 1 m arena grid (drift-corrected)",
                "return_source": "arena grid", "doing": "Flying home through the 1 m arena grid"}
    m = _CELL_SHIFT.search(t)
    if m:
        return {"level": "warn", "key": None,
                "text": f"Pose corrected: scan fits the grid ({m.group(1)}, {m.group(2)}) cell(s) over",
                "return_source": "arena grid", "doing": "Pose corrected against the arena grid, flying home"}
    if "arena grid is stuck" in t:
        return {"level": "warn", "key": None, "text": "Arena-grid route stuck -- using the map's way home for a while",
                "return_source": "map", "doing": "Flying home on the SLAM map (arena grid stuck)"}
    if t.startswith("no path on the map"):
        source = "map + flown track" if "map + the flown track" in t else "flown track"
        return {"level": "warn", "key": None, "text": f"No path on the map -- home along the {source}",
                "return_source": source, "doing": f"Flying home along the {source}"}
    if "still blocked" in t and "flown track" in t:
        return {"level": "warn", "key": "reroute", "text": "Return still blocked -- flying the flown track back",
                "return_source": "flown track", "doing": "Flying the flown track back to the entry"}
    if t.startswith("return blocked") or t.startswith("return still blocked"):
        return {"level": "warn", "key": "reroute", "text": f"Stuck on the way home -- {_after_dashes(t)}",
                "doing": "Stuck on the way home, rerouting"}
    if t.startswith("no progress"):
        return {"level": "warn", "key": "no_progress", "text": "No progress -- trying another way",
                "doing": "Not making progress, trying another way"}
    if t.startswith("return over its expected time"):
        return {"level": "warn", "key": None, "text": "Return is over its expected time -- still flying home",
                "doing": "Still flying home (over the expected return time)"}
    if t.startswith("SLAM pose/map lost -- holding"):
        return {"level": "failsafe", "key": "slam_lost", "text": "SLAM pose/map lost -- holding position",
                "doing": "Holding position: SLAM pose/map lost"}
    if t.startswith("back at the entry"):
        return {"level": "good", "key": None, "text": "Back at the entry -- landing", "doing": "Landing at the entry"}
    lowered = t.lower()
    if any(w in lowered for w in _FAILSAFE_WORDS):
        level = "failsafe"
    elif any(w in lowered for w in _WARN_WORDS):
        level = "warn"
    else:
        level = "info"
    return {"level": level, "key": None, "text": t[:1].upper() + t[1:], "doing": t[:1].upper() + t[1:]}


def _after_dashes(text: str) -> str:
    return text.split(" -- ", 1)[1] if " -- " in text else text


class MissionTimeline:
    """Not thread-safe: RadioTelemetryClient calls it under its own lock."""

    def __init__(self, budget_s: float = BUDGET_S, max_events: int = MAX_EVENTS,
                 wall: Optional[Callable[[], float]] = None) -> None:
        import time

        self._budget_s = budget_s
        self._max_events = max_events
        self._wall = wall or time.time
        self._state: Optional[str] = None
        self._mission: Optional[str] = None
        self._detail: Optional[str] = None
        self._fcu: Optional[tuple] = None  # (armed, mode)
        self._jetson_explore_default: Optional[str] = None  # from its idle line
        self._ekf_source: Optional[str] = None  # "flow" / "slam", from its idle line
        self._state_at = float("-inf")
        self._clear(None)

    def _clear(self, run_key: Optional[str]) -> None:
        self._run_key = run_key
        self._events: list[dict] = []
        self._phases: list[dict] = []
        self._started_at: Optional[float] = None  # backend clock
        self._started_wall: Optional[float] = None
        self._reset_at: Optional[float] = None
        self._active = False
        self._ended_t: Optional[float] = None
        self._end_state: Optional[str] = None
        self._elap: Optional[tuple] = None  # (mission seconds, backend clock when received)
        self._turn: Optional[tuple] = None  # (predicted turn-back second, received at)
        self._turned_back_t: Optional[float] = None
        self._turn_reason: Optional[str] = None
        self._explore_mode: Optional[str] = None
        self._return_source: Optional[str] = None
        self._doing: Optional[str] = None  # from the latest detail line
        self._doing_at = float("-inf")
        self._joined_mid_run = False

    # -- run lifecycle --------------------------------------------------------------

    def reset(self, now: float, run_key: Optional[str], explore_mode: Optional[str] = None) -> None:
        """A START the Jetson acknowledged: a new run starts here."""
        if run_key is not None and run_key == self._run_key:
            return
        self._clear(run_key)
        self._begin(now)
        self._reset_at = now
        self._explore_mode = explore_mode  # confirmed by the "exploring (X mode)" line later
        chosen = f" (explore: {explore_mode})" if explore_mode else ""
        self._add(now, "phase", f"START sent -- mission run begins{chosen}", None)

    def _begin(self, now: float) -> None:
        self._started_at = now
        self._started_wall = self._wall()
        self._active = True

    # -- clock ------------------------------------------------------------------------

    def _t(self, now: float) -> float:
        if self._ended_t is not None:
            return self._ended_t
        if self._elap is not None:
            value, at = self._elap
            t = value + max(0.0, now - at)
        elif self._started_at is not None:
            t = now - self._started_at
        else:
            t = 0.0
        last = self._events[-1]["t_s"] if self._events else 0.0
        return round(max(t, last), 1)

    # -- inputs -----------------------------------------------------------------------

    def on_state(self, now: float, state: str, mission: Optional[str] = None) -> None:
        if mission:
            self._mission = mission
        if state == self._state:
            return
        previous, self._state = self._state, state
        active = state not in INACTIVE_STATES
        if active and not self._active:
            # a run this backend did not START (or one already going when it started)
            recent_reset = self._reset_at is not None and now - self._reset_at < 30.0
            if not recent_reset:
                self._clear(None)
                self._joined_mid_run = previous is None and state not in ("preflight", "setting_guided", "arming")
                self._begin(now)
                if self._joined_mid_run:
                    self._add(now, "info", "GCS joined a run already in progress", None)
            self._active = True
        self._state_at = now
        if self._started_at is None or (self._ended_t is not None and not active):
            return  # no run yet, or the run is over (idle after complete: no news)
        self._phase(now, state)
        label = STATE_LABEL.get(state, state)
        self._add(now, _STATE_LEVEL.get(state, "phase"), f"Phase: {label}", None)
        if state == "returning" and self._turned_back_t is None:
            self._turned_back_t = self._t(now)
        if state in END_STATES or (state in INACTIVE_STATES and self._active):
            self._ended_t = self._t(now)
            self._end_state = state
            self._active = False
            self._close_phase(self._ended_t)

    def on_detail(self, now: float, text: str) -> None:
        if not text or text == self._detail:
            return
        self._detail = text
        default = _DEFAULT_EXPLORE.search(text)
        if default:
            self._jetson_explore_default = default.group(1)
        ekf = _EKF_SOURCE.search(text)
        if ekf:
            self._ekf_source = ekf.group(1)
        info = classify_detail(text)
        if info is None or self._started_at is None:
            return
        self._doing = info.get("doing") or info["text"]
        self._doing_at = now
        for field in ("explore_mode", "return_source"):
            if info.get(field):
                setattr(self, "_" + field, info[field])
        if info.get("turn_reason"):
            self._turn_reason = info["turn_reason"]
            if self._turned_back_t is None:
                self._turned_back_t = self._t(now)
        self._add(now, info["level"], info["text"], info.get("key"))

    def on_fcu(self, now: float, armed: bool, mode: str) -> None:
        current = (armed, mode)
        previous, self._fcu = self._fcu, current
        if previous is None or previous == current or self._started_at is None:
            return
        if armed != previous[0]:
            self._add(now, "info" if armed else "good", "Motors armed" if armed else "Disarmed (on the ground)", None)
        if mode != previous[1] and self._ended_t is None:
            level = "info" if mode in ("GUIDED", "LAND") else "warn"
            self._add(now, level, f"Flight mode: {mode}", None)

    def on_value(self, now: float, key: str, value: float) -> None:
        if key == "mission_elapsed_s":
            if self._started_at is None or self._ended_t is not None:
                return
            if self._elap is None:
                # first mission-clock value of this run: move what was stamped
                # with the backend clock onto the mission's own clock
                shift = value - (now - self._started_at)
                if abs(shift) > 0.05:
                    for e in self._events:
                        e["t_s"] = round(max(0.0, e["t_s"] + shift), 1)
                    for p in self._phases:
                        p["start_s"] = round(max(0.0, p["start_s"] + shift), 1)
                        if p["end_s"] is not None:
                            p["end_s"] = round(max(0.0, p["end_s"] + shift), 1)
                    if self._turned_back_t is not None:
                        self._turned_back_t = round(max(0.0, self._turned_back_t + shift), 1)
            self._elap = (value, now)
        elif key == "turnback_at_s":
            self._turn = (value, now)

    # -- log --------------------------------------------------------------------------

    def _add(self, now: float, level: str, text: str, key: Optional[str]) -> None:
        t = self._t(now)
        last = self._events[-1] if self._events else None
        if key is not None and last is not None and last.get("key") == key:
            last["text"] = text
            last["count"] += 1
            last["last_t_s"] = t
            return
        self._events.append({"t_s": t, "level": level, "text": text, "key": key, "count": 1, "last_t_s": t})
        del self._events[: -self._max_events]

    def _phase(self, now: float, state: str) -> None:
        phase = STATE_PHASE.get(state)
        if phase is None:
            return
        t = self._t(now)
        if self._phases and self._phases[-1]["phase"] == phase:
            return
        self._close_phase(t)
        if phase != "done":
            self._phases.append({"phase": phase, "start_s": t, "end_s": None})

    def _close_phase(self, t: float) -> None:
        if self._phases and self._phases[-1]["end_s"] is None:
            self._phases[-1]["end_s"] = t

    # -- output -----------------------------------------------------------------------

    def _doing_now(self) -> Optional[str]:
        """Plain English: the latest detail line's meaning, unless the state
        changed since (heartbeat and detail arrive separately: 2 s slack)."""
        label = STATE_LABEL.get(self._state or "", self._state)
        if self._end_state is not None:
            return STATE_LABEL.get(self._end_state, self._end_state)
        if self._doing is not None and self._doing_at >= self._state_at - 2.0 and self._ended_t is None:
            return self._doing
        return label

    def snapshot(self, now: float) -> dict:
        started = self._started_at is not None
        elapsed = self._t(now) if started else None
        turn = None
        if self._turn is not None and self._state == "exploring" and now - self._turn[1] < TURN_STALE_S:
            turn = round(self._turn[0], 1)
        return {
            "run_key": self._run_key,
            "mission": self._mission,
            "active": self._active and self._ended_t is None,
            "state": self._state,
            "phase": STATE_PHASE.get(self._state or "", "idle"),
            "label": STATE_LABEL.get(self._state or "", self._state),
            "doing": self._doing_now(),
            "detail": self._detail,
            "elapsed_s": elapsed,
            "mission_clock": self._elap is not None,
            "budget_s": self._budget_s,
            "started_wall": self._started_wall,
            "joined_mid_run": self._joined_mid_run,
            "turnback_at_s": turn,
            "turned_back_at_s": self._turned_back_t,
            "turn_reason": self._turn_reason,
            "explore_mode": self._explore_mode,
            "jetson_explore_default": self._jetson_explore_default,
            "ekf_source": self._ekf_source,
            "return_source": self._return_source,
            "phases": [dict(p) for p in self._phases],
            "events": [{k: v for k, v in e.items() if k != "key"} for e in self._events],
        }
