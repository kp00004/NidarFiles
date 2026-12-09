"""Main Mission decision logic -- pure, no rclpy (same pattern as
missions/hover/hover_logic.py): driven by start()/abort()/tick()/on_result()
with a monotonic `now`, returns Actions for mission.py to execute.

The NIDAR AirMouse flight, ArduCopter 4.6.3 GUIDED (no PX4 OFFBOARD):

    preflight -> GUIDED -> ARM -> TAKEOFF(h) -> reach ~h
      -> record the entry (SLAM pose) -> EXPLORING: fly to frontiers until
         nothing reachable is left (or the time budget is used)
      -> RETURNING: fly back to the entry
      -> LAND at the entry -> ArduCopter disarms after touchdown -> complete

The same logic flies the real drone (Main Mission) and ArduPilot SITL in
Gazebo (Main Mission (Sim)); only MainConfig values differ (mission.py).

Two position frames: the SLAM map (Cartographer: plans, frontiers, the
entry) and the FCU's local frame (setpoints). They drift apart (optical-flow
EKF vs scan matching), so the map->local transform is re-estimated every
tick from both live poses (SimilarityTransform2D below: rotation + offset smoothed, flow scale fitted) -- the
approach gps_denied's path follower used against PX4.

Safety rules (on top of hover's, which are kept as-is):
  - Preflight also needs a fresh map and SLAM pose.
  - In the air every failure ends in LAND; never a mid-air disarm.
  - ABORT: before arming -> stop; while arming -> disarm; airborne -> LAND
    where it is (the rulebook's abort stops, it does not recover).
  - Pilot takes the RC mode switch -> stop commanding at once.
  - SLAM pose lost -> hold position; still lost after slam_lost_land_s -> LAND.
  - Low battery, geofence (too far from the entry) or the time budget ->
    RETURNING; critical battery -> LAND where it is.
  - No path home at all -> LAND where it is. A return that runs over its
    estimated time only says so: it keeps flying to the entry (kp, 2026-11-28).
"""

from __future__ import annotations

import dataclasses
import math
from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from explore_logic import (
    EntryPose,
    ExploreConfig,
    Explorer,
    GridExplorer,
    GridThenFrontierExplorer,
    FollowConfig,
    PathFollower,
    PlanningGrid,
    WallMemory,
    detect_entry_corner,
    path_length,
    plan_path,
    lead_keepout,
    scan_slide,
    trail_path,
)
from nidar_autonomy.arena_grid import (
    ArenaGrid, OccupancyMap, best_cell_shift, clearance_fn, estimate_alignment, route, wall_segments,
)
from nidar_autonomy.geometry import wrap
from nidar_autonomy.vehicle_snapshot import VehicleSnapshot

GUIDED = "GUIDED"
LAND = "LAND"

IDLE = "idle"
PREFLIGHT = "preflight"
SETTING_GUIDED = "setting_guided"
ARMING = "arming"
TAKING_OFF = "taking_off"
EXPLORING = "exploring"
RETURNING = "returning"
LANDING = "landing"
COMPLETE = "complete"
ABORTED = "aborted"
FAILED = "failed"
PILOT_OVERRIDE = "pilot_override"

EXPLORE_MODES = ("frontier", "grid")


def explore_mode_for_start(requested: Optional[str], default: str) -> str:
    """The explore mode a START flies: the one the GCS chose in its START
    (radio param5) if valid, else the node's default (NIDAR_EXPLORE / config)."""
    return requested if requested in EXPLORE_MODES else default


TERMINAL_STATES = frozenset({IDLE, COMPLETE, ABORTED, FAILED, PILOT_OVERRIDE})
FLYING_STATES = frozenset({TAKING_OFF, EXPLORING, RETURNING})


@dataclass(frozen=True)
class MainConfig:
    takeoff_altitude_m: float = 1.0
    cruise_speed_mps: float = 0.4  # DO_CHANGE_SPEED after takeoff (GUIDED)
    # Optional fixed cap on exploring (None = only the dynamic turn-back below).
    explore_budget_s: Optional[float] = None
    # Dynamic turn-back (kp 2026-11-28: use the rulebook's 30 min to map as
    # much as possible, but ALWAYS get home and land at the entry). Every
    # turnback_check_s the way home is planned on the current map (A*) and
    #   est_return = path length / return_speed_mps + return_allowance_s
    # (return_speed_mps = the real average speed home incl. corners, the scan
    # guard and pauses -- well below cruise). Exploring goes on while
    #   time_left - turnback_margin_s > turnback_factor * est_return
    # with time_left = flight_limit_s - time since START. The margin covers
    # landing and the unexpected; the low/critical battery limits stay hard
    # failsafes on top.
    flight_limit_s: Optional[float] = 1800.0  # rulebook: 30 min max flight; None = no time limit
    turnback_margin_s: float = 150.0
    turnback_factor: float = 1.5
    return_speed_mps: float = 0.2
    return_allowance_s: float = 30.0
    turnback_check_s: float = 10.0
    # Expected return time = max(return_timeout_s, turnback_factor * est_return
    # at the turn), capped at flight_limit_s - land_reserve_s. Going past it is
    # a WARNING (status/GCS detail) only: the drone keeps flying to the entry
    # and lands there (kp 2026-11-28). Only real failsafes land it in place.
    return_timeout_s: float = 240.0
    land_reserve_s: float = 60.0
    # A return that makes no progress -- the follower reports stuck (hardly
    # moved in its stuck window), or the path left to the entry has not got
    # return_progress_m shorter in return_stall_s (going round in circles) --
    # tries another way: the spot just ahead is blocked (return_avoid_radius_m)
    # and the route replanned; failing that, planned on the raw /map without
    # wall memory (drifted submaps can leave a wall drawn twice). After
    # return_max_reroutes the alternatives start over (keep trying; time
    # running out never lands it in the maze -- kp 2026-11-28).
    # (Gazebo annex5 grid run 162248, 2026-11-26: the return froze for 150 s
    # beside a wall at (14, 5), replanning the same path again and again.)
    # The window is long on purpose: a replan can show a briefly shorter way
    # home, and a 20 s window then called a moving drone 'blocked' and sent it
    # round a 50 m detour (Gazebo annex5 grid run 20261128_144423).
    return_stall_s: float = 90.0
    return_progress_m: float = 1.0
    return_avoid_radius_m: float = 0.5
    return_avoid_ahead_m: float = 0.7
    return_max_reroutes: int = 3
    # The flown track (a point every trail_step_m) backs up the way home: if
    # the map gives no path, plan again with the track's corridor
    # (trail_radius_m) forced free, then fly the track itself backwards.
    trail_step_m: float = 0.3
    trail_radius_m: float = 0.25
    entry_tolerance_m: float = 0.4  # "back at the entry" -> LAND
    entry_ground_max_drift_m: float = 0.5  # the entry = the SLAM pose at START unless the climb moved it more
    # The entry heading (the frame of the entry funnel, the behind-start line
    # and the corner block in explore_logic.in_bounds) snapped to the nearest
    # arena wall axis, fitted on the map (arena_grid.estimate_alignment), if
    # within this many degrees of the take-off heading; 0 = off. Without it a
    # drone placed 10 deg off mapped 21 % of annex5 instead of 57 %: the
    # tilted funnel sealed the first side corridor (review 2026-12-04).
    entry_axis_snap_max_deg: float = 30.0
    entry_axis_snap_window_s: float = 30.0  # only while this young into exploring (no late frame change)
    # Grid snapping: fly home to where the entry really is (the recorded entry
    # + the SLAM drift measured against the 1 m arena grid), not to where the
    # drifted SLAM frame puts it (run 20261129_003547 landed 0.59 m off).
    # Bounded here as well as in grid_snap; 0 = off.
    max_drift_correction_m: float = 1.6  # grid_snap: <= 1.5 per arena axis (tracked past half a cell)
    # The way home through the 1 m arena grid when it has an OPEN way: cell
    # centre to cell centre, followed with the drift-corrected pose (the map's
    # own walls near the entry are drawn twice by then -- run 20261129_013150
    # sat 250 s 'blocked' 1.5 m from the entry with 0.6 m of SLAM drift).
    arena_return: bool = True
    arena_return_retry_s: float = 60.0  # after it got stuck: the map's way home this long
    # Whole-cell check of the corrected pose (arena_grid.best_cell_shift): a
    # neighbouring cell whose WALL edges fit the live scan clearly better
    # (>= this many returns and this many times the current cell's), twice
    # in a row, moves the pose there. Run 20261129_070906: SLAM slipped 1.15 m,
    # the drift estimate (modulo 1 m) put the drone one cell west of where it
    # was and the way home ran into a wall for 25 min.
    # Only after the way through the grid got stuck or found no OPEN way (the
    # symptom of a wrong cell), for a few checks, at most 1 cell per axis in
    # all: run 20261201_065411 (frontier, drift estimate right within 0.1 m)
    # made 6 wrong shifts on a patchy grid while flying fine and landed 3 m
    # from the entry.
    cell_shift_min_inliers: int = 15
    cell_shift_ratio: float = 1.5  # 070906 offline: true cell 67 vs claimed 34 returns
    cell_shift_checks: int = 4  # checks (one per replan) after a stuck / no-way
    cell_shift_max: int = 1  # total whole-cell shift per arena axis
    replan_period_s: float = 3.0  # while following a path
    idle_replan_s: float = 1.0  # while holding without one (the map updates ~1 Hz)
    exploration_done_cycles: int = 3  # replans in a row with nothing reachable
    forgive_period_s: float = 60.0  # 'nothing left' -> forget strikes / visited goals once per this, then look again
    map_ready_timeout_s: float = 30.0  # no free space around the drone yet -> wait this long, then land
    geofence_m: float = 20.0  # from the entry, horizontal
    max_altitude_margin_m: float = 0.6
    altitude_reached_fraction: float = 0.8
    climb_timeout_s: float = 20.0
    position_stale_s: float = 1.0
    state_stale_s: float = 3.0
    map_stale_s: float = 5.0
    slam_stale_s: float = 1.5
    slam_lost_land_s: float = 6.0
    # The LiDAR went quiet (no fresh /scan) for this long while flying -> LAND.
    # The near-wall guard holds position meanwhile (_scan_stop), but SLAM
    # loss alone would not end that: Cartographer keeps stamping its TF with
    # 'now' from its extrapolator, so the pose never looks stale and the drone
    # would hover until critical battery (review 2026-12-09).
    scan_lost_land_s: float = 3.0
    max_map_local_jump_m: float = 0.6  # map->local residual jump = a SLAM/flow fault (1.5 let a 1.45 m loop-closure jump steer the drone into a wall, Gazebo annex5 2026-11-25)
    # The SLAM pose lags the FCU's pose (LiDAR rate + scan matching), so while
    # the heading changes the two disagree: don't learn the transform then,
    # and only believe a jump that lasts (2026-10-21 sim crash: a lagged 50
    # deg/s turn looked like a "jump", the reset rotated every setpoint).
    transform_max_yaw_rate_rps: float = math.radians(60)  # only skip real spins: the time matching handles normal turns
    # How fast the map->local transform follows (fraction per tick). Optical
    # flow's scale error makes the true offset change as the drone moves.
    transform_smoothing: float = 0.3  # 2D sim sweep with 25 % flow scale error: 0.05 hit walls, 0.3 cleared them
    transform_jump_confirm_s: float = 1.0
    # Fit the map->local SCALE too (optical flow over/under-reads distance:
    # SITL in Gazebo ~25 %, the real MTF-01 is never calibrated perfectly).
    # A rigid transform can't hold a scale error, so the further the drone
    # flies from where the offset was last learnt, the more every setpoint is
    # off -- across a 1 m corridor that is a wall strike (Annexure 5 2D sim,
    # 2026-11-25). Least squares over the last transform_window_s of paired
    # SLAM/FCU positions, only once they spread over transform_min_spread_m.
    transform_fit_scale: bool = True
    transform_window_s: float = 8.0
    transform_min_spread_m: float = 0.5
    transform_scale_bounds: Tuple[float, float] = (0.6, 1.6)
    transform_scale_smoothing: float = 0.1
    # Until the scale has been fitted transform_calibrated_fits times the
    # setpoints can be ~0.2-0.3 m off (2D sim): fly the first metres slowly.
    # Learn the map->local ROTATION only while the heading is steady: the
    # SLAM heading is matched to an FCU heading up to ~0.2 s apart, so in a
    # 30 deg/s turn the rotation estimate swung +-6 deg -- 0.3-0.8 m of
    # setpoint error 10-15 m from the start (Annexure 5 2D sim, 2026-11-25).
    transform_yaw_learn_max_rate_rps: float = math.radians(8)
    transform_calibrated_fits: int = 15
    calibration_speed_mps: float = 0.25
    mode_confirm_timeout_s: float = 5.0
    arm_timeout_s: float = 15.0
    takeoff_ack_timeout_s: float = 5.0
    land_request_interval_s: float = 2.0
    land_timeout_s: float = 90.0
    origin_stale_s: float = 10.0
    min_battery_voltage_v: Optional[float] = None  # preflight
    low_battery_v: Optional[float] = None  # in flight -> return
    critical_battery_v: Optional[float] = None  # in flight -> land now
    battery_stale_s: float = 5.0
    # low_battery_v must hold this long before the return (a sag under a
    # climb or a hard turn is not an empty pack); critical lands at once.
    low_battery_hold_s: float = 3.0
    # Communication-loss recovery (rulebook 8.19 / 8.31 / Annexure 2 10):
    # nothing heard from the GCS for this long while exploring -> fly back to
    # the entry and land there (the operator can't ABORT without the radio).
    # None = off.
    radio_loss_return_s: Optional[float] = 15.0
    explore: ExploreConfig = field(default_factory=ExploreConfig)
    follow: FollowConfig = field(default_factory=FollowConfig)


def c_entry_max_climb_drift_m(c: "MainConfig") -> float:
    """Further than this from the launch spot after the climb: the ground
    SLAM pose is not trusted (SLAM moved), the airborne one is used."""
    return c.entry_ground_max_drift_m


class SimilarityTransform2D:
    """map -> local: local = scale * R(yaw) * map + (x, y).

    yaw follows the heading difference and (x, y) the newest pair, both
    low-pass filtered as RigidTransform2D does; scale is a least-squares fit
    of the recent paired positions (see MainConfig.transform_fit_scale).
    With fit_scale False it is exactly a RigidTransform2D."""

    def __init__(self, smoothing: float, fit_scale: bool = True, window_s: float = 8.0,
                 min_spread_m: float = 0.5, scale_bounds: Tuple[float, float] = (0.6, 1.6),
                 scale_smoothing: float = 0.1) -> None:
        self.smoothing = smoothing
        self.fit_scale = fit_scale
        self.window_s = window_s
        self.min_spread_m = min_spread_m
        self.scale_bounds = scale_bounds
        self.scale_smoothing = scale_smoothing
        self.yaw = 0.0
        self.x = 0.0
        self.y = 0.0
        self.scale = 1.0
        self.fits = 0  # scale fits so far (0 = scale not learnt yet)
        self.initialized = False
        self._pairs: deque = deque()  # (now, mx, my, lx, ly)

    def reset(self) -> None:
        """Forget the offset (keep the learnt scale): after a confirmed jump."""
        self.initialized = False
        self._pairs.clear()

    def update(self, now: float, mx: float, my: float, myaw: float, lx: float, ly: float, lyaw: float,
               learn_yaw: bool = True) -> None:
        dyaw = wrap(lyaw - myaw)
        if not self.initialized:
            self.yaw = dyaw
        elif learn_yaw:
            self.yaw = wrap(self.yaw + self.smoothing * wrap(dyaw - self.yaw))
        if self.fit_scale:
            self._pairs.append((now, mx, my, lx, ly))
            while self._pairs and self._pairs[0][0] < now - self.window_s:
                self._pairs.popleft()
            self._fit_scale()
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        tx = lx - self.scale * (c * mx - s * my)
        ty = ly - self.scale * (s * mx + c * my)
        if not self.initialized:
            self.x, self.y = tx, ty
            self.initialized = True
            return
        self.x += self.smoothing * (tx - self.x)
        self.y += self.smoothing * (ty - self.y)

    def _fit_scale(self) -> None:
        n = len(self._pairs)
        if n < 5:
            return
        mxc = sum(p[1] for p in self._pairs) / n
        myc = sum(p[2] for p in self._pairs) / n
        lxc = sum(p[3] for p in self._pairs) / n
        lyc = sum(p[4] for p in self._pairs) / n
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        num = den = 0.0
        for _, mx, my, lx, ly in self._pairs:
            ax, ay = mx - mxc, my - myc
            rx, ry = c * ax - s * ay, s * ax + c * ay  # R * (map - centroid)
            num += rx * (lx - lxc) + ry * (ly - lyc)
            den += ax * ax + ay * ay
        if den / n < self.min_spread_m ** 2:
            return  # not spread out enough to tell scale from noise
        lo, hi = self.scale_bounds
        fit = min(hi, max(lo, num / den))
        self.scale += self.scale_smoothing * (fit - self.scale)
        self.fits += 1

    def apply(self, x: float, y: float, yaw: float) -> Tuple[float, float, float]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.scale * (c * x - s * y) + self.x, self.scale * (s * x + c * y) + self.y, wrap(yaw + self.yaw))

    def inverse(self, lx: float, ly: float, lyaw: float) -> Tuple[float, float, float]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = (lx - self.x) / self.scale, (ly - self.y) / self.scale
        return (c * dx + s * dy, -s * dx + c * dy, wrap(lyaw - self.yaw))


@dataclass(frozen=True)
class Perception:
    """What the mission sees besides the FCU. `map_grid` is the /map dict
    (frontier_detector shape); `slam_pose` = (x, y, yaw) of the LiDAR in the
    map frame (TF map -> laser). Ages in seconds, None = never."""

    map_grid: Optional[dict] = None
    map_age_s: Optional[float] = None
    slam_pose: Optional[Tuple[float, float, float]] = None
    slam_age_s: Optional[float] = None
    # live LiDAR: closest return per sector (scan_sector_points), (x, y) in
    # the LiDAR frame, and its age; None = no scan
    scan_points: Optional[Tuple[Tuple[float, float], ...]] = None
    scan_age_s: Optional[float] = None
    # SLAM drift measured against the arena's 1 m grid (nidar_autonomy.grid_snap):
    # (dx, dy) map frame, where the SLAM frame puts a point minus where it
    # really is. None = no grid snapping (treated as zero).
    drift: Optional[Tuple[float, float]] = None
    # The sticky 1 m arena grid (arena_grid.build_grid + EdgeMemory) in the
    # map frame's drift-free part (the frame its alignment was fitted in).
    arena: Optional[ArenaGrid] = None
    # Seconds since the Jetson last heard the GCS over the radio (the GCS
    # sends a 1 Hz heartbeat); None = unknown (no radio status) -> no action.
    radio_age_s: Optional[float] = None


@dataclass(frozen=True)
class Action:
    kind: str  # "set_mode" | "arm" | "disarm" | "takeoff" | "set_speed" | "goto"
    value: object = None  # goto: (x, y, z, yaw) in the FCU's local frame


class MainMission:
    def __init__(self, config: MainConfig, mission_id: str = "main_mission") -> None:
        self.config = config
        self.mission_id = mission_id
        self.state = IDLE
        # the GCS reads the default explore mode from this line (Mission Control dropdown)
        self.detail = f"waiting for START (default explore: {config.explore.explore_mode})"
        self._outcome = COMPLETE
        self._snap: Optional[VehicleSnapshot] = None
        self._seen = Perception()
        self._ground: Optional[Tuple[float, float, float]] = None
        self._deadline = 0.0
        self._climb_deadline = 0.0
        self._takeoff_acked = False
        self._landing_started = 0.0
        self._last_land_request = 0.0
        self._land_timeout_reported = False
        self._started_at: Optional[float] = None
        self._explore_started: Optional[float] = None
        self._return_started: Optional[float] = None
        self._return_deadline: Optional[float] = None  # expected end of the return (warning only)
        self._trail: List[Tuple[float, float]] = []  # flown track, map frame, from the entry
        self._return_overtime = False
        self._return_cycles = 0
        self._est_return_s: Optional[float] = None  # latest estimate of the time home (s)
        self._est_return_at = -math.inf
        self._entry: Optional[EntryPose] = None
        self._entry_axis_done = False  # entry heading snapped to the arena axis (or given up)
        self._ground_slam: Optional[Tuple[float, float, float]] = None  # SLAM pose at START
        self._last_tick = 0.0  # `now` of the latest tick
        self._low_batt_since: Optional[float] = None  # below low_battery_v since
        self._drift: Tuple[float, float] = (0.0, 0.0)  # grid-snap drift (Perception.drift), bounded
        self._arena_mode = False  # returning along the arena grid now
        self._arena_planned = -math.inf
        self._arena_walls: list = []
        self._arena_off_until = -math.inf
        self._cell_shift = (0, 0)  # whole cells the corrected pose was moved by (arena grid frame)
        self._shift_vec = (0.0, 0.0)  # the same in the map frame
        self._shift_candidate = None
        self._cell_checks_left = 0  # whole-cell checks still due (set by a stuck / no-way)
        self._speed_sent: Optional[float] = None
        self._transform = SimilarityTransform2D(
            smoothing=config.transform_smoothing, fit_scale=config.transform_fit_scale,
            window_s=config.transform_window_s, min_spread_m=config.transform_min_spread_m,
            scale_bounds=config.transform_scale_bounds, scale_smoothing=config.transform_scale_smoothing,
        )
        self._last_local_yaw: Optional[Tuple[float, float]] = None  # (now, yaw)
        # FCU local poses (now, x, y, yaw), ~10 s: the SLAM pose is matched
        # with the FCU pose from the same moment (its age), not the newest.
        self._local_history: deque = deque(maxlen=150)
        self._jump_since: Optional[float] = None
        self._explorer = GridThenFrontierExplorer(config.explore) if config.explore.explore_mode == "grid" else Explorer(config.explore)
        self._follower = PathFollower(config.follow)
        self._last_plan = -math.inf
        self._empty_cycles = 0
        self._last_forgive = -math.inf
        self._map_wait_since: Optional[float] = None
        self._slam_lost_since: Optional[float] = None
        self._scan_lost_since: Optional[float] = None  # LiDAR quiet since (it had sent scans)
        self._hold: Optional[Tuple[float, float, float]] = None  # local x, y, yaw while holding
        self._return_reason = ""
        self._shown_goal: Optional[Tuple[float, float]] = None
        self._grid: Optional[PlanningGrid] = None
        self._grid_source: Optional[dict] = None  # the /map dict it was built from (kept, so `is` is safe)
        self._wall_memory = WallMemory()  # walls the /map once showed (ExploreConfig.wall_memory_at)
        self._raw_grid: Optional[PlanningGrid] = None  # the same /map without wall memory (return reroute)
        self._raw_source: Optional[dict] = None
        self._reset_return_progress()

    def _reset_return_progress(self) -> None:
        self._return_avoid: List[Tuple[float, float]] = []  # spots the return could not get past
        self._return_raw = False  # plan the return without wall memory
        self._return_reroutes = 0
        self._return_track_only = False  # fly the flown track itself home (after the reroutes failed)
        self._return_track: deque = deque()  # (now, path left to the entry)

    # -- operator commands ----------------------------------------------------

    def start(self, now: float, snap: VehicleSnapshot, seen: Perception,
              config: Optional[MainConfig] = None) -> List[Action]:
        """`config`: this run's config (e.g. the explore mode chosen in the
        START); None keeps the current one. Ignored while a run is going."""
        self._snap = snap
        if self.state not in TERMINAL_STATES:
            self.detail = f"START ignored: already {self.state}"
            return []
        self.__init__(config or self.config, self.mission_id)
        self._snap, self._seen = snap, seen
        self.state = PREFLIGHT
        problems = self._preflight_problems(snap, seen)
        if problems:
            return self._fail("preflight failed: " + "; ".join(problems))
        self._ground = snap.position
        self._ground_slam = seen.slam_pose  # the launch spot in the map frame (the entry to land on)
        self._started_at = now
        if snap.mode == GUIDED:
            return self._request_arm(now)
        self.state = SETTING_GUIDED
        self.detail = "requesting GUIDED"
        self._deadline = now + self.config.mode_confirm_timeout_s
        return [Action("set_mode", GUIDED)]

    def reject_start(self, reason: str) -> None:
        if self.state in TERMINAL_STATES:
            self.state = FAILED
            self.detail = reason

    def abort(self, now: float, snap: VehicleSnapshot) -> List[Action]:
        self._snap = snap
        if self.state in TERMINAL_STATES:
            self.detail = f"ABORT received while {self.state}: nothing to stop"
            return []
        if self.state in (PREFLIGHT, SETTING_GUIDED):
            self.state = ABORTED
            self.detail = "operator ABORT before arming"
            return []
        if self.state == ARMING:
            self.state = ABORTED
            self.detail = "operator ABORT while arming -- disarming on the ground"
            return [Action("disarm")]
        if self.state in FLYING_STATES:
            return self._land(now, "operator ABORT -- landing where it is", ABORTED)
        if self._outcome == COMPLETE:
            self._outcome = ABORTED
        self.detail = "operator ABORT -- already landing"
        return []

    def recall(self, now: float, snap: VehicleSnapshot) -> List[Action]:
        """Operator RECALL (the rulebook's 'emergency recall'): stop exploring,
        fly back to the entry and land there. On the ground or still climbing
        it is an ABORT (it is at the entry anyway)."""
        self._snap = snap
        if self.state == EXPLORING:
            return self._begin_return(now, "operator RECALL")
        if self.state == RETURNING:
            self.detail = f"RECALL received: already returning ({self._return_reason})"
            return []
        return self.abort(now, snap)

    def internal_error(self, now: float, reason: str) -> List[Action]:
        if self.state in TERMINAL_STATES:
            self.detail = reason
            return []
        if self.state in (PREFLIGHT, SETTING_GUIDED):
            self.state = FAILED
            self.detail = reason
            return []
        if self.state == ARMING:
            self.state = FAILED
            self.detail = f"{reason} -- disarming on the ground"
            return [Action("disarm")]
        if self.state in FLYING_STATES:
            return self._land(now, f"{reason} -- landing", FAILED)
        self._outcome = FAILED
        self.detail = f"{reason} -- already landing"
        return []

    # -- periodic ---------------------------------------------------------------

    def tick(self, now: float, snap: VehicleSnapshot, seen: Perception) -> List[Action]:
        self._snap, self._seen = snap, seen
        self._last_tick = now
        self._drift = self._bounded_drift(seen)
        if self.state == SETTING_GUIDED:
            if not self._link_ok(snap):
                return self._fail("FCU link lost while setting GUIDED")
            if snap.mode == GUIDED:
                return self._request_arm(now)
            if now > self._deadline:
                return self._fail(f"GUIDED not confirmed within {self.config.mode_confirm_timeout_s:.0f}s")
            return []

        if self.state == ARMING:
            if self._pilot_switched(snap):
                return self._pilot_override(f"flight mode changed to {snap.mode} while arming -- pilot has control")
            if now > self._deadline:
                self._fail(f"ARM not confirmed within {self.config.arm_timeout_s:.0f}s")
                return [Action("disarm")]
            return []

        if self.state in FLYING_STATES:
            actions = self._airborne_watchdog(now, snap)
            if actions is not None:
                return actions
            self._update_transform(now, seen, snap)
            if self.state == TAKING_OFF:
                return self._tick_takeoff(now, snap, seen)
            return self._tick_navigate(now, snap, seen)

        if self.state == LANDING:
            return self._tick_landing(now, snap)
        return []

    def on_result(self, now: float, kind: str, ok: bool, detail: str) -> List[Action]:
        if kind == "arm":
            if self.state == PILOT_OVERRIDE:
                return []
            if self.state != ARMING:
                return [Action("disarm")] if ok else []
            if not ok:
                self._fail(f"ARM failed: {detail}")
                return [Action("disarm")]
            if self._pilot_switched(self._snap):
                return self._pilot_override(f"flight mode changed to {self._snap.mode} while arming -- pilot has control")
            if self._snap is not None and self._snap.position is not None:
                self._ground = self._snap.position
            self.state = TAKING_OFF
            self.detail = f"armed -- taking off to {self.config.takeoff_altitude_m:.2f} m"
            self._takeoff_acked = False
            self._deadline = now + self.config.takeoff_ack_timeout_s
            self._climb_deadline = now + self.config.climb_timeout_s
            return [Action("takeoff", self.config.takeoff_altitude_m)]

        if kind == "takeoff" and self.state == TAKING_OFF:
            if ok:
                self._takeoff_acked = True
                return []
            if self._pilot_switched(self._snap):
                return self._pilot_override(f"TAKEOFF rejected in {self._snap.mode} -- pilot has control")
            return self._land(now, f"TAKEOFF rejected ({detail}) -- landing", FAILED)

        if kind == "set_mode" and not ok:
            if self.state == SETTING_GUIDED:
                return self._fail(f"GUIDED request rejected: {detail}")
            if self.state == LANDING:
                self.detail = f"LAND request failed ({detail}) -- retrying"
            return []

        if kind == "set_speed" and not ok:
            # ArduCopter keeps WPNAV_SPEED: not fatal, but say so.
            self.detail = f"{self.detail} (speed limit not set: {detail} -- WPNAV_SPEED applies)"
            return []

        if kind == "disarm" and not ok:
            self.detail = f"DISARM FAILED ({detail}) -- USE THE KILL SWITCH"
        return []

    # -- status -----------------------------------------------------------------

    def status(self, now: float) -> dict:
        snap = self._snap
        altitude = self._altitude(snap) if snap is not None else None
        pose = self._seen.slam_pose
        to_entry = None
        if self._entry is not None and pose is not None:
            hx, hy = self._home()
            to_entry = round(math.hypot(pose[0] - hx, pose[1] - hy), 2)
        return {
            "scenario": self.mission_id,
            "state": self.state,
            "detail": self.detail,
            "target_altitude_m": self.config.takeoff_altitude_m,
            "current_altitude_m": None if altitude is None else round(altitude, 2),
            "current_position": None if snap is None or snap.position is None else [round(v, 2) for v in snap.position],
            "mission_elapsed_s": None if self._started_at is None or self.state in TERMINAL_STATES else round(now - self._started_at, 1),
            "explore_elapsed_s": (
                round(now - self._explore_started, 1) if self._explore_started is not None and self.state == EXPLORING else None
            ),
            "explore_budget_s": self.config.explore_budget_s,
            # GCS timeline: the mission second at which exploring will turn
            # back on the current estimate (moves as the way home changes)
            "turnback_at_s": self._turnback_at(),
            "frontier_count": self._explorer.frontier_count,
            "goal": None if self._explorer.goal is None else [round(v, 2) for v in self._explorer.goal],
            "distance_to_entry_m": to_entry,
            "armed": None if snap is None else snap.armed,
            "flight_mode": None if snap is None else snap.mode,
            "execution_mode": "real",
        }

    # -- internals: flight phases ------------------------------------------------

    def _tick_takeoff(self, now: float, snap: VehicleSnapshot, seen: Perception) -> List[Action]:
        if not self._takeoff_acked and now > self._deadline:
            return self._land(now, "TAKEOFF not acknowledged -- landing", FAILED)
        altitude = self._altitude(snap)
        if altitude is not None and altitude >= self.config.altitude_reached_fraction * self.config.takeoff_altitude_m:
            if not self._slam_ok(seen):
                return self._land(now, "no SLAM pose at take-off altitude -- landing", FAILED)
            x, y, yaw = seen.slam_pose
            dx, dy = self._bounded_drift(seen)
            g = self._ground_slam
            if g is not None and math.hypot(x - g[0], y - g[1]) <= c_entry_max_climb_drift_m(self.config):
                # land where it took off, not where the climb drifted it to
                # (the entry used to be recorded at 80 % of take-off height)
                x, y = g[0], g[1]
            self._entry = EntryPose(x - dx, y - dy, yaw)  # where it really is (drift ~0 this early)
            self.state = EXPLORING
            self._explore_started = now
            self.detail = f"at {altitude:.2f} m -- entry recorded, exploring ({self.config.explore.explore_mode} mode)"
            return self._speed_actions() + self._hold_here(snap)
        if now > self._climb_deadline:
            return self._land(now, "target altitude not reached in time -- landing", FAILED)
        return []

    def _tick_navigate(self, now: float, snap: VehicleSnapshot, seen: Perception) -> List[Action]:
        c = self.config
        # LiDAR quiet (it was sending scans): _scan_stop holds; land if it stays quiet
        f = c.follow
        if (f.scan_repulsion and seen.scan_points is not None and seen.scan_age_s is not None
                and seen.scan_age_s > f.scan_max_age_s):
            if self._scan_lost_since is None:
                self._scan_lost_since = now
            if now - self._scan_lost_since > c.scan_lost_land_s:
                return self._land(now, f"LiDAR scan lost ({seen.scan_age_s:.1f} s) -- landing", FAILED)
        else:
            self._scan_lost_since = None
        # SLAM pose lost: hold where the FCU thinks it is, land if it stays lost
        if not self._slam_ok(seen) or not self._map_ok(seen):
            if self._slam_lost_since is None:
                self._slam_lost_since = now
                self._hold = None
            if now - self._slam_lost_since > c.slam_lost_land_s:
                return self._land(now, "SLAM pose/map lost -- landing", FAILED)
            self.detail = "SLAM pose/map lost -- holding position"
            return self._hold_here(snap)
        if self._slam_lost_since is not None:
            self._slam_lost_since = None
            self._hold = None
            self._follower.clear()  # replan from the recovered pose
            self._last_plan = -math.inf

        # Steer from where the drone is NOW: the FCU's current pose in the map
        # frame (the SLAM pose is a fraction of a second old -- 0.3 m at
        # cruise speed, enough to cut a corner into a wall in the sim).
        x, y, yaw = self._map_pose_now(seen, snap)
        self._explorer.record_pose(x, y)
        tr = self._trail
        if not tr:
            tr.append((self._entry.x, self._entry.y))
        if math.hypot(x - tr[-1][0], y - tr[-1][1]) >= c.trail_step_m:
            tr.append((x, y))
        entry = self._entry

        # leaving the arena / out of time / low battery -> go home
        if self.state == EXPLORING:
            reason = None
            if math.hypot(x - entry.x, y - entry.y) > c.geofence_m:
                reason = f"geofence: {c.geofence_m:.0f} m from the entry"
            elif self._low_battery_held(now, snap):
                reason = f"low battery ({snap.battery_voltage_v:.2f} V)"
            elif (c.radio_loss_return_s is not None and seen.radio_age_s is not None
                  and seen.radio_age_s > c.radio_loss_return_s):
                reason = f"radio link to the GCS lost ({seen.radio_age_s:.0f} s)"
            elif c.explore_budget_s is not None and now - self._explore_started >= c.explore_budget_s:
                reason = f"exploration time budget ({c.explore_budget_s:.0f} s) used"
            else:
                reason = self._turnback_reason(now, (x, y), seen.map_grid)
            if reason:
                return self._begin_return(now, reason)

        if self.state == RETURNING and c.arena_return and seen.arena is not None and now >= self._arena_off_until:
            actions = self._tick_arena_return(now, snap, seen, x, y, yaw)
            if actions is not None:
                return actions

        grid = self._planning_grid(seen.map_grid)
        due = c.replan_period_s if self._follower.path else c.idle_replan_s
        if now - self._last_plan >= due:
            self._last_plan = now
            if self.state == EXPLORING and grid.nearest_free((x, y), c.explore.snap_radius_m) is None:
                # Nothing confirmed free around the drone yet (a fresh map):
                # that is "map not ready", not "map complete".
                if self._map_wait_since is None:
                    self._map_wait_since = now
                if now - self._map_wait_since > c.map_ready_timeout_s:
                    return self._land(now, "no free space on the map around the drone -- landing", FAILED)
                self.detail = "waiting for the map to show free space around the drone"
                self._follower.clear()
            elif self.state == EXPLORING:
                self._map_wait_since = None
                choice = self._explorer.choose(seen.map_grid, (x, y), entry, grid)
                if choice is None and now - self._last_forgive >= c.forgive_period_s:
                    # second chance before 'complete': forget strikes and
                    # visited goals, look again
                    self._last_forgive = now
                    self._explorer.forgive()
                    choice = self._explorer.choose(seen.map_grid, (x, y), entry, grid)
                if choice is None:
                    self._empty_cycles += 1
                    if self._empty_cycles >= c.exploration_done_cycles:
                        return self._begin_return(now, "no reachable frontier left -- map complete")
                    self.detail = f"no reachable frontier ({self._empty_cycles}/{c.exploration_done_cycles}) -- holding"
                    self._follower.clear()
                else:
                    self._empty_cycles = 0
                    self._follower.set_path(choice.path, now, choice.dwell_at)
                    shown = self._shown_goal
                    if shown is None or math.hypot(choice.goal[0] - shown[0], choice.goal[1] - shown[1]) > 0.5:
                        # the detail line goes out over the radio: only on a new goal
                        self._shown_goal = choice.goal
                        self.detail = (
                            f"exploring: goal ({choice.goal[0]:.1f}, {choice.goal[1]:.1f}), "
                            f"{path_length(choice.path):.1f} m, {choice.frontier_count} frontier(s)"
                            f"{self._goal_source()}"
                        )
            elif math.hypot(x - self._home()[0], y - self._home()[1]) > c.entry_tolerance_m:  # RETURNING: path home on the newest map
                path = self._return_path(grid, seen.map_grid, (x, y))
                if path is None:
                    if not self._follower.path:
                        return self._land(now, "no path back to the entry -- landing where it is", FAILED)
                else:
                    self._follower.set_path(path, now, pauses=False)

        if self.state == RETURNING:
            if math.hypot(x - self._home()[0], y - self._home()[1]) <= c.entry_tolerance_m:
                return self._land(now, f"back at the entry ({self._return_reason}) -- landing", COMPLETE)
            if now > self._return_deadline and not self._return_overtime:
                # only a warning: the drone keeps flying home (kp 2026-11-28)
                self._return_overtime = True
                self.detail = (f"return over its expected time ({self._return_deadline - self._return_started:.0f} s) "
                               f"-- still flying to the entry")

        if not self._follower.path:
            return self._hold_here(snap)
        cmd = self._follower.step(now, (x, y), yaw, self._near_walls(seen, x, y, yaw, grid), grid.segment_clearance)
        if self.state == RETURNING and not cmd.reached:
            if cmd.stuck or self._return_stalled(now, cmd.remaining_m):
                self._reroute_return(now, grid, seen.map_grid, (x, y))
                return self._hold_here(snap)
        if cmd.reached:
            if self.state == EXPLORING and self._explorer.goal is not None:
                self._explorer.arrived(self._explorer.goal)
            self._follower.clear()
            self._last_plan = -math.inf  # next goal at once
            return self._hold_here(snap)
        if cmd.stuck:
            if self.state == EXPLORING and self._explorer.goal is not None:
                self._explorer.fail(self._explorer.goal)
            self._follower.clear()
            self._last_plan = -math.inf
            self.detail = "no progress -- trying another way"
            return self._hold_here(snap)
        self._hold = None
        target = self._scan_stop(seen, x, y, yaw, cmd.target)
        return self._speed_actions() + [self._goto_map(target, cmd.yaw)]

    # -- internals: the way home ----------------------------------------------------

    def _tick_arena_return(self, now: float, snap: VehicleSnapshot, seen: Perception,
                           x: float, y: float, yaw: float) -> Optional[List[Action]]:
        """The way home through the arena grid's OPEN edges, flown in the
        drift-corrected frame (pose - drift; targets + drift back into the
        SLAM frame for the FCU). None = no such way: the map's way home."""
        c = self.config
        f = c.follow
        scan_ok = (f.scan_repulsion and seen.scan_points is not None and seen.scan_age_s is not None
                   and seen.scan_age_s <= f.scan_max_age_s)
        dx, dy = self._drift[0] - self._shift_vec[0], self._drift[1] - self._shift_vec[1]
        pc = (x - dx, y - dy)
        entry = (self._entry.x, self._entry.y)
        if (scan_ok and self._cell_checks_left > 0
                and (not self._arena_mode or now - self._arena_planned >= c.replan_period_s)):
            self._cell_checks_left -= 1
            shift, n_best, n_zero = best_cell_shift(seen.arena, pc, yaw, seen.scan_points)
            total = (self._cell_shift[0] + shift[0], self._cell_shift[1] + shift[1])
            if (shift != (0, 0) and n_best >= c.cell_shift_min_inliers
                    and n_best >= c.cell_shift_ratio * max(1, n_zero)
                    and max(abs(total[0]), abs(total[1])) <= c.cell_shift_max):
                if self._shift_candidate == shift:
                    self._cell_checks_left = 0
                    self._cell_shift = total
                    th = seen.arena.alignment.theta_rad
                    ca, sa = math.cos(th), math.sin(th)
                    sc, sr = self._cell_shift
                    self._shift_vec = (sc * ca - sr * sa, sc * sa + sr * ca)
                    self._shift_candidate = None
                    self._arena_planned = -math.inf  # replan from the right cell
                    self.detail = (f"{self._return_reason} -- the scan fits the arena grid {shift} cell(s) over "
                                   f"({n_best} vs {n_zero} returns): pose moved, home through the grid")
                    dx, dy = self._drift[0] - self._shift_vec[0], self._drift[1] - self._shift_vec[1]
                    pc = (x - dx, y - dy)
                else:
                    self._shift_candidate = shift
            else:
                self._shift_candidate = None
        if math.hypot(pc[0] - entry[0], pc[1] - entry[1]) <= c.entry_tolerance_m:
            return self._land(now, f"back at the entry ({self._return_reason}) -- landing", COMPLETE)
        if not self._arena_mode or now - self._arena_planned >= c.replan_period_s:
            path = route(seen.arena, pc, entry)
            if path is None:
                if self._arena_mode:
                    self._cell_checks_left = c.cell_shift_checks  # maybe the wrong cell
                    self._arena_mode = False
                    self._follower.clear()
                    self._last_plan = -math.inf
                return None
            if not self._arena_mode:
                self._follower.clear()
                self.detail = f"{self._return_reason} -- home through the 1 m arena grid (drift-corrected)"
            self._arena_mode = True
            self._arena_planned = now
            self._arena_walls = wall_segments(seen.arena)
            self._follower.set_path(path, now, pauses=False)
        walls = self._near_walls(seen, pc[0], pc[1], yaw, None) if scan_ok else []
        cmd = self._follower.step(now, pc, yaw, walls, clearance_fn(self._arena_walls, pc))
        if cmd.stuck:
            self._cell_checks_left = c.cell_shift_checks  # maybe the wrong cell: check when back on the grid
            self._arena_mode = False
            self._arena_off_until = now + c.arena_return_retry_s
            self._follower.clear()
            self._last_plan = -math.inf
            self.detail = "home through the arena grid is stuck -- the map's way home for a while"
            return self._hold_here(snap)
        if cmd.reached:
            self._follower.clear()
            self._arena_planned = -math.inf
            return self._hold_here(snap)
        self._hold = None
        tx, ty = self._scan_stop(seen, pc[0], pc[1], yaw, cmd.target)
        return self._speed_actions() + [self._goto_map((tx + dx, ty + dy), cmd.yaw)]

    def _return_path(self, grid: PlanningGrid, map_grid: dict, pose: Tuple[float, float]):
        """Path to the entry. While rerouting: round the blocked spots and/or
        on the map without wall memory. Then the plain plan; then without wall
        memory; then with the flown track forced free; last, the flown track
        itself backwards. None only without any of them (no map, no track)."""
        c = self.config
        goal = self._home()
        snap = c.explore.snap_radius_m
        if self._return_track_only:
            path = trail_path(self._trail, pose)
            if path is not None:
                return path
        if self._return_avoid or self._return_raw:
            g = self._raw_planning_grid(map_grid) if self._return_raw else grid
            if self._return_avoid:
                g = g.with_blocked(self._return_avoid, c.return_avoid_radius_m, keep=pose, keep_radius_m=0.3)
            path = plan_path(g, pose, goal, snap)
            if path is not None:
                return path
        path = plan_path(grid, pose, goal, snap)
        if path is not None:
            return path
        raw = self._raw_planning_grid(map_grid)
        path = plan_path(raw, pose, goal, snap)
        if path is not None:
            return path
        trail = self._trail + [pose]
        if len(trail) >= 2:
            path = plan_path(raw.with_trail(trail, c.trail_radius_m), pose, goal, snap)
            if path is not None:
                self.detail = "no path on the map -- home along the map + the flown track"
                return path
        path = trail_path(self._trail, pose)
        if path is not None:
            self.detail = "no path on the map -- flying the flown track back to the entry"
        return path

    def _raw_planning_grid(self, map_grid: dict) -> PlanningGrid:
        if self._raw_grid is None or self._raw_source is not map_grid:
            self._raw_grid = PlanningGrid(map_grid, self.config.explore, self._entry, None)
            self._raw_source = map_grid
        return self._raw_grid

    def _return_stalled(self, now: float, remaining: float) -> bool:
        """The path left to the entry is not return_progress_m shorter now
        (at best) than return_stall_s ago -- compared over a sliding window,
        so one briefly shorter replan can't make a later stall out of it."""
        c = self.config
        track = self._return_track
        track.append((now, remaining))
        while len(track) > 1 and now - track[1][0] >= c.return_stall_s:
            track.popleft()
        then = track[0][0]
        if now - then < c.return_stall_s:
            return False
        third = c.return_stall_s / 3
        start = max(r for t, r in track if t <= then + third)  # robust to one short replan
        end = min(r for t, r in track if t >= now - third)
        return start - end < c.return_progress_m

    def _reroute_return(self, now: float, grid: PlanningGrid, map_grid: dict, pose: Tuple[float, float]) -> None:
        c = self.config
        self._return_track.clear()  # a fresh window either way
        if self._return_reroutes >= c.return_max_reroutes:
            if not self._return_track_only and len(self._trail) >= 2:
                # the map's routes all failed: fly the flown track itself home
                # (Gazebo annex5 run 20261128_221221: the track-forced plan cut
                # a wall corner next to the entry and hovered there 5+ min)
                self._return_track_only = True
                path = trail_path(self._trail, pose)
                self._follower.clear()
                if path is not None:
                    self._follower.set_path(path, now, pauses=False)
                self._last_plan = now
                self.detail = "return still blocked -- flying the flown track back to the entry"
                return
            # back off and start over: forget the avoided spots, the raw map
            # and the track, replan the plain way home (the map may have improved)
            self._return_avoid, self._return_raw, self._return_reroutes = [], False, 0
            self._return_track_only = False
            self._return_cycles += 1
            self._follower.clear()
            self._last_plan = -math.inf
            self.detail = (f"return still blocked after {c.return_max_reroutes} other routes -- "
                           f"starting over (round {self._return_cycles + 1}), still flying home")
            return
        self._return_reroutes += 1
        spot = self._follower.point_ahead(pose, c.return_avoid_ahead_m)
        goal = self._home()
        tries = []
        if spot is not None:
            tries.append((self._return_avoid + [spot], self._return_raw))
            tries.append((self._return_avoid + [spot], True))
        tries.append(([], True))
        chosen = None
        for avoid, raw in tries:
            g = self._raw_planning_grid(map_grid) if raw else grid
            if avoid:
                g = g.with_blocked(avoid, c.return_avoid_radius_m, keep=pose, keep_radius_m=0.3)
            path = plan_path(g, pose, goal, c.explore.snap_radius_m)
            if path is not None:
                chosen = (avoid, raw, path)
                break
        self._follower.clear()
        self._last_plan = now  # the next periodic replan keeps to the new route
        where = "" if spot is None else f" near ({spot[0]:.1f}, {spot[1]:.1f})"
        if chosen is None:
            self.detail = f"return blocked{where}, no other route ({self._return_reroutes}/{c.return_max_reroutes}) -- retrying"
            self._last_plan = -math.inf
            return
        self._return_avoid, self._return_raw, path = chosen
        self._follower.set_path(path, now, pauses=False)
        how = "around it" if self._return_avoid else "on the map without remembered walls"
        self.detail = (f"return blocked{where} -- another route {how}, {path_length(path):.1f} m "
                       f"({self._return_reroutes}/{c.return_max_reroutes})")

    def _near_walls(self, seen: Perception, x: float, y: float, yaw: float, grid: PlanningGrid) -> List[Tuple[float, float]]:
        """Obstacle points (map frame) for the follower's wall push: the live
        scan placed around the drone's pose when fresh (immune to SLAM drift),
        else the mapped walls. `yaw` = the map-frame heading of the LiDAR."""
        f = self.config.follow
        if (f.scan_repulsion and seen.scan_points is not None and seen.scan_age_s is not None
                and seen.scan_age_s <= f.scan_max_age_s):
            cy, sy = math.cos(yaw), math.sin(yaw)
            r = f.repulsion_radius_m
            return [(x + px * cy - py * sy, y + px * sy + py * cy)
                    for px, py in seen.scan_points if px * px + py * py < r * r]
        return grid.wall_points_near((x, y), f.repulsion_radius_m)

    def _scan_stop(self, seen: Perception, x: float, y: float, yaw: float,
                   target: Tuple[float, float]) -> Tuple[float, float]:
        """Cut the part of the step to `target` that would take the drone
        closer than scan_stop_m to a live LiDAR return (FollowConfig.scan_stop_m,
        explore_logic.scan_slide): stops at a wall ahead, slides along a side wall."""
        f = self.config.follow
        if not f.scan_repulsion or seen.scan_points is None or seen.scan_age_s is None:
            return target  # no LiDAR in this setup at all
        if seen.scan_age_s > f.scan_max_age_s:
            # the LiDAR went quiet: the near-wall guard is blind -- hold here
            # rather than fly on (_tick_navigate lands it after scan_lost_land_s)
            return (x, y)
        cy, sy = math.cos(yaw), math.sin(yaw)
        pts = [(x + px * cy - py * sy, y + px * sy + py * cy) for px, py in seen.scan_points]
        target = scan_slide((x, y), target, pts, f.scan_stop_m)
        v = self._velocity_map()
        if v is None or f.scan_lead_s <= 0:
            return target
        ahead = (x + v[0] * f.scan_lead_s, y + v[1] * f.scan_lead_s)
        return lead_keepout(ahead, target, pts, f.scan_stop_m, f.scan_lead_push_max_m)

    def _velocity_map(self) -> Optional[Tuple[float, float]]:
        """The drone's horizontal velocity in the map frame, from the FCU
        positions of the last ~0.5 s (None without them / the transform)."""
        hist = self._local_history
        tr = self._transform
        if len(hist) < 2 or not tr.initialized:
            return None
        t1, x1, y1, _ = hist[-1]
        old = None
        for t0, x0, y0, _ in reversed(hist):
            old = (t0, x0, y0)
            if t1 - t0 >= 0.4:
                break
        if old is None or t1 - old[0] < 0.1:
            return None
        dt = t1 - old[0]
        vx, vy = (x1 - old[1]) / dt, (y1 - old[2]) / dt  # local frame
        c, s_ = math.cos(tr.yaw), math.sin(tr.yaw)
        k = 1.0 / tr.scale if tr.scale else 1.0
        return ((c * vx + s_ * vy) * k, (-s_ * vx + c * vy) * k)

    def _speed_actions(self) -> List[Action]:
        """Slow until the map->local scale is learnt, then cruise (sent only
        when the wanted limit changes)."""
        c = self.config
        want = c.cruise_speed_mps
        if c.transform_fit_scale and self._transform.fits < c.transform_calibrated_fits:
            want = min(want, c.calibration_speed_mps)
        if self._speed_sent is not None and abs(self._speed_sent - want) < 1e-6:
            return []
        self._speed_sent = want
        return [Action("set_speed", want)]

    def _begin_return(self, now: float, reason: str) -> List[Action]:
        self.state = RETURNING
        self._return_started = now
        self._return_deadline = self._return_deadline_at(now)
        self._return_overtime = False
        self._return_cycles = 0
        self._return_reason = reason
        self._arena_mode = False
        self._follower.clear()
        self._last_plan = -math.inf
        self._explorer.goal = None
        self._reset_return_progress()
        self.detail = f"{reason} -- returning to the entry"
        return self._hold_here(self._snap)

    # -- internals: time ---------------------------------------------------------

    def _time_left(self, now: float) -> Optional[float]:
        c = self.config
        if c.flight_limit_s is None or self._started_at is None:
            return None
        return c.flight_limit_s - (now - self._started_at)

    def _estimate_return(self, now: float, pose: Tuple[float, float], map_grid: dict) -> Optional[float]:
        """Seconds home on the current map (re-planned every turnback_check_s).
        No path found: keep the last estimate, or twice the straight line."""
        c = self.config
        if now - self._est_return_at >= c.turnback_check_s:
            self._est_return_at = now
            grid = self._planning_grid(map_grid)
            path = plan_path(grid, pose, self._home(), c.explore.snap_radius_m)
            if path is None:
                path = trail_path(self._trail, pose)  # the flown track home
            if path is not None:
                length = path_length(path)
            elif self._est_return_s is not None:
                return self._est_return_s
            else:
                length = 2.0 * math.hypot(pose[0] - self._home()[0], pose[1] - self._home()[1])
            self._est_return_s = length / c.return_speed_mps + c.return_allowance_s
        return self._est_return_s

    def _turnback_at(self) -> Optional[float]:
        """Mission second (since START) at which _turnback_reason fires on
        the latest return estimate; None when not exploring / no limit."""
        c = self.config
        if self.state != EXPLORING or c.flight_limit_s is None or self._est_return_s is None:
            return None
        return round(c.flight_limit_s - c.turnback_margin_s - c.turnback_factor * self._est_return_s, 1)

    def _goal_source(self) -> str:
        """', via grid' / ', via frontier' in grid mode (which explorer chose
        the goal: the grid, or the frontier safety net); '' in frontier mode."""
        if isinstance(self._explorer, GridThenFrontierExplorer):
            return ", via grid" if self._explorer.active is self._explorer.grid else ", via frontier"
        return ""

    def _turnback_reason(self, now: float, pose: Tuple[float, float], map_grid: dict) -> Optional[str]:
        c = self.config
        left = self._time_left(now)
        if left is None:
            return None
        est = self._estimate_return(now, pose, map_grid)
        if est is None or left - c.turnback_margin_s > c.turnback_factor * est:
            return None
        return f"time to turn back: {left:.0f} s of flight left, ~{est:.0f} s home"

    def _return_deadline_at(self, now: float) -> float:
        c = self.config
        est = self._est_return_s
        span = c.return_timeout_s if est is None else max(c.return_timeout_s, c.turnback_factor * est)
        left = self._time_left(now)
        if left is not None:
            span = min(span, max(0.0, left - c.land_reserve_s))
        return now + span

    def _planning_grid(self, map_grid: dict) -> PlanningGrid:
        """Rebuilt only when a new /map arrives (~1 Hz), not every tick."""
        if self._grid is None or self._grid_source is not map_grid:
            if self._entry is not None and not self._entry_axis_done and self.state == EXPLORING:
                self._snap_entry_to_axis(map_grid)
            self._grid = PlanningGrid(map_grid, self.config.explore, self._entry, self._wall_memory)
            self._grid_source = map_grid
            if self._entry is not None and not self._entry.corner_side and self.state == EXPLORING:
                corner = detect_entry_corner(self._grid, self._entry, self.config.explore)
                if corner is not None:
                    # the arena's corner side: the hall outside its side wall is out of bounds
                    self._entry = dataclasses.replace(self._entry, corner_side=corner[0], corner_edge_m=corner[1])
                    self._grid = PlanningGrid(map_grid, self.config.explore, self._entry, self._wall_memory)
                    self._raw_grid = None
        return self._grid

    def _snap_entry_to_axis(self, map_grid: dict) -> None:
        """Turn the entry heading onto the nearest arena wall axis (see
        MainConfig.entry_axis_snap_max_deg). Tried on each new /map until the
        walls give an alignment, for entry_axis_snap_window_s at most."""
        c = self.config
        if c.entry_axis_snap_max_deg <= 0:
            self._entry_axis_done = True
            return
        if self._explore_started is not None and self._last_tick - self._explore_started > c.entry_axis_snap_window_s:
            self._entry_axis_done = True
            return
        al = self._seen.arena.alignment if self._seen.arena is not None else None
        if al is None:
            try:
                i = map_grid["info"]
                o = i["origin"]["position"]
                m = OccupancyMap(map_grid["data"], int(i["width"]), int(i["height"]), float(i["resolution"]),
                                 float(o["x"]), float(o["y"]))
                al = estimate_alignment(m)
            except (KeyError, TypeError, ValueError):
                al = None
        if al is None:
            return  # too little wall mapped yet: next /map
        self._entry_axis_done = True
        quarter = math.pi / 2
        k = round(wrap(self._entry.yaw - al.theta_rad) / quarter)
        axis = wrap(al.theta_rad + k * quarter)
        delta = wrap(axis - self._entry.yaw)
        if abs(delta) <= math.radians(c.entry_axis_snap_max_deg):
            self._entry = dataclasses.replace(self._entry, yaw=axis)
            self._raw_grid = None

    # -- internals: frames --------------------------------------------------------

    def _map_pose_now(self, seen: Perception, snap: VehicleSnapshot) -> Tuple[float, float, float]:
        """The FCU's current pose expressed in the map frame (inverse of the
        map->local transform); the SLAM pose itself until there is one."""
        tr = self._transform
        if not tr.initialized or snap.position is None or snap.yaw is None:
            return seen.slam_pose
        return tr.inverse(snap.position[0], snap.position[1], snap.yaw)

    def _local_at(self, t: float) -> Optional[Tuple[float, float, float]]:
        """The FCU pose closest to time t (from the recent history)."""
        best = None
        for when, x, y, yaw in self._local_history:
            if best is None or abs(when - t) < abs(best[0] - t):
                best = (when, x, y, yaw)
        return None if best is None else best[1:]

    def _update_transform(self, now: float, seen: Perception, snap: VehicleSnapshot) -> None:
        if snap.position is not None and snap.yaw is not None:
            self._local_history.append((now, snap.position[0], snap.position[1], snap.yaw))
        if not self._slam_ok(seen) or snap.position is None or snap.yaw is None:
            return
        c = self.config
        mx, my, myaw = seen.slam_pose
        # the FCU pose from when the SLAM pose was valid (its age)
        lx, ly, lyaw = self._local_at(now - (seen.slam_age_s or 0.0)) or (snap.position[0], snap.position[1], snap.yaw)
        turning = False
        yaw_rate = 0.0
        if self._last_local_yaw is not None:
            then, yaw_then = self._last_local_yaw
            if now > then:
                yaw_rate = abs(wrap(lyaw - yaw_then)) / (now - then)
                turning = yaw_rate > c.transform_max_yaw_rate_rps
        self._last_local_yaw = (now, lyaw)
        tr = self._transform
        if tr.initialized and turning:
            return  # the lagging SLAM pose would skew it: keep the last estimate
        if tr.initialized:
            # Does this sample fit the current estimate? (A residual, not the
            # translation term: with scale != 1 that grows with distance.)
            px, py, pyaw = tr.apply(mx, my, myaw)
            if math.hypot(px - lx, py - ly) > c.max_map_local_jump_m or abs(wrap(pyaw - lyaw)) > math.radians(30):
                # Looks like one pose source jumped (e.g. a SLAM loop closure
                # moved the map). Only believe it if it lasts; then restart
                # from this sample instead of averaging the jump in slowly.
                if self._jump_since is None:
                    self._jump_since = now
                if now - self._jump_since >= c.transform_jump_confirm_s:
                    tr.reset()
                    tr.update(now, mx, my, myaw, lx, ly, lyaw)
                    self._jump_since = None
                return
        self._jump_since = None
        tr.update(now, mx, my, myaw, lx, ly, lyaw, learn_yaw=yaw_rate <= c.transform_yaw_learn_max_rate_rps)

    def _goto_map(self, target, yaw: float) -> Action:
        lx, ly, lyaw = self._transform.apply(target[0], target[1], yaw)
        return Action("goto", (lx, ly, self._target_z(), lyaw))

    def _hold_here(self, snap: Optional[VehicleSnapshot]) -> List[Action]:
        """Keep the FCU's target where the vehicle is now (latched on the
        first call, so holding doesn't creep with position noise)."""
        if snap is None or snap.position is None:
            return []
        if self._hold is None:
            self._hold = (snap.position[0], snap.position[1], snap.yaw if snap.yaw is not None else 0.0)
        hx, hy, hyaw = self._hold
        return [Action("goto", (hx, hy, self._target_z(), hyaw))]

    def _target_z(self) -> float:
        ground = self._ground[2] if self._ground is not None else 0.0
        return ground + self.config.takeoff_altitude_m

    # -- internals: checks --------------------------------------------------------

    def _preflight_problems(self, snap: VehicleSnapshot, seen: Perception) -> List[str]:
        c = self.config
        problems = []
        if not self._link_ok(snap):
            problems.append("FCU not connected (/mavros/state stale or connected=false)")
        if snap.armed is not False:
            problems.append("vehicle already armed or armed state unknown")
        if snap.ekf_origin_age_s is None or snap.ekf_origin_age_s > c.origin_stale_s:
            problems.append("EKF origin not set (ArduCopter refuses a GUIDED takeoff without it)")
        if snap.position is None or snap.position_age_s is None or snap.position_age_s > c.position_stale_s:
            problems.append("no fresh local position (optical flow / rangefinder / EKF3 sources)")
        if snap.yaw is None:
            problems.append("no local heading yet")
        if not self._map_ok(seen):
            problems.append("no fresh SLAM map (/map) -- is Cartographer running?")
        if not self._slam_ok(seen):
            problems.append("no fresh SLAM pose (TF map -> laser)")
        if c.min_battery_voltage_v is not None:
            if snap.battery_voltage_v is None or snap.battery_age_s is None or snap.battery_age_s > c.battery_stale_s:
                problems.append("no battery voltage reading")
            elif snap.battery_voltage_v < c.min_battery_voltage_v:
                problems.append(f"battery {snap.battery_voltage_v:.2f} V below minimum {c.min_battery_voltage_v:.2f} V")
        return problems

    def _airborne_watchdog(self, now: float, snap: VehicleSnapshot) -> Optional[List[Action]]:
        c = self.config
        if not self._link_ok(snap):
            return self._land(now, "FCU/MAVROS link lost -- requesting LAND", FAILED)
        if snap.armed is False:
            return self._fail("vehicle disarmed unexpectedly while airborne")
        if snap.mode == LAND:
            self.state = LANDING
            self._outcome = FAILED
            self._landing_started = now
            self._last_land_request = now
            self.detail = "FCU switched to LAND (failsafe?) -- following it"
            return []
        if snap.mode != GUIDED:
            self.state = PILOT_OVERRIDE
            self.detail = f"flight mode changed to {snap.mode} -- mission stopped commanding (pilot has control)"
            return []
        if snap.position is None or snap.position_age_s is None or snap.position_age_s > c.position_stale_s:
            return self._land(now, "local position stale -- landing", FAILED)
        altitude = self._altitude(snap)
        if altitude is not None and altitude > c.takeoff_altitude_m + c.max_altitude_margin_m:
            return self._land(now, f"altitude {altitude:.2f} m above limit -- landing", FAILED)
        if self._battery_below(snap, c.critical_battery_v):
            return self._land(now, f"critical battery ({snap.battery_voltage_v:.2f} V) -- landing where it is", FAILED)
        return None

    def _tick_landing(self, now: float, snap: VehicleSnapshot) -> List[Action]:
        if snap.armed is False and self._link_ok(snap):
            self.state = self._outcome
            self.detail = {
                COMPLETE: "landed at the entry and disarmed -- mission complete",
                ABORTED: "landed and disarmed after ABORT",
            }.get(self._outcome, f"landed and disarmed ({self.detail})")
            return []
        if now - self._landing_started > self.config.land_timeout_s and not self._land_timeout_reported:
            self._land_timeout_reported = True
            self.detail = "still not disarmed after LAND timeout -- check the vehicle"
        if snap.mode == LAND:
            return []
        if snap.mode == GUIDED or snap.mode is None:
            if now - self._last_land_request >= self.config.land_request_interval_s:
                self._last_land_request = now
                return [Action("set_mode", LAND)]
            return []
        self.state = PILOT_OVERRIDE
        self.detail = f"flight mode changed to {snap.mode} during landing -- pilot has control"
        return []

    def _land(self, now: float, reason: str, outcome: str) -> List[Action]:
        self.state = LANDING
        self._outcome = outcome
        self.detail = reason
        self._landing_started = now
        self._last_land_request = now
        self._follower.clear()
        return [Action("set_mode", LAND)]

    def _link_ok(self, snap: VehicleSnapshot) -> bool:
        return snap.fcu_connected and snap.state_age_s is not None and snap.state_age_s <= self.config.state_stale_s

    def _bounded_drift(self, seen: Perception) -> Tuple[float, float]:
        lim = self.config.max_drift_correction_m
        if seen.drift is None or lim <= 0:
            return 0.0, 0.0
        dx, dy = seen.drift
        n = math.hypot(dx, dy)
        return (dx, dy) if n <= lim else (dx * lim / n, dy * lim / n)

    def _home(self) -> Tuple[float, float]:
        """The entry in the SLAM frame NOW: where the SLAM pose will be when
        the drone is really back at the entry (recorded entry + drift)."""
        return (self._entry.x + self._drift[0] - self._shift_vec[0],
                self._entry.y + self._drift[1] - self._shift_vec[1])

    def _slam_ok(self, seen: Perception) -> bool:
        return seen.slam_pose is not None and seen.slam_age_s is not None and seen.slam_age_s <= self.config.slam_stale_s

    def _map_ok(self, seen: Perception) -> bool:
        return seen.map_grid is not None and seen.map_age_s is not None and seen.map_age_s <= self.config.map_stale_s

    def _battery_below(self, snap: VehicleSnapshot, limit: Optional[float]) -> bool:
        return (
            limit is not None
            and snap.battery_voltage_v is not None
            and snap.battery_age_s is not None
            and snap.battery_age_s <= self.config.battery_stale_s
            and snap.battery_voltage_v < limit
        )

    def _low_battery_held(self, now: float, snap: VehicleSnapshot) -> bool:
        if not self._battery_below(snap, self.config.low_battery_v):
            self._low_batt_since = None
            return False
        if self._low_batt_since is None:
            self._low_batt_since = now
        return now - self._low_batt_since >= self.config.low_battery_hold_s

    def _request_arm(self, now: float) -> List[Action]:
        self.state = ARMING
        self.detail = "GUIDED confirmed -- arming"
        self._deadline = now + self.config.arm_timeout_s
        return [Action("arm")]

    @staticmethod
    def _pilot_switched(snap: Optional[VehicleSnapshot]) -> bool:
        return snap is not None and snap.mode not in (None, GUIDED, LAND)

    def _pilot_override(self, reason: str) -> List[Action]:
        self.state = PILOT_OVERRIDE
        self.detail = reason
        return []

    def _fail(self, reason: str) -> List[Action]:
        self.state = FAILED
        self.detail = reason
        return []

    def _altitude(self, snap: Optional[VehicleSnapshot]) -> Optional[float]:
        if snap is None or snap.position is None or self._ground is None:
            return None
        return snap.position[2] - self._ground[2]


__all__ = ["Action", "MainConfig", "MainMission", "Perception", "wrap"]
