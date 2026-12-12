// Flown-path trail for the Map panel: the drone's SLAM-map-frame positions
// (/api/map `robot`) kept client-side, so the operator can watch where the
// drone has actually been. Display only -- it never sends anything to the
// drone, and it is drawn in the same map frame as the drone marker (see
// mapRender.ts), so trail and marker always line up, through map growth
// (origin shifts) and the arena-grid rotation alike.
import type { RadioStatusResponse, TrackResponse } from "./types";

export interface TrailPoint {
  x: number;
  y: number;
}

/** Skip a new point closer than this (m) to the last kept one. */
export const TRAIL_MIN_SPACING_M = 0.1;
/** Most points kept; past it the older points are thinned (start always kept). */
export const TRAIL_MAX_POINTS = 3000;

/** Adds `p` to the trail unless it is within `minSpacing` of the last point.
 * Returns the SAME array when nothing changed (cheap React state updates),
 * otherwise a new one. Over `maxPoints` it drops every second point (keeping
 * the first = start and the newest), so a long flight keeps its whole shape
 * at a coarser spacing instead of losing its beginning. */
export function appendTrail(
  trail: TrailPoint[],
  p: TrailPoint,
  minSpacing = TRAIL_MIN_SPACING_M,
  maxPoints = TRAIL_MAX_POINTS,
): TrailPoint[] {
  if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) return trail;
  const last = trail[trail.length - 1];
  if (last && Math.hypot(p.x - last.x, p.y - last.y) < minSpacing) return trail;
  const next = [...trail, { x: p.x, y: p.y }];
  if (next.length <= maxPoints) return next;
  const newest = next[next.length - 1];
  const thinned = next.filter((_, i) => i % 2 === 0);
  if (thinned[thinned.length - 1] !== newest) thinned.push(newest);
  return thinned;
}

/** Identifies the current mission run: the nonce of the last acknowledged
 * START, or of the last map reset the Jetson ACCEPTED (a new SLAM frame: the
 * old path no longer lines up). A new value -> the trail resets. Same rule
 * as the backend's flight_track.run_key_for. null = unknown (no radio / no
 * START yet / a refused reset), which never resets anything. */
export function missionRunKey(radio: RadioStatusResponse | null | undefined): string | null {
  const cmd = radio?.last_command;
  if (!cmd || cmd.nonce == null) return null;
  if (cmd.command === "reset_map") {
    return cmd.acked !== false && cmd.result === 0 ? `reset_map:${cmd.nonce}` : null;
  }
  if (cmd.command !== "start" || cmd.acked === false) return null;
  return `start:${cmd.nonce}`;
}

/** The trail to show once the backend's track (GET /api/track) arrives, or
 * null to keep the local one. The backend hears every SLAM pose, also while
 * no page is open, so for the same run it holds the whole flight; a page
 * opened mid-run therefore takes it. Kept local instead: no track (rosbridge
 * telemetry / older backend), a backend that has not seen this run's START
 * (restarted mid-run: run_key null), or a shorter track of the same run. */
export function trailFromTrack(
  track: TrackResponse | null | undefined,
  local: StoredTrail,
): StoredTrail | null {
  if (!track?.available || !Array.isArray(track.points)) return null;
  const runKey = track.run_key ?? null;
  const points = track.points
    .filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]))
    .map(([x, y]) => ({ x, y }));
  if (runKey !== local.runKey) {
    if (runKey == null && local.points.length > 0) return null;
    return { runKey, points };
  }
  return points.length >= local.points.length ? { runKey, points } : null;
}

// Kept in localStorage so a page reload mid-flight keeps the trail.
const STORAGE_KEY = "nidar.gcs.flightTrail.v1";

export interface StoredTrail {
  runKey: string | null;
  points: TrailPoint[];
}

export function loadTrail(): StoredTrail {
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) return { runKey: null, points: [] };
    const parsed = JSON.parse(raw) as StoredTrail;
    const points = Array.isArray(parsed.points)
      ? parsed.points.filter((p) => p && Number.isFinite(p.x) && Number.isFinite(p.y))
      : [];
    return { runKey: typeof parsed.runKey === "string" ? parsed.runKey : null, points };
  } catch {
    return { runKey: null, points: [] };
  }
}

export function saveTrail(t: StoredTrail): void {
  try {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(t));
  } catch {
    // storage full / blocked: the trail still works for this page view
  }
}
