import { useEffect, useRef, useState } from "react";
import Panel from "./Panel";
import { getCoverage, getFrontiers, getMap, getPath, getRadioStatus, getTrack } from "../api";
import { arenaCounts, cellOf } from "../arenaGrid";
import { appendTrail, loadTrail, missionRunKey, saveTrail, trailFromTrack, type StoredTrail } from "../flightTrail";
import { renderOccupancyMapCanvas } from "../mapRender";
import type {
  CoverageResponse,
  FrontiersResponse,
  MapResponse,
  PathResponse,
  TelemetryResponse,
} from "../types";

const POLL_INTERVAL_MS = 1000;

// Extension point: /api/map has no real data until onboard-autonomy's
// SLAM/mapping pipeline is running (AUTONOMY_ROADMAP.md Phase 4/5 -- see
// the NIDAR Autonomy Migration report, CHECKPOINT/CURRENT_STATE.md, for
// current status) -- renders an explicit "no map yet" placeholder rather
// than a fake/demo grid, same posture as before this panel had real
// rendering logic. Once /api/map has real data (or the sim/rosbridge_sim
// synthetic feed is used for testing), this renders it for real: occupied/
// free/unknown cells, a coverage overlay, the planned path, the drone's
// current position, and the current frontier/target -- see
// custom-gcs/CLAUDE.md "never invent" for why nothing here is fabricated
// beyond what the backend actually reports.
//
// This is the REAL-mission map, sourced from /api/map (the real /map
// topic) -- for the separate simulation map, see SimulationPanel.tsx,
// which renders via the same renderOccupancyMapCanvas() but from
// /api/simulation/map. The two never share data.
// fill: the map sits beside the Gazebo view (App's map/sim row) -- the
// canvas scales to fill a square box (no stretching, letterboxed); without
// it the panel spans the row and the canvas keeps its own pixel size.
export default function MapPanel({ telemetry, fill = false }: { telemetry: TelemetryResponse | null; fill?: boolean }) {
  const [map, setMap] = useState<MapResponse | null>(null);
  const [coverage, setCoverage] = useState<CoverageResponse | null>(null);
  const [path, setPath] = useState<PathResponse | null>(null);
  const [frontiers, setFrontiers] = useState<FrontiersResponse | null>(null);
  const [error, setError] = useState<string | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  // Flown path (display only): every fresh SLAM position, reset on a new
  // mission START (new command nonce), kept across page reloads and filled
  // in from the backend's track on load.
  const [trail, setTrail] = useState<StoredTrail>(() => loadTrail());
  const [showTrail, setShowTrail] = useState(true);

  // Opened mid-flight: the backend kept every position of this run, so the
  // WHOLE flown path shows, not just what this page saw. Live positions
  // from /api/map keep appending after it. No track (older backend,
  // rosbridge telemetry): the locally saved trail stays.
  useEffect(() => {
    let mounted = true;
    getTrack().then(
      (t) => {
        if (mounted) setTrail((local) => trailFromTrack(t, local) ?? local);
      },
      () => {},
    );
    return () => {
      mounted = false;
    };
  }, []);

  useEffect(() => {
    let mounted = true;

    async function poll() {
      // Radio status only tells the trail when a new mission started; its
      // failure (no radio, older backend) must not hide the map.
      const radio = getRadioStatus().then(missionRunKey, () => null);
      try {
        const [m, c, p, f] = await Promise.all([getMap(), getCoverage(), getPath(), getFrontiers()]);
        const runKey = await radio;
        if (mounted) {
          setMap(m);
          setCoverage(c);
          setPath(p);
          setFrontiers(f);
          setError(null);
          setTrail((t) => {
            let next = t;
            if (runKey != null && runKey !== t.runKey) next = { runKey, points: [] };
            if (m.robot) {
              const points = appendTrail(next.points, m.robot);
              if (points !== next.points) next = { ...next, points };
            }
            return next;
          });
        }
      } catch (e) {
        if (mounted) setError(e instanceof Error ? e.message : String(e));
      }
    }

    poll();
    const id = setInterval(poll, POLL_INTERVAL_MS);
    return () => {
      mounted = false;
      clearInterval(id);
    };
  }, []);

  useEffect(() => saveTrail(trail), [trail]);

  const hasMap = map?.data != null && map.data.length > 0 && map.width != null && map.height != null;
  const arena = map?.arena ?? null;
  const counts = arena ? arenaCounts(arena) : null;
  const robotCell = arena && map?.robot ? cellOf(arena, map.robot.x, map.robot.y) : null;

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !hasMap || !map) return;

    renderOccupancyMapCanvas(canvas, {
      map,
      coverage,
      path,
      // Map origin is always (0,0) here: /api/map doesn't carry the
      // origin separately (see MapResponse) -- it's derived from the
      // telemetry mapping block when available, defaulting to (0,0).
      // Radio SLAM map: its own origin and the SLAM pose; otherwise the
      // telemetry mapping block / FCU pose as before.
      originX: map.origin_x ?? telemetry?.mapping?.origin_x ?? 0,
      originY: map.origin_y ?? telemetry?.mapping?.origin_y ?? 0,
      dronePosition: map.robot ?? telemetry?.pose?.position ?? null,
      droneYawDeg: map.robot?.yaw_deg ?? null,
      cellPx: Math.max(3, Math.min(8, Math.floor(720 / Math.max(map.width ?? 1, map.height ?? 1)))),
      target: telemetry?.autonomy?.target ?? telemetry?.navigation?.target ?? null,
      frontiers: frontiers?.points ?? null,
      arena: map.arena ?? null,
      trail: showTrail ? trail.points : null,
    });
    if (fill) {
      // the renderer sizes the canvas in px; beside the sim it fills its
      // square instead (object-contain keeps the map's aspect)
      canvas.style.width = "100%";
      canvas.style.height = "100%";
    }
  }, [map, coverage, path, frontiers, telemetry, hasMap, trail, showTrail, fill]);

  const btn = (active: boolean) =>
    `px-2 py-0.5 rounded border ${active ? "border-accent text-text" : "border-border text-dim hover:text-text"}`;

  return (
    <Panel title="Map" className={fill ? "flex flex-col min-w-0" : "col-span-full"}>
      {error && <div className="text-bad text-xs mb-2">map fetch failed: {error}</div>}
      {hasMap ? (
        <div>
          <div className="text-xs text-dim mb-2">
            {map!.width} × {map!.height} cells, resolution {map!.resolution} m/cell
            {map!.age_s != null && ` — updated ${map!.age_s} s ago`}
            {map!.robot && ` — position ${map!.robot.x.toFixed(2)}, ${map!.robot.y.toFixed(2)} m, heading ${Math.round(map!.robot.yaw_deg)}°`}
            {telemetry?.mapping?.explored_pct != null && ` — ${telemetry.mapping.explored_pct}% searched`}
          </div>
          <div className="text-xs text-dim mb-2" data-testid="arena-grid-summary">
            {arena && counts ? (
              <>
                1 m grid: {arena.cols} × {arena.rows} cells — {counts.walls} walls, {counts.open} open,{" "}
                {counts.unknown} unknown
                {robotCell && ` — drone in cell (${robotCell[0]}, ${robotCell[1]})`}
                {` — cell (0, 0) = take-off, rotated ${arena.theta_deg.toFixed(1)}° (map turned to square it)`}
                {arena.age_s != null && arena.age_s > 10 && ` — grid ${arena.age_s} s old`}
              </>
            ) : (
              "1 m grid: not aligned yet — the Jetson needs a few walls in the map first"
            )}
          </div>
          <div className="flex items-center justify-between mb-2 text-xs" data-testid="trail-controls">
            <span className="text-dim">
              <span className="inline-block w-3 h-0.5 align-middle mr-1" style={{ background: "#f778ba" }} />
              flown path: {trail.points.length} point{trail.points.length === 1 ? "" : "s"}
              {trail.points.length > 0 && " (ring = start)"}
            </span>
            <span className="flex gap-1.5">
              <button
                type="button"
                className={btn(showTrail)}
                onClick={() => setShowTrail((v) => !v)}
                title="Show or hide where the drone has flown (display only)"
              >
                {showTrail ? "Hide trail" : "Show trail"}
              </button>
              <button
                type="button"
                className={btn(false)}
                onClick={() => setTrail((t) => ({ ...t, points: [] }))}
                title="Forget the flown path drawn so far on this page (display only, nothing is sent; a reload shows the whole flight again, a new START clears it)"
              >
                Clear trail
              </button>
            </span>
          </div>
          {fill ? (
            <div className="w-full aspect-square border border-border rounded bg-[#0d1217] overflow-hidden" data-testid="map-square">
              <canvas ref={canvasRef} data-testid="map-canvas" className="block w-full h-full object-contain" />
            </div>
          ) : (
            <div className="overflow-auto border border-border rounded">
              <canvas ref={canvasRef} data-testid="map-canvas" />
            </div>
          )}
        </div>
      ) : (
        <div className="text-dim text-xs">
          No map data yet — start_jetson.sh runs the map by default (LiDAR + Cartographer SLAM;
          not with --no-map / --no-lidar). It arrives over the radio and grows as the LiDAR moves.
          See the Components panel for what is connected.
        </div>
      )}
    </Panel>
  );
}
