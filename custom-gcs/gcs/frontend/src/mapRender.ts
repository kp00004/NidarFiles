// Shared occupancy-grid canvas renderer -- extracted from MapPanel.tsx so
// SimulationPanel.tsx can render the SAME kind of map (occupancy +
// coverage overlay + planned path + drone position + target) without
// duplicating the drawing logic. Two callers, one renderer -- the
// simulation is a consumer of the same visualization, not a second
// implementation of it.
import { CELL_FREE, CELL_WALL, alignMap, fromArena, toArena, type AlignedRaster } from "./alignedRaster";
import { EDGE_OPEN, EDGE_WALL, arenaSegments, cellOf, cornerToMap } from "./arenaGrid";
import type { ArenaGrid, CoverageResponse, FrontierPointResponse, MapResponse, PathResponse } from "./types";

// Palette matches tailwind.config.js's dark operator-panel colors --
// canvas fills can't reference Tailwind classes, so the same hex values
// are duplicated here deliberately (see tailwind.config.js comment: the
// visual language should stay one system).
export const COLOR_UNKNOWN = "#26313d"; // border
export const COLOR_FREE = "#0b0f14"; // bg
export const COLOR_OCCUPIED = "#e6edf3"; // text
export const COLOR_SEARCHED = "rgba(46, 160, 67, 0.35)"; // ok, translucent
export const COLOR_PATH = "#388bfd"; // accent
export const COLOR_DRONE = "#388bfd"; // accent
export const COLOR_TARGET = "#d29922"; // warn
export const COLOR_FRONTIER = "#a371f7"; // purple, distinct from path/target/drone
// 1 m arena grid: walls must stand out from the raw SLAM cells (white)
export const COLOR_GRID_WALL = "#f0883e"; // orange
export const COLOR_GRID_OPEN = "#3fb950"; // ok green
export const COLOR_GRID_UNKNOWN = "rgba(139, 148, 158, 0.3)"; // dim, faint
export const COLOR_GRID_ENTRY = "rgba(56, 139, 253, 0.22)"; // accent, translucent
// Flown-path trail: pastel pink, distinct from the blue planned path/drone,
// the purple frontiers, the orange/green grid edges and the white walls.
export const COLOR_TRAIL = "rgba(247, 120, 186, 0.85)";
export const COLOR_TRAIL_START = "#f778ba";

// nav_msgs/OccupancyGrid cell semantics (standard for /map and
// /simulation/map; /coverage_grid and /simulation/coverage_grid reuse the
// same encoding with different meaning -- see
// CHECKPOINT/docs/gcs_telemetry_contract.md).
const UNKNOWN = -1;
// Map wall threshold = onboard-autonomy map_grid.py OCCUPIED_MIN (55: one
// Cartographer hit). The radio map arrives as 0/100/-1 so any threshold
// works there, but a fine /map (rosbridge) draws thin maze walls at 50-64
// for a long time -- the old 65 painted those as free floor.
export const MAP_OCCUPIED_MIN = 55;
// /coverage_grid marks searched cells 100; unchanged.
const COVERAGE_SEARCHED_MIN = 65;

export interface RenderMapOptions {
  map: MapResponse;
  coverage?: CoverageResponse | null;
  path?: PathResponse | null;
  dronePosition?: { x: number; y: number } | null;
  /** Heading in degrees, counter-clockwise from +x (map frame); draws an arrow. */
  droneYawDeg?: number | null;
  target?: [number, number] | null;
  frontiers?: FrontierPointResponse[] | null;
  originX?: number;
  originY?: number;
  cellPx?: number;
  /** The 1 m arena grid (radio ARENA_GRID); drawn over the SLAM cells. */
  arena?: ArenaGrid | null;
  /** Draw in the arena grid's frame, so the 1 m grid and the maze walls sit
   * square to the screen: the map is resampled onto an arena-aligned raster
   * (alignedRaster.ts), only known cells are drawn (unknown = the panel's
   * background), and every overlay goes through the same map->screen
   * transform (default: on whenever an arena grid is known). */
  squareToGrid?: boolean;
  /** Where the drone has flown (map frame, oldest first): a line under the
   * planned path and the drone marker, with a ring on its first point. */
  trail?: { x: number; y: number }[] | null;
}

type Pt = [number, number];

/** How map-frame metres land on the canvas (CSS px), shared by the cells and
 * every overlay so trail, marker, path, grid and entry always line up. */
export interface MapView {
  width: number;
  height: number;
  toScreen(x: number, y: number): Pt;
}

/** North-up view of the raw map cells (no arena grid, or squaring off). */
export function rawView(map: MapResponse, originX: number, originY: number, cellPx: number): MapView {
  const width = map.width! * cellPx;
  const height = map.height! * cellPx;
  const ppm = cellPx / map.resolution!;
  return { width, height, toScreen: (x, y) => [(x - originX) * ppm, height - (y - originY) * ppm] };
}

const VIEW_PAD_M = 0.5;

/** Arena-aligned view: u to the right, v up, sized to what there is to show
 * (known map cells, the 1 m grid, the drone, trail, path), not to the whole
 * turned map rectangle. */
export function alignedView(
  raster: AlignedRaster,
  ppm: number,
  arena: ArenaGrid,
  extra: ({ x: number; y: number } | null | undefined)[],
): MapView {
  let u0 = Infinity;
  let u1 = -Infinity;
  let v0 = Infinity;
  let v1 = -Infinity;
  const add = (u: number, v: number) => {
    u0 = Math.min(u0, u);
    u1 = Math.max(u1, u);
    v0 = Math.min(v0, v);
    v1 = Math.max(v1, v);
  };
  const { cols, rows, cells, res } = raster;
  for (let j = 0; j < rows; j++) {
    let first = -1;
    let last = -1;
    for (let i = 0; i < cols; i++) {
      if (cells[j * cols + i] === 0) continue;
      if (first < 0) first = i;
      last = i;
    }
    if (first < 0) continue;
    add(raster.u0 + first * res, raster.v0 + j * res);
    add(raster.u0 + (last + 1) * res, raster.v0 + (j + 1) * res);
  }
  const gu = arena.offset_u + arena.entry_u + arena.col0;
  const gv = arena.offset_v + arena.entry_v + arena.row0;
  add(gu, gv);
  add(gu + arena.cols, gv + arena.rows);
  for (const p of extra) {
    if (p && Number.isFinite(p.x) && Number.isFinite(p.y)) add(...toArena(raster.theta, p.x, p.y));
  }
  // snap to the raster's lines so its cells land on whole pixels where they can
  const snap = (a: number, o: number, up: boolean) => o + (up ? Math.ceil : Math.floor)((a - o) / res) * res;
  u0 = snap(u0 - VIEW_PAD_M, raster.u0, false);
  v0 = snap(v0 - VIEW_PAD_M, raster.v0, false);
  u1 = snap(u1 + VIEW_PAD_M, raster.u0, true);
  v1 = snap(v1 + VIEW_PAD_M, raster.v0, true);
  const width = Math.max(1, Math.round((u1 - u0) * ppm));
  const height = Math.max(1, Math.round((v1 - v0) * ppm));
  const theta = raster.theta;
  return {
    width,
    height,
    toScreen: (x, y) => {
      const [u, v] = toArena(theta, x, y);
      return [(u - u0) * ppm, (v1 - v) * ppm];
    },
  };
}

// one fillRect per horizontal run of equal cells, edges on whole pixels so
// neighbouring runs leave no seams
function drawRuns(
  ctx: CanvasRenderingContext2D,
  raster: AlignedRaster,
  view: MapView,
  ppm: number,
  pick: (p: number) => boolean,
  style: string,
): void {
  const { cols, rows, res } = raster;
  ctx.fillStyle = style;
  // screen position of the raster's south-west corner; u runs right, v up
  const [ox, oy] = view.toScreen(...rasterToMap(raster, 0, 0));
  const px = (i: number) => Math.round(ox + i * res * ppm);
  const py = (j: number) => Math.round(oy - j * res * ppm);
  for (let j = 0; j < rows; j++) {
    let i = 0;
    while (i < cols) {
      if (!pick(j * cols + i)) {
        i++;
        continue;
      }
      let k = i + 1;
      while (k < cols && pick(j * cols + k)) k++;
      const x0 = px(i);
      const x1 = px(k);
      const y0 = py(j + 1); // north edge (smaller screen y)
      const y1 = py(j);
      if (x1 > x0 && y1 > y0) ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
      i = k;
    }
  }
}

/** Map-frame point of raster position (i, j) (cell corners at integers). */
function rasterToMap(raster: AlignedRaster, i: number, j: number): Pt {
  return fromArena(raster.theta, raster.u0 + i * raster.res, raster.v0 + j * raster.res);
}

/** Draws one frame of the occupancy map (+ overlays) onto `canvas`. Sizes
 * the canvas to fit the grid at `cellPx` pixels/cell, DPR-aware. Callers
 * are responsible for polling fresh data and calling this again -- this
 * function has no state or timers of its own. */
export function renderOccupancyMapCanvas(canvas: HTMLCanvasElement, options: RenderMapOptions): void {
  const {
    map,
    coverage,
    path,
    dronePosition,
    droneYawDeg,
    target,
    frontiers,
    originX = 0,
    originY = 0,
    cellPx = 8,
    arena,
    squareToGrid = true,
    trail,
  } = options;
  if (map.data == null || map.width == null || map.height == null || map.resolution == null) {
    return;
  }

  const ppm = cellPx / map.resolution;
  const raster = arena && squareToGrid ? alignMap(map, originX, originY, arena) : null;
  const view =
    raster && arena
      ? alignedView(raster, ppm, arena, [
          dronePosition,
          ...(trail ?? []),
          ...(path?.points ?? []),
          target ? { x: target[0], y: target[1] } : null,
        ])
      : rawView(map, originX, originY, cellPx);
  const toScreen = view.toScreen;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = view.width * dpr;
  canvas.height = view.height * dpr;
  canvas.style.width = `${view.width}px`;
  canvas.style.height = `${view.height}px`;

  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.scale(dpr, dpr);

  if (raster) {
    // -- occupancy, arena-aligned: floor, then walls; unknown left empty --
    const cells = raster.cells;
    drawRuns(ctx, raster, view, ppm, (p) => cells[p] === CELL_FREE, COLOR_FREE);
    drawRuns(ctx, raster, view, ppm, (p) => cells[p] === CELL_WALL, COLOR_OCCUPIED);
    // -- coverage: searched cells, sampled at each known raster cell --
    if (coverage?.data != null && coverage.width != null && coverage.height != null) {
      const cov = coverage.data;
      const cw = coverage.width;
      const ch = coverage.height;
      const sx = cw / (map.width * map.resolution);
      const sy = ch / (map.height * map.resolution);
      const searched = new Uint8Array(cells.length);
      for (let j = 0; j < raster.rows; j++) {
        for (let i = 0; i < raster.cols; i++) {
          const p = j * raster.cols + i;
          if (cells[p] === 0) continue;
          const [x, y] = rasterToMap(raster, i + 0.5, j + 0.5);
          const col = Math.floor((x - originX) * sx);
          const row = Math.floor((y - originY) * sy);
          if (col >= 0 && row >= 0 && col < cw && row < ch && cov[row * cw + col] >= COVERAGE_SEARCHED_MIN) searched[p] = 1;
        }
      }
      drawRuns(ctx, raster, view, ppm, (p) => searched[p] === 1, COLOR_SEARCHED);
    }
  } else {
    // -- occupancy grid, north up --
    // Floor/unknown first, walls in a second pass, so a 1-cell wall is never
    // painted over by a neighbour.
    for (const walls of [false, true]) {
      for (let row = 0; row < map.height; row++) {
        for (let col = 0; col < map.width; col++) {
          const v = map.data[row * map.width + col];
          const wall = v !== UNKNOWN && v >= MAP_OCCUPIED_MIN;
          if (wall !== walls) continue;
          ctx.fillStyle = wall ? COLOR_OCCUPIED : v === UNKNOWN ? COLOR_UNKNOWN : COLOR_FREE;
          // Canvas Y grows downward; occupancy grid Y grows "up" (world
          // convention) -- flip the row so north is up on screen.
          ctx.fillRect(col * cellPx, (map.height - 1 - row) * cellPx, cellPx, cellPx);
        }
      }
    }
    // -- coverage overlay (searched cells only; leaves unsearched/unknown transparent) --
    if (coverage?.data != null && coverage.width != null && coverage.height != null) {
      const covCellPx = (map.width * cellPx) / coverage.width;
      const covCellPy = (map.height * cellPx) / coverage.height;
      for (let row = 0; row < coverage.height; row++) {
        for (let col = 0; col < coverage.width; col++) {
          const v = coverage.data[row * coverage.width + col];
          if (v >= COVERAGE_SEARCHED_MIN) {
            ctx.fillStyle = COLOR_SEARCHED;
            ctx.fillRect(col * covCellPx, (coverage.height - 1 - row) * covCellPy, covCellPx, covCellPy);
          }
        }
      }
    }
  }

  // -- 1 m arena grid: take-off cell, drone's cell, then every edge --
  if (arena) {
    const cellPath = (col: number, row: number) => {
      const corners = [
        cornerToMap(arena, col, row),
        cornerToMap(arena, col + 1, row),
        cornerToMap(arena, col + 1, row + 1),
        cornerToMap(arena, col, row + 1),
      ].map(([x, y]) => toScreen(x, y));
      ctx.beginPath();
      corners.forEach(([px, py], i) => (i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
      ctx.closePath();
    };
    cellPath(0, 0);
    ctx.fillStyle = COLOR_GRID_ENTRY;
    ctx.fill();
    if (dronePosition) {
      const [col, row] = cellOf(arena, dronePosition.x, dronePosition.y);
      cellPath(col, row);
      ctx.setLineDash([3, 3]);
      ctx.strokeStyle = COLOR_DRONE;
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.setLineDash([]);
    }
    // unknown first, walls last, so walls are never painted over
    const order = [0, EDGE_OPEN, EDGE_WALL];
    const segments = arenaSegments(arena).sort((a, b) => order.indexOf(a.state) - order.indexOf(b.state));
    for (const seg of segments) {
      const [x0, y0] = toScreen(...seg.from);
      const [x1, y1] = toScreen(...seg.to);
      ctx.strokeStyle =
        seg.state === EDGE_WALL ? COLOR_GRID_WALL : seg.state === EDGE_OPEN ? COLOR_GRID_OPEN : COLOR_GRID_UNKNOWN;
      ctx.lineWidth = seg.state === EDGE_WALL ? 3 : 1;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();
    }
  }

  // -- flown path (trail): same map->screen transform as the drone marker --
  if (trail && trail.length > 0) {
    const pts = trail.map((pt) => toScreen(pt.x, pt.y));
    if (pts.length > 1) {
      ctx.strokeStyle = COLOR_TRAIL;
      ctx.lineWidth = 2;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      pts.forEach(([px, py], i) => (i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
      ctx.stroke();
    }
    // start point: a small hollow ring
    ctx.strokeStyle = COLOR_TRAIL_START;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(pts[0][0], pts[0][1], 5, 0, Math.PI * 2);
    ctx.stroke();
  }

  // -- planned path --
  if (path?.points && path.points.length > 1) {
    ctx.strokeStyle = COLOR_PATH;
    ctx.lineWidth = 2;
    ctx.beginPath();
    path.points.forEach((pt, i) => {
      const [px, py] = toScreen(pt.x, pt.y);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // -- drone position --
  if (dronePosition) {
    const [dx, dy] = toScreen(dronePosition.x, dronePosition.y);
    ctx.fillStyle = COLOR_DRONE;
    ctx.beginPath();
    ctx.arc(dx, dy, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 1;
    ctx.stroke();
    if (droneYawDeg != null) {
      // heading: a point 1 m ahead in the map frame, through the same
      // transform, so the arrow turns with the view
      const a = (droneYawDeg * Math.PI) / 180;
      const [ax, ay] = toScreen(dronePosition.x + Math.cos(a), dronePosition.y + Math.sin(a));
      const d = Math.hypot(ax - dx, ay - dy) || 1;
      const len = 14;
      ctx.strokeStyle = COLOR_DRONE;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(dx, dy);
      ctx.lineTo(dx + (len * (ax - dx)) / d, dy + (len * (ay - dy)) / d);
      ctx.stroke();
    }
  }

  // -- current frontier/target --
  if (target) {
    const [tx, ty] = toScreen(target[0], target[1]);
    ctx.strokeStyle = COLOR_TARGET;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(tx, ty, 6, 0, Math.PI * 2);
    ctx.stroke();
  }

  // -- frontier candidates (exploration boundary points, /frontiers) --
  if (frontiers && frontiers.length > 0) {
    ctx.fillStyle = COLOR_FRONTIER;
    for (const f of frontiers) {
      const [fx, fy] = toScreen(f.x, f.y);
      ctx.beginPath();
      ctx.arc(fx, fy, 3, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}
