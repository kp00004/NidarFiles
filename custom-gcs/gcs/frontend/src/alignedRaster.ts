// The SLAM occupancy map resampled into the 1 m arena grid's frame, for the
// Map panel's square (untilted) view.
//
// Cartographer's map frame is turned against the arena (flow-odometry start
// heading), so a straight maze wall is a diagonal staircase of 0.25 m cells.
// Turning those cells on screen squares the grid but leaves tilted squares and
// jagged walls. Here every map cell is re-sampled onto an arena-aligned raster
// (half the map's cell size, its lines on the 1 m grid lines), and walls are
// found per arena axis: a run along u (or v) whose wall share, averaged over
// about one staircase period, is high. Such a wall comes out as a straight
// band on its true line instead of a staircase. Wall cells that belong to no
// axis-aligned wall (debris, odd angles) are kept as they are, so nothing the
// map shows is dropped. Display only: the drone plans on the real map.
import type { ArenaGrid, MapResponse } from "./types";

export const CELL_UNKNOWN = 0;
export const CELL_FREE = 1;
export const CELL_WALL = 2;

// same wall threshold as mapRender.ts MAP_OCCUPIED_MIN (one Cartographer hit)
const OCCUPIED_MIN = 55;
/** Averaging length along a wall: one staircase period (map cell / tan of
 * the turn, so the step pattern averages out), at least 3 map cells, at
 * most 1 m (so a 1 m doorway stays open). */
const ALONG_MIN_CELLS = 3;
const ALONG_MAX_M = 1.0;
/** Wall if the averaged wall share along an axis is at least this (a wall
 * band seen across the other axis averages only thickness / window, < this)... */
const AXIS_MIN = 0.5;
/** ...and, half a window away across it on at least one side, at most this
 * share of it: a wall band is narrow, while the smear of a wall running the
 * other way (or its staircase teeth) is just as strong beside the cell. */
const SIDE_RATIO = 0.6;
/** ...and at least this share of the strongest row (column) of that band
 * within half a window: the band's core, not its staircase teeth. */
const CORE_RATIO = 0.75;
/** An axis wall is at least this long (m): maze walls come in 1 m pieces,
 * the staircase teeth of a turned wall are a map cell or so. */
const MIN_WALL_M = 0.8;
/** Solid wall areas (thick walls, blocks): share at least this both ways. */
const SOLID_MIN = 0.7;
/** Raw wall cells further than this many map cells from any aligned wall are
 * kept as they are (objects that are not part of an axis-aligned wall); the
 * staircase teeth of a turned wall reach up to ~1.2 map cells off its line. */
const RAW_KEEP_GAP_CELLS = 1.5;
const MAX_CELLS = 600_000;

export interface AlignedRaster {
  /** arena rotation (rad, CCW, map frame): u = x cos + y sin, v = -x sin + y cos */
  theta: number;
  /** raster cell size (m) */
  res: number;
  /** arena-frame (u, v) of the raster's south-west corner */
  u0: number;
  v0: number;
  cols: number;
  rows: number;
  /** CELL_* per cell, row-major, row 0 = south (smallest v) */
  cells: Uint8Array;
}

export function toArena(theta: number, x: number, y: number): [number, number] {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [x * c + y * s, -x * s + y * c];
}

export function fromArena(theta: number, u: number, v: number): [number, number] {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [u * c - v * s, u * s + v * c];
}

/** Raster cell size for a map of `resolution` m/cell: half a map cell,
 * never finer than 5 cm unless the map itself is. */
export function rasterResolution(resolution: number): number {
  return Math.max(resolution / 2, Math.min(resolution, 0.05));
}

// box average of `src` along rows (dx = 1) or columns (dx = cols), window len
function boxAverage(src: Float32Array, cols: number, rows: number, alongRows: boolean, len: number): Float32Array {
  const out = new Float32Array(src.length);
  const a = Math.floor((len - 1) / 2);
  const b = len - 1 - a;
  const n = alongRows ? cols : rows;
  const lines = alongRows ? rows : cols;
  const step = alongRows ? 1 : cols;
  for (let line = 0; line < lines; line++) {
    const base = alongRows ? line * cols : line;
    let sum = 0;
    for (let k = 0; k <= Math.min(b, n - 1); k++) sum += src[base + k * step];
    for (let k = 0; k < n; k++) {
      out[base + k * step] = sum / len;
      const add = k + b + 1;
      const drop = k - a;
      if (add < n) sum += src[base + add * step];
      if (drop >= 0) sum -= src[base + drop * step];
    }
  }
  return out;
}

// only the runs of set cells along rows (alongRows) or columns at least
// `min` long
function keepRuns(mask: Uint8Array, cols: number, rows: number, alongRows: boolean, min: number): Uint8Array {
  const out = new Uint8Array(mask.length);
  const n = alongRows ? cols : rows;
  const lines = alongRows ? rows : cols;
  const step = alongRows ? 1 : cols;
  for (let line = 0; line < lines; line++) {
    const base = alongRows ? line * cols : line;
    let k = 0;
    while (k < n) {
      if (!mask[base + k * step]) {
        k++;
        continue;
      }
      let e = k + 1;
      while (e < n && mask[base + e * step]) e++;
      if (e - k >= min) for (let q = k; q < e; q++) out[base + q * step] = 1;
      k = e;
    }
  }
  return out;
}

// largest value within `r` cells along rows (alongRows) or columns
function maxAcross(src: Float32Array, cols: number, rows: number, alongRows: boolean, r: number): Float32Array {
  const out = new Float32Array(src.length);
  for (let j = 0; j < rows; j++) {
    for (let i = 0; i < cols; i++) {
      let m = 0;
      if (alongRows) for (let k = Math.max(0, i - r); k <= Math.min(cols - 1, i + r); k++) m = Math.max(m, src[j * cols + k]);
      else for (let k = Math.max(0, j - r); k <= Math.min(rows - 1, j + r); k++) m = Math.max(m, src[k * cols + i]);
      out[j * cols + i] = m;
    }
  }
  return out;
}

// any set cell within `r` cells along rows (alongRows) or columns
function dilate1(mask: Uint8Array, cols: number, rows: number, alongRows: boolean, r: number): Uint8Array {
  const out = new Uint8Array(mask.length);
  for (let j = 0; j < rows; j++) {
    for (let i = 0; i < cols; i++) {
      if (!mask[j * cols + i]) continue;
      if (alongRows) for (let k = Math.max(0, i - r); k <= Math.min(cols - 1, i + r); k++) out[j * cols + k] = 1;
      else for (let k = Math.max(0, j - r); k <= Math.min(rows - 1, j + r); k++) out[k * cols + i] = 1;
    }
  }
  return out;
}

// any set cell within `r` cells (Chebyshev) of each cell
function dilate(mask: Uint8Array, cols: number, rows: number, r: number): Uint8Array {
  return dilate1(dilate1(mask, cols, rows, true, r), cols, rows, false, r);
}

let cache: { key: unknown[]; raster: AlignedRaster } | null = null;

/** The map resampled into the arena frame (see the file comment). Cached:
 * the same map + grid alignment returns the same raster object. */
export function alignMap(map: MapResponse, originX: number, originY: number, arena: ArenaGrid): AlignedRaster | null {
  const { data, width, height, resolution } = map;
  if (data == null || width == null || height == null || resolution == null || width < 1 || height < 1) return null;
  const theta = (arena.theta_deg * Math.PI) / 180;
  const key = [data, width, height, resolution, originX, originY, theta, arena.offset_u, arena.offset_v];
  if (cache && cache.key.length === key.length && cache.key.every((k, i) => k === key[i])) return cache.raster;

  // bounds of the map rectangle in the arena frame, snapped to raster lines
  // that fall on the 1 m grid lines
  let res = rasterResolution(resolution);
  const corners = [
    [originX, originY],
    [originX + width * resolution, originY],
    [originX, originY + height * resolution],
    [originX + width * resolution, originY + height * resolution],
  ].map(([x, y]) => toArena(theta, x, y));
  const us = corners.map((p) => p[0]);
  const vs = corners.map((p) => p[1]);
  let u0 = 0;
  let v0 = 0;
  let cols = 0;
  let rows = 0;
  for (;;) {
    u0 = arena.offset_u + Math.floor((Math.min(...us) - arena.offset_u) / res) * res;
    v0 = arena.offset_v + Math.floor((Math.min(...vs) - arena.offset_v) / res) * res;
    cols = Math.ceil((Math.max(...us) - u0) / res - 1e-9);
    rows = Math.ceil((Math.max(...vs) - v0) / res - 1e-9);
    if (cols * rows <= MAX_CELLS) break;
    res *= 2;
  }

  // 2 x 2 point samples per raster cell: share of wall / known samples
  const n = cols * rows;
  const wall = new Float32Array(n);
  const known = new Float32Array(n);
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const inv = 1 / resolution;
  for (let j = 0; j < rows; j++) {
    for (let i = 0; i < cols; i++) {
      let w = 0;
      let k = 0;
      for (const fy of [0.25, 0.75]) {
        const v = v0 + (j + fy) * res;
        for (const fx of [0.25, 0.75]) {
          const u = u0 + (i + fx) * res;
          const col = Math.floor((u * c - v * s - originX) * inv);
          const row = Math.floor((u * s + v * c - originY) * inv);
          if (col < 0 || row < 0 || col >= width || row >= height) continue;
          const val = data[row * width + col];
          if (val < 0) continue;
          k++;
          if (val >= OCCUPIED_MIN) w++;
        }
      }
      wall[j * cols + i] = w / 4;
      known[j * cols + i] = k / 4;
    }
  }

  // walls along u: high wall share averaged along the row, with map wall
  // right there across it (not a smear of a wall running the other way);
  // the same along v; plus solid areas
  const folded = theta - (Math.PI / 2) * Math.round(theta / (Math.PI / 2)); // [-45, 45] deg
  const period = resolution / Math.max(Math.tan(Math.abs(folded)), 1e-3);
  const alongM = Math.min(ALONG_MAX_M, Math.max(ALONG_MIN_CELLS * resolution, period));
  const len = Math.max(3, Math.round(alongM / res));
  const alongU = boxAverage(wall, cols, rows, true, len);
  const alongV = boxAverage(wall, cols, rows, false, len);
  const gap = Math.ceil((RAW_KEEP_GAP_CELLS * resolution) / res);
  const raw = new Uint8Array(n);
  for (let p = 0; p < n; p++) raw[p] = wall[p] >= 0.5 ? 1 : 0;
  const rawAcrossU = dilate1(raw, cols, rows, false, gap); // map wall within `gap` rows
  const rawAcrossV = dilate1(raw, cols, rows, true, gap);
  const d = Math.ceil(len / 2);
  const coreU = maxAcross(alongU, cols, rows, false, d);
  const coreV = maxAcross(alongV, cols, rows, true, d);
  const at = (a: Float32Array, i: number, j: number) => (i < 0 || j < 0 || i >= cols || j >= rows ? 0 : a[j * cols + i]);
  const wallsU = new Uint8Array(n);
  const wallsV = new Uint8Array(n);
  const solid = new Uint8Array(n);
  for (let j = 0; j < rows; j++) {
    for (let i = 0; i < cols; i++) {
      const p = j * cols + i;
      const hu = alongU[p];
      const hv = alongV[p];
      if (hu >= AXIS_MIN && hu >= CORE_RATIO * coreU[p] && rawAcrossU[p] === 1) {
        if (Math.min(at(alongU, i, j - d), at(alongU, i, j + d)) <= SIDE_RATIO * hu) wallsU[p] = 1;
      }
      if (hv >= AXIS_MIN && hv >= CORE_RATIO * coreV[p] && rawAcrossV[p] === 1) {
        if (Math.min(at(alongV, i - d, j), at(alongV, i + d, j)) <= SIDE_RATIO * hv) wallsV[p] = 1;
      }
      if (hu >= SOLID_MIN && hv >= SOLID_MIN) solid[p] = 1;
    }
  }
  const minRun = Math.max(2, Math.round(MIN_WALL_M / res));
  const longU = keepRuns(wallsU, cols, rows, true, minRun);
  const longV = keepRuns(wallsV, cols, rows, false, minRun);
  const aligned = new Uint8Array(n);
  for (let p = 0; p < n; p++) aligned[p] = longU[p] | longV[p] | solid[p];
  const nearAligned = dilate(aligned, cols, rows, gap);

  const cells = new Uint8Array(n);
  for (let p = 0; p < n; p++) {
    if (aligned[p] || (wall[p] >= 0.75 && !nearAligned[p])) cells[p] = CELL_WALL;
    else if (known[p] >= 0.5) cells[p] = CELL_FREE;
  }
  const raster = { theta, res, u0, v0, cols, rows, cells };
  cache = { key, raster };
  return raster;
}
