import { afterEach, describe, expect, it, vi } from "vitest";
import { cornerToMap } from "./arenaGrid";
import { COLOR_GRID_WALL, COLOR_OCCUPIED, MAP_OCCUPIED_MIN, renderOccupancyMapCanvas, rotatedBounds } from "./mapRender";
import type { ArenaGrid, MapResponse } from "./types";

describe("rotatedBounds", () => {
  it("is the drawing itself when not turned", () => {
    expect(rotatedBounds(300, 200, 0)).toEqual({ width: 300, height: 200 });
  });

  it("swaps width and height at 90 degrees", () => {
    expect(rotatedBounds(300, 200, Math.PI / 2)).toEqual({ width: 200, height: 300 });
  });

  it("grows a little for a few degrees, enough to hold every corner", () => {
    const t = (3 * Math.PI) / 180;
    const b = rotatedBounds(400, 600, t);
    expect(b.width).toBe(Math.ceil(400 * Math.cos(t) + 600 * Math.sin(t)));
    expect(b.height).toBe(Math.ceil(400 * Math.sin(t) + 600 * Math.cos(t)));
    expect(rotatedBounds(400, 600, -t)).toEqual(b);
  });
});

// jsdom has no 2D canvas: a fake context that keeps the current transform
// (scale/translate/rotate, as a canvas does) and records every fill and
// stroked line in SCREEN pixels, so tests check what the operator sees.
type Pt = [number, number];
function fakeCanvas() {
  let m = [1, 0, 0, 1, 0, 0]; // a b c d e f
  const apply = (x: number, y: number): Pt => [m[0] * x + m[2] * y + m[4], m[1] * x + m[3] * y + m[5]];
  const mul = (n: number[]) => {
    const [a, b, c, d, e, f] = m;
    m = [
      a * n[0] + c * n[1],
      b * n[0] + d * n[1],
      a * n[2] + c * n[3],
      b * n[2] + d * n[3],
      a * n[4] + c * n[5] + e,
      b * n[4] + d * n[5] + f,
    ];
  };
  const fills: { style: string; corners: Pt[] }[] = [];
  const lines: { style: string; from: Pt; to: Pt }[] = [];
  let pathPts: Pt[] = [];
  const ctx = {
    fillStyle: "",
    strokeStyle: "",
    lineWidth: 1,
    scale: (x: number, y: number) => mul([x, 0, 0, y, 0, 0]),
    translate: (x: number, y: number) => mul([1, 0, 0, 1, x, y]),
    rotate: (a: number) => mul([Math.cos(a), Math.sin(a), -Math.sin(a), Math.cos(a), 0, 0]),
    fillRect(x: number, y: number, w: number, h: number) {
      fills.push({ style: this.fillStyle, corners: [apply(x, y), apply(x + w, y), apply(x + w, y + h), apply(x, y + h)] });
    },
    beginPath: () => {
      pathPts = [];
    },
    moveTo: (x: number, y: number) => {
      pathPts.push(apply(x, y));
    },
    lineTo: (x: number, y: number) => {
      pathPts.push(apply(x, y));
    },
    closePath: () => {},
    fill: () => {},
    arc: () => {},
    setLineDash: () => {},
    stroke() {
      if (pathPts.length === 2) lines.push({ style: this.strokeStyle, from: pathPts[0], to: pathPts[1] });
    },
  };
  const canvas = document.createElement("canvas");
  vi.spyOn(canvas, "getContext").mockReturnValue(ctx as unknown as CanvasRenderingContext2D);
  return { canvas, fills, lines };
}

afterEach(() => {
  vi.restoreAllMocks();
});

// 6 m x 6 m fine map (0.1 m cells) of free floor, origin (0, 0).
function floor(n = 60): MapResponse {
  return { resolution: 0.1, width: n, height: n, data: new Array(n * n).fill(0), origin_x: 0, origin_y: 0 };
}

// 4 x 4 cell 1 m grid with every edge a wall, turned by theta_deg in the map frame.
function arenaAt(theta_deg: number): ArenaGrid {
  const walls = (r: number, c: number) => Array.from({ length: r }, () => new Array(c).fill(2));
  return {
    theta_deg,
    offset_u: 0.5,
    offset_v: 0.5,
    entry_u: 1,
    entry_v: 1,
    col0: 0,
    row0: 0,
    cols: 4,
    rows: 4,
    v_edges: walls(4, 5),
    h_edges: walls(5, 4),
  };
}

const span = (l: { from: Pt; to: Pt }) => {
  const dx = Math.abs(l.to[0] - l.from[0]);
  const dy = Math.abs(l.to[1] - l.from[1]);
  return { short: Math.min(dx, dy), long: Math.max(dx, dy) };
};

describe("renderOccupancyMapCanvas", () => {
  it("draws a thin one-hit wall (55) from a fine /map as a wall, not floor", () => {
    const map = floor();
    for (let r = 0; r < 60; r++) map.data![r * 60 + 30] = MAP_OCCUPIED_MIN; // 1 cell (0.1 m) thick
    const { canvas, fills } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, { map, cellPx: 4 });
    const walls = fills.filter((f) => f.style === COLOR_OCCUPIED);
    expect(walls).toHaveLength(60);
    // drawn after every floor cell, so no neighbour paints over them
    const firstWall = fills.findIndex((f) => f.style === COLOR_OCCUPIED);
    expect(fills.slice(firstWall).every((f) => f.style === COLOR_OCCUPIED)).toBe(true);
  });

  it("does not turn the drawing without an arena grid, or when asked not to", () => {
    const a = fakeCanvas();
    renderOccupancyMapCanvas(a.canvas, { map: floor(), cellPx: 4 });
    expect(a.canvas.style.width).toBe("240px");
    const [p0, p1] = a.fills[0].corners;
    expect(p1[1]).toBe(p0[1]); // cell edges stay square to the screen
    expect(p1[0] - p0[0]).toBe(4);

    const b = fakeCanvas();
    renderOccupancyMapCanvas(b.canvas, { map: floor(), cellPx: 4, arena: arenaAt(12), squareToGrid: false });
    expect(b.canvas.style.width).toBe("240px");
    const wall = b.lines.find((l) => l.style === COLOR_GRID_WALL)!;
    expect(span(wall).short).toBeGreaterThan(1); // still tilted with the map
  });

  it.each([12, -7, 33])("squares a %s deg arena grid to the screen and keeps it on the map", (deg) => {
    const arena = arenaAt(deg);
    const map = floor();
    // a map wall cell right under one grid corner: after the turn the grid
    // must still sit on the map's walls, not just be square
    const [cx, cy] = cornerToMap(arena, 1, 1);
    map.data![Math.floor(cy / 0.1) * 60 + Math.floor(cx / 0.1)] = 100;
    const { canvas, fills, lines } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, { map, cellPx: 4, arena });

    const grid = lines.filter((l) => l.style === COLOR_GRID_WALL);
    expect(grid).toHaveLength(40);
    for (const l of grid) {
      expect(span(l).short).toBeLessThan(1e-6); // horizontal or vertical on screen
      expect(span(l).long).toBeCloseTo(40, 6); // 1 m = 10 cells x 4 px
    }

    // the whole turned map fits the (larger) canvas
    const w = parseFloat(canvas.style.width);
    const h = parseFloat(canvas.style.height);
    expect(w).toBeGreaterThan(240);
    const pts = fills.flatMap((f) => f.corners);
    expect(Math.min(...pts.map((p) => p[0]))).toBeGreaterThan(-1);
    expect(Math.max(...pts.map((p) => p[0]))).toBeLessThan(w + 1);
    expect(Math.min(...pts.map((p) => p[1]))).toBeGreaterThan(-1);
    expect(Math.max(...pts.map((p) => p[1]))).toBeLessThan(h + 1);

    // the map's wall cell holds that grid corner on screen
    const cell = fills.find((f) => f.style === COLOR_OCCUPIED)!;
    const xs = cell.corners.map((p) => p[0]);
    const ys = cell.corners.map((p) => p[1]);
    const inside = ([x, y]: Pt) =>
      x >= Math.min(...xs) - 1e-6 && x <= Math.max(...xs) + 1e-6 && y >= Math.min(...ys) - 1e-6 && y <= Math.max(...ys) + 1e-6;
    expect(grid.flatMap((l) => [l.from, l.to]).some(inside)).toBe(true);
  });
});
