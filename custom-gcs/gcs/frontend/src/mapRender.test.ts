import { afterEach, describe, expect, it, vi } from "vitest";
import { cornerToMap } from "./arenaGrid";
import {
  COLOR_DRONE,
  COLOR_GRID_WALL,
  COLOR_OCCUPIED,
  COLOR_PATH,
  COLOR_TRAIL,
  COLOR_TRAIL_START,
  COLOR_UNKNOWN,
  MAP_OCCUPIED_MIN,
  renderOccupancyMapCanvas,
} from "./mapRender";
import type { ArenaGrid, MapResponse } from "./types";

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
  const strokes: { style: string; pts: Pt[] }[] = [];
  const arcs: { fill: string; stroke: string; center: Pt }[] = [];
  let pathPts: Pt[] = [];
  let arcCenter: Pt | null = null;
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
      arcCenter = null;
    },
    moveTo: (x: number, y: number) => {
      pathPts.push(apply(x, y));
    },
    lineTo: (x: number, y: number) => {
      pathPts.push(apply(x, y));
    },
    closePath: () => {},
    fill() {
      if (arcCenter) arcs.push({ fill: this.fillStyle, stroke: "", center: arcCenter });
    },
    arc: (x: number, y: number) => {
      arcCenter = apply(x, y);
    },
    setLineDash: () => {},
    stroke() {
      if (arcCenter) arcs.push({ fill: "", stroke: this.strokeStyle, center: arcCenter });
      if (pathPts.length === 2) lines.push({ style: this.strokeStyle, from: pathPts[0], to: pathPts[1] });
      if (pathPts.length >= 2) strokes.push({ style: this.strokeStyle, pts: [...pathPts] });
    },
  };
  const canvas = document.createElement("canvas");
  vi.spyOn(canvas, "getContext").mockReturnValue(ctx as unknown as CanvasRenderingContext2D);
  return { canvas, fills, lines, strokes, arcs };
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

  it.each([12, -7, -20.7, 33])("squares a %s deg arena grid to the screen and draws the map axis-aligned", (deg) => {
    const arena = arenaAt(deg);
    const map = floor();
    const { canvas, fills, lines } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, { map, cellPx: 4, arena });

    const grid = lines.filter((l) => l.style === COLOR_GRID_WALL);
    expect(grid).toHaveLength(40);
    for (const l of grid) {
      expect(span(l).short).toBeLessThan(1e-6); // horizontal or vertical on screen
      expect(span(l).long).toBeCloseTo(40, 6); // 1 m = 10 cells x 4 px
    }

    // no tilted canvas: every map fill is a screen-aligned rectangle, and
    // nothing paints unknown space
    expect(fills.length).toBeGreaterThan(0);
    for (const f of fills) {
      const [p0, p1, p2, p3] = f.corners;
      expect(p0[1]).toBe(p1[1]);
      expect(p1[0]).toBe(p2[0]);
      expect(p2[1]).toBe(p3[1]);
    }
    expect(fills.some((f) => f.style === COLOR_UNKNOWN)).toBe(false);

    // everything fits the canvas
    const w = parseFloat(canvas.style.width);
    const h = parseFloat(canvas.style.height);
    const pts = [...fills.flatMap((f) => f.corners), ...grid.flatMap((l) => [l.from, l.to])];
    expect(Math.min(...pts.map((p) => p[0]))).toBeGreaterThan(-1);
    expect(Math.max(...pts.map((p) => p[0]))).toBeLessThan(w + 1);
    expect(Math.min(...pts.map((p) => p[1]))).toBeGreaterThan(-1);
    expect(Math.max(...pts.map((p) => p[1]))).toBeLessThan(h + 1);
  });

  // 15 m x 15 m radio map (0.25 m cells) of free floor, origin (-5, -5), with
  // a straight arena wall along the grid line v = offset_v + 1 + 3 (row 3's
  // south edge), u from 2 to 9 m -- a diagonal staircase of map cells.
  function staircaseWall(deg: number): { map: MapResponse; arena: ArenaGrid } {
    const arena = arenaAt(deg);
    const t = (deg * Math.PI) / 180;
    const n = 60;
    const map: MapResponse = { resolution: 0.25, width: n, height: n, data: new Array(n * n).fill(0), origin_x: -5, origin_y: -5 };
    const lineV = arena.offset_v + arena.entry_v + 3;
    for (let r = 0; r < n; r++) {
      for (let c = 0; c < n; c++) {
        const x = -5 + (c + 0.5) * 0.25;
        const y = -5 + (r + 0.5) * 0.25;
        const u = x * Math.cos(t) + y * Math.sin(t);
        const v = -x * Math.sin(t) + y * Math.cos(t);
        // the cells Cartographer marks: those within ~half a cell of the wall
        if (u > 2 && u < 9 && Math.abs(v - lineV) < 0.17) map.data![r * n + c] = 100;
      }
    }
    return { map, arena };
  }

  it.each([-20.7, 12, 33])("draws a staircase wall of a %s deg map as one straight band on its grid line", (deg) => {
    const { map, arena } = staircaseWall(deg);
    const { canvas, fills, lines } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, { map, cellPx: 4, arena, originX: -5, originY: -5 });
    const walls = fills.filter((f) => f.style === COLOR_OCCUPIED);
    expect(walls.length).toBeGreaterThan(0);
    const ys = walls.flatMap((f) => f.corners.map((p) => p[1]));
    // one band: at most 0.25 m (two 0.125 m raster rows = 4 px) thick
    expect(Math.max(...ys) - Math.min(...ys)).toBeLessThanOrEqual(4 + 1e-6);
    // ...on the arena grid line the map wall lies along (the same 1 m grid
    // the orange edges are drawn on)
    const rowLines = [
      ...new Set(lines.filter((l) => l.style === COLOR_GRID_WALL && Math.abs(l.from[1] - l.to[1]) < 1e-6).map((l) => Math.round(l.from[1] * 1e6) / 1e6)),
    ].sort((p, q) => q - p); // bottom (row 0's south edge) first
    expect(rowLines).toHaveLength(5);
    const gridY = rowLines[3];
    const mid = (Math.max(...ys) + Math.min(...ys)) / 2;
    expect(Math.abs(mid - gridY)).toBeLessThanOrEqual(2.5); // within ~1 raster cell (0.125 m = 2 px at 16 px/m)
    // and as long as the wall (7 m = 112 px at 16 px/m), give or take a map cell (4 px)
    const xs = walls.flatMap((f) => f.corners.map((p) => p[0]));
    expect(Math.max(...xs) - Math.min(...xs)).toBeGreaterThanOrEqual(112 - 8);
    expect(Math.max(...xs) - Math.min(...xs)).toBeLessThanOrEqual(112 + 8);
  });

  it("only sizes the canvas to what is known, not the whole turned map", () => {
    const arena = arenaAt(-20.7);
    const n = 100; // 25 m map, all unknown but the take-off area
    const map: MapResponse = { resolution: 0.25, width: n, height: n, data: new Array(n * n).fill(-1), origin_x: -12.5, origin_y: -12.5 };
    for (let r = 46; r < 58; r++) for (let c = 46; c < 58; c++) map.data![r * n + c] = 0;
    const { canvas } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, { map, cellPx: 4, arena, originX: -12.5, originY: -12.5 });
    // 4 x 4 m grid + 3 m floor patch + padding, at 16 px/m -- not 25+ m
    expect(parseFloat(canvas.style.width)).toBeLessThan(10 * 16);
    expect(parseFloat(canvas.style.height)).toBeLessThan(10 * 16);
  });
});

describe("flown-path trail", () => {
  const near = (a: Pt, b: Pt) => Math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-6;

  it.each([0, 12, -7, -20.7, 33, 45])("draws the trail in the drone marker's frame (arena %s deg), ending on the marker", (deg) => {
    const map = floor();
    const trail = [
      { x: 1, y: 1 },
      { x: 2, y: 1.5 },
      { x: 3, y: 3 },
    ];
    const { canvas, strokes, arcs } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, {
      map,
      cellPx: 4,
      arena: deg === 0 ? null : arenaAt(deg),
      trail,
      dronePosition: { x: 3, y: 3 },
    });
    const line = strokes.find((s) => s.style === COLOR_TRAIL)!;
    expect(line.pts).toHaveLength(3);
    const marker = arcs.find((a) => a.fill === COLOR_DRONE)!;
    expect(near(line.pts[2], marker.center)).toBe(true); // newest point under the drone dot
    const start = arcs.find((a) => a.stroke === COLOR_TRAIL_START)!;
    expect(near(start.center, line.pts[0])).toBe(true); // ring on the start point
    // 1 m east of start = 10 cells x 4 px away on screen, whatever the turn
    const d = Math.hypot(line.pts[1][0] - line.pts[0][0], line.pts[1][1] - line.pts[0][1]);
    expect(d).toBeCloseTo(Math.hypot(1, 0.5) * 40, 6);
  });

  it.each([12, -7, -20.7, 33, 45])("keeps drone, planned path, trail and grid on the same spot (arena %s deg)", (deg) => {
    const arena = arenaAt(deg);
    const map = floor();
    const centre = cornerToMap(arena, 2.5, 1.5); // middle of grid cell (2, 1)
    const corner = cornerToMap(arena, 3, 3); // a grid line crossing
    const { canvas, strokes, arcs, lines } = fakeCanvas();
    renderOccupancyMapCanvas(canvas, {
      map,
      cellPx: 4,
      arena,
      dronePosition: { x: centre[0], y: centre[1] },
      trail: [{ x: corner[0], y: corner[1] }, { x: centre[0], y: centre[1] }],
      path: { points: [{ x: centre[0], y: centre[1] }, { x: corner[0], y: corner[1] }] } as never,
    });
    // grid line positions on screen (square to it): x of vertical, y of horizontal lines
    const grid = lines.filter((l) => l.style === COLOR_GRID_WALL);
    const xs = [...new Set(grid.filter((l) => Math.abs(l.from[0] - l.to[0]) < 1e-6).map((l) => Math.round(l.from[0] * 1e6) / 1e6))].sort((a, b) => a - b);
    const ys = [...new Set(grid.filter((l) => Math.abs(l.from[1] - l.to[1]) < 1e-6).map((l) => Math.round(l.from[1] * 1e6) / 1e6))].sort((a, b) => b - a);
    expect(xs).toHaveLength(5);
    expect(ys).toHaveLength(5);
    const cellPx = xs[1] - xs[0];
    const marker = arcs.find((a) => a.fill === COLOR_DRONE)!;
    expect(marker.center[0]).toBeCloseTo(xs[2] + cellPx / 2, 6);
    expect(marker.center[1]).toBeCloseTo(ys[1] - cellPx / 2, 6);
    const trail = strokes.find((st) => st.style === COLOR_TRAIL)!;
    // (the dashed drone-cell outline shares the path colour: 4+ points)
    const path = strokes.find((st) => st.style === COLOR_PATH && st.pts.length === 2)!;
    for (const pt of [trail.pts[0], path.pts[1]]) {
      expect(pt[0]).toBeCloseTo(xs[3], 6);
      expect(pt[1]).toBeCloseTo(ys[3], 6);
    }
    expect(near(trail.pts[1], marker.center)).toBe(true);
    expect(near(path.pts[0], marker.center)).toBe(true);
  });

  it("is drawn before (under) the drone marker", () => {
    const order: string[] = [];
    const { canvas, strokes, arcs } = fakeCanvas();
    const ctx = canvas.getContext("2d") as unknown as { stroke: () => void; fill: () => void };
    const stroke = ctx.stroke.bind(ctx);
    const fill = ctx.fill.bind(ctx);
    ctx.stroke = () => {
      stroke();
      if (strokes.length && strokes[strokes.length - 1].style === COLOR_TRAIL && !order.includes("trail")) order.push("trail");
    };
    ctx.fill = () => {
      fill();
      if (arcs.length && arcs[arcs.length - 1].fill === COLOR_DRONE && !order.includes("drone")) order.push("drone");
    };
    renderOccupancyMapCanvas(canvas, {
      map: floor(),
      cellPx: 4,
      trail: [
        { x: 1, y: 1 },
        { x: 2, y: 2 },
      ],
      dronePosition: { x: 2, y: 2 },
    });
    expect(order).toEqual(["trail", "drone"]);
  });

  it("draws nothing for an empty or hidden trail", () => {
    for (const trail of [[], null, undefined]) {
      const { canvas, strokes, arcs } = fakeCanvas();
      renderOccupancyMapCanvas(canvas, { map: floor(), cellPx: 4, trail });
      expect(strokes.some((s) => s.style === COLOR_TRAIL)).toBe(false);
      expect(arcs.some((a) => a.stroke === COLOR_TRAIL_START)).toBe(false);
    }
  });
});
