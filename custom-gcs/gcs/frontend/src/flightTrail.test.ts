import { afterEach, describe, expect, it } from "vitest";
import { appendTrail, loadTrail, missionRunKey, saveTrail, trailFromTrack, TRAIL_MIN_SPACING_M } from "./flightTrail";
import type { RadioStatusResponse, TrackResponse } from "./types";

afterEach(() => {
  window.localStorage.clear();
});

describe("appendTrail", () => {
  it("adds the first point and points further than the minimum spacing", () => {
    let t = appendTrail([], { x: 0, y: 0 });
    t = appendTrail(t, { x: 0.5, y: 0 });
    expect(t).toEqual([
      { x: 0, y: 0 },
      { x: 0.5, y: 0 },
    ]);
  });

  it("skips points closer than the spacing and returns the same array (hovering adds nothing)", () => {
    const t = appendTrail([], { x: 1, y: 1 });
    const same = appendTrail(t, { x: 1 + TRAIL_MIN_SPACING_M / 2, y: 1 });
    expect(same).toBe(t);
    expect(appendTrail(t, { x: 1, y: 1 })).toBe(t);
    expect(appendTrail(t, { x: 1, y: 1 + TRAIL_MIN_SPACING_M * 1.5 })).toHaveLength(2);
  });

  it("ignores non-finite positions", () => {
    const t = appendTrail([], { x: 0, y: 0 });
    expect(appendTrail(t, { x: NaN, y: 1 })).toBe(t);
    expect(appendTrail(t, { x: 1, y: Infinity })).toBe(t);
  });

  it("thins old points past the cap but keeps the start and the newest point", () => {
    let t: { x: number; y: number }[] = [];
    for (let i = 0; i <= 25; i++) t = appendTrail(t, { x: i, y: 0 }, 0.1, 10);
    expect(t.length).toBeLessThanOrEqual(10);
    expect(t[0]).toEqual({ x: 0, y: 0 });
    expect(t[t.length - 1]).toEqual({ x: 25, y: 0 });
    // still in flight order
    for (let i = 1; i < t.length; i++) expect(t[i].x).toBeGreaterThan(t[i - 1].x);
  });
});

const RADIO: RadioStatusResponse = {
  enabled: true,
  port: "socket://127.0.0.1:5800",
  baud: 115200,
  port_open: true,
  port_error: null,
  jetson_link_up: true,
  jetson_heartbeat_age_s: 0.5,
  jetson_mission_state: "exploring",
  jetson_mission: "main_mission_sim",
  last_command: null,
};

const cmd = (command: string, nonce: number, acked = true) => ({
  command,
  mission_code: 4,
  nonce,
  attempts: 1,
  acked,
  result: 0,
  reason: "OK",
  time: "2026-11-28T15:29:25",
});

describe("missionRunKey", () => {
  it("is the nonce of the last acknowledged START", () => {
    expect(missionRunKey({ ...RADIO, last_command: cmd("start", 42) })).toBe("start:42");
    expect(missionRunKey({ ...RADIO, last_command: cmd("start", 43) })).not.toBe("start:42");
  });

  it("is unknown (never resets) without a radio, a command, an ack, or after ABORT", () => {
    expect(missionRunKey(null)).toBeNull();
    expect(missionRunKey(RADIO)).toBeNull();
    expect(missionRunKey({ ...RADIO, last_command: cmd("start", 42, false) })).toBeNull();
    expect(missionRunKey({ ...RADIO, last_command: cmd("abort", 44) })).toBeNull();
  });

  it("an ACCEPTED map reset starts a new trail; a refused or unacked one does not", () => {
    expect(missionRunKey({ ...RADIO, last_command: cmd("reset_map", 45) })).toBe("reset_map:45");
    const refused = { ...cmd("reset_map", 46), result: 1, reason: "MISSION_BUSY" };
    expect(missionRunKey({ ...RADIO, last_command: refused })).toBeNull();
    const unacked = { ...cmd("reset_map", 47, false), result: null };
    expect(missionRunKey({ ...RADIO, last_command: unacked })).toBeNull();
  });
});

describe("loadTrail / saveTrail", () => {
  it("round-trips through localStorage so a reload keeps the trail", () => {
    saveTrail({ runKey: "start:1", points: [{ x: 1, y: 2 }] });
    expect(loadTrail()).toEqual({ runKey: "start:1", points: [{ x: 1, y: 2 }] });
  });

  it("starts empty when nothing (or junk) is stored", () => {
    expect(loadTrail()).toEqual({ runKey: null, points: [] });
    window.localStorage.setItem("nidar.gcs.flightTrail.v1", "{not json");
    expect(loadTrail()).toEqual({ runKey: null, points: [] });
  });
});

describe("trailFromTrack", () => {
  const track = (run_key: string | null, n: number, available = true): TrackResponse => ({
    available,
    run_key,
    points: Array.from({ length: n }, (_, i) => [i * 0.5, 0] as [number, number]),
    min_spacing_m: 0.1,
  });
  const local = (runKey: string | null, n: number) => ({
    runKey,
    points: Array.from({ length: n }, (_, i) => ({ x: i, y: 1 })),
  });

  it("takes the whole flight when the page opens mid-run", () => {
    const t = trailFromTrack(track("start:7", 40), local("start:7", 3))!;
    expect(t.runKey).toBe("start:7");
    expect(t.points).toHaveLength(40);
    expect(t.points[1]).toEqual({ x: 0.5, y: 0 });
  });

  it("takes a newer run's track over a stale local trail", () => {
    expect(trailFromTrack(track("start:8", 2), local("start:7", 50))?.runKey).toBe("start:8");
  });

  it("keeps the local trail without a backend track, after a backend restart, or when longer", () => {
    expect(trailFromTrack(track(null, 0, false), local("start:7", 5))).toBeNull();
    expect(trailFromTrack(null, local(null, 0))).toBeNull();
    expect(trailFromTrack(track(null, 3), local("start:7", 5))).toBeNull();
    expect(trailFromTrack(track("start:7", 3), local("start:7", 5))).toBeNull();
    expect(trailFromTrack(track(null, 3), local(null, 0))?.points).toHaveLength(3);
  });
});
