import { describe, expect, it } from "vitest";
import { axisEnd, initLocal, levelOf, mmss, newestFirst, segmentBox, stepLocal } from "./timeline";
import type { FlightTestStatusResponse } from "./types";

const STATUS: FlightTestStatusResponse = {
  scenario: "main_mission_sim", state: "idle", target_altitude_m: 1, current_altitude_m: null,
  current_position: null, duration_s: null, elapsed_hover_s: null, armed: false,
  execution_mode: "real", detail: "waiting for START", flight_mode: "GUIDED",
};

describe("timeline helpers", () => {
  it("formats mm:ss", () => {
    expect(mmss(0)).toBe("00:00");
    expect(mmss(75.9)).toBe("01:15");
    expect(mmss(900)).toBe("15:00");
    expect(mmss(null)).toBe("--:--");
  });

  it("axis is the budget, stretched past it", () => {
    expect(axisEnd({ elapsed_s: 100, budget_s: 900 })).toBe(900);
    expect(axisEnd({ elapsed_s: 1000, budget_s: 900 })).toBe(1000);
  });

  it("places phase segments on the axis, the open one up to now", () => {
    expect(segmentBox({ phase: "explore", start_s: 90, end_s: 180 }, 500, 900)).toEqual({ left: 10, width: 10 });
    const open = segmentBox({ phase: "return", start_s: 450, end_s: null }, 540, 900);
    expect(open.left).toBe(50);
    expect(open.width).toBeCloseTo(10);
  });

  it("lists events newest first without touching the input", () => {
    const ev = [{ t_s: 1, level: "info", text: "a", count: 1, last_t_s: 1 }, { t_s: 2, level: "info", text: "b", count: 1, last_t_s: 2 }];
    expect(newestFirst(ev).map((e) => e.text)).toEqual(["b", "a"]);
    expect(ev[0].text).toBe("a");
  });

  it("colours detail lines like the backend", () => {
    expect(levelOf("time to turn back: 300 s -- returning to the entry")).toBe("turn");
    expect(levelOf("SLAM pose/map lost -- holding position")).toBe("failsafe");
    expect(levelOf("home through the arena grid is stuck -- the map's way home for a while")).toBe("warn");
    expect(levelOf("back at the entry (map complete) -- landing")).toBe("good");
    expect(levelOf("exploring: goal (1.0, 2.0), 3.0 m, 4 frontier(s)")).toBe("info");
  });
});

describe("stepLocal (backend without the timeline route)", () => {
  it("builds phases and events from status polls, merging goal lines", () => {
    let s = initLocal(0);
    s = stepLocal(s, STATUS, 1000);
    expect(s.timeline.events).toEqual([expect.objectContaining({ text: "Phase: Idle -- waiting for START" })]);
    s = stepLocal(s, { ...STATUS, state: "exploring", detail: "exploring: goal (1.0, 2.0), 3.0 m, 4 frontier(s)" }, 5000);
    s = stepLocal(s, { ...STATUS, state: "exploring", detail: "exploring: goal (2.0, 2.0), 1.0 m, 3 frontier(s)" }, 9000);
    s = stepLocal(s, { ...STATUS, state: "returning", detail: "map complete -- returning to the entry" }, 20000);
    const tl = s.timeline;
    expect(tl.phases.map((p) => p.phase)).toEqual(["explore", "return"]);
    expect(tl.phases[0]).toEqual({ phase: "explore", start_s: 5, end_s: 20 });
    const goal = tl.events.find((e) => e.text.startsWith("Exploring: goal"));
    expect(goal?.count).toBe(2);
    expect(goal?.text).toContain("(2.0, 2.0)");
    expect(tl.turned_back_at_s).toBe(20);
    expect(tl.turn_reason).toBe("map complete");
    expect(tl.phase).toBe("return");
    expect(tl.doing).toBe("map complete -- returning to the entry");
  });
});
