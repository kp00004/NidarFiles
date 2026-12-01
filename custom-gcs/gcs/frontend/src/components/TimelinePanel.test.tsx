import { act, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import * as api from "../api";
import TimelinePanel from "./TimelinePanel";
import { emptyTimeline } from "../timeline";
import type { TimelineResponse } from "../types";

afterEach(() => {
  vi.restoreAllMocks();
  vi.useRealTimers();
});

const RUN: TimelineResponse = {
  ...emptyTimeline(),
  available: true,
  run_key: "start:1",
  mission: "main_mission_sim",
  active: true,
  state: "exploring",
  phase: "explore",
  label: "Exploring the arena",
  doing: "Flying to goal (4.8, 14.1) -- 4.9 m away, 14 frontiers left",
  detail: "exploring: goal (4.8, 14.1), 4.9 m, 14 frontier(s)",
  elapsed_s: 462,
  mission_clock: true,
  budget_s: 900,
  turnback_at_s: 610,
  explore_mode: "grid",
  phases: [
    { phase: "preflight", start_s: 0, end_s: 4 },
    { phase: "takeoff", start_s: 4, end_s: 12 },
    { phase: "explore", start_s: 12, end_s: null },
  ],
  events: [
    { t_s: 0, level: "phase", text: "START sent -- mission run begins", count: 1, last_t_s: 0 },
    { t_s: 12, level: "phase", text: "Phase: Exploring the arena", count: 1, last_t_s: 12 },
    { t_s: 300, level: "warn", text: "No progress -- trying another way", count: 1, last_t_s: 300 },
    { t_s: 310, level: "info", text: "Exploring: goal (4.8, 14.1), 4.9 m away, 14 frontiers left", count: 7, last_t_s: 455 },
  ],
};

async function renderWith(t: TimelineResponse) {
  vi.useFakeTimers();
  vi.spyOn(api, "getMissionTimeline").mockResolvedValue(t);
  render(<TimelinePanel />);
  await act(async () => {
    await vi.advanceTimersByTimeAsync(10);
  });
}

describe("TimelinePanel", () => {
  it("shows the phase, what it's doing and the time vs the 15-min budget", async () => {
    await renderWith(RUN);
    expect(screen.getByTestId("tl-phase")).toHaveTextContent("Explore");
    expect(screen.getByTestId("tl-doing")).toHaveTextContent("Flying to goal (4.8, 14.1)");
    expect(screen.getByTestId("tl-elapsed")).toHaveTextContent("07:42 / 15:00");
    expect(screen.getByTestId("tl-turn-expected")).toHaveStyle({ left: `${(610 / 900) * 100}%` });
    expect(screen.getByText(/turn-back expected ~10:10/)).toBeInTheDocument();
    expect(screen.getAllByTestId("tl-segment")).toHaveLength(3);
  });

  it("shows the EKF source next to the explore mode (EKF-SLAM mode)", async () => {
    await renderWith({ ...RUN, ekf_source: "slam" });
    expect(screen.getByText(/grid explore · EKF SLAM/)).toBeInTheDocument();
  });

  it("lists events newest first with stamps, colours and merged counts", async () => {
    await renderWith(RUN);
    const rows = screen.getAllByTestId("tl-event");
    expect(rows[0]).toHaveTextContent("05:10");
    expect(rows[0]).toHaveTextContent("×7 · 07:35");
    expect(rows[1]).toHaveAttribute("data-level", "warn");
    expect(rows[rows.length - 1]).toHaveTextContent("START sent");
  });

  it("marks the actual turn-back and why once returning", async () => {
    await renderWith({
      ...RUN,
      state: "returning",
      phase: "return",
      turnback_at_s: null,
      turned_back_at_s: 600,
      turn_reason: "time to turn back: 300 s of flight left, ~100 s home",
      return_source: "arena grid",
    });
    expect(screen.getByTestId("tl-turned")).toBeInTheDocument();
    expect(screen.queryByTestId("tl-turn-expected")).toBeNull();
    expect(screen.getByText("turned back at 10:00")).toBeInTheDocument();
    expect(screen.getByText(/why: time to turn back/)).toBeInTheDocument();
    expect(screen.getByText(/home via arena grid/)).toBeInTheDocument();
  });

  it("falls back to a browser-built timeline when the backend has no route yet", async () => {
    vi.useFakeTimers();
    vi.spyOn(api, "getMissionTimeline").mockRejectedValue(new Error("GET /api/mission/timeline failed: HTTP 404"));
    vi.spyOn(api, "getFlightTestStatus").mockResolvedValue({
      scenario: "main_mission_sim", state: "returning", target_altitude_m: 1, current_altitude_m: 1,
      current_position: null, duration_s: null, elapsed_hover_s: null, armed: true, execution_mode: "real",
      detail: "home through the arena grid is stuck -- the map's way home for a while", flight_mode: "GUIDED",
    });
    render(<TimelinePanel />);
    await act(async () => {
      await vi.advanceTimersByTimeAsync(10);
    });
    expect(screen.getByTestId("tl-phase")).toHaveTextContent("Return");
    expect(screen.getByText(/watched since page load/)).toBeInTheDocument();
    expect(screen.queryByTestId("tl-budget")).toBeNull();
    expect(screen.getAllByTestId("tl-event")[0]).toHaveAttribute("data-level", "warn");
  });

  it("says so before any mission data", async () => {
    await renderWith(emptyTimeline());
    expect(screen.getByText(/No mission data yet/)).toBeInTheDocument();
  });
});
