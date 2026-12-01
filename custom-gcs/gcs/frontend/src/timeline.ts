// Timeline panel helpers -- pure, so they are unit-tested on their own.
//
// The backend keeps the real timeline (GET /api/mission/timeline, app/
// mission_timeline.py). A backend started before that route existed answers
// 404: then `stepLocal` builds a lighter one in the browser from
// /api/flight-test/status (state + detail line), timed since the page loaded.

import type { FlightTestStatusResponse, TimelineEvent, TimelinePhase, TimelineResponse } from "./types";

export const BUDGET_S = 900; // main mission: home by 15 min (mission.py flight_limit_s)

/** 75.4 -> "01:15"; null -> "--:--". */
export function mmss(s: number | null | undefined): string {
  if (s == null || !Number.isFinite(s)) return "--:--";
  const t = Math.max(0, Math.floor(s));
  return `${String(Math.floor(t / 60)).padStart(2, "0")}:${String(t % 60).padStart(2, "0")}`;
}

// Pastel phase colours (kp's pink / lavender / sky), readable on the dark panel.
export const PHASE_COLOURS: Record<string, string> = {
  preflight: "#cbd5e1",
  takeoff: "#7dd3fc",
  hover: "#7dd3fc",
  explore: "#c4b5fd",
  return: "#f9a8d4",
  land: "#86efac",
  done: "#86efac",
  idle: "#8b98a5",
};

export const PHASE_NAMES: Record<string, string> = {
  preflight: "Preflight",
  takeoff: "Take-off",
  hover: "Hover",
  explore: "Explore",
  return: "Return",
  land: "Land",
  done: "Done",
  idle: "Idle",
};

export const LEVEL_COLOURS: Record<string, string> = {
  info: "#7dd3fc",
  phase: "#c4b5fd",
  turn: "#f9a8d4",
  good: "#86efac",
  warn: "#fcd34d",
  failsafe: "#f87171",
};

/** The time axis the bars share: the 15-min budget, stretched if the run goes past it. */
export function axisEnd(t: Pick<TimelineResponse, "elapsed_s" | "budget_s">): number {
  return Math.max(t.budget_s ?? BUDGET_S, t.elapsed_s ?? 0, 1);
}

/** Phase segments as [left %, width %] on a 0..end axis (open one runs to `now`). */
export function segmentBox(p: TimelinePhase, now: number, end: number): { left: number; width: number } {
  const start = Math.min(Math.max(p.start_s, 0), end);
  const stop = Math.min(Math.max(p.end_s ?? now, start), end);
  return { left: (start / end) * 100, width: ((stop - start) / end) * 100 };
}

/** Events newest first, for the list. */
export function newestFirst(events: TimelineEvent[]): TimelineEvent[] {
  return [...events].reverse();
}

// -- local fallback (backend without /api/mission/timeline) -----------------

const STATE_PHASE: Record<string, string> = {
  preflight: "preflight",
  setting_guided: "preflight",
  arming: "preflight",
  taking_off: "takeoff",
  hovering: "hover",
  testing: "hover",
  exploring: "explore",
  returning: "return",
  landing: "land",
};

const STATE_LABEL: Record<string, string> = {
  idle: "Idle -- waiting for START",
  preflight: "Preflight checks",
  setting_guided: "Switching to GUIDED",
  arming: "Arming motors",
  taking_off: "Taking off",
  hovering: "Hovering",
  exploring: "Exploring the arena",
  returning: "Returning to the entry",
  landing: "Landing",
  complete: "Mission complete",
  aborted: "Mission aborted",
  failed: "Mission failed",
  pilot_override: "Pilot took control",
};

/** Detail line -> event level (same words the backend uses). */
export function levelOf(text: string): string {
  const t = text.toLowerCase();
  if (t.endsWith("-- returning to the entry")) return "turn";
  if (t.startsWith("back at the entry") || t.startsWith("landed")) return "good";
  if (["lost", "fail", "abort", "kill", "pilot", "landing where it is", "disarm"].some((w) => t.includes(w))) return "failsafe";
  if (["blocked", "stuck", "reject", "no path", "no progress", "over its expected", "no reachable"].some((w) => t.includes(w)))
    return "warn";
  return "info";
}

export interface LocalState {
  timeline: TimelineResponse;
  pageStartMs: number;
  lastState: string | null;
  lastDetail: string | null;
}

export function emptyTimeline(): TimelineResponse {
  return {
    available: false, run_key: null, mission: null, active: false, state: null, phase: null, label: null,
    doing: null, detail: null, elapsed_s: null, mission_clock: false, budget_s: BUDGET_S, started_wall: null,
    joined_mid_run: false, turnback_at_s: null, turned_back_at_s: null, turn_reason: null, explore_mode: null,
    return_source: null, phases: [], events: [],
  };
}

export function initLocal(nowMs: number): LocalState {
  return { timeline: emptyTimeline(), pageStartMs: nowMs, lastState: null, lastDetail: null };
}

/** One /api/flight-test/status poll folded into the local timeline. */
export function stepLocal(prev: LocalState, status: FlightTestStatusResponse, nowMs: number): LocalState {
  const t = Math.round((nowMs - prev.pageStartMs) / 100) / 10;
  const tl: TimelineResponse = {
    ...prev.timeline,
    phases: prev.timeline.phases.map((p) => ({ ...p })),
    events: prev.timeline.events.map((e) => ({ ...e })),
  };
  const add = (level: string, text: string, key: string | null) => {
    const last = tl.events[tl.events.length - 1];
    if (key && last && last.text.startsWith(key)) {
      Object.assign(last, { text, count: last.count + 1, last_t_s: t });
      return;
    }
    tl.events.push({ t_s: t, level, text, count: 1, last_t_s: t });
    if (tl.events.length > 300) tl.events.shift();
  };
  const state = status.state;
  const detail = status.detail;
  if (state && state !== prev.lastState) {
    const phase = STATE_PHASE[state];
    const open = tl.phases[tl.phases.length - 1];
    if (open && open.end_s == null && open.phase !== phase) open.end_s = t;
    if (phase && (!open || open.phase !== phase || open.end_s != null)) tl.phases.push({ phase, start_s: t, end_s: null });
    add(["complete"].includes(state) ? "good" : ["aborted", "failed", "pilot_override"].includes(state) ? "failsafe" : "phase",
      `Phase: ${STATE_LABEL[state] ?? state}`, null);
    if (state === "returning" && tl.turned_back_at_s == null) tl.turned_back_at_s = t;
  }
  if (detail && detail !== prev.lastDetail && detail !== "waiting for START") {
    const goal = detail.startsWith("exploring: goal");
    add(levelOf(detail), goal ? `Exploring: ${detail.slice("exploring: ".length)}` : detail, goal ? "Exploring: goal" : null);
    if (detail.endsWith("-- returning to the entry")) tl.turn_reason = detail.replace(/\s*-- returning to the entry$/, "");
  }
  tl.available = true;
  tl.state = state;
  tl.mission = status.scenario;
  tl.phase = state ? (STATE_PHASE[state] ?? "done") : null;
  tl.label = state ? (STATE_LABEL[state] ?? state) : null;
  tl.doing = detail ?? tl.label;
  tl.detail = detail;
  tl.active = state != null && STATE_PHASE[state] != null;
  tl.elapsed_s = t; // seconds watched, not mission time
  return { timeline: tl, pageStartMs: prev.pageStartMs, lastState: state ?? prev.lastState, lastDetail: detail ?? prev.lastDetail };
}
