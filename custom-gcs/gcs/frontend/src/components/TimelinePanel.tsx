import { useEffect, useRef, useState } from "react";
import Panel from "./Panel";
import { getFlightTestStatus, getMissionTimeline } from "../api";
import type { TimelineResponse } from "../types";
import {
  LEVEL_COLOURS,
  PHASE_COLOURS,
  PHASE_NAMES,
  axisEnd,
  initLocal,
  mmss,
  newestFirst,
  segmentBox,
  stepLocal,
  type LocalState,
} from "../timeline";

// Mission timeline at a glance: what phase it's in and what it's doing now,
// time used vs the 15-min budget (with the turn-back point), the phases as
// coloured segments, and every step it took (newest on top). Read only.
// Data: GET /api/mission/timeline (backend keeps it for the whole run); an
// older backend without that route -> built here from /api/flight-test/status
// since the page loaded.

const POLL_MS = 1000;
const TICKS_S = [0, 300, 600, 900];

export default function TimelinePanel() {
  const [data, setData] = useState<TimelineResponse | null>(null);
  const [local, setLocal] = useState(false);
  const localRef = useRef<LocalState | null>(null);

  useEffect(() => {
    let mounted = true;
    let useLocal = false;
    const pollLocal = () =>
      getFlightTestStatus()
        .then((s) => {
          if (!mounted) return;
          localRef.current = stepLocal(localRef.current ?? initLocal(Date.now()), s, Date.now());
          setData(localRef.current.timeline);
        })
        .catch(() => undefined);
    const poll = () => {
      if (useLocal) return pollLocal();
      return getMissionTimeline()
        .then((t) => mounted && setData(t))
        .catch((e: unknown) => {
          if (mounted && e instanceof Error && e.message.includes("HTTP 404")) {
            useLocal = true;
            setLocal(true);
            return pollLocal();
          }
        });
    };
    poll();
    const id = setInterval(poll, POLL_MS);
    return () => {
      mounted = false;
      clearInterval(id);
    };
  }, []);

  if (!data || !data.available) {
    return (
      <Panel title="Mission timeline" className="col-span-full">
        <div className="text-sm text-dim">No mission data yet -- waiting for the Jetson.</div>
      </Panel>
    );
  }

  const phase = data.phase ?? "idle";
  const colour = PHASE_COLOURS[phase] ?? PHASE_COLOURS.idle;
  const elapsed = data.elapsed_s;
  const end = local ? Math.max(elapsed ?? 0, 60) : axisEnd(data);
  const pct = (s: number) => `${Math.min(100, Math.max(0, (s / end) * 100))}%`;
  const overBudget = !local && elapsed != null && data.budget_s != null && elapsed > data.budget_s;
  const events = newestFirst(data.events);

  return (
    <Panel title="Mission timeline" className="col-span-full">
      {/* NOW: phase + what it's doing + time */}
      <div className="flex items-center gap-3 border rounded-md px-3 py-2 mb-2" style={{ borderColor: colour }} data-testid="tl-now">
        <span
          className="shrink-0 px-2 py-0.5 rounded text-xs font-bold uppercase tracking-wide text-[#0b0f14]"
          style={{ background: colour }}
          data-testid="tl-phase"
        >
          {PHASE_NAMES[phase] ?? phase}
        </span>
        <div className="min-w-0 flex-1">
          <div className="text-base font-semibold truncate whitespace-nowrap" title={data.detail ?? undefined} data-testid="tl-doing">
            {data.doing ?? data.label ?? "—"}
          </div>
          <div className="text-xs text-dim truncate whitespace-nowrap">
            {data.label}
            {data.mission ? ` · ${data.mission}` : ""}
            {data.explore_mode ? ` · ${data.explore_mode} explore` : ""}
            {data.ekf_source ? ` · EKF ${data.ekf_source === "slam" ? "SLAM" : "flow"}` : ""}
            {data.return_source ? ` · home via ${data.return_source}` : ""}
            {data.joined_mid_run ? " · GCS joined mid-run" : ""}
          </div>
        </div>
        <div className="shrink-0 text-right">
          <div className={`text-2xl font-semibold tabular-nums ${overBudget ? "text-bad" : ""}`} data-testid="tl-elapsed">
            {mmss(elapsed)}
            {!local && <span className="text-sm text-dim"> / {mmss(data.budget_s)}</span>}
          </div>
          <div className="text-[11px] text-dim whitespace-nowrap">
            {local ? "watched since page load" : data.mission_clock ? "mission clock" : "GCS clock"}
          </div>
        </div>
      </div>

      {/* budget bar with the turn-back point */}
      {!local && (
        <div className="relative h-3 rounded bg-[#0d1217] border border-border mb-1" data-testid="tl-budget">
          <div className="absolute inset-y-0 left-0 rounded" style={{ width: pct(elapsed ?? 0), background: colour, opacity: 0.55 }} />
          {data.turnback_at_s != null && data.turned_back_at_s == null && (
            <div
              className="absolute -inset-y-1 border-l-2 border-dashed"
              style={{ left: pct(data.turnback_at_s), borderColor: LEVEL_COLOURS.turn }}
              title={`expected turn-back at ${mmss(data.turnback_at_s)}`}
              data-testid="tl-turn-expected"
            />
          )}
          {data.turned_back_at_s != null && (
            <div
              className="absolute -inset-y-1 border-l-2"
              style={{ left: pct(data.turned_back_at_s), borderColor: LEVEL_COLOURS.turn }}
              title={`turned back at ${mmss(data.turned_back_at_s)}`}
              data-testid="tl-turned"
            />
          )}
        </div>
      )}
      {!local && (
        <div className="flex justify-between text-[11px] text-dim mb-2 whitespace-nowrap">
          <span>
            {data.turned_back_at_s != null
              ? `turned back at ${mmss(data.turned_back_at_s)}`
              : data.turnback_at_s != null
                ? `turn-back expected ~${mmss(data.turnback_at_s)}`
                : "turn-back: decided live from the way home"}
          </span>
          <span className="truncate ml-3" title={data.turn_reason ?? undefined}>
            {data.turn_reason ? `why: ${data.turn_reason}` : ""}
          </span>
        </div>
      )}

      {/* phase bar */}
      <div className="relative h-6 rounded bg-[#0d1217] border border-border overflow-hidden" data-testid="tl-phasebar">
        {data.phases.map((p, i) => {
          const box = segmentBox(p, elapsed ?? 0, end);
          return (
            <div
              key={`${p.phase}-${i}`}
              className="absolute inset-y-0 flex items-center justify-center text-[10px] font-semibold text-[#0b0f14] overflow-hidden whitespace-nowrap"
              style={{ left: `${box.left}%`, width: `${box.width}%`, background: PHASE_COLOURS[p.phase] ?? PHASE_COLOURS.idle }}
              title={`${PHASE_NAMES[p.phase] ?? p.phase}: ${mmss(p.start_s)} – ${p.end_s == null ? "now" : mmss(p.end_s)}`}
              data-testid="tl-segment"
            >
              {box.width > 7 ? PHASE_NAMES[p.phase] ?? p.phase : ""}
            </div>
          );
        })}
        {elapsed != null && data.active && <div className="absolute inset-y-0 w-0.5 bg-white" style={{ left: pct(elapsed) }} />}
      </div>
      <div className="relative h-4 text-[10px] text-dim tabular-nums mb-2">
        {(local ? [0, end / 2, end] : TICKS_S.filter((s) => s <= end)).map((s) => (
          <span key={s} className="absolute -translate-x-1/2 first:translate-x-0 last:-translate-x-full" style={{ left: pct(s) }}>
            {mmss(s)}
          </span>
        ))}
      </div>

      {/* events, newest first */}
      <div className="max-h-[220px] overflow-y-auto border-t border-border pt-1" data-testid="tl-events">
        {events.length === 0 && <div className="text-xs text-dim py-1">No events yet.</div>}
        {events.map((e, i) => (
          <div
            key={`${e.t_s}-${i}`}
            className="flex items-center gap-2 py-0.5 text-[13px] border-b border-b-[#1d252d] last:border-b-0"
            data-testid="tl-event"
            data-level={e.level}
          >
            <span className="shrink-0 tabular-nums text-dim w-11">{mmss(e.t_s)}</span>
            <span className="shrink-0 w-2 h-2 rounded-full" style={{ background: LEVEL_COLOURS[e.level] ?? LEVEL_COLOURS.info }} />
            <span
              className="truncate whitespace-nowrap"
              style={{ color: e.level === "info" ? undefined : LEVEL_COLOURS[e.level] }}
              title={e.text}
            >
              {e.text}
            </span>
            {e.count > 1 && (
              <span className="shrink-0 ml-auto text-[11px] text-dim tabular-nums" title={`last at ${mmss(e.last_t_s)}`}>
                ×{e.count} · {mmss(e.last_t_s)}
              </span>
            )}
          </div>
        ))}
      </div>
      {local && (
        <div className="text-[11px] text-warn mt-1">
          Built in the browser since this page loaded -- the full timeline comes from the GCS backend after its next restart.
        </div>
      )}
    </Panel>
  );
}
