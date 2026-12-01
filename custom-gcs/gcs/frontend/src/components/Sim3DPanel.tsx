import { useEffect, useRef, useState } from "react";
import type { SceneManager } from "gzweb";
import Panel from "./Panel";
import {
  chasePose,
  dist,
  expAlpha,
  lerpAngle,
  lerpV,
  topFollowPose,
  topPose,
  v3,
  yawFromQuat,
  zoomPose,
  type Pose,
  type V3,
} from "../simCamera";

// Live 3D view of Main Mission (Sim): Gazebo's own scene (the maze, the
// simulated drone flying it) streamed over Gazebo's websocket server
// (scripts/sim/start_sim.sh) and drawn by Gazebo's browser viewer, gzweb.
// Shown ONLY when the backend reports a sim_view_url, i.e. when the GCS's
// "radio" is the simulator's TCP link -- never with the real MicroLR900, so
// the competition panel and its START/ABORT-only command surface are
// unchanged. The view buttons move the camera only; they send nothing to
// the drone.
//
// Camera (kp, 2026-11-25: gzweb's own "move to"/third-person follow put the
// camera at wall height inside the maze and spun with the drone's yaw): this
// panel drives gzweb's THREE camera + OrbitControls target itself, always
// from ABOVE the walls, with exponential smoothing and a slowly smoothed
// heading (src/simCamera.ts).

const ELEMENT_ID = "gz-sim-3d";
// The drone's entity name in the sim world (sim/tools/make_sim_world.py).
export const SIM_DRONE_ENTITY = "nidar_drone";
// The maze model in both sim worlds (nidar_sim.sdf, nidar_annex5.sdf).
export const SIM_MAZE_ENTITY = "maze";

const MOVE_TAU_S = 0.25; // one-shot moves (zoom / top view)
const FOLLOW_TAU_S = 0.35; // chase camera position
const HEADING_TAU_S = 1.5; // chase heading: ignores fast yaw wobble
const MARKER_COLOR = 0xff4fa3;

type Status = "loading viewer" | "connecting" | "connected" | "disconnected" | string;
export type CamMode = "free" | "move" | "follow" | "top-follow";

// gzweb keeps these private in its typings; at runtime they are plain fields.
type GzScene = {
  camera: {
    position: { x: number; y: number; z: number; set(x: number, y: number, z: number): void };
    fov?: number;
    lookAt(x: number, y: number, z: number): void;
  };
  controls?: { target: { set(x: number, y: number, z: number): void } };
  cameraMode?: string;
  getByName(name: string): unknown;
  scene?: { add(o: unknown): void; remove(o: unknown): void };
};
type GzObject = {
  position: V3;
  quaternion: { x: number; y: number; z: number; w: number };
};
type ThreeModule = typeof import("three");
type Marker = { obj: { position: { set(x: number, y: number, z: number): void } }; scene: GzScene };

const sceneOf = (m: SceneManager | null): GzScene | null =>
  (m as unknown as { scene?: GzScene } | null)?.scene ?? null;

// fill: beside the Map (App's map/sim row) -- the view stretches to the
// row's height (the map's square) instead of a fixed 440 px.
export default function Sim3DPanel({ url, fill = false }: { url: string; fill?: boolean }) {
  const [status, setStatus] = useState<Status>("loading viewer");
  // Free orbit by default: the operator zooms/orbits freely; following is opt-in.
  const [mode, setModeState] = useState<CamMode>("free");
  const manager = useRef<SceneManager | null>(null);
  const three = useRef<ThreeModule | null>(null);
  const cam = useRef({
    mode: "free" as CamMode,
    goal: null as Pose | null, // for "move"
    current: null as Pose | null,
    heading: null as number | null,
    followScale: 1,
    pointerDown: false,
    last: 0,
    marker: null as Marker | null,
  });

  const setMode = (m: CamMode) => {
    cam.current.mode = m;
    setModeState(m === "move" ? "free" : m);
  };

  const drone = (): GzObject | null => {
    const s = sceneOf(manager.current);
    const o = s?.getByName(SIM_DRONE_ENTITY) as GzObject | undefined;
    return o && o.position && o.quaternion ? o : null;
  };

  const readPose = (s: GzScene): Pose => {
    const p = s.camera.position;
    const c = cam.current;
    return c.current ?? { pos: v3(p.x, p.y, p.z), target: c.goal?.target ?? v3(p.x, p.y, 0) };
  };

  const applyPose = (s: GzScene, pose: Pose) => {
    s.cameraMode = ""; // gzweb's own follow modes off: this panel drives the camera
    s.camera.position.set(pose.pos.x, pose.pos.y, pose.pos.z);
    s.controls?.target.set(pose.target.x, pose.target.y, pose.target.z);
    s.camera.lookAt(pose.target.x, pose.target.y, pose.target.z);
    cam.current.current = pose;
  };

  // A bright ring + pin over the drone, drawn through walls, so it is easy to
  // spot from above (visual only: the physics model is unchanged).
  const ensureMarker = (s: GzScene) => {
    const T = three.current;
    if (!T || cam.current.marker || !s.scene) return;
    const group = new T.Group();
    const mat = new T.MeshBasicMaterial({
      color: MARKER_COLOR,
      depthTest: false,
      transparent: true,
      opacity: 0.9,
      side: T.DoubleSide,
    });
    const ring = new T.Mesh(new T.RingGeometry(0.45, 0.6, 32), mat);
    ring.renderOrder = 999;
    const pin = new T.Mesh(new T.CylinderGeometry(0.04, 0.04, 1.2, 8), mat);
    pin.rotation.x = Math.PI / 2; // three's cylinder is along Y; the world is Z-up
    pin.position.z = 0.6;
    pin.renderOrder = 999;
    group.add(ring, pin);
    group.name = "isai_drone_marker";
    s.scene.add(group);
    cam.current.marker = { obj: group, scene: s };
  };

  const stepCamera = (now: number) => {
    const c = cam.current;
    const dt = c.last ? Math.min(0.2, (now - c.last) / 1000) : 0;
    c.last = now;
    const s = sceneOf(manager.current);
    if (!s?.camera) return;
    const d = drone();
    if (d) {
      const yaw = yawFromQuat(d.quaternion);
      c.heading = c.heading === null ? yaw : lerpAngle(c.heading, yaw, expAlpha(dt, HEADING_TAU_S));
      ensureMarker(s);
      c.marker?.obj.position.set(d.position.x, d.position.y, d.position.z + 0.25);
    }
    if (c.mode === "move" && c.goal) {
      const from = readPose(s);
      const a = expAlpha(dt, MOVE_TAU_S);
      const pose = { pos: lerpV(from.pos, c.goal.pos, a), target: lerpV(from.target, c.goal.target, a) };
      applyPose(s, pose);
      if (dist(pose.pos, c.goal.pos) < 0.05 && dist(pose.target, c.goal.target) < 0.05) {
        applyPose(s, c.goal);
        c.goal = null;
        c.mode = "free"; // then free orbit, as before
      }
    } else if ((c.mode === "follow" || c.mode === "top-follow") && d && !c.pointerDown) {
      const k = c.followScale;
      const want =
        c.mode === "follow" ? chasePose(d.position, c.heading ?? 0, 2.5 * k, 5 * k) : topFollowPose(d.position, 8 * k);
      const from = readPose(s);
      const a = expAlpha(dt, FOLLOW_TAU_S);
      applyPose(s, { pos: lerpV(from.pos, want.pos, a), target: lerpV(from.target, want.target, a) });
    } else if (c.mode === "free") {
      c.current = null; // the operator owns the camera; re-read it next time
    }
  };
  const stepRef = useRef(stepCamera);
  stepRef.current = stepCamera;

  useEffect(() => {
    let cancelled = false;
    let unsubscribe: (() => void) | undefined;
    let raf = 0;
    // Loaded on demand: three.js + gzweb stay out of the normal panel's bundle.
    Promise.all([import("gzweb"), import("three").catch(() => null)])
      .then(([{ SceneManager }, THREE]) => {
        if (cancelled) return;
        three.current = THREE as ThreeModule | null;
        setStatus("connecting");
        const m = new SceneManager({ elementId: ELEMENT_ID, websocketUrl: url });
        manager.current = m;
        const sub = m
          .getConnectionStatusAsObservable()
          .subscribe((ok) => setStatus(ok ? "connected" : "disconnected"));
        unsubscribe = () => sub.unsubscribe();
        const loop = (now: number) => {
          stepRef.current(now);
          raf = requestAnimationFrame(loop);
        };
        raf = requestAnimationFrame(loop);
      })
      .catch((err) => !cancelled && setStatus(`3D viewer failed to load: ${String(err)}`));
    const onResize = () => manager.current?.resize();
    window.addEventListener("resize", onResize);
    const el = document.getElementById(ELEMENT_ID);
    // the view also changes size with the layout (beside the map, whose
    // square grows once the map arrives), not only with the window
    const observer = typeof ResizeObserver !== "undefined" ? new ResizeObserver(onResize) : null;
    if (el) observer?.observe(el);
    // While the operator drags, the chase camera lets go; the wheel changes
    // how far back/up it sits.
    const down = () => (cam.current.pointerDown = true);
    const up = () => (cam.current.pointerDown = false);
    const wheel = (e: WheelEvent) => {
      const c = cam.current;
      if (c.mode === "follow" || c.mode === "top-follow") {
        c.followScale = Math.min(3, Math.max(0.5, c.followScale * (e.deltaY > 0 ? 1.1 : 1 / 1.1)));
      }
    };
    el?.addEventListener("pointerdown", down);
    window.addEventListener("pointerup", up);
    el?.addEventListener("wheel", wheel, { passive: true });
    return () => {
      cancelled = true;
      cancelAnimationFrame(raf);
      window.removeEventListener("resize", onResize);
      observer?.disconnect();
      el?.removeEventListener("pointerdown", down);
      window.removeEventListener("pointerup", up);
      el?.removeEventListener("wheel", wheel);
      unsubscribe?.();
      const mk = cam.current.marker;
      if (mk) mk.scene.scene?.remove(mk.obj);
      cam.current.marker = null;
      manager.current?.destroy();
      manager.current = null;
    };
  }, [url]);

  // Camera changes only when the operator clicks -- never on (re)connects,
  // so nothing moves the view while they are zooming or orbiting.
  const moveTo = (goal: Pose) => {
    cam.current.goal = goal;
    cam.current.current = null;
    setMode("move");
  };

  const zoomToDrone = () => {
    const d = drone();
    if (!d) return;
    moveTo(zoomPose(d.position, cam.current.heading ?? yawFromQuat(d.quaternion)));
  };

  const topView = () => {
    const s = sceneOf(manager.current);
    if (!s) return;
    const T = three.current;
    const el = document.getElementById(ELEMENT_ID);
    const aspect = el && el.clientHeight ? el.clientWidth / el.clientHeight : 2;
    const fov = s.camera.fov ?? 60;
    const maze = s.getByName(SIM_MAZE_ENTITY);
    if (T && maze) {
      const b = new T.Box3().setFromObject(maze as never);
      if (Number.isFinite(b.min.x) && Number.isFinite(b.max.x)) {
        moveTo(topPose({ min: v3(b.min.x, b.min.y, b.min.z), max: v3(b.max.x, b.max.y, b.max.z) }, fov, aspect));
        return;
      }
    }
    const d = drone();
    const c = d ? d.position : v3(0, 0, 0);
    moveTo(topPose({ min: v3(c.x - 8, c.y - 8, 0), max: v3(c.x + 8, c.y + 8, 2.5) }, fov, aspect));
  };

  const toggle = (m: "follow" | "top-follow") => {
    cam.current.current = null;
    cam.current.followScale = 1;
    setMode(cam.current.mode === m ? "free" : m);
  };

  const btn = (active: boolean) =>
    `px-2 py-0.5 rounded border ${active ? "border-accent text-text" : "border-border text-dim hover:text-text"}`;
  const off = status !== "connected";
  const dot =
    status === "connected" ? "bg-ok" : status === "connecting" || status === "loading viewer" ? "bg-warn" : "bg-bad";
  return (
    <Panel title="Simulation — Gazebo 3D (Main Mission (Sim))" className={fill ? "flex flex-col min-w-0" : "col-span-full"}>
      <div className="flex items-center justify-between mb-2 text-xs">
        <span className="flex items-center gap-2" data-testid="sim3d-status">
          <span className={`inline-block w-2 h-2 rounded-full ${dot}`} />
          <span className="text-dim">Gazebo {url}:</span> <span>{status}</span>
        </span>
        <span className="flex gap-1.5">
          <button
            type="button"
            className={btn(false)}
            onClick={zoomToDrone}
            disabled={off}
            title="Jump above and behind the drone once; then orbit/zoom freely"
          >
            Zoom to drone
          </button>
          <button
            type="button"
            className={btn(mode === "follow")}
            onClick={() => toggle("follow")}
            disabled={off}
            title={
              mode === "follow"
                ? "Stop chasing the drone"
                : "Smooth chase from above and behind (drag to look around, wheel = closer/further)"
            }
          >
            {mode === "follow" ? "Free view" : "Follow drone"}
          </button>
          <button
            type="button"
            className={btn(false)}
            onClick={topView}
            disabled={off}
            title="Look straight down on the whole maze, north up"
          >
            Top view
          </button>
          <button
            type="button"
            className={btn(mode === "top-follow")}
            onClick={() => toggle("top-follow")}
            disabled={off}
            title={
              mode === "top-follow"
                ? "Stop following from above"
                : "Follow the drone from straight above (wheel = higher/lower)"
            }
          >
            {mode === "top-follow" ? "Stop top follow" : "Top follow"}
          </button>
        </span>
      </div>
      <div
        id={ELEMENT_ID}
        className={`w-full rounded-md overflow-hidden bg-black ${fill ? "flex-1 min-h-[440px]" : "h-[440px]"}`}
      />
      <div className="mt-1.5 text-[11px] text-dim">
        Simulator only (not shown with the real radio). Drag to orbit, right-drag to pan, scroll to zoom.
        <b> Zoom to drone</b> jumps above it once; <b>Follow drone</b> / <b>Top follow</b> chase it smoothly (pink
        ring = the drone); <b>Top view</b> shows the whole maze. START <b>Main Mission (Sim)</b> in Mission Control to
        fly it.
      </div>
    </Panel>
  );
}
