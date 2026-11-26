import { act, fireEvent, render, screen } from "@testing-library/react";
import { Subject } from "rxjs";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

const status$ = new Subject<boolean>();

type Vec = { x: number; y: number; z: number; set(x: number, y: number, z: number): void };
const vec = (x = 0, y = 0, z = 0): Vec => ({
  x,
  y,
  z,
  set(a, b, c) {
    this.x = a;
    this.y = b;
    this.z = c;
  },
});

// A drone flying north (yaw +90 deg) at (2, 4, 1).
const drone = { position: { x: 2, y: 4, z: 1 }, quaternion: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 } };

type Fake = {
  config: unknown;
  destroy: ReturnType<typeof vi.fn>;
  moveTo: ReturnType<typeof vi.fn>;
  thirdPersonFollow: ReturnType<typeof vi.fn>;
  resetView: ReturnType<typeof vi.fn>;
  scene: {
    camera: { position: Vec; fov: number; lookAt: ReturnType<typeof vi.fn> };
    controls: { target: Vec };
    cameraMode: string;
    getByName: (n: string) => unknown;
    scene: { add: ReturnType<typeof vi.fn>; remove: ReturnType<typeof vi.fn> };
  };
};
const instances: Fake[] = [];

vi.mock("gzweb", () => ({
  SceneManager: class {
    config: unknown;
    destroy = vi.fn();
    resize = vi.fn();
    resetView = vi.fn();
    follow = vi.fn();
    moveTo = vi.fn();
    thirdPersonFollow = vi.fn();
    scene = {
      camera: { position: vec(0, -10, 10), fov: 60, lookAt: vi.fn() },
      controls: { target: vec() },
      cameraMode: "",
      getByName: (n: string) => (n === "nidar_drone" ? drone : undefined),
      scene: { add: vi.fn(), remove: vi.fn() },
    };
    getConnectionStatusAsObservable = () => status$.asObservable();
    constructor(config: unknown) {
      this.config = config;
      instances.push(this as never);
    }
  },
}));

import Sim3DPanel from "./Sim3DPanel";

const flush = async (ms = 0) => {
  await act(async () => {
    await vi.advanceTimersByTimeAsync(ms);
  });
};

// The panel lazy-loads gzweb (mocked) and the real three.js. On a cold module
// cache the three.js import takes real I/O time, so a fixed number of flushes
// is not enough for the first test (it failed ~1 run in 2). Wait for the
// SceneManager to exist instead.
const viewerLoaded = async () => {
  await flush();
  await act(async () => {
    await vi.waitFor(() => expect(instances).toHaveLength(1), { timeout: 10000, interval: 10 });
  });
};

beforeEach(() => {
  vi.useFakeTimers({ toFake: ["requestAnimationFrame", "cancelAnimationFrame", "setTimeout", "performance"] });
});
afterEach(() => {
  instances.length = 0;
  vi.useRealTimers();
});

async function connected() {
  render(<Sim3DPanel url="ws://127.0.0.1:9010" />);
  await viewerLoaded(); // dynamic imports
  act(() => status$.next(true));
  return instances[0];
}

describe("Sim3DPanel", () => {
  it("connects gzweb to the sim websocket and shows the status", async () => {
    render(<Sim3DPanel url="ws://127.0.0.1:9010" />);
    await viewerLoaded();
    expect(instances).toHaveLength(1);
    expect(instances[0].config).toEqual({ elementId: "gz-sim-3d", websocketUrl: "ws://127.0.0.1:9010" });
    expect(screen.getByTestId("sim3d-status").textContent).toContain("connecting");
    act(() => status$.next(true));
    expect(screen.getByTestId("sim3d-status").textContent).toContain("connected");
  });

  it("connecting and reconnecting never move the camera", async () => {
    const m = await connected();
    act(() => status$.next(false));
    act(() => status$.next(true));
    await flush(2000);
    expect(m.scene.camera.position).toMatchObject({ x: 0, y: -10, z: 10 });
    expect(m.thirdPersonFollow).not.toHaveBeenCalled();
    expect(m.resetView).not.toHaveBeenCalled();
  });

  it("zoom to drone glides once to a view above and behind it, then leaves the camera free", async () => {
    const m = await connected();
    fireEvent.click(screen.getByRole("button", { name: "Zoom to drone" }));
    await flush(3000);
    const p = m.scene.camera.position;
    expect(p.z).toBeGreaterThanOrEqual(drone.position.z + 4); // above the 2.5 m walls
    expect(p.y).toBeLessThan(drone.position.y); // behind a north-facing drone
    expect(m.scene.controls.target.y).toBeGreaterThanOrEqual(drone.position.y); // looking at it
    expect(m.moveTo).not.toHaveBeenCalled(); // not gzweb's wall-height move
    // free afterwards: an operator move is not overridden
    p.set(5, 5, 5);
    await flush(1000);
    expect(p).toMatchObject({ x: 5, y: 5, z: 5 });
  });

  it("follow drone chases smoothly from above and can be switched off", async () => {
    const m = await connected();
    fireEvent.click(screen.getByRole("button", { name: "Follow drone" }));
    await flush(16 * 3);
    // eased: a few frames in, still far from the target pose
    expect(Math.abs(m.scene.camera.position.z - (drone.position.z + 5))).toBeGreaterThan(0.5);
    await flush(4000);
    expect(m.scene.camera.position.z).toBeCloseTo(drone.position.z + 5, 1);
    expect(m.scene.camera.position.y).toBeLessThan(drone.position.y);
    expect(m.thirdPersonFollow).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole("button", { name: "Free view" }));
    m.scene.camera.position.set(9, 9, 9);
    await flush(1000);
    expect(m.scene.camera.position).toMatchObject({ x: 9, y: 9, z: 9 });
  });

  it("top view looks straight down from high up; top follow stays over the drone", async () => {
    const m = await connected();
    fireEvent.click(screen.getByRole("button", { name: "Top view" }));
    await flush(3000);
    expect(m.scene.camera.position.z).toBeGreaterThan(10);
    fireEvent.click(screen.getByRole("button", { name: "Top follow" }));
    await flush(4000);
    expect(m.scene.camera.position.x).toBeCloseTo(drone.position.x, 1);
    expect(m.scene.camera.position.z).toBeCloseTo(drone.position.z + 8, 1);
  });

  it("puts a marker over the drone (visual only)", async () => {
    const m = await connected();
    await flush(100);
    expect(m.scene.scene.add).toHaveBeenCalledTimes(1);
  });

  it("releases the viewer when removed", async () => {
    const { unmount } = render(<Sim3DPanel url="ws://127.0.0.1:9010" />);
    await flush();
    await flush(10);
    unmount();
    expect(instances[0].destroy).toHaveBeenCalled();
  });
});
