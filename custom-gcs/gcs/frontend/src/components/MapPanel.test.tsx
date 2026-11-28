import { afterEach, describe, expect, it, vi } from "vitest";
import { fireEvent, render, screen, waitFor } from "@testing-library/react";
import MapPanel from "./MapPanel";
import * as api from "../api";

const EMPTY_COVERAGE = { resolution: null, width: null, height: null, data: null };
const EMPTY_PATH = { points: [] };
const EMPTY_FRONTIERS = { points: [] };

function mockMapApis(map: Awaited<ReturnType<typeof api.getMap>>) {
  vi.spyOn(api, "getMap").mockResolvedValue(map);
  vi.spyOn(api, "getCoverage").mockResolvedValue(EMPTY_COVERAGE);
  vi.spyOn(api, "getPath").mockResolvedValue(EMPTY_PATH);
  vi.spyOn(api, "getFrontiers").mockResolvedValue(EMPTY_FRONTIERS);
}

afterEach(() => {
  vi.restoreAllMocks();
  window.localStorage.clear();
});

describe("MapPanel", () => {
  it("shows an explicit no-map-yet placeholder when data is null, not a fabricated grid", async () => {
    mockMapApis({ resolution: null, width: null, height: null, data: null });
    render(<MapPanel telemetry={null} />);

    expect(await screen.findByText(/No map data yet/)).toBeInTheDocument();
  });

  it("shows the placeholder when data is an empty array", async () => {
    mockMapApis({ resolution: 1, width: 0, height: 0, data: [] });
    render(<MapPanel telemetry={null} />);

    await waitFor(() => expect(screen.getByText(/No map data yet/)).toBeInTheDocument());
  });

  it("renders a real map: dimensions text and a canvas, once real data arrives", async () => {
    const width = 3;
    const height = 3;
    mockMapApis({ resolution: 1, width, height, data: new Array(width * height).fill(0) });
    render(<MapPanel telemetry={null} />);

    expect(await screen.findByText(/3 × 3 cells/)).toBeInTheDocument();
    expect(screen.queryByText(/No map data yet/)).not.toBeInTheDocument();
    expect(await screen.findByTestId("map-canvas")).toBeInTheDocument();
  });

  it("says the 1 m grid isn't aligned yet when the map has no arena grid", async () => {
    mockMapApis({ resolution: 1, width: 2, height: 2, data: [0, 0, 0, 0] });
    render(<MapPanel telemetry={null} />);

    expect(await screen.findByText(/1 m grid: not aligned yet/)).toBeInTheDocument();
  });

  it("summarises the 1 m grid and the drone's cell when the Jetson sends one", async () => {
    mockMapApis({
      resolution: 0.25,
      width: 8,
      height: 8,
      data: new Array(64).fill(0),
      origin_x: -1,
      origin_y: -1,
      robot: { x: 1.2, y: 0.3, yaw_deg: 0 },
      arena: {
        theta_deg: 0,
        offset_u: 0,
        offset_v: 0,
        entry_u: 0,
        entry_v: 0,
        col0: 0,
        row0: 0,
        cols: 2,
        rows: 1,
        v_edges: [[2, 1, 2]],
        h_edges: [
          [2, 0],
          [2, 2],
        ],
      },
    });
    render(<MapPanel telemetry={null} />);

    const summary = await screen.findByTestId("arena-grid-summary");
    await waitFor(() => expect(summary).toHaveTextContent("1 m grid: 2 × 1 cells — 5 walls, 1 open, 1 unknown"));
    expect(summary).toHaveTextContent("drone in cell (1, 0)");
  });

  it("shows the explored percentage from telemetry.mapping when available", async () => {
    const width = 2;
    const height = 2;
    mockMapApis({ resolution: 1, width, height, data: new Array(width * height).fill(0) });
    render(
      <MapPanel
        telemetry={{
          connected: true,
          mission_state: "searching",
          fcu: { connected: true, armed: true, guided: true, mode: "GUIDED", system_status: 4 },
          battery: { voltage: null, current: null, percentage: null },
          pose: { position: null },
          velocity: null,
          attitude: null,
          gps: null,
          statustext: [],
          heartbeat_age_s: null,
          autonomy: { state: "SEARCHING_FRONTIER", objective: null, target: null, next_action: null },
          sensors: { slam: "ok", lidar: "ok", rangefinder: null, camera: null },
          mapping: {
            available: true, resolution_m: 1, width_cells: 2, height_cells: 2,
            origin_x: 0, origin_y: 0, coverage_cell_size_m: 1, explored_pct: 42.5,
          },
          navigation: { target: null, frontier_count: null, candidate_count: null, blacklisted_count: null, geofence_breached: null },
        }}
      />,
    );

    expect(await screen.findByText(/42\.5% searched/)).toBeInTheDocument();
  });
});

describe("MapPanel with the radio SLAM map", () => {
  it("shows the SLAM position, heading and age", async () => {
    vi.spyOn(api, "getMap").mockResolvedValue({
      resolution: 0.25, width: 4, height: 3, data: [-1, 0, 0, 100, 0, 0, 0, 100, -1, -1, 0, 100],
      origin_x: -0.5, origin_y: -0.25, robot: { x: 0.12, y: -0.03, yaw_deg: 90 }, age_s: 0.6,
    });
    vi.spyOn(api, "getCoverage").mockResolvedValue({ resolution: null, width: null, height: null, data: null });
    vi.spyOn(api, "getPath").mockResolvedValue({ points: [] });
    vi.spyOn(api, "getFrontiers").mockResolvedValue({ points: [] });
    render(<MapPanel telemetry={null} />);
    expect(await screen.findByText(/position 0\.12, -0\.03 m, heading 90°/)).toBeInTheDocument();
    expect(screen.getByText(/updated 0\.6 s ago/)).toBeInTheDocument();
  });
});

describe("MapPanel flown-path trail", () => {
  const radioWith = (nonce: number | null) => ({
    enabled: true, port: "socket://127.0.0.1:5800", baud: 115200, port_open: true, port_error: null,
    jetson_link_up: true, jetson_heartbeat_age_s: 0.5, jetson_mission_state: "exploring",
    jetson_mission: "main_mission_sim",
    last_command:
      nonce == null
        ? null
        : { command: "start", mission_code: 4, nonce, attempts: 1, acked: true, result: 0, reason: "OK", time: "t" },
  });
  // each /api/map poll moves the drone 1 m east
  function mockMovingDrone() {
    let x = 0;
    vi.spyOn(api, "getMap").mockImplementation(async () => ({
      resolution: 0.25, width: 8, height: 8, data: new Array(64).fill(0), origin_x: -1, origin_y: -1,
      robot: { x: x++, y: 0, yaw_deg: 0 }, age_s: 0.1,
    }));
    vi.spyOn(api, "getCoverage").mockResolvedValue(EMPTY_COVERAGE);
    vi.spyOn(api, "getPath").mockResolvedValue(EMPTY_PATH);
    vi.spyOn(api, "getFrontiers").mockResolvedValue(EMPTY_FRONTIERS);
  }
  const controls = () => screen.getByTestId("trail-controls");
  const WAIT = { timeout: 4000 };

  it("collects the drone's positions, and Clear / Hide only change the display", async () => {
    mockMovingDrone();
    vi.spyOn(api, "getRadioStatus").mockResolvedValue(radioWith(7));
    render(<MapPanel telemetry={null} />);
    await waitFor(() => expect(controls()).toHaveTextContent(/flown path: [2-9] points \(ring = start\)/), WAIT);

    fireEvent.click(screen.getByRole("button", { name: "Clear trail" }));
    expect(controls()).toHaveTextContent("flown path: 0 points");

    fireEvent.click(screen.getByRole("button", { name: "Hide trail" }));
    expect(screen.getByRole("button", { name: "Show trail" })).toBeInTheDocument();
  }, 10000);

  it("starts a new trail when a new mission START is acknowledged, and keeps it over a reload", async () => {
    mockMovingDrone();
    const radio = vi.spyOn(api, "getRadioStatus").mockResolvedValue(radioWith(7));
    const first = render(<MapPanel telemetry={null} />);
    await waitFor(() => expect(controls()).toHaveTextContent(/flown path: [2-9] points/), WAIT);
    first.unmount();

    // reload during the same mission: the saved trail comes back
    render(<MapPanel telemetry={null} />);
    expect(await screen.findByTestId("trail-controls")).toHaveTextContent(/flown path: [3-9] points/);

    // new START (new nonce): the trail restarts from the next position
    radio.mockResolvedValue(radioWith(8));
    await waitFor(() => expect(controls()).toHaveTextContent(/flown path: 1 point(?!s)/), WAIT);
  }, 15000);

  it("still shows the map when radio status is unavailable (trail never resets)", async () => {
    mockMovingDrone();
    vi.spyOn(api, "getRadioStatus").mockRejectedValue(new Error("404"));
    render(<MapPanel telemetry={null} />);
    expect(await screen.findByTestId("map-canvas")).toBeInTheDocument();
    expect(screen.queryByText(/map fetch failed/)).not.toBeInTheDocument();
    expect(controls()).toHaveTextContent(/flown path: 1 point/);
  });
});
