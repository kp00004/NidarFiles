import { describe, expect, it } from "vitest";
import {
  chasePose,
  expAlpha,
  lerpAngle,
  topFollowPose,
  topPose,
  v3,
  wrapAngle,
  yawFromQuat,
  zoomPose,
} from "./simCamera";

const yawQuat = (yaw: number) => ({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) });

describe("simCamera", () => {
  it("reads the heading of a Z-up body", () => {
    for (const yaw of [0, 0.7, Math.PI / 2, -2.5, 3.1]) {
      expect(yawFromQuat(yawQuat(yaw))).toBeCloseTo(yaw, 6);
    }
  });

  it("smooths angles the short way round", () => {
    expect(wrapAngle(3 * Math.PI)).toBeCloseTo(Math.PI, 6);
    // from +170 deg to -170 deg is +20 deg, not -340
    const a = (170 * Math.PI) / 180;
    const b = (-170 * Math.PI) / 180;
    expect(lerpAngle(a, b, 0.5)).toBeCloseTo(Math.PI, 6);
  });

  it("exponential smoothing: no jump, converges", () => {
    expect(expAlpha(0, 0.3)).toBe(0);
    expect(expAlpha(0.016, 0.3)).toBeGreaterThan(0);
    expect(expAlpha(0.016, 0.3)).toBeLessThan(0.1);
    expect(expAlpha(3, 0.3)).toBeGreaterThan(0.99);
    expect(expAlpha(0.016, 0)).toBe(1);
  });

  it("chase and zoom views sit above and behind the drone, looking down", () => {
    const drone = v3(2, 4, 1);
    for (const pose of [chasePose(drone, Math.PI / 2), zoomPose(drone, Math.PI / 2)]) {
      expect(pose.pos.z).toBeGreaterThanOrEqual(drone.z + 4); // above every 2.5 m wall
      expect(pose.pos.y).toBeLessThan(drone.y); // behind a north-facing drone
      expect(pose.pos.x).toBeCloseTo(drone.x, 6);
      const pitch = Math.atan2(pose.pos.z - pose.target.z, Math.hypot(pose.pos.x - pose.target.x, pose.pos.y - pose.target.y));
      expect((pitch * 180) / Math.PI).toBeGreaterThan(45); // steep: walls never block
    }
  });

  it("top view frames the whole maze", () => {
    const box = { min: v3(-0.5, 0.5, 0), max: v3(14.5, 15.5, 2.5) };
    const pose = topPose(box, 60, 1568 / 440);
    expect(pose.target.x).toBeCloseTo(7, 6);
    expect(pose.target.y).toBeCloseTo(8, 6);
    const half = Math.tan(Math.PI / 6);
    // the 15 m north-south extent fits the vertical field of view
    expect(((pose.pos.z - box.max.z) * half * 2)).toBeGreaterThan(15);
    // nearly straight down
    expect(Math.abs(pose.pos.y - pose.target.y)).toBeLessThan(pose.pos.z * 0.05);
  });

  it("top follow stays over the drone", () => {
    const p = topFollowPose(v3(3, 5, 1), 8);
    expect(p.pos.z).toBe(9);
    expect(p.target).toEqual(v3(3, 5, 1));
    expect(Math.abs(p.pos.x - 3)).toBeLessThan(0.01);
  });
});
