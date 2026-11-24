// Camera maths for the Gazebo 3D sim panel (Sim3DPanel). Pure functions on
// plain {x, y, z} values so they are testable without three.js; the panel
// copies the results onto gzweb's THREE camera / OrbitControls target.
// Gazebo world: Z up, X east, Y north; yaw 0 = +X.

export type V3 = { x: number; y: number; z: number };
export type Quat = { x: number; y: number; z: number; w: number };
export type Pose = { pos: V3; target: V3 };
export type Box = { min: V3; max: V3 };

export const v3 = (x: number, y: number, z: number): V3 => ({ x, y, z });

/** Heading (rad) of a Z-up body from its quaternion. */
export function yawFromQuat(q: Quat): number {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

/** Wrap to (-pi, pi]. */
export function wrapAngle(a: number): number {
  let r = a % (2 * Math.PI);
  if (r <= -Math.PI) r += 2 * Math.PI;
  if (r > Math.PI) r -= 2 * Math.PI;
  return r;
}

/** Fraction to move this frame for exponential smoothing with time constant tau (s). */
export function expAlpha(dtSec: number, tauSec: number): number {
  if (tauSec <= 0) return 1;
  return 1 - Math.exp(-Math.max(0, dtSec) / tauSec);
}

export function lerpV(a: V3, b: V3, t: number): V3 {
  return v3(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
}

/** Angle smoothing along the short way round. */
export function lerpAngle(a: number, b: number, t: number): number {
  return wrapAngle(a + wrapAngle(b - a) * t);
}

export function dist(a: V3, b: V3): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

/**
 * Above-and-behind view of the drone: `back` m behind it along `heading`,
 * `up` m above it, looking at a point `ahead` m in front of it (so the
 * camera looks down at ~atan(up / (back + ahead)) and walls never block).
 */
export function chasePose(drone: V3, heading: number, back = 2.5, up = 5, ahead = 0.8): Pose {
  const c = Math.cos(heading);
  const s = Math.sin(heading);
  return {
    pos: v3(drone.x - back * c, drone.y - back * s, drone.z + up),
    target: v3(drone.x + ahead * c, drone.y + ahead * s, drone.z),
  };
}

/** One-shot "Zoom to drone": a little further back/up than the chase view. */
export function zoomPose(drone: V3, heading: number): Pose {
  return chasePose(drone, heading, 3, 5, 0.3);
}

/**
 * Straight-down view of a box (the maze), north up. A small southward
 * offset keeps the camera off the exact vertical (gzweb's camera is Z-up,
 * and a perfectly vertical look-at has no defined "up").
 */
export function topPose(box: Box, fovDeg = 60, aspect = 2, margin = 1.15): Pose {
  const cx = (box.min.x + box.max.x) / 2;
  const cy = (box.min.y + box.max.y) / 2;
  const w = Math.max(1, box.max.x - box.min.x);
  const h = Math.max(1, box.max.y - box.min.y);
  const half = Math.tan(((fovDeg * Math.PI) / 180) / 2);
  // vertical fov covers the north-south extent, horizontal = vertical * aspect
  const needV = (h * margin) / 2 / half;
  const needH = (w * margin) / 2 / (half * Math.max(0.2, aspect));
  const height = Math.max(needV, needH) + box.max.z;
  return { pos: v3(cx, cy - height * 0.02, height), target: v3(cx, cy, 0) };
}

/** Straight-down chase from `height` m above the drone, north up. */
export function topFollowPose(drone: V3, height = 8): Pose {
  return { pos: v3(drone.x, drone.y - height * 0.02, drone.z + height), target: v3(drone.x, drone.y, drone.z) };
}
