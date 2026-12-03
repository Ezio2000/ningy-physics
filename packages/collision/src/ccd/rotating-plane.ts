import { Vector3, type Vector3 as Vec } from "@ningy/physics-math";
import type { OrientedBox } from "@ningy/physics-geometry";
import type { ConvexProxy } from "../narrowphase/support.js";
const tau = 2 * Math.PI;
/** First descending zero of C+vt+A cos(wt)+B sin(wt). The extrema partition each turn into monotone intervals. */
function crossing(c: number, v: number, a: number, b: number, w: number, limit: number): number {
  const r = Math.hypot(a, b),
    gap = (t: number) => c + v * t + a * Math.cos(w * t) + b * Math.sin(w * t);
  if (!r || !w) {
    const g = gap(0);
    return v < 0 && Math.max(0, -g / v) <= limit ? Math.max(0, -g / v) : Infinity;
  }
  const eps = 1e-12 * Math.max(1, r, Math.abs(c)),
    g0 = gap(0);
  if (g0 <= eps && v + w * b < -1e-9) return 0;
  let left = 0;
  if (c - r > 0) {
    if (v >= 0) return Infinity;
    left = (c - r) / -v;
    if (left > limit) return Infinity;
  }
  const period = tau / w,
    end = Math.min(limit, left + 2 * period);
  const boundaries = [left, end],
    phase = Math.atan2(b, a),
    ratio = v / (w * r);
  if (Math.abs(ratio) < 1) {
    const alpha = Math.asin(ratio);
    for (const offset of [phase + alpha, phase + Math.PI - alpha]) {
      let t = (offset + tau * Math.ceil((w * left - offset) / tau)) / w;
      for (let j = 0; j < 3 && t < end; j++, t += period) if (t > left) boundaries.push(t);
    }
  }
  boundaries.sort((x, y) => x - y);
  for (let i = 1; i < boundaries.length; i++) {
    let lo = boundaries[i - 1]!,
      hi = boundaries[i]!;
    const mid = (lo + hi) / 2;
    if (
      v + w * (-a * Math.sin(w * mid) + b * Math.cos(w * mid)) >= 0 ||
      gap(lo) < -eps ||
      gap(hi) > eps
    )
      continue;
    if (Math.abs(gap(hi)) <= eps && v + w * (-a * Math.sin(w * hi) + b * Math.cos(w * hi)) >= -1e-9)
      continue;
    for (let j = 0; j < 52; j++) {
      const t = (lo + hi) / 2;
      if (gap(t) > 0) lo = t;
      else hi = t;
    }
    return hi;
  }
  return Infinity;
}
export function boxCorners(box: OrientedBox): Vec[] {
  const out: Vec[] = [],
    u = box.axes;
  for (let bits = 0; bits < 1 << box.dimension; bits++) {
    const x = box.half[0]! * (bits & 1 ? 1 : -1),
      y = box.half[1]! * (bits & 2 ? 1 : -1),
      z = box.half[2]! * (bits & 4 ? 1 : -1);
    out.push([
      x * u[0]! + y * u[3]! + z * u[6]!,
      x * u[1]! + y * u[4]! + z * u[7]!,
      x * u[2]! + y * u[5]! + z * u[8]!,
    ]);
  }
  return out;
}
export function coreVertices(proxy: ConvexProxy, center: Vec): Vec[] | undefined {
  const p = proxy.shape;
  let points: (readonly number[])[];
  if ("vertices" in p) points = [...p.vertices];
  else if (p.kind === "capsule")
    points = [
      [0, -p.halfSegment, 0],
      [0, p.halfSegment, 0],
    ];
  else if (p.kind === "box") {
    points = [];
    for (let i = 0; i < 1 << proxy.dimension; i++)
      points.push([
        p.halfExtents[0] * (i & 1 ? 1 : -1),
        p.halfExtents[1] * (i & 2 ? 1 : -1),
        (p.halfExtents[2] ?? 0) * (i & 4 ? 1 : -1),
      ]);
  } else if (proxy.margin) points = [[0, 0, 0]];
  else return;
  const u = proxy.axes;
  return points.map((vertex) => {
    const x = vertex[0]! - proxy.center[0],
      y = vertex[1]! - proxy.center[1],
      z = (vertex[2] ?? 0) - proxy.center[2];
    return [
      proxy.x - center[0] + x * u[0]! + y * u[3]! + z * u[6]!,
      proxy.y - center[1] + x * u[1]! + y * u[4]! + z * u[7]!,
      proxy.z - center[2] + x * u[2]! + y * u[5]! + z * u[8]!,
    ];
  });
}
/** Project each material vertex of a constant-axis rigid rotation. Rounded cores subtract their spherical radius from centerGap. */
export function rotatingPlaneTime(
  vertices: readonly Vec[],
  n: Vec,
  omega: Vec,
  centerGap: number,
  normalVelocity: number,
  limit: number,
): number {
  const speed = Vector3.length(omega);
  if (!speed) throw new RangeError("Expected nonzero angular velocity");
  const axis = Vector3.scale(omega, 1 / speed);
  let earliest = Infinity;
  for (const r of vertices) {
    const axial = Vector3.dot(axis, r) * Vector3.dot(n, axis);
    earliest = Math.min(
      earliest,
      crossing(
        centerGap + axial,
        normalVelocity,
        Vector3.dot(n, r) - axial,
        Vector3.dot(n, Vector3.cross(axis, r)),
        speed,
        Math.min(limit, earliest),
      ),
    );
  }
  return earliest;
}
