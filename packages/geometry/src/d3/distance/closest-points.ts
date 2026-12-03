import { type Vector3, type Vector3Like, clamp } from "@ningy/physics-math";

/**
 * Closest point to `p` on segment `[a, b]`; returns its parameter `t ∈ [0, 1]`
 * with `out = a + t (b − a)`. A degenerate segment returns `t = 0`.
 */
export function closestPointOnSegment(
  p: Vector3Like,
  a: Vector3Like,
  b: Vector3Like,
  out: Vector3,
): number {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const lengthSquared = abx * abx + aby * aby + abz * abz;
  const t =
    lengthSquared > 0
      ? clamp(((p.x - a.x) * abx + (p.y - a.y) * aby + (p.z - a.z) * abz) / lengthSquared, 0, 1)
      : 0;
  out.set(a.x + t * abx, a.y + t * aby, a.z + t * abz);
  return t;
}

/** Parameters of the closest points found by {@link closestPointsSegmentSegment}. */
export interface SegmentPairParameters {
  s: number;
  t: number;
}

/**
 * Closest points `c1 = p1 + s (q1 − p1)` and `c2 = p2 + t (q2 − p2)` between
 * two segments, following Ericson, Real-Time Collision Detection §5.1.9.
 * Handles degenerate (point) segments and parallel segments, for which an
 * arbitrary closest pair is chosen. Returns the squared distance.
 */
export function closestPointsSegmentSegment(
  p1: Vector3Like,
  q1: Vector3Like,
  p2: Vector3Like,
  q2: Vector3Like,
  c1: Vector3,
  c2: Vector3,
  parameters?: SegmentPairParameters,
): number {
  const d1x = q1.x - p1.x;
  const d1y = q1.y - p1.y;
  const d1z = q1.z - p1.z;
  const d2x = q2.x - p2.x;
  const d2y = q2.y - p2.y;
  const d2z = q2.z - p2.z;
  const rx = p1.x - p2.x;
  const ry = p1.y - p2.y;
  const rz = p1.z - p2.z;
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;
  const epsilon = 1e-12;
  let s: number;
  let t: number;
  if (a <= epsilon && e <= epsilon) {
    s = 0;
    t = 0;
  } else if (a <= epsilon) {
    s = 0;
    t = clamp(f / e, 0, 1);
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= epsilon) {
      t = 0;
      s = clamp(-c / a, 0, 1);
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denominator = a * e - b * b;
      // Parallel segments (denominator 0): pick s = 0 and let the clamps below fix t.
      s = denominator > epsilon * a * e ? clamp((b * f - c * e) / denominator, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }
  c1.set(p1.x + d1x * s, p1.y + d1y * s, p1.z + d1z * s);
  c2.set(p2.x + d2x * t, p2.y + d2y * t, p2.z + d2z * t);
  if (parameters !== undefined) {
    parameters.s = s;
    parameters.t = t;
  }
  return c1.distanceSquared(c2);
}

/**
 * Closest point to `p` on triangle `abc` by Voronoi region classification
 * (Ericson §5.1.5). Writes the point to `out` and, when given, its
 * barycentric weights `(u, v, w)` with `out = u a + v b + w c`.
 */
export function closestPointOnTriangle(
  p: Vector3Like,
  a: Vector3Like,
  b: Vector3Like,
  c: Vector3Like,
  out: Vector3,
  barycentric?: Vector3,
): void {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const acx = c.x - a.x;
  const acy = c.y - a.y;
  const acz = c.z - a.z;
  const apx = p.x - a.x;
  const apy = p.y - a.y;
  const apz = p.z - a.z;
  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) return weights(a, b, c, 1, 0, 0, out, barycentric);

  const bpx = p.x - b.x;
  const bpy = p.y - b.y;
  const bpz = p.z - b.z;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return weights(a, b, c, 0, 1, 0, out, barycentric);

  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    return weights(a, b, c, 1 - v, v, 0, out, barycentric);
  }

  const cpx = p.x - c.x;
  const cpy = p.y - c.y;
  const cpz = p.z - c.z;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return weights(a, b, c, 0, 0, 1, out, barycentric);

  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    return weights(a, b, c, 1 - w, 0, w, out, barycentric);
  }

  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return weights(a, b, c, 0, 1 - w, w, out, barycentric);
  }

  const denominator = 1 / (va + vb + vc);
  const v = vb * denominator;
  const w = vc * denominator;
  return weights(a, b, c, 1 - v - w, v, w, out, barycentric);
}

function weights(
  a: Vector3Like,
  b: Vector3Like,
  c: Vector3Like,
  u: number,
  v: number,
  w: number,
  out: Vector3,
  barycentric: Vector3 | undefined,
): void {
  out.set(u * a.x + v * b.x + w * c.x, u * a.y + v * b.y + w * c.y, u * a.z + v * b.z + w * c.z);
  barycentric?.set(u, v, w);
}

/**
 * Closest point to local point `p` on or inside a box of `halfExtents`
 * centred at the origin. Points inside map to themselves.
 */
export function closestPointOnBox(p: Vector3Like, halfExtents: Vector3Like, out: Vector3): Vector3 {
  return out.set(
    clamp(p.x, -halfExtents.x, halfExtents.x),
    clamp(p.y, -halfExtents.y, halfExtents.y),
    clamp(p.z, -halfExtents.z, halfExtents.z),
  );
}

/** Signed distance from `p` to the plane `n·x = d` (positive on the side `n` points to). */
export function signedDistanceToPlane(p: Vector3Like, normal: Vector3Like, d: number): number {
  return normal.x * p.x + normal.y * p.y + normal.z * p.z - d;
}

/** Scratch for {@link closestPointsSegmentBox}; module-private, never escapes a call. */
const BREAKPOINTS = new Float64Array(8);
const START = new Float64Array(3);
const DELTA = new Float64Array(3);
const HALF = new Float64Array(3);

/**
 * Exact closest points between segment `[p0, p1]` and the solid box of
 * `halfExtents` centred at the origin (local frame).
 *
 * The squared distance from p(t) = p0 + t·d to the box is Σᵢ (pᵢ(t) −
 * clamp(pᵢ(t), −hᵢ, hᵢ))², a convex piecewise quadratic whose pieces change
 * where pᵢ(t) = ±hᵢ. Between consecutive breakpoints the clamping pattern is
 * fixed, so the minimizer of each piece is found in closed form; the global
 * minimum is the best of at most seven pieces. Returns the squared distance
 * (0 when the segment touches or enters the box) and writes the closest
 * points; for intersecting segments `onSegment` is a point inside the box.
 * Allocation-free: it runs in the narrow phase every step.
 */
export function closestPointsSegmentBox(
  p0: Vector3Like,
  p1: Vector3Like,
  halfExtents: Vector3Like,
  onSegment: Vector3,
  onBox: Vector3,
): number {
  START[0] = p0.x;
  START[1] = p0.y;
  START[2] = p0.z;
  DELTA[0] = p1.x - p0.x;
  DELTA[1] = p1.y - p0.y;
  DELTA[2] = p1.z - p0.z;
  HALF[0] = halfExtents.x;
  HALF[1] = halfExtents.y;
  HALF[2] = halfExtents.z;
  let count = 0;
  BREAKPOINTS[count++] = 0;
  for (let axis = 0; axis < 3; axis++) {
    const delta = DELTA[axis]!;
    if (delta === 0) continue;
    const h = HALF[axis]!;
    const lower = (-h - START[axis]!) / delta;
    const upper = (h - START[axis]!) / delta;
    if (lower > 0 && lower < 1) BREAKPOINTS[count++] = lower;
    if (upper > 0 && upper < 1) BREAKPOINTS[count++] = upper;
  }
  BREAKPOINTS[count++] = 1;
  // Insertion sort: at most eight values.
  for (let i = 1; i < count; i++) {
    const value = BREAKPOINTS[i]!;
    let j = i - 1;
    while (j >= 0 && BREAKPOINTS[j]! > value) {
      BREAKPOINTS[j + 1] = BREAKPOINTS[j]!;
      j--;
    }
    BREAKPOINTS[j + 1] = value;
  }
  let bestT = 0;
  let bestDistance = Infinity;
  for (let k = 0; k + 1 < count && bestDistance > 0; k++) {
    const ta = BREAKPOINTS[k]!;
    const tb = BREAKPOINTS[k + 1]!;
    const mid = 0.5 * (ta + tb);
    // Axes violated on this piece contribute (s + t·d − c)², c the violated bound.
    let numerator = 0;
    let denominator = 0;
    for (let axis = 0; axis < 3; axis++) {
      const start = START[axis]!;
      const delta = DELTA[axis]!;
      const h = HALF[axis]!;
      const x = start + mid * delta;
      if (x >= -h && x <= h) continue;
      const c = x < -h ? -h : h;
      numerator -= (start - c) * delta;
      denominator += delta * delta;
    }
    const t = denominator > 0 ? clamp(numerator / denominator, ta, tb) : ta;
    const distance = boxDistanceSquared(
      START[0]! + t * DELTA[0]!,
      START[1]! + t * DELTA[1]!,
      START[2]! + t * DELTA[2]!,
      halfExtents,
    );
    if (distance < bestDistance) {
      bestDistance = distance;
      bestT = t;
    }
  }
  onSegment.set(
    START[0]! + bestT * DELTA[0]!,
    START[1]! + bestT * DELTA[1]!,
    START[2]! + bestT * DELTA[2]!,
  );
  closestPointOnBox(onSegment, halfExtents, onBox);
  return bestDistance;
}

function boxDistanceSquared(x: number, y: number, z: number, h: Vector3Like): number {
  const ex = x - clamp(x, -h.x, h.x);
  const ey = y - clamp(y, -h.y, h.y);
  const ez = z - clamp(z, -h.z, h.z);
  return ex * ex + ey * ey + ez * ez;
}
