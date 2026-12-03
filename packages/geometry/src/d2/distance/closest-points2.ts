import { Vector2, type Vector2Like, clamp } from "@ningy/physics-math";

/** Closest point to `p` on segment `[a, b]`; returns its parameter `t ∈ [0, 1]`. */
export function closestPointOnSegment2(
  p: Vector2Like,
  a: Vector2Like,
  b: Vector2Like,
  out: Vector2,
): number {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const lengthSquared = abx * abx + aby * aby;
  const t =
    lengthSquared > 0 ? clamp(((p.x - a.x) * abx + (p.y - a.y) * aby) / lengthSquared, 0, 1) : 0;
  out.set(a.x + t * abx, a.y + t * aby);
  return t;
}

/** Result of {@link segmentDistance2}; reused by callers to avoid allocation. */
export class SegmentDistance2 {
  /** Parameter of the closest point on the first segment, in [0, 1]. */
  fraction1 = 0;
  /** Parameter of the closest point on the second segment, in [0, 1]. */
  fraction2 = 0;
  distanceSquared = 0;
  readonly closest1 = new Vector2();
  readonly closest2 = new Vector2();
}

/**
 * Closest points between segments `[p1, q1]` and `[p2, q2]` (Ericson
 * §5.1.9 in 2D). Exposes the fractions so callers can tell vertex–vertex
 * from edge configurations, which planar contact generation relies on.
 */
export function segmentDistance2(
  p1: Vector2Like,
  q1: Vector2Like,
  p2: Vector2Like,
  q2: Vector2Like,
  out: SegmentDistance2,
): SegmentDistance2 {
  const d1x = q1.x - p1.x;
  const d1y = q1.y - p1.y;
  const d2x = q2.x - p2.x;
  const d2y = q2.y - p2.y;
  const rx = p1.x - p2.x;
  const ry = p1.y - p2.y;
  const a = d1x * d1x + d1y * d1y;
  const e = d2x * d2x + d2y * d2y;
  const f = d2x * rx + d2y * ry;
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
    const c = d1x * rx + d1y * ry;
    if (e <= epsilon) {
      t = 0;
      s = clamp(-c / a, 0, 1);
    } else {
      const b = d1x * d2x + d1y * d2y;
      const denominator = a * e - b * b;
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
  out.fraction1 = s;
  out.fraction2 = t;
  out.closest1.set(p1.x + s * d1x, p1.y + s * d1y);
  out.closest2.set(p2.x + t * d2x, p2.y + t * d2y);
  const dx = out.closest2.x - out.closest1.x;
  const dy = out.closest2.y - out.closest1.y;
  out.distanceSquared = dx * dx + dy * dy;
  return out;
}
