import { type Vector2, type Vector2Like, clamp } from "@ningy/physics-math";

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
