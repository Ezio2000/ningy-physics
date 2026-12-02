import type { Vector2, Vector2Like } from "@ningy/physics-math";
import { NO_HIT } from "../../d3/intersection/ray-intersections.js";

/** Ray `o + t d`, `t ∈ [0, maxT]`, against a disc; same conventions as the 3D queries. */
export function rayCircle(
  origin: Vector2Like,
  direction: Vector2Like,
  center: Vector2Like,
  radius: number,
  maxT: number,
  normal?: Vector2,
): number {
  const mx = origin.x - center.x;
  const my = origin.y - center.y;
  const c = mx * mx + my * my - radius * radius;
  if (c <= 0) {
    normal?.setZero();
    return 0;
  }
  const a = direction.x * direction.x + direction.y * direction.y;
  const b = mx * direction.x + my * direction.y;
  if (b >= 0 || a === 0) return NO_HIT;
  const discriminant = b * b - a * c;
  if (discriminant < 0) return NO_HIT;
  const t = c / (-b + Math.sqrt(discriminant));
  if (t > maxT) return NO_HIT;
  normal?.set((mx + t * direction.x) / radius, (my + t * direction.y) / radius);
  return t;
}

/**
 * Ray against segment `[a, b]`. Writes the segment normal facing the ray
 * origin. Collinear overlap is reported as a miss.
 */
export function raySegment2(
  origin: Vector2Like,
  direction: Vector2Like,
  a: Vector2Like,
  b: Vector2Like,
  maxT: number,
  normal?: Vector2,
): number {
  const ex = b.x - a.x;
  const ey = b.y - a.y;
  const denominator = direction.x * ey - direction.y * ex;
  if (denominator === 0) return NO_HIT;
  const ox = a.x - origin.x;
  const oy = a.y - origin.y;
  const t = (ox * ey - oy * ex) / denominator;
  const s = (ox * direction.y - oy * direction.x) / denominator;
  if (t < 0 || t > maxT || s < 0 || s > 1) return NO_HIT;
  if (normal !== undefined) {
    normal.set(ey, -ex);
    normal.normalize();
    if (normal.dot(direction) > 0) normal.negate();
  }
  return t;
}
