import { StrictMath } from "@ningy/physics-core";
import { type Vector2, type Vector2Like, clamp } from "@ningy/physics-math";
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

/**
 * Ray against a convex polygon given by counter-clockwise `vertices` and
 * outward unit `normals` (packed xy, `count` of each), by clipping the ray
 * parameter interval against every edge half-plane (Cyrus–Beck). A ray
 * starting inside returns 0 with a zero normal.
 */
export function rayPolygon(
  origin: Vector2Like,
  direction: Vector2Like,
  vertices: ArrayLike<number>,
  normals: ArrayLike<number>,
  count: number,
  maxT: number,
  normal?: Vector2,
): number {
  let lower = 0;
  let upper = maxT;
  let edge = -1;
  for (let i = 0; i < count; i++) {
    const nx = normals[2 * i]!;
    const ny = normals[2 * i + 1]!;
    // Half-plane n·(x − v) ≤ 0 along the ray: numerator − t·denominator ≥ 0.
    const numerator = nx * (vertices[2 * i]! - origin.x) + ny * (vertices[2 * i + 1]! - origin.y);
    const denominator = nx * direction.x + ny * direction.y;
    if (denominator === 0) {
      if (numerator < 0) return NO_HIT;
      continue;
    }
    const t = numerator / denominator;
    if (denominator < 0) {
      if (t > lower) {
        lower = t;
        edge = i;
      }
    } else if (t < upper) {
      upper = t;
    }
    if (upper < lower) return NO_HIT;
  }
  if (normal !== undefined) {
    if (edge >= 0) normal.set(normals[2 * edge]!, normals[2 * edge + 1]!);
    else normal.setZero();
  }
  return lower;
}

/**
 * Ray against a 2D capsule (points within `radius` of segment `[a, b]`):
 * the earliest of the two offset side segments and the two end discs.
 */
export function rayCapsule2(
  origin: Vector2Like,
  direction: Vector2Like,
  a: Vector2Like,
  b: Vector2Like,
  radius: number,
  maxT: number,
  normal?: Vector2,
): number {
  const ex = b.x - a.x;
  const ey = b.y - a.y;
  const length = StrictMath.hypot(ex, ey);
  // Origin inside: distance to the core segment within the radius.
  const along =
    length > 0
      ? clamp(((origin.x - a.x) * ex + (origin.y - a.y) * ey) / (length * length), 0, 1)
      : 0;
  const px = origin.x - (a.x + along * ex);
  const py = origin.y - (a.y + along * ey);
  if (px * px + py * py <= radius * radius) {
    normal?.setZero();
    return 0;
  }
  let best = NO_HIT;
  if (length > 0) {
    const nx = ey / length;
    const ny = -ex / length;
    for (const side of [1, -1]) {
      const ox = side * nx * radius;
      const oy = side * ny * radius;
      const t = raySegment2(
        origin,
        direction,
        { x: a.x + ox, y: a.y + oy },
        { x: b.x + ox, y: b.y + oy },
        maxT,
      );
      if (t >= 0 && (best < 0 || t < best)) {
        best = t;
        normal?.set(side * nx, side * ny);
      }
    }
  }
  for (const cap of [a, b]) {
    const t = rayCircle(origin, direction, cap, radius, best >= 0 ? best : maxT);
    if (t >= 0 && (best < 0 || t < best)) {
      best = t;
      normal?.set(
        (origin.x + t * direction.x - cap.x) / radius,
        (origin.y + t * direction.y - cap.y) / radius,
      );
    }
  }
  return best;
}
