import { StrictMath } from "@ningy/physics-core";
import type { Vector3, Vector3Like } from "@ningy/physics-math";

/**
 * Support mappings `S(d) = argmax_{x ∈ C} d·x` of convex shapes in their
 * local frames. GJK, EPA and MPR only need this function, so any convex
 * shape that provides one gains collision and distance queries. Ties are
 * broken toward the positive side so results are deterministic.
 */

export function supportSphere(radius: number, direction: Vector3Like, out: Vector3): Vector3 {
  const length = StrictMath.hypot(direction.x, direction.y, direction.z);
  if (length === 0) return out.set(radius, 0, 0);
  const s = radius / length;
  return out.set(direction.x * s, direction.y * s, direction.z * s);
}

export function supportBox(
  halfExtents: Vector3Like,
  direction: Vector3Like,
  out: Vector3,
): Vector3 {
  return out.set(
    direction.x < 0 ? -halfExtents.x : halfExtents.x,
    direction.y < 0 ? -halfExtents.y : halfExtents.y,
    direction.z < 0 ? -halfExtents.z : halfExtents.z,
  );
}

/** Capsule along the local Y axis: segment `[−h, h]` swept by `radius`. */
export function supportCapsule(
  halfHeight: number,
  radius: number,
  direction: Vector3Like,
  out: Vector3,
): Vector3 {
  supportSphere(radius, direction, out);
  out.y += direction.y < 0 ? -halfHeight : halfHeight;
  return out;
}

/** Cylinder along the local Y axis with half height `h` and `radius`. */
export function supportCylinder(
  halfHeight: number,
  radius: number,
  direction: Vector3Like,
  out: Vector3,
): Vector3 {
  const radial = StrictMath.hypot(direction.x, direction.z);
  const y = direction.y < 0 ? -halfHeight : halfHeight;
  if (radial === 0) return out.set(radius, y, 0);
  const s = radius / radial;
  return out.set(direction.x * s, y, direction.z * s);
}

/**
 * Point set `points` (packed xyz). Linear scan; hill climbing over adjacency
 * is an optimization for large hulls, not needed at typical hull sizes.
 */
export function supportPoints(
  points: ArrayLike<number>,
  count: number,
  direction: Vector3Like,
  out: Vector3,
): Vector3 {
  let best = 0;
  let bestDot = -Infinity;
  for (let i = 0; i < count; i++) {
    const d =
      points[3 * i]! * direction.x +
      points[3 * i + 1]! * direction.y +
      points[3 * i + 2]! * direction.z;
    if (d > bestDot) {
      bestDot = d;
      best = i;
    }
  }
  return out.set(points[3 * best]!, points[3 * best + 1]!, points[3 * best + 2]!);
}
