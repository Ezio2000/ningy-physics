import type { Vector3, Vector3Like } from "@ningy/physics-math";

/**
 * Ray queries share one convention: the ray is `o + t d` for `t ∈ [0, maxT]`
 * with `d` not necessarily unit length; the result is the smallest hit `t`,
 * or -1 for no hit. A ray starting inside a solid returns `t = 0` and leaves
 * the normal at zero, because no surface was crossed. Normals point out of
 * the surface hit.
 */
export const NO_HIT = -1;

export function raySphere(
  origin: Vector3Like,
  direction: Vector3Like,
  center: Vector3Like,
  radius: number,
  maxT: number,
  normal?: Vector3,
): number {
  const mx = origin.x - center.x;
  const my = origin.y - center.y;
  const mz = origin.z - center.z;
  const c = mx * mx + my * my + mz * mz - radius * radius;
  if (c <= 0) {
    normal?.setZero();
    return 0;
  }
  const a = direction.x * direction.x + direction.y * direction.y + direction.z * direction.z;
  const b = mx * direction.x + my * direction.y + mz * direction.z;
  if (b >= 0 || a === 0) return NO_HIT;
  const discriminant = b * b - a * c;
  if (discriminant < 0) return NO_HIT;
  // Citardauq form −c/(−b + √D) equals (−b − √D)/a without cancellation.
  const t = c / (-b + Math.sqrt(discriminant));
  if (t > maxT) return NO_HIT;
  if (normal !== undefined) {
    normal.set(mx + t * direction.x, my + t * direction.y, mz + t * direction.z).scale(1 / radius);
  }
  return t;
}

/**
 * Slab test against `[min, max]`. Axes with a zero direction component reject
 * the ray unless the origin lies within that slab.
 */
export function rayAabb(
  origin: Vector3Like,
  direction: Vector3Like,
  min: Vector3Like,
  max: Vector3Like,
  maxT: number,
  normal?: Vector3,
): number {
  let tMin = 0;
  let tMax = maxT;
  let hitAxis = -1;
  let hitSign = 0;
  for (let axis = 0; axis < 3; axis++) {
    const o = axis === 0 ? origin.x : axis === 1 ? origin.y : origin.z;
    const d = axis === 0 ? direction.x : axis === 1 ? direction.y : direction.z;
    const lo = axis === 0 ? min.x : axis === 1 ? min.y : min.z;
    const hi = axis === 0 ? max.x : axis === 1 ? max.y : max.z;
    if (d === 0) {
      if (o < lo || o > hi) return NO_HIT;
      continue;
    }
    const inverse = 1 / d;
    let t1 = (lo - o) * inverse;
    let t2 = (hi - o) * inverse;
    let sign = -1;
    if (t1 > t2) {
      const t = t1;
      t1 = t2;
      t2 = t;
      sign = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      hitAxis = axis;
      hitSign = sign;
    }
    if (t2 < tMax) tMax = t2;
    if (tMin > tMax) return NO_HIT;
  }
  if (normal !== undefined) {
    normal.setZero();
    if (hitAxis >= 0) normal.setComponent(hitAxis, hitSign);
  }
  return tMin;
}

/**
 * Ray against a capsule: the set of points within `radius` of segment
 * `[a, b]`. Takes the earliest of the cylinder body hit (within the segment's
 * extent) and the two end-cap sphere hits, which avoids the division by zero
 * of closed-form solutions for rays parallel to the axis.
 */
export function rayCapsule(
  origin: Vector3Like,
  direction: Vector3Like,
  a: Vector3Like,
  b: Vector3Like,
  radius: number,
  maxT: number,
  normal?: Vector3,
): number {
  const bax = b.x - a.x;
  const bay = b.y - a.y;
  const baz = b.z - a.z;
  const oax = origin.x - a.x;
  const oay = origin.y - a.y;
  const oaz = origin.z - a.z;
  const baba = bax * bax + bay * bay + baz * baz;
  const bard = bax * direction.x + bay * direction.y + baz * direction.z;
  const baoa = bax * oax + bay * oay + baz * oaz;
  const rdoa = direction.x * oax + direction.y * oay + direction.z * oaz;
  const rdrd = direction.x * direction.x + direction.y * direction.y + direction.z * direction.z;
  const oaoa = oax * oax + oay * oay + oaz * oaz;

  // Origin inside: distance to the axis segment at most the radius.
  const along = baba > 0 ? Math.min(Math.max(baoa / baba, 0), 1) : 0;
  const px = oax - along * bax;
  const py = oay - along * bay;
  const pz = oaz - along * baz;
  if (px * px + py * py + pz * pz <= radius * radius) {
    normal?.setZero();
    return 0;
  }

  let best = NO_HIT;
  // Infinite cylinder: |(o + t d − a) × ba|² = r² |ba|², a quadratic in t.
  const qa = baba * rdrd - bard * bard;
  if (qa > 1e-12 * baba * rdrd) {
    const qb = baba * rdoa - baoa * bard;
    const qc = baba * oaoa - baoa * baoa - radius * radius * baba;
    const discriminant = qb * qb - qa * qc;
    if (discriminant >= 0) {
      const t = (-qb - Math.sqrt(discriminant)) / qa;
      const y = baoa + t * bard;
      if (t >= 0 && t <= maxT && y >= 0 && y <= baba) {
        best = t;
        if (normal !== undefined) {
          const s = y / baba;
          normal
            .set(
              oax + t * direction.x - s * bax,
              oay + t * direction.y - s * bay,
              oaz + t * direction.z - s * baz,
            )
            .scale(1 / radius);
        }
      }
    }
  }
  if (best >= 0) return best;
  const tA = raySphere(origin, direction, a, radius, maxT);
  const tB = raySphere(origin, direction, b, radius, maxT);
  let cap: Vector3Like;
  let t: number;
  if (tA >= 0 && (tB < 0 || tA <= tB)) {
    t = tA;
    cap = a;
  } else if (tB >= 0) {
    t = tB;
    cap = b;
  } else {
    return NO_HIT;
  }
  normal
    ?.set(
      origin.x + t * direction.x - cap.x,
      origin.y + t * direction.y - cap.y,
      origin.z + t * direction.z - cap.z,
    )
    .scale(1 / radius);
  return t;
}

/**
 * Möller–Trumbore ray/triangle test, two-sided. Writes barycentric `(u, v, w)`
 * of the hit (with `p = u a + v b + w c`) and the geometric normal facing the
 * ray origin when requested.
 */
export function rayTriangle(
  origin: Vector3Like,
  direction: Vector3Like,
  a: Vector3Like,
  b: Vector3Like,
  c: Vector3Like,
  maxT: number,
  normal?: Vector3,
  barycentric?: Vector3,
): number {
  const e1x = b.x - a.x;
  const e1y = b.y - a.y;
  const e1z = b.z - a.z;
  const e2x = c.x - a.x;
  const e2y = c.y - a.y;
  const e2z = c.z - a.z;
  const px = direction.y * e2z - direction.z * e2y;
  const py = direction.z * e2x - direction.x * e2z;
  const pz = direction.x * e2y - direction.y * e2x;
  const det = e1x * px + e1y * py + e1z * pz;
  if (Math.abs(det) < 1e-14) return NO_HIT;
  const inverse = 1 / det;
  const tx = origin.x - a.x;
  const ty = origin.y - a.y;
  const tz = origin.z - a.z;
  const v = (tx * px + ty * py + tz * pz) * inverse;
  if (v < 0 || v > 1) return NO_HIT;
  const qx = ty * e1z - tz * e1y;
  const qy = tz * e1x - tx * e1z;
  const qz = tx * e1y - ty * e1x;
  const w = (direction.x * qx + direction.y * qy + direction.z * qz) * inverse;
  if (w < 0 || v + w > 1) return NO_HIT;
  const t = (e2x * qx + e2y * qy + e2z * qz) * inverse;
  if (t < 0 || t > maxT) return NO_HIT;
  if (normal !== undefined) {
    normal.set(e1y * e2z - e1z * e2y, e1z * e2x - e1x * e2z, e1x * e2y - e1y * e2x);
    normal.normalize();
    if (normal.dot(direction) > 0) normal.negate();
  }
  barycentric?.set(1 - v - w, v, w);
  return t;
}

/** Ray against the plane `n·x = d`; hits from either side, parallel rays miss. */
export function rayPlane(
  origin: Vector3Like,
  direction: Vector3Like,
  planeNormal: Vector3Like,
  d: number,
  maxT: number,
): number {
  const denominator =
    planeNormal.x * direction.x + planeNormal.y * direction.y + planeNormal.z * direction.z;
  if (denominator === 0) return NO_HIT;
  const t =
    (d - (planeNormal.x * origin.x + planeNormal.y * origin.y + planeNormal.z * origin.z)) /
    denominator;
  return t >= 0 && t <= maxT ? t : NO_HIT;
}
