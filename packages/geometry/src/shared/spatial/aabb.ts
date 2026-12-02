import { Vector3, checkVector, type Vector2 } from "@ningy/physics-math";
export interface Aabb {
  readonly minX: number;
  readonly minY: number;
  readonly minZ: number;
  readonly maxX: number;
  readonly maxY: number;
  readonly maxZ: number;
}
export function aabb3D(min: Vector3, max: Vector3): Aabb {
  checkVector(min, 3, "minimum");
  checkVector(max, 3, "maximum");
  if (min.some((n, i) => n > max[i]!)) throw new RangeError("Reversed bounds");
  return { minX: min[0], minY: min[1], minZ: min[2], maxX: max[0], maxY: max[1], maxZ: max[2] };
}
export function aabb2D(min: Vector2, max: Vector2): Aabb {
  return aabb3D([min[0], min[1], 0], [max[0], max[1], 0]);
}
export function intersectsAabb(a: Aabb, b: Aabb): boolean {
  return (
    a.minX <= b.maxX &&
    b.minX <= a.maxX &&
    a.minY <= b.maxY &&
    b.minY <= a.maxY &&
    a.minZ <= b.maxZ &&
    b.minZ <= a.maxZ
  );
}
export function containsAabb(a: Aabb, b: Aabb): boolean {
  return (
    a.minX <= b.minX &&
    a.maxX >= b.maxX &&
    a.minY <= b.minY &&
    a.maxY >= b.maxY &&
    a.minZ <= b.minZ &&
    a.maxZ >= b.maxZ
  );
}
export function unionAabb(a: Aabb, b: Aabb): Aabb {
  return {
    minX: Math.min(a.minX, b.minX),
    minY: Math.min(a.minY, b.minY),
    minZ: Math.min(a.minZ, b.minZ),
    maxX: Math.max(a.maxX, b.maxX),
    maxY: Math.max(a.maxY, b.maxY),
    maxZ: Math.max(a.maxZ, b.maxZ),
  };
}
/** Direction need not be normalized. Return the entering ray parameter, or Infinity for a miss. */
export function rayAabb(b: Aabb, p: Vector3, v: Vector3, limit = Infinity): number {
  let near = 0,
    far = limit;
  for (let i = 0; i < 3; i++) {
    const low = i === 0 ? b.minX : i === 1 ? b.minY : b.minZ,
      high = i === 0 ? b.maxX : i === 1 ? b.maxY : b.maxZ,
      d = v[i]!,
      x = p[i]!;
    if (d === 0) {
      if (x < low || x > high) return Infinity;
      continue;
    }
    const a = (low - x) / d,
      c = (high - x) / d;
    near = Math.max(near, Math.min(a, c));
    far = Math.min(far, Math.max(a, c));
    if (near > far) return Infinity;
  }
  return near;
}
export function squaredDistanceToAabb(b: Aabb, p: Vector3): number {
  const x = Math.max(0, b.minX - p[0], p[0] - b.maxX),
    y = Math.max(0, b.minY - p[1], p[1] - b.maxY),
    z = Math.max(0, b.minZ - p[2], p[2] - b.maxZ);
  return x * x + y * y + z * z;
}
export function boundsOf(points: readonly Vector3[]): Aabb {
  if (!points.length) throw new RangeError("No points for bounds");
  let minX = Infinity,
    minY = Infinity,
    minZ = Infinity,
    maxX = -Infinity,
    maxY = -Infinity,
    maxZ = -Infinity;
  for (const p of points) {
    checkVector(p, 3, "point");
    minX = Math.min(minX, p[0]);
    minY = Math.min(minY, p[1]);
    minZ = Math.min(minZ, p[2]);
    maxX = Math.max(maxX, p[0]);
    maxY = Math.max(maxY, p[1]);
    maxZ = Math.max(maxZ, p[2]);
  }
  return { minX, minY, minZ, maxX, maxY, maxZ };
}
export interface BoundingSphere {
  readonly center: Vector3;
  readonly radius: number;
}
/** Ritter bounding sphere; every input point is enclosed with one expansion pass. */
export function boundingSphere(points: readonly Vector3[]): BoundingSphere {
  const bounds = boundsOf(points),
    len = [bounds.maxX - bounds.minX, bounds.maxY - bounds.minY, bounds.maxZ - bounds.minZ],
    axis = len.indexOf(Math.max(...len));
  let a = points[0]!,
    b = a;
  for (const p of points) {
    if (p[axis]! < a[axis]!) a = p;
    if (p[axis]! > b[axis]!) b = p;
  }
  let center = Vector3.add(a, Vector3.scale(Vector3.subtract(b, a), 0.5)),
    radius = Vector3.length(Vector3.subtract(a, b)) / 2;
  for (const p of points) {
    const offset = Vector3.subtract(p, center),
      distance = Vector3.length(offset);
    if (distance <= radius) continue;
    const next = (distance + radius) / 2;
    center = Vector3.add(center, Vector3.scale(offset, (next - radius) / distance));
    radius = next;
  }
  return { center, radius };
}
/** Bound every intermediate position in a linear translation. */
export function sweptAabb(b: Aabb, d: Vector3): Aabb {
  return {
    minX: b.minX + Math.min(0, d[0]),
    minY: b.minY + Math.min(0, d[1]),
    minZ: b.minZ + Math.min(0, d[2]),
    maxX: b.maxX + Math.max(0, d[0]),
    maxY: b.maxY + Math.max(0, d[1]),
    maxZ: b.maxZ + Math.max(0, d[2]),
  };
}
export function expandedAabb(b: Aabb, margin: number): Aabb {
  if (!(margin >= 0) || !Number.isFinite(margin)) throw new RangeError("Invalid AABB margin");
  return {
    minX: b.minX - margin,
    minY: b.minY - margin,
    minZ: b.minZ - margin,
    maxX: b.maxX + margin,
    maxY: b.maxY + margin,
    maxZ: b.maxZ + margin,
  };
}
