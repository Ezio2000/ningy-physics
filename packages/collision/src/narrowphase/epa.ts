import { closestOnTriangle, hullFaces, expandHull, type HullFace } from "@ningy/physics-geometry";
import { Vector3, orthonormalBasis } from "@ningy/physics-math";
import { SupportPair, vertex, type MinkowskiVertex } from "./support.js";
import type { Simplex } from "./simplex.js";
export interface Penetration {
  normal: Vector3;
  depth: number;
  points: readonly MinkowskiVertex[];
  weights: ArrayLike<number>;
  iterations: number;
  converged: boolean;
}
const origin: Vector3 = [0, 0, 0];
const position = (v: MinkowskiVertex): Vector3 => [v.x, v.y, v.z];
function lineHull(points: readonly Vector3[]): number[] {
  const sorted = Array.from({ length: points.length }, (_, i) => i).sort(
    (a, b) => points[a]![0] - points[b]![0] || points[a]![1] - points[b]![1],
  );
  const build = (order: readonly number[]) => {
    const list: number[] = [];
    for (const id of order) {
      const p = points[id]!;
      while (list.length > 1) {
        const a = points[list[list.length - 2]!]!,
          b = points[list[list.length - 1]!]!;
        if ((b[0] - a[0]) * (p[1] - a[1]) > (b[1] - a[1]) * (p[0] - a[0])) break;
        list.pop();
      }
      list.push(id);
    }
    list.pop();
    return list;
  };
  return [...build(sorted), ...build(sorted.reverse())];
}
function tangent(pair: SupportPair, s: Simplex, n: Vector3): Penetration {
  const dx = pair.b.x - pair.a.x,
    dy = pair.b.y - pair.a.y,
    dz = pair.b.z - pair.a.z,
    sign = n[0] * dx + n[1] * dy + n[2] * dz < 0 ? -1 : 1;
  return {
    normal: Vector3.scale(n, sign),
    depth: 0,
    points: s.points.slice(0, s.size),
    weights: s.weights,
    iterations: 0,
    converged: true,
  };
}
/** Expanding-polytope penetration in the core Minkowski difference. Rounded skins are applied by the caller. */
export function penetration(
  pair: SupportPair,
  s: Simplex,
  tol: number,
  limit: number,
): Penetration {
  const dim = pair.a.dimension,
    scale = Math.max(
      pair.a.radius,
      pair.b.radius,
      Math.hypot(pair.a.x - pair.b.x, pair.a.y - pair.b.y, pair.a.z - pair.b.z),
      Number.MIN_VALUE,
    ),
    eps = 64 * Number.EPSILON * scale;
  const vertices: MinkowskiVertex[] = [],
    points: Vector3[] = [];
  const insert = (v: MinkowskiVertex) => {
    if (points.some((p) => Math.hypot(p[0] - v.x, p[1] - v.y, p[2] - v.z) <= eps)) return false;
    vertices.push(v);
    points.push(position(v));
    return true;
  };
  const add = (x: number, y: number, z: number) => {
    const v = vertex();
    pair.write(x, y, z, v);
    return insert(v);
  };
  for (let i = 0; i < s.size; i++) insert(s.points[i]!);
  add(1, 0, 0);
  add(-1, 0, 0);
  add(0, 1, 0);
  add(0, -1, 0);
  if (dim === 3) {
    add(0, 0, 1);
    add(0, 0, -1);
  }
  const first = points[0]!,
    far = points.reduce((a, b) =>
      Vector3.length(Vector3.subtract(first, a)) >= Vector3.length(Vector3.subtract(first, b))
        ? a
        : b,
    ),
    line = Vector3.subtract(far, first);
  if (Vector3.length(line) <= eps) return tangent(pair, s, [1, 0, 0]);
  const u = Vector3.normalize(line);
  let normal: Vector3 = [0, 0, 0],
    max = 0;
  for (const p of points) {
    const cross = Vector3.cross(u, Vector3.subtract(p, first)),
      d = Vector3.length(cross);
    if (d > max) {
      max = d;
      normal = cross;
    }
  }
  if (max <= eps) {
    const n: Vector3 = dim === 2 ? [-u[1], u[0], 0] : orthonormalBasis(u)[0];
    return tangent(pair, s, n);
  }
  if (dim === 2) {
    let ring = lineHull(points),
      best = Infinity,
      edge = 0,
      n: Vector3 = [1, 0, 0],
      iterations = 0,
      done = false;
    for (; iterations <= limit; iterations++) {
      best = Infinity;
      for (let i = 0; i < ring.length; i++) {
        const a = points[ring[i]!]!,
          b = points[ring[(i + 1) % ring.length]!]!,
          x = b[1] - a[1],
          y = a[0] - b[0],
          len = Math.hypot(x, y),
          dist = (a[0] * x + a[1] * y) / len;
        if (dist < best) {
          best = dist;
          edge = i;
          n = [x / len, y / len, 0];
        }
      }
      const v = vertex();
      pair.write(...n, v);
      if (v.x * n[0] + v.y * n[1] - best <= tol) {
        done = true;
        break;
      }
      if (iterations === limit) break;
      if (!insert(v)) {
        done = true;
        break;
      }
      ring = lineHull(points);
    }
    const a = ring[edge]!,
      b = ring[(edge + 1) % ring.length]!,
      p = points[a]!,
      q = points[b]!,
      x = q[0] - p[0],
      y = q[1] - p[1],
      t = Math.max(0, Math.min(1, -(p[0] * x + p[1] * y) / (x * x + y * y)));
    return {
      depth: Math.max(0, best),
      normal: n,
      points: [vertices[a]!, vertices[b]!],
      weights: [1 - t, t],
      iterations,
      converged: done,
    };
  }
  normal = Vector3.normalize(normal);
  add(...normal);
  add(-normal[0], -normal[1], -normal[2]);
  if (points.every((p) => Math.abs(Vector3.dot(normal, Vector3.subtract(p, first))) <= eps))
    return tangent(pair, s, normal);
  const faces = hullFaces(points, eps),
    inside = Vector3.scale(
      points.reduce((a, b) => Vector3.add(a, b), origin),
      1 / points.length,
    );
  let face: HullFace = faces[0]!,
    best = 0,
    done = false,
    iterations = 0;
  for (; iterations <= limit; iterations++) {
    best = Infinity;
    for (const f of faces) {
      const d = Vector3.dot(f.normal, points[f.a]!);
      if (d < best) {
        best = d;
        face = f;
      }
    }
    const v = vertex();
    pair.write(...face.normal, v);
    const gap = v.x * face.normal[0] + v.y * face.normal[1] + v.z * face.normal[2] - best;
    if (gap <= tol) {
      done = true;
      break;
    }
    if (iterations === limit) break;
    if (!insert(v) || !expandHull(points, faces, points.length - 1, inside, eps)) {
      done = gap <= tol + eps;
      break;
    }
  }
  // Coplanar polygons can span several triangles. Select the one containing the normal projection.
  let chosen = face,
    witness = closestOnTriangle(points[face.a]!, points[face.b]!, points[face.c]!, origin),
    rad2 = Vector3.dot(witness.point, witness.point);
  for (const f of faces) {
    if (
      f === face ||
      Vector3.dot(f.normal, face.normal) < 1 - 1e-9 ||
      Math.abs(Vector3.dot(f.normal, points[f.a]!) - best) > Math.max(8 * eps, tol)
    )
      continue;
    const w = closestOnTriangle(points[f.a]!, points[f.b]!, points[f.c]!, origin),
      r = Vector3.dot(w.point, w.point);
    if (r < rad2) {
      rad2 = r;
      chosen = f;
      witness = w;
    }
  }
  return {
    depth: Math.max(0, best),
    normal: face.normal,
    points: [vertices[chosen.a]!, vertices[chosen.b]!, vertices[chosen.c]!],
    weights: witness.weights,
    iterations,
    converged: done,
  };
}
