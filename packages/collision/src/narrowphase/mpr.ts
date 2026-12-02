import { Vector3 } from "@ningy/physics-math";
import { barycentric3D, hullFaces, supportPoint } from "@ningy/physics-geometry";
import { ConvexQuery } from "./gjk.js";
import type { ConvexSupport } from "./support.js";
interface Portal {
  points: readonly Vector3[];
  normal: Vector3;
  fraction: number;
}
const axes: readonly Vector3[] = [
  [1, 0, 0],
  [-1, 0, 0],
  [0, 1, 0],
  [0, -1, 0],
  [0, 0, 1],
  [0, 0, -1],
];
function portal(v: readonly Vector3[], inside: Vector3, ray: Vector3): Portal | undefined {
  const a = v[0]!,
    e = Vector3.subtract(v[1]!, a),
    raw: Vector3 = v.length === 3 ? Vector3.cross(e, Vector3.subtract(v[2]!, a)) : [e[1], -e[0], 0],
    len = Vector3.length(raw);
  if (!len) return;
  let n = Vector3.scale(raw, 1 / len),
    offset = Vector3.dot(n, Vector3.subtract(a, inside));
  if (offset < 0) {
    offset = -offset;
    n = Vector3.scale(n, -1);
  }
  const denominator = Vector3.dot(n, ray);
  if (denominator <= 0 || offset <= 0) return;
  const t = offset / denominator,
    hit = Vector3.add(inside, Vector3.scale(ray, t));
  if (v.length === 3) {
    const w = barycentric3D(a, v[1]!, v[2]!, hit);
    if (w.some((x) => x < -1e-10)) return;
  } else {
    const s = Vector3.dot(e, Vector3.subtract(hit, a)) / Vector3.dot(e, e);
    if (s < -1e-10 || s > 1 + 1e-10) return;
  }
  return { points: v, normal: n, fraction: t };
}
export interface PortalResult {
  readonly intersects: boolean;
  readonly iterations: number;
  readonly converged: boolean;
}
/** Minkowski portal refinement, intersecting the ray from a known interior point toward the origin. */
export function portalIntersection(
  a: ConvexSupport,
  b: ConvexSupport,
  query = new ConvexQuery(),
): PortalResult {
  if (a.dimension !== b.dimension) throw new RangeError("Convex query dimensions differ");
  const dim = a.dimension,
    pa = supportPoint(),
    pb = supportPoint(),
    tol = query.tolerance;
  const support = (d: Vector3): Vector3 => {
    a.support(...d, pa);
    b.support(-d[0], -d[1], -d[2], pb);
    const r = (a.margin + b.margin) / Vector3.length(d);
    return [
      a.x - b.x + pa.x - pb.x + r * d[0],
      a.y - b.y + pa.y - pb.y + r * d[1],
      a.z - b.z + pa.z - pb.z + r * d[2],
    ];
  };
  const points = axes.slice(0, dim * 2).map(support),
    inside = Vector3.scale(points.reduce(Vector3.add), 1 / points.length),
    ray = Vector3.scale(inside, -1),
    length = Vector3.length(ray);
  if (length <= tol) return { intersects: true, iterations: 0, converged: true };
  let iterations = 0;
  const degenerate = () => {
    const d = query.distance(a, b);
    return { intersects: d.distance <= tol, iterations, converged: d.converged };
  };
  let current: Portal | undefined;
  const choose = (face: readonly Vector3[]) => {
    const next = portal(face, inside, ray);
    if (next && (!current || next.fraction > current.fraction)) current = next;
  };
  if (dim === 2) {
    const sorted = points
      .slice()
      .sort(
        (p, q) =>
          Math.atan2(p[1] - inside[1], p[0] - inside[0]) -
          Math.atan2(q[1] - inside[1], q[0] - inside[0]),
      );
    for (let i = 0; i < sorted.length; i++) choose([sorted[i]!, sorted[(i + 1) % sorted.length]!]);
  } else {
    const epsilon = 64 * Number.EPSILON * Math.max(a.radius, b.radius, Number.MIN_VALUE);
    // Sampled support can be planar for flat input geometry. The distance simplex handles that rank.
    const u = Vector3.subtract(points[1]!, points[0]!),
      v = Vector3.subtract(points[3]!, points[2]!),
      w = Vector3.subtract(points[5]!, points[4]!);
    if (Math.abs(Vector3.dot(Vector3.cross(u, v), w)) <= epsilon ** 3) return degenerate();
    for (const f of hullFaces(points, epsilon)) choose([points[f.a]!, points[f.b]!, points[f.c]!]);
  }
  for (; iterations < query.iterations; iterations++) {
    const p: Portal | undefined = current;
    if (!p) return degenerate();
    if ((1 - p.fraction) * length <= tol) return { intersects: true, iterations, converged: true };
    const next = support(p.normal),
      upper = Vector3.dot(p.normal, next);
    if (upper < -tol) return { intersects: false, iterations, converged: true };
    if (upper - Vector3.dot(p.normal, p.points[0]!) <= tol)
      return {
        intersects: upper >= -tol && Vector3.dot(p.normal, p.points[0]!) >= -tol,
        iterations,
        converged: true,
      };
    current = undefined;
    for (let i = 0; i < p.points.length; i++) {
      const face = [...p.points];
      face[i] = next;
      choose(face);
    }
    if (!current || (current as Portal).fraction <= p.fraction + Number.EPSILON)
      return degenerate();
  }
  return degenerate();
}
