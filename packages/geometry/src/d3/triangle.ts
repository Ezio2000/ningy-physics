import { Vector3 } from "@ningy/physics-math";
export type TriangleRegion = "a" | "b" | "c" | "ab" | "bc" | "ca" | "face";
export interface TriangleWitness {
  readonly point: Vector3;
  readonly weights: Vector3;
  readonly region: TriangleRegion;
}
export function closestOnSegment(
  a: Vector3,
  b: Vector3,
  p: Vector3,
): { point: Vector3; fraction: number } {
  const ab = Vector3.subtract(b, a),
    den = Vector3.dot(ab, ab),
    t = den ? Math.max(0, Math.min(1, Vector3.dot(Vector3.subtract(p, a), ab) / den)) : 0;
  return { point: Vector3.add(a, Vector3.scale(ab, t)), fraction: t };
}
/** Projection onto the unbounded triangle plane, with signed barycentric coordinates. */
export function barycentric3D(a: Vector3, b: Vector3, c: Vector3, p: Vector3): Vector3 {
  const ab = Vector3.subtract(b, a),
    ac = Vector3.subtract(c, a),
    ap = Vector3.subtract(p, a),
    n = Vector3.cross(ab, ac),
    den = Vector3.dot(n, n);
  if (!(den > 0)) throw new RangeError("Degenerate triangle");
  const v = Vector3.dot(Vector3.cross(ap, ac), n) / den,
    w = Vector3.dot(Vector3.cross(ab, ap), n) / den;
  return [1 - v - w, v, w];
}
/** Voronoi-region closest point for triangles, segments and collapsed vertices. */
export function closestOnTriangle(a: Vector3, b: Vector3, c: Vector3, p: Vector3): TriangleWitness {
  const ab = Vector3.subtract(b, a),
    ac = Vector3.subtract(c, a),
    normal = Vector3.cross(ab, ac),
    den = Vector3.dot(normal, normal);
  if (den > 0) {
    const weights = barycentric3D(a, b, c, p);
    if (weights.every((x) => x > 0))
      return {
        point: Vector3.add(
          a,
          Vector3.add(Vector3.scale(ab, weights[1]), Vector3.scale(ac, weights[2])),
        ),
        weights,
        region: "face",
      };
  }
  let best = Infinity,
    result: TriangleWitness | undefined;
  const vs = [a, b, c],
    regions = ["a", "b", "c", "ab", "bc", "ca"] as const;
  for (let i = 0; i < 3; i++) {
    const j = (i + 1) % 3,
      s = closestOnSegment(vs[i]!, vs[j]!, p),
      e = Vector3.subtract(s.point, p),
      d = Vector3.dot(e, e);
    if (d >= best) continue;
    best = d;
    const weights: [number, number, number] = [0, 0, 0];
    weights[i] = 1 - s.fraction;
    weights[j] = s.fraction;
    result = {
      point: s.point,
      weights,
      region: regions[s.fraction === 0 ? i : s.fraction === 1 ? j : 3 + i]!,
    };
  }
  return result!;
}
export function rayTriangle(
  origin: Vector3,
  direction: Vector3,
  a: Vector3,
  b: Vector3,
  c: Vector3,
  maxDistance = Infinity,
): number | undefined {
  const e = Vector3.subtract(b, a),
    f = Vector3.subtract(c, a),
    p = Vector3.cross(direction, f),
    det = Vector3.dot(e, p);
  if (det === 0) return;
  const s = Vector3.subtract(origin, a),
    u = Vector3.dot(s, p) / det;
  if (u < 0 || u > 1) return;
  const q = Vector3.cross(s, e),
    v = Vector3.dot(direction, q) / det;
  if (v < 0 || u + v > 1) return;
  const t = Vector3.dot(f, q) / det;
  return t >= 0 && t <= maxDistance ? t : undefined;
}
