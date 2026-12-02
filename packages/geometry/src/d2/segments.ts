import { Vector2, checkVector } from "@ningy/physics-math";
import { nonnegative } from "@ningy/physics-core";
import type { TriangleRegion } from "../d3/triangle.js";
export interface Segment<V> {
  readonly a: V;
  readonly b: V;
}
export interface Ray<V> {
  readonly origin: V;
  readonly direction: V;
}
export function closestOnSegment2D(
  a: Vector2,
  b: Vector2,
  p: Vector2,
): { point: Vector2; fraction: number } {
  const x = b[0] - a[0],
    y = b[1] - a[1],
    den = x * x + y * y,
    t = den ? Math.max(0, Math.min(1, ((p[0] - a[0]) * x + (p[1] - a[1]) * y) / den)) : 0;
  return { point: [a[0] + t * x, a[1] + t * y], fraction: t };
}
export function barycentric2D(
  a: Vector2,
  b: Vector2,
  c: Vector2,
  p: Vector2,
): readonly [number, number, number] {
  const u = Vector2.subtract(b, a),
    v = Vector2.subtract(c, a),
    q = Vector2.subtract(p, a),
    det = Vector2.cross(u, v);
  if (!det) throw new RangeError("Degenerate planar triangle");
  const y = Vector2.cross(q, v) / det,
    z = Vector2.cross(u, q) / det;
  return [1 - y - z, y, z];
}
export function closestOnTriangle2D(
  a: Vector2,
  b: Vector2,
  c: Vector2,
  p: Vector2,
): { point: Vector2; weights: readonly [number, number, number]; region: TriangleRegion } {
  const pts = [a, b, c] as const,
    names = ["a", "b", "c"] as const,
    edges = ["ab", "bc", "ca"] as const;
  if (Vector2.cross(Vector2.subtract(b, a), Vector2.subtract(c, a))) {
    const w = barycentric2D(a, b, c, p);
    if (w.every((x) => x > 0)) return { point: [...p], weights: w, region: "face" };
  }
  let best = Infinity,
    out: { point: Vector2; weights: [number, number, number]; region: TriangleRegion } = {
      point: a,
      weights: [1, 0, 0],
      region: "a",
    };
  for (let i = 0; i < 3; i++) {
    const j = (i + 1) % 3,
      { point, fraction } = closestOnSegment2D(pts[i]!, pts[j]!, p),
      q = Vector2.subtract(point, p),
      d = Vector2.dot(q, q);
    if (d >= best) continue;
    const w: [number, number, number] = [0, 0, 0];
    w[i] = 1 - fraction;
    w[j] = fraction;
    out = {
      point,
      weights: w,
      region: fraction === 0 ? names[i]! : fraction === 1 ? names[j]! : edges[i]!,
    };
    best = d;
  }
  return out;
}
export type SegmentIntersection =
  | { readonly kind: "point"; readonly point: Vector2 }
  | { readonly kind: "overlap"; readonly segment: Segment<Vector2> };
/** Inclusive intersection, including collinear overlap and zero-length segments. */
export function intersectSegments2D(
  A: Segment<Vector2>,
  B: Segment<Vector2>,
  tolerance = 1e-12,
): SegmentIntersection | undefined {
  nonnegative(tolerance, "segment tolerance");
  for (const p of [A.a, A.b, B.a, B.b]) checkVector(p, 2, "segment endpoint");
  const r = Vector2.subtract(A.b, A.a),
    s = Vector2.subtract(B.b, B.a),
    p = Vector2.subtract(B.a, A.a),
    ra = Vector2.length(r),
    sb = Vector2.length(s);
  if (ra <= tolerance || sb <= tolerance) {
    const [point, segment] = ra <= tolerance ? ([A.a, B] as const) : ([B.a, A] as const);
    const q = closestOnSegment2D(segment.a, segment.b, point);
    return Vector2.length(Vector2.subtract(q.point, point)) <= tolerance
      ? { kind: "point", point: [...point] }
      : undefined;
  }
  const cross = Vector2.cross(r, s),
    at = (t: number) => Vector2.add(A.a, Vector2.scale(r, t));
  if (Math.abs(cross) > tolerance * Math.max(ra, sb)) {
    const t = Vector2.cross(p, s) / cross,
      u = Vector2.cross(p, r) / cross;
    return t >= -tolerance / ra &&
      t <= 1 + tolerance / ra &&
      u >= -tolerance / sb &&
      u <= 1 + tolerance / sb
      ? { kind: "point", point: at(Math.max(0, Math.min(1, t))) }
      : undefined;
  }
  if (Math.abs(Vector2.cross(p, r)) > tolerance * ra) return;
  const t0 = Vector2.dot(p, r) / (ra * ra),
    t1 = t0 + Vector2.dot(s, r) / (ra * ra),
    lo = Math.max(0, Math.min(t0, t1)),
    hi = Math.min(1, Math.max(t0, t1));
  if (hi + tolerance / ra < lo) return;
  return (hi - lo) * ra <= tolerance
    ? { kind: "point", point: at((lo + hi) / 2) }
    : { kind: "overlap", segment: { a: at(lo), b: at(hi) } };
}
