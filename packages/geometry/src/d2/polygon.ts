import { checkVector, Vector2 } from "@ningy/physics-math";
export interface ConvexPolygon {
  readonly kind: "polygon";
  readonly vertices: readonly Vector2[];
}
function orient(a: Vector2, b: Vector2, c: Vector2): number {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}
function area(p: readonly Vector2[]): number {
  let v = 0;
  for (let i = 1; i + 1 < p.length; i++) v += orient(p[0]!, p[i]!, p[i + 1]!);
  return v / 2;
}
/** Monotone-chain convex hull. Collinear boundary points reduce to their extremities. */
export function convexHull2D(input: readonly Vector2[]): ConvexPolygon {
  if (input.length < 3) throw new RangeError("A convex polygon needs three points");
  for (const p of input) checkVector(p, 2, "point");
  const sorted = [...input]
    .sort((a, b) => a[0] - b[0] || a[1] - b[1])
    .filter((x, i, a) => i === 0 || x[0] !== a[i - 1]![0] || x[1] !== a[i - 1]![1]);
  const chain = (points: readonly Vector2[]) => {
    const half: Vector2[] = [];
    for (const p of points) {
      while (half.length >= 2 && orient(half[half.length - 2]!, half[half.length - 1]!, p) <= 0)
        half.pop();
      half.push(p);
    }
    half.pop();
    return half;
  };
  const vertices = [...chain(sorted), ...chain([...sorted].reverse())];
  if (vertices.length < 3) throw new RangeError("Collinear polygon");
  return Object.freeze({
    kind: "polygon",
    vertices: Object.freeze(vertices.map((v) => Object.freeze([v[0], v[1]] as const))),
  });
}
export function pointInConvexPolygon(vertices: readonly Vector2[], p: Vector2): boolean {
  for (let i = 0; i < vertices.length; i++)
    if (orient(vertices[i]!, vertices[(i + 1) % vertices.length]!, p) < 0) return false;
  return true;
}
/** Clip a convex boundary by a half-plane n·x <= offset using Sutherland–Hodgman. */
export function clipPolygon2D(
  polygon: readonly Vector2[],
  normal: Vector2,
  offset: number,
): Vector2[] {
  const out: Vector2[] = [];
  if (!polygon.length) return out;
  let previous = polygon[polygon.length - 1]!,
    a = Vector2.dot(previous, normal) - offset;
  for (const current of polygon) {
    const b = Vector2.dot(current, normal) - offset;
    if ((a < 0 && b > 0) || (b < 0 && a > 0)) {
      const t = a / (a - b);
      out.push([
        previous[0] + t * (current[0] - previous[0]),
        previous[1] + t * (current[1] - previous[1]),
      ]);
    }
    if (b <= 0) out.push(current);
    previous = current;
    a = b;
  }
  return out;
}
function onSegment(a: Vector2, b: Vector2, p: Vector2) {
  return (
    orient(a, b, p) === 0 &&
    p[0] >= Math.min(a[0], b[0]) &&
    p[0] <= Math.max(a[0], b[0]) &&
    p[1] >= Math.min(a[1], b[1]) &&
    p[1] <= Math.max(a[1], b[1])
  );
}
function segmentsCross(a: Vector2, b: Vector2, c: Vector2, d: Vector2): boolean {
  const u = orient(a, b, c),
    v = orient(a, b, d),
    s = orient(c, d, a),
    t = orient(c, d, b);
  return (
    (((u < 0 && v > 0) || (u > 0 && v < 0)) && ((s < 0 && t > 0) || (s > 0 && t < 0))) ||
    onSegment(a, b, c) ||
    onSegment(a, b, d) ||
    onSegment(c, d, a) ||
    onSegment(c, d, b)
  );
}
/** Ear decomposition of a simple, possibly concave boundary. Both windings are accepted. */
export function decomposePolygon2D(input: readonly Vector2[]): ConvexPolygon[] {
  if (input.length < 3) throw new RangeError("Expected a simple polygon");
  for (const v of input) checkVector(v, 2, "vertex");
  const p = [...input];
  if (area(p) < 0) p.reverse();
  for (let i = 0; i < p.length; i++)
    for (let j = i + 1; j < p.length; j++) {
      const a = (i + 1) % p.length,
        b = (j + 1) % p.length;
      if (a === j || b === i) continue;
      if (segmentsCross(p[i]!, p[a]!, p[j]!, p[b]!))
        throw new RangeError("Self-intersecting polygon");
    }
  for (let i = p.length - 1; i >= 0 && p.length > 3; i--)
    if (onSegment(p[(i + p.length - 1) % p.length]!, p[(i + 1) % p.length]!, p[i]!)) p.splice(i, 1);
  const pieces: ConvexPolygon[] = [];
  while (p.length > 3) {
    let cut = false;
    for (let i = 0; i < p.length; i++) {
      const before = (i + p.length - 1) % p.length,
        after = (i + 1) % p.length,
        a = p[before]!,
        b = p[i]!,
        c = p[after]!;
      if (orient(a, b, c) <= 0) continue;
      const tri = [a, b, c];
      if (p.some((v, j) => j !== before && j !== i && j !== after && pointInConvexPolygon(tri, v)))
        continue;
      pieces.push(convexHull2D(tri));
      p.splice(i, 1);
      cut = true;
      break;
    }
    if (!cut) throw new RangeError("Degenerate polygon boundary");
  }
  pieces.push(convexHull2D(p));
  return pieces;
}
