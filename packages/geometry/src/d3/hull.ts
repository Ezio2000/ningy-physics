import { checkVector, Vector3 } from "@ningy/physics-math";
export interface ConvexPolyhedron {
  readonly kind: "polyhedron";
  readonly vertices: readonly Vector3[];
  readonly indices: readonly number[];
}
export interface HullFace {
  readonly a: number;
  readonly b: number;
  readonly c: number;
  readonly normal: Vector3;
}
function simplex(
  points: readonly Vector3[],
  epsilon: number,
): readonly [number, number, number, number] {
  const lo = [0, 0, 0],
    hi = [0, 0, 0];
  for (let i = 1; i < points.length; i++)
    for (let d = 0; d < 3; d++) {
      if (points[i]![d]! < points[lo[d]!]![d]!) lo[d] = i;
      if (points[i]![d]! > points[hi[d]!]![d]!) hi[d] = i;
    }
  const span = lo.map((n, d) => points[hi[d]!]![d]! - points[n]![d]!),
    axis = span.indexOf(Math.max(...span)),
    a = lo[axis]!,
    b = hi[axis]!;
  if (span[axis]! <= epsilon) throw new RangeError("Coincident hull");
  const dir = Vector3.normalize(Vector3.subtract(points[b]!, points[a]!));
  let c = -1,
    largest = epsilon;
  for (let i = 0; i < points.length; i++) {
    const t = Vector3.length(Vector3.cross(dir, Vector3.subtract(points[i]!, points[a]!)));
    if (t > largest) {
      c = i;
      largest = t;
    }
  }
  if (c < 0) throw new RangeError("Collinear hull");
  const n = Vector3.normalize(Vector3.cross(dir, Vector3.subtract(points[c]!, points[a]!)));
  let d = -1;
  largest = epsilon;
  for (let i = 0; i < points.length; i++) {
    const t = Math.abs(Vector3.dot(n, Vector3.subtract(points[i]!, points[a]!)));
    if (t > largest) {
      d = i;
      largest = t;
    }
  }
  if (d < 0) throw new RangeError("Coplanar hull");
  return [a, b, c, d];
}
function makeFace(
  points: readonly Vector3[],
  a: number,
  b: number,
  c: number,
  inside: Vector3,
): HullFace | undefined {
  const p = points[a]!,
    n = Vector3.cross(Vector3.subtract(points[b]!, p), Vector3.subtract(points[c]!, p)),
    len = Vector3.length(n);
  if (len === 0) return;
  const normal = Vector3.scale(n, 1 / len);
  return Vector3.dot(normal, Vector3.subtract(inside, p)) > 0
    ? { a, b: c, c: b, normal: Vector3.scale(normal, -1) }
    : { a, b, c, normal };
}
/** Incrementally insert a support point across its visible faces. Boundary edges form the new horizon. */
export function expandHull(
  points: readonly Vector3[],
  faces: HullFace[],
  index: number,
  inside: Vector3,
  epsilon: number,
): boolean {
  const boundary = new Map<string, readonly [number, number]>(),
    keep: HullFace[] = [],
    point = points[index]!;
  for (const f of faces) {
    if (Vector3.dot(f.normal, Vector3.subtract(point, points[f.a]!)) <= epsilon) {
      keep.push(f);
      continue;
    }
    for (const [a, b] of [
      [f.a, f.b],
      [f.b, f.c],
      [f.c, f.a],
    ] as const) {
      const key = a < b ? a + "," + b : b + "," + a;
      if (boundary.has(key)) boundary.delete(key);
      else boundary.set(key, [a, b]);
    }
  }
  if (keep.length === faces.length) return false;
  faces.length = 0;
  for (const f of keep) faces.push(f);
  for (const [a, b] of boundary.values()) {
    const f = makeFace(points, a, b, index, inside);
    if (f) faces.push(f);
  }
  return true;
}
export function hullFaces(points: readonly Vector3[], epsilon: number): HullFace[] {
  if (points.length < 4) throw new RangeError("A spatial hull needs four points");
  const tetra = simplex(points, epsilon),
    [a, b, c, d] = tetra,
    base = points[a]!;
  const inside: Vector3 = [0, 1, 2].map(
    (k) =>
      base[k]! +
      (points[b]![k]! - base[k]! + (points[c]![k]! - base[k]!) + (points[d]![k]! - base[k]!)) / 4,
  ) as unknown as Vector3;
  const faces = [
    [a, b, c],
    [a, b, d],
    [a, c, d],
    [b, c, d],
  ].map(([i, j, k]) => makeFace(points, i!, j!, k!, inside)!);
  for (let i = 0; i < points.length; i++)
    if (!tetra.includes(i)) expandHull(points, faces, i, inside, epsilon);
  return faces;
}
/** Build a compact outward triangulation. Tolerance is a length in input coordinates. */
export function convexHull3D(points: readonly Vector3[], tolerance?: number): ConvexPolyhedron {
  if (points.length < 4) throw new RangeError("A spatial hull needs four points");
  let scale = 0;
  for (const p of points) {
    checkVector(p, 3, "hull point");
    for (let k = 0; k < 3; k++) scale = Math.max(scale, Math.abs(p[k]! - points[0]![k]!));
  }
  const eps = tolerance ?? 64 * Number.EPSILON * scale;
  if (!(eps >= 0) || !Number.isFinite(eps)) throw new RangeError("Invalid hull tolerance");
  const faces = hullFaces(points, eps),
    remap = new Map<number, number>(),
    vertices: Vector3[] = [],
    indices: number[] = [];
  for (const f of faces)
    for (const id of [f.a, f.b, f.c]) {
      let index = remap.get(id);
      if (index === undefined) {
        index = vertices.length;
        remap.set(id, index);
        vertices.push(Object.freeze([...points[id]!] as [number, number, number]));
      }
      indices.push(index);
    }
  return Object.freeze({
    kind: "polyhedron",
    vertices: Object.freeze(vertices),
    indices: Object.freeze(indices),
  });
}
