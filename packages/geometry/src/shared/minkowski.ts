import { Vector2, Vector3 } from "@ningy/physics-math";
import type { ConvexPolygon } from "../d2/polygon.js";
import { convexHull3D, type ConvexPolyhedron } from "../d3/hull.js";
import { support2D, support3D, type ConvexShape2D, type ConvexShape3D } from "./convex.js";
export type MinkowskiOperation = "sum" | "difference";
export function minkowskiSupport2D(
  a: ConvexShape2D,
  b: ConvexShape2D,
  d: Vector2,
  operation: MinkowskiOperation = "sum",
): Vector2 {
  const s = operation === "difference" ? -1 : 1;
  return Vector2.add(support2D(a, d), Vector2.scale(support2D(b, Vector2.scale(d, s)), s));
}
export function minkowskiSupport3D(
  a: ConvexShape3D,
  b: ConvexShape3D,
  d: Vector3,
  operation: MinkowskiOperation = "sum",
): Vector3 {
  const s = operation === "difference" ? -1 : 1;
  return Vector3.add(support3D(a, d), Vector3.scale(support3D(b, Vector3.scale(d, s)), s));
}
function start(v: readonly Vector2[]): number {
  let j = 0;
  for (let i = 1; i < v.length; i++)
    if (v[i]![1] < v[j]![1] || (v[i]![1] === v[j]![1] && v[i]![0] < v[j]![0])) j = i;
  return j;
}
function polarOrder(a: Vector2, b: Vector2): number {
  const half = (p: Vector2) => (p[1] < 0 || (p[1] === 0 && p[0] < 0) ? 1 : 0);
  const side = half(a) - half(b);
  return side || -Math.sign(a[0] * b[1] - a[1] * b[0]);
}
/** Linear merge of the ordered boundary edge directions of two counterclockwise convex polygons. */
export function minkowskiPolygon(
  a: ConvexPolygon,
  b: ConvexPolygon,
  operation: MinkowskiOperation = "sum",
): ConvexPolygon {
  const A = a.vertices,
    B = operation === "difference" ? b.vertices.map((v) => Vector2.scale(v, -1)) : b.vertices,
    ia = start(A),
    ib = start(B),
    out: Vector2[] = [];
  let i = 0,
    j = 0;
  while (i < A.length || j < B.length) {
    const u = A[(ia + i) % A.length]!,
      v = B[(ib + j) % B.length]!;
    out.push(Object.freeze(Vector2.add(u, v)));
    const comparison =
      i === A.length
        ? 1
        : j === B.length
          ? -1
          : polarOrder(
              Vector2.subtract(A[(ia + i + 1) % A.length]!, u),
              Vector2.subtract(B[(ib + j + 1) % B.length]!, v),
            );
    if (comparison <= 0) i++;
    if (comparison >= 0) j++;
  }
  return Object.freeze({ kind: "polygon", vertices: Object.freeze(out) });
}
/** Offline hull construction. Support queries can evaluate curved shapes without materializing pairwise vertex sums. */
export function minkowskiPolyhedron(
  a: ConvexPolyhedron,
  b: ConvexPolyhedron,
  operation: MinkowskiOperation = "sum",
): ConvexPolyhedron {
  const points: Vector3[] = [],
    s = operation === "difference" ? -1 : 1;
  for (const u of a.vertices)
    for (const v of b.vertices) points.push([u[0] + s * v[0], u[1] + s * v[1], u[2] + s * v[2]]);
  return convexHull3D(points);
}
