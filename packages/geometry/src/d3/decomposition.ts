import { integer, nonnegative } from "@ningy/physics-core";
import { Vector3 } from "@ningy/physics-math";
import { convexHull3D, type ConvexPolyhedron } from "./hull.js";
import { TriangleMesh, triangleNormal } from "./mesh.js";
interface Plane {
  normal: Vector3;
  point: Vector3;
}
const signed = (p: Vector3, plane: Plane) =>
  Vector3.dot(plane.normal, Vector3.subtract(p, plane.point));
function volume(cell: ConvexPolyhedron): number {
  const p = cell.vertices,
    indices = cell.indices,
    ref = p[0]!;
  let six = 0;
  for (let i = 0; i < indices.length; i += 3)
    six += Vector3.dot(
      Vector3.subtract(p[indices[i]!]!, ref),
      Vector3.cross(
        Vector3.subtract(p[indices[i + 1]!]!, ref),
        Vector3.subtract(p[indices[i + 2]!]!, ref),
      ),
    );
  return Math.abs(six) / 6;
}
function center(cell: ConvexPolyhedron): Vector3 {
  const ref = cell.vertices[0]!,
    sum: [number, number, number] = [0, 0, 0];
  for (const p of cell.vertices)
    for (let i = 0; i < 3; i++) sum[i] = sum[i]! + (p[i]! - ref[i]!) / cell.vertices.length;
  return Vector3.add(ref, sum);
}
function split(cell: ConvexPolyhedron, plane: Plane, eps: number): readonly ConvexPolyhedron[] {
  const d = cell.vertices.map((p) => signed(p, plane));
  if (!d.some((n) => n > eps) || !d.some((n) => n < -eps)) return [cell];
  const positive: Vector3[] = [],
    negative: Vector3[] = [],
    v = cell.vertices;
  for (let i = 0; i < v.length; i++) {
    if (d[i]! >= -eps) positive.push(v[i]!);
    if (d[i]! <= eps) negative.push(v[i]!);
  }
  const edges = new Set<string>();
  for (let i = 0; i < cell.indices.length; i += 3)
    for (let j = 0; j < 3; j++) {
      const a = cell.indices[i + j]!,
        b = cell.indices[i + ((j + 1) % 3)]!,
        x = d[a]!,
        y = d[b]!;
      if (!((x > eps && y < -eps) || (y > eps && x < -eps))) continue;
      const key = Math.min(a, b) + "," + Math.max(a, b);
      if (edges.has(key)) continue;
      edges.add(key);
      const p = Vector3.add(v[a]!, Vector3.scale(Vector3.subtract(v[b]!, v[a]!), x / (x - y)));
      positive.push(p);
      negative.push(p);
    }
  return [convexHull3D(positive, eps * 0.1), convexHull3D(negative, eps * 0.1)];
}
export interface DecompositionOptions {
  readonly tolerance?: number;
  readonly maximumCells?: number;
  readonly merge?: boolean;
}
/** Partition a closed solid by its face-plane arrangement, classify cells by winding, then merge convex neighbors.
 * This construction is intended for asset preprocessing. The cell budget is explicit.
 */
export function decomposeMesh3D(
  mesh: TriangleMesh,
  options: DecompositionOptions = {},
): ConvexPolyhedron[] {
  mesh.assertClosed();
  const b = mesh.bounds,
    scale = Math.max(b.maxX - b.minX, b.maxY - b.minY, b.maxZ - b.minZ),
    eps = nonnegative(options.tolerance ?? scale * 1e-10, "tolerance"),
    max = integer(options.maximumCells ?? 16384, 1, 1e6, "decomposition cell budget");
  const seed: Vector3[] = [];
  for (const x of [b.minX, b.maxX])
    for (const y of [b.minY, b.maxY]) for (const z of [b.minZ, b.maxZ]) seed.push([x, y, z]);
  const planes: Plane[] = [];
  for (let i = 0; i < mesh.triangleCount; i++) {
    const tri = mesh.triangle(i),
      plane = { normal: triangleNormal(tri), point: tri[0] };
    if (
      !planes.some(
        (q) =>
          Math.abs(Vector3.dot(q.normal, plane.normal)) > 1 - 2e-14 &&
          Math.abs(signed(plane.point, q)) <= eps,
      )
    )
      planes.push(plane);
  }
  let cells = [convexHull3D(seed, eps * 0.1)];
  for (const plane of planes) {
    const next: ConvexPolyhedron[] = [];
    for (const c of cells) {
      next.push(...split(c, plane, eps));
      if (next.length > max) throw new RangeError("Convex decomposition exceeded its cell budget");
    }
    cells = next;
  }
  cells = cells.filter((cell) => Math.abs(mesh.windingNumber(center(cell))) > 0.5);
  if (options.merge !== false) {
    let changed = true;
    while (changed) {
      changed = false;
      outer: for (let i = 0; i < cells.length; i++)
        for (let j = i + 1; j < cells.length; j++) {
          const a = cells[i]!,
            b = cells[j]!,
            p = convexHull3D([...a.vertices, ...b.vertices], eps * 0.1),
            v = volume(p),
            sum = volume(a) + volume(b);
          if (Math.abs(v - sum) <= Math.max(sum * 1e-10, eps ** 3)) {
            cells[i] = p;
            cells.splice(j, 1);
            changed = true;
            break outer;
          }
        }
    }
  }
  return cells;
}
