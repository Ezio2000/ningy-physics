import { StrictMath } from "@ningy/physics-core";
import type { Vector3, Vector3Like } from "@ningy/physics-math";
import { NO_HIT } from "../intersection/ray-intersections.js";
import { type MassProperties3, polyhedronMassProperties } from "../primitive/mass-properties.js";

/**
 * Convex polyhedron with polygonal faces and edge adjacency, the data SAT
 * contact generation and clipping need:
 *
 * - `vertices`: packed xyz;
 * - faces: outward unit normal and offset (`n·x = d` on the face) in
 *   `planes` (4 per face), vertex loops counter-clockwise seen from outside
 *   in `faceVertices[faceStart[f] .. faceStart[f + 1])`;
 * - edges: `edges[4e .. 4e + 3] = (v0, v1, faceLeft, faceRight)` where
 *   `faceLeft` traverses v0 → v1 and `faceRight` traverses v1 → v0.
 *
 * Coplanar triangles of the hull are merged into one face, so a box has six
 * quadrilateral faces and twelve edges. Immutable once built.
 */
export class ConvexHull3 {
  readonly vertices: Float64Array;
  readonly planes: Float64Array;
  readonly faceStart: Int32Array;
  readonly faceVertices: Int32Array;
  readonly edges: Int32Array;
  /** Average of the vertices; strictly inside the hull. */
  readonly centroid: Float64Array;

  private constructor(data: HullData) {
    const { vertices } = data;
    this.vertices = vertices;
    this.planes = data.planes;
    this.faceStart = data.faceStart;
    this.faceVertices = data.faceVertices;
    this.edges = data.edges;
    const n = vertices.length / 3;
    const c = new Float64Array(3);
    for (let i = 0; i < n; i++) {
      c[0] = c[0]! + vertices[i * 3]! / n;
      c[1] = c[1]! + vertices[i * 3 + 1]! / n;
      c[2] = c[2]! + vertices[i * 3 + 2]! / n;
    }
    this.centroid = c;
  }

  get vertexCount(): number {
    return this.vertices.length / 3;
  }

  get faceCount(): number {
    return this.faceStart.length - 1;
  }

  get edgeCount(): number {
    return this.edges.length / 4;
  }

  /**
   * Hull of packed xyz `points`, or `undefined` when the points do not span
   * a volume (fewer than four points, or all within `tolerance` of a plane).
   * `tolerance` is relative to the points' extent.
   */
  static fromPoints(points: ArrayLike<number>, tolerance = 1e-9): ConvexHull3 | undefined {
    const data = buildHull(points, tolerance);
    return data === undefined ? undefined : new ConvexHull3(data);
  }

  /** Axis-aligned box hull with half extents (x, y, z). */
  static box(x: number, y: number, z: number): ConvexHull3 {
    const points: number[] = [];
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) for (const sz of [-1, 1]) points.push(sx * x, sy * y, sz * z);
    }
    return new ConvexHull3(buildHull(points, 1e-9)!);
  }

  /** Index of the vertex farthest along (dx, dy, dz); ties go to the lowest index. */
  supportIndex(dx: number, dy: number, dz: number): number {
    const v = this.vertices;
    let best = 0;
    let bestDot = -Infinity;
    for (let i = 0; i < v.length; i += 3) {
      const d = v[i]! * dx + v[i + 1]! * dy + v[i + 2]! * dz;
      if (d > bestDot) {
        bestDot = d;
        best = i / 3;
      }
    }
    return best;
  }

  /** Solid mass properties by tetrahedral decomposition of the faces. */
  computeMassProperties(density: number, out: MassProperties3): MassProperties3 {
    const indices: number[] = [];
    for (let f = 0; f < this.faceCount; f++) {
      const start = this.faceStart[f]!;
      const end = this.faceStart[f + 1]!;
      for (let k = start + 1; k + 1 < end; k++) {
        indices.push(this.faceVertices[start]!, this.faceVertices[k]!, this.faceVertices[k + 1]!);
      }
    }
    // Relative to the centroid for precision, then shifted back.
    const c = this.centroid;
    const shifted = new Float64Array(this.vertices.length);
    for (let i = 0; i < shifted.length; i++) shifted[i] = this.vertices[i]! - c[i % 3]!;
    polyhedronMassProperties(shifted, indices, density, out);
    out.center.set(out.center.x + c[0]!, out.center.y + c[1]!, out.center.z + c[2]!);
    return out;
  }

  /**
   * Ray `origin + t·direction`, t ∈ [0, maxT], against the solid hull
   * (Cyrus–Beck clipping by the face planes). Returns the entry parameter
   * and writes the face normal; an origin inside returns 0 with a zero
   * normal, like the other solid ray queries.
   */
  raycast(origin: Vector3Like, direction: Vector3Like, maxT: number, normal?: Vector3): number {
    const p = this.planes;
    let tEnter = 0;
    let tExit = maxT;
    let face = -1;
    for (let f = 0; f < this.faceCount; f++) {
      const nx = p[f * 4]!;
      const ny = p[f * 4 + 1]!;
      const nz = p[f * 4 + 2]!;
      const distance = p[f * 4 + 3]! - (nx * origin.x + ny * origin.y + nz * origin.z);
      const denominator = nx * direction.x + ny * direction.y + nz * direction.z;
      if (denominator === 0) {
        if (distance < 0) return NO_HIT;
        continue;
      }
      const t = distance / denominator;
      if (denominator < 0) {
        if (t > tEnter) {
          tEnter = t;
          face = f;
        }
      } else if (t < tExit) {
        tExit = t;
      }
      if (tEnter > tExit) return NO_HIT;
    }
    if (normal !== undefined) {
      if (face < 0) normal.setZero();
      else normal.set(p[face * 4]!, p[face * 4 + 1]!, p[face * 4 + 2]!);
    }
    return tEnter;
  }
}

// ------------------------------------------------------------- construction

/** Arrays of a built hull (see {@link ConvexHull3}). */
interface HullData {
  readonly vertices: Float64Array;
  readonly planes: Float64Array;
  readonly faceStart: Int32Array;
  readonly faceVertices: Int32Array;
  readonly edges: Int32Array;
}

/**
 * Incremental hull (Clarkson–Shor style without conflict lists): starts
 * from a maximal tetrahedron and, for each remaining point outside, removes
 * the faces it sees and connects it to the horizon. O(n·h) for n points and
 * h hull triangles, ample for collision hulls of up to a few hundred points.
 * Points within the tolerance of the current hull are treated as inside, so
 * near-coplanar input does not create slivers.
 */
function buildHull(points: ArrayLike<number>, relativeTolerance: number): HullData | undefined {
  const n = Math.floor(points.length / 3);
  if (n < 4) return undefined;
  let extent = 0;
  for (let axis = 0; axis < 3; axis++) {
    let lo = Infinity;
    let hi = -Infinity;
    for (let i = 0; i < n; i++) {
      const value = points[i * 3 + axis]!;
      if (!Number.isFinite(value)) return undefined;
      lo = Math.min(lo, value);
      hi = Math.max(hi, value);
    }
    extent = Math.max(extent, hi - lo);
  }
  const tolerance = Math.max(relativeTolerance * extent, 1e-12);
  const P = (i: number, axis: number) => points[i * 3 + axis]!;

  // Initial tetrahedron from extreme points.
  let i0 = 0;
  for (let i = 1; i < n; i++) if (P(i, 0) < P(i0, 0)) i0 = i;
  let i1 = -1;
  let best = 0;
  for (let i = 0; i < n; i++) {
    const d =
      StrictMath.powInt(P(i, 0) - P(i0, 0), 2) +
      StrictMath.powInt(P(i, 1) - P(i0, 1), 2) +
      StrictMath.powInt(P(i, 2) - P(i0, 2), 2);
    if (d > best) {
      best = d;
      i1 = i;
    }
  }
  if (i1 < 0 || Math.sqrt(best) <= tolerance) return undefined;
  const ux = P(i1, 0) - P(i0, 0);
  const uy = P(i1, 1) - P(i0, 1);
  const uz = P(i1, 2) - P(i0, 2);
  let i2 = -1;
  best = 0;
  for (let i = 0; i < n; i++) {
    const wx = P(i, 0) - P(i0, 0);
    const wy = P(i, 1) - P(i0, 1);
    const wz = P(i, 2) - P(i0, 2);
    const cx = uy * wz - uz * wy;
    const cy = uz * wx - ux * wz;
    const cz = ux * wy - uy * wx;
    const d = cx * cx + cy * cy + cz * cz;
    if (d > best) {
      best = d;
      i2 = i;
    }
  }
  if (i2 < 0 || Math.sqrt(best) / StrictMath.hypot(ux, uy, uz) <= tolerance) return undefined;
  const vx = P(i2, 0) - P(i0, 0);
  const vy = P(i2, 1) - P(i0, 1);
  const vz = P(i2, 2) - P(i0, 2);
  let nx = uy * vz - uz * vy;
  let ny = uz * vx - ux * vz;
  let nz = ux * vy - uy * vx;
  const nLength = StrictMath.hypot(nx, ny, nz);
  nx /= nLength;
  ny /= nLength;
  nz /= nLength;
  let i3 = -1;
  best = 0;
  for (let i = 0; i < n; i++) {
    const d = Math.abs(
      (P(i, 0) - P(i0, 0)) * nx + (P(i, 1) - P(i0, 1)) * ny + (P(i, 2) - P(i0, 2)) * nz,
    );
    if (d > best) {
      best = d;
      i3 = i;
    }
  }
  if (i3 < 0 || best <= tolerance) return undefined;

  const triangles = new TriangleSet(points);
  // Orient so the fourth point lies below the base face.
  const above =
    (P(i3, 0) - P(i0, 0)) * nx + (P(i3, 1) - P(i0, 1)) * ny + (P(i3, 2) - P(i0, 2)) * nz > 0;
  const [a, b, c] = above ? [i0, i2, i1] : [i0, i1, i2];
  triangles.add(a, b, c);
  triangles.add(a, i3, b);
  triangles.add(b, i3, c);
  triangles.add(c, i3, a);

  for (let p = 0; p < n; p++) {
    if (p === i0 || p === i1 || p === i2 || p === i3) continue;
    triangles.addPoint(p, tolerance);
  }
  return triangles.toHull(tolerance);
}

/** Working set of outward-oriented hull triangles. */
class TriangleSet {
  private readonly points: ArrayLike<number>;
  private readonly corners: number[] = [];
  private readonly normals: number[] = [];
  private readonly alive: boolean[] = [];

  constructor(points: ArrayLike<number>) {
    this.points = points;
  }

  add(a: number, b: number, c: number): void {
    const p = this.points;
    const ux = p[b * 3]! - p[a * 3]!;
    const uy = p[b * 3 + 1]! - p[a * 3 + 1]!;
    const uz = p[b * 3 + 2]! - p[a * 3 + 2]!;
    const vx = p[c * 3]! - p[a * 3]!;
    const vy = p[c * 3 + 1]! - p[a * 3 + 1]!;
    const vz = p[c * 3 + 2]! - p[a * 3 + 2]!;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const length = StrictMath.hypot(nx, ny, nz);
    if (length > 0) {
      nx /= length;
      ny /= length;
      nz /= length;
    }
    this.corners.push(a, b, c);
    this.normals.push(nx, ny, nz, nx * p[a * 3]! + ny * p[a * 3 + 1]! + nz * p[a * 3 + 2]!);
    this.alive.push(true);
  }

  /** Adds point `index` if it lies outside the current hull. */
  addPoint(index: number, tolerance: number): void {
    const p = this.points;
    const x = p[index * 3]!;
    const y = p[index * 3 + 1]!;
    const z = p[index * 3 + 2]!;
    const count = this.alive.length;
    const visible: boolean[] = new Array<boolean>(count).fill(false);
    let anyVisible = false;
    for (let t = 0; t < count; t++) {
      if (!this.alive[t]) continue;
      const n = this.normals;
      const distance = n[t * 4]! * x + n[t * 4 + 1]! * y + n[t * 4 + 2]! * z - n[t * 4 + 3]!;
      if (distance > tolerance) {
        visible[t] = true;
        anyVisible = true;
      }
    }
    if (!anyVisible) return;
    // Directed edge → triangle of the live hull.
    const owner = new Map<number, number>();
    for (let t = 0; t < count; t++) {
      if (!this.alive[t]) continue;
      for (let k = 0; k < 3; k++) {
        owner.set(edgeKey(this.corners[t * 3 + k]!, this.corners[t * 3 + ((k + 1) % 3)]!), t);
      }
    }
    const horizon: number[] = [];
    for (let t = 0; t < count; t++) {
      if (!visible[t]) continue;
      for (let k = 0; k < 3; k++) {
        const u = this.corners[t * 3 + k]!;
        const v = this.corners[t * 3 + ((k + 1) % 3)]!;
        const twin = owner.get(edgeKey(v, u));
        if (twin !== undefined && !visible[twin]) horizon.push(u, v);
      }
    }
    for (let t = 0; t < count; t++) if (visible[t]) this.alive[t] = false;
    for (let e = 0; e < horizon.length; e += 2) this.add(horizon[e]!, horizon[e + 1]!, index);
  }

  /**
   * Merges coplanar neighbouring triangles into polygon faces, compacts the
   * vertices and derives the edge list.
   */
  toHull(tolerance: number): HullData | undefined {
    const live: number[] = [];
    for (let t = 0; t < this.alive.length; t++) if (this.alive[t]) live.push(t);
    const owner = new Map<number, number>();
    for (const t of live) {
      for (let k = 0; k < 3; k++) {
        owner.set(edgeKey(this.corners[t * 3 + k]!, this.corners[t * 3 + ((k + 1) % 3)]!), t);
      }
    }
    // Union coplanar neighbours: nearly equal normals and the neighbour's
    // far vertex on this triangle's plane.
    const parent = new Map<number, number>(live.map((t) => [t, t]));
    const find = (t: number): number => {
      let root = t;
      while (parent.get(root) !== root) root = parent.get(root)!;
      while (parent.get(t) !== root) {
        const next = parent.get(t)!;
        parent.set(t, root);
        t = next;
      }
      return root;
    };
    const n = this.normals;
    const p = this.points;
    for (const t of live) {
      for (let k = 0; k < 3; k++) {
        const u = this.corners[t * 3 + k]!;
        const v = this.corners[t * 3 + ((k + 1) % 3)]!;
        const s = owner.get(edgeKey(v, u));
        if (s === undefined || s < t) continue;
        const dot =
          n[t * 4]! * n[s * 4]! + n[t * 4 + 1]! * n[s * 4 + 1]! + n[t * 4 + 2]! * n[s * 4 + 2]!;
        if (dot < 1 - 1e-9) continue;
        let isCoplanar = true;
        for (let c = 0; c < 3; c++) {
          const w = this.corners[s * 3 + c]!;
          const distance =
            n[t * 4]! * p[w * 3]! +
            n[t * 4 + 1]! * p[w * 3 + 1]! +
            n[t * 4 + 2]! * p[w * 3 + 2]! -
            n[t * 4 + 3]!;
          if (Math.abs(distance) > tolerance) isCoplanar = false;
        }
        if (isCoplanar) parent.set(find(s), find(t));
      }
    }
    const groups = new Map<number, number[]>();
    for (const t of live) {
      const root = find(t);
      const group = groups.get(root);
      if (group === undefined) groups.set(root, [t]);
      else group.push(t);
    }
    // Boundary loops of each group.
    const loops: number[][] = [];
    for (const group of groups.values()) {
      const members = new Set(group);
      const next = new Map<number, number>();
      let isSimple = true;
      for (const t of group) {
        for (let k = 0; k < 3; k++) {
          const u = this.corners[t * 3 + k]!;
          const v = this.corners[t * 3 + ((k + 1) % 3)]!;
          const twin = owner.get(edgeKey(v, u));
          if (twin !== undefined && members.has(twin)) continue;
          if (next.has(u)) isSimple = false;
          next.set(u, v);
        }
      }
      const loop: number[] = [];
      if (isSimple && next.size >= 3) {
        const start = next.keys().next().value!;
        let vertex = start;
        do {
          loop.push(vertex);
          vertex = next.get(vertex)!;
        } while (vertex !== start && vertex !== undefined && loop.length <= next.size);
        if (vertex !== start || loop.length !== next.size) isSimple = false;
      } else {
        isSimple = false;
      }
      if (isSimple) {
        loops.push(loop);
      } else {
        // Keep the triangles separately rather than emit a malformed face.
        for (const t of group) {
          loops.push([this.corners[t * 3]!, this.corners[t * 3 + 1]!, this.corners[t * 3 + 2]!]);
        }
      }
    }
    // Compact vertices and build the face arrays.
    const remap = new Map<number, number>();
    const vertices: number[] = [];
    const faceStart: number[] = [0];
    const faceVertices: number[] = [];
    const planes: number[] = [];
    for (const loop of loops) {
      for (const vertex of loop) {
        if (!remap.has(vertex)) {
          remap.set(vertex, vertices.length / 3);
          vertices.push(p[vertex * 3]!, p[vertex * 3 + 1]!, p[vertex * 3 + 2]!);
        }
        faceVertices.push(remap.get(vertex)!);
      }
      faceStart.push(faceVertices.length);
      // Newell normal of the loop (robust for polygons).
      let fx = 0;
      let fy = 0;
      let fz = 0;
      for (let k = 0; k < loop.length; k++) {
        const a = loop[k]!;
        const b = loop[(k + 1) % loop.length]!;
        fx += (p[a * 3 + 1]! - p[b * 3 + 1]!) * (p[a * 3 + 2]! + p[b * 3 + 2]!);
        fy += (p[a * 3 + 2]! - p[b * 3 + 2]!) * (p[a * 3]! + p[b * 3]!);
        fz += (p[a * 3]! - p[b * 3]!) * (p[a * 3 + 1]! + p[b * 3 + 1]!);
      }
      const length = StrictMath.hypot(fx, fy, fz);
      if (length === 0) return undefined;
      fx /= length;
      fy /= length;
      fz /= length;
      let offset = -Infinity;
      for (const vertex of loop) {
        offset = Math.max(
          offset,
          fx * p[vertex * 3]! + fy * p[vertex * 3 + 1]! + fz * p[vertex * 3 + 2]!,
        );
      }
      planes.push(fx, fy, fz, offset);
    }
    // Edges from the directed face loops; each undirected edge has two faces.
    const edgeIndex = new Map<number, number>();
    const edges: number[] = [];
    for (let f = 0; f + 1 < faceStart.length; f++) {
      const start = faceStart[f]!;
      const end = faceStart[f + 1]!;
      for (let k = start; k < end; k++) {
        const u = faceVertices[k]!;
        const v = faceVertices[k + 1 < end ? k + 1 : start]!;
        const existing = edgeIndex.get(edgeKey(v, u));
        if (existing !== undefined) {
          edges[existing * 4 + 3] = f;
          edgeIndex.delete(edgeKey(v, u));
        } else {
          edgeIndex.set(edgeKey(u, v), edges.length / 4);
          edges.push(u, v, f, -1);
        }
      }
    }
    if (edgeIndex.size !== 0) return undefined;
    return {
      vertices: new Float64Array(vertices),
      planes: new Float64Array(planes),
      faceStart: new Int32Array(faceStart),
      faceVertices: new Int32Array(faceVertices),
      edges: new Int32Array(edges),
    };
  }
}

/** Directed edge key; vertex indices are below 2²⁶, so the key stays an exact integer. */
function edgeKey(u: number, v: number): number {
  return u * 67108864 + v;
}
