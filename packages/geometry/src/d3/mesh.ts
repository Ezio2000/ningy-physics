import { integer } from "@ningy/physics-core";
import { checkVector, Vector3 } from "@ningy/physics-math";
import { boundsOf, type Aabb } from "../shared/spatial/aabb.js";
import { StaticBvh } from "../shared/spatial/bvh.js";
import { closestOnTriangle, rayTriangle } from "./triangle.js";
export type TriangleVertices = readonly [Vector3, Vector3, Vector3];
export interface SurfaceRayHit {
  readonly triangle: number;
  readonly distance: number;
  readonly point: Vector3;
  readonly normal: Vector3;
}
export interface SurfaceNearest {
  readonly triangle: number;
  readonly distance: number;
  readonly point: Vector3;
  readonly normal: Vector3;
}
export interface TriangleSurface {
  readonly triangleCount: number;
  readonly bounds: Aabb;
  triangle(id: number): TriangleVertices;
  query(bounds: Aabb, visit: (id: number, triangle: TriangleVertices) => void | boolean): void;
}
export const triangleNormal = (v: TriangleVertices) =>
  Vector3.normalize(Vector3.cross(Vector3.subtract(v[1], v[0]), Vector3.subtract(v[2], v[0])));
/** Immutable indexed triangle surface with a local-space BVH. Vertex and face ids survive pose changes. */
export class TriangleMesh implements TriangleSurface {
  readonly kind = "mesh";
  readonly triangleCount: number;
  readonly vertexCount: number;
  readonly bounds: Aabb;
  private readonly points: Float64Array;
  private readonly faces: Uint32Array;
  private readonly bvh: StaticBvh;
  constructor(vertices: readonly Vector3[], indices: ArrayLike<number>, leafCapacity = 4) {
    if (vertices.length < 3 || indices.length < 3 || indices.length % 3)
      throw new RangeError("Invalid mesh dimensions");
    this.bounds = Object.freeze(boundsOf(vertices));
    this.vertexCount = vertices.length;
    this.triangleCount = indices.length / 3;
    this.points = new Float64Array(vertices.length * 3);
    for (let i = 0; i < vertices.length; i++) this.points.set(vertices[i]!, 3 * i);
    this.faces = new Uint32Array(indices.length);
    for (let i = 0; i < indices.length; i++)
      this.faces[i] = integer(indices[i]!, 0, vertices.length - 1, "triangle index");
    const boxes: Aabb[] = [];
    for (let i = 0; i < this.triangleCount; i++) {
      const v = this.triangle(i);
      if (
        Vector3.length(
          Vector3.cross(Vector3.subtract(v[1], v[0]), Vector3.subtract(v[2], v[0])),
        ) === 0
      )
        throw new RangeError("Degenerate mesh triangle");
      boxes.push(boundsOf(v));
    }
    this.bvh = new StaticBvh(boxes, leafCapacity);
  }
  vertex(id: number): Vector3 {
    const k = 3 * integer(id, 0, this.vertexCount - 1, "vertex");
    return [this.points[k]!, this.points[k + 1]!, this.points[k + 2]!];
  }
  nodes(visit: (bounds: Aabb, leaf: boolean) => void): void {
    this.bvh.nodes(visit);
  }
  indices(): Uint32Array {
    return this.faces.slice();
  }
  triangle(id: number): TriangleVertices {
    const k = 3 * integer(id, 0, this.triangleCount - 1, "triangle");
    return [
      this.vertex(this.faces[k]!),
      this.vertex(this.faces[k + 1]!),
      this.vertex(this.faces[k + 2]!),
    ];
  }
  query(bounds: Aabb, visit: (id: number, triangle: TriangleVertices) => void | boolean): void {
    this.bvh.query(bounds, (id) => visit(id, this.triangle(id)));
  }
  raycast(
    origin: Vector3,
    direction: Vector3,
    limit = Infinity,
    accept?: (triangle: number) => boolean,
  ): SurfaceRayHit | undefined {
    checkVector(origin, 3, "origin");
    const d = Vector3.normalize(direction);
    if (!(limit >= 0)) throw new RangeError("Invalid ray limit");
    let hit: SurfaceRayHit | undefined;
    this.bvh.raycast(origin, d, limit, (id, best) => {
      if (accept && !accept(id)) return best;
      const tri = this.triangle(id),
        t = rayTriangle(origin, d, ...tri, best);
      if (t !== undefined && (t < best || !hit || id < hit.triangle)) {
        hit = {
          triangle: id,
          distance: t,
          point: Vector3.add(origin, Vector3.scale(d, t)),
          normal: triangleNormal(tri),
        };
        return t;
      }
      return best;
    });
    return hit;
  }
  nearest(
    point: Vector3,
    limit = Infinity,
    accept?: (id: number) => boolean,
  ): SurfaceNearest | undefined {
    checkVector(point, 3, "point");
    if (!(limit >= 0)) throw new RangeError("Invalid distance limit");
    let hit: SurfaceNearest | undefined;
    this.bvh.nearest(point, limit * limit, (id, best) => {
      if (accept && !accept(id)) return best;
      const tri = this.triangle(id),
        v = closestOnTriangle(...tri, point).point,
        delta = Vector3.subtract(v, point),
        d = Vector3.dot(delta, delta);
      if (d <= best && (d < best || !hit || id < hit.triangle)) {
        hit = { triangle: id, distance: Math.sqrt(d), point: v, normal: triangleNormal(tri) };
        return d;
      }
      return best;
    });
    return hit;
  }
  /** Signed solid angle divided by 4π. Closed outward boundaries are +1 inside and 0 outside. */
  windingNumber(point: Vector3): number {
    checkVector(point, 3, "point");
    let sum = 0;
    for (let i = 0; i < this.triangleCount; i++) {
      const v = this.triangle(i),
        a = Vector3.subtract(v[0], point),
        b = Vector3.subtract(v[1], point),
        c = Vector3.subtract(v[2], point),
        x = Vector3.length(a),
        y = Vector3.length(b),
        z = Vector3.length(c);
      sum +=
        2 *
        Math.atan2(
          Vector3.dot(a, Vector3.cross(b, c)),
          x * y * z + Vector3.dot(a, b) * z + Vector3.dot(b, c) * x + Vector3.dot(c, a) * y,
        );
    }
    return sum / (4 * Math.PI);
  }
  assertClosed(): void {
    const edges = new Map<string, number>();
    for (let i = 0; i < this.faces.length; i += 3)
      for (let k = 0; k < 3; k++) {
        const a = this.faces[i + k]!,
          b = this.faces[i + ((k + 1) % 3)]!,
          key = Math.min(a, b) + "," + Math.max(a, b),
          seen = edges.get(key),
          w = a < b ? 1 : -1;
        if (seen !== undefined && seen !== -w)
          throw new RangeError("Inconsistent mesh winding or non-manifold edge");
        edges.set(key, seen === undefined ? w : 0);
      }
    for (const e of edges.values()) if (e !== 0) throw new RangeError("Open mesh boundary");
  }
}
