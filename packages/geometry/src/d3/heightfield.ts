import { integer, positive } from "@ningy/physics-core";
import { checkVector, Vector3, type Vector2 } from "@ningy/physics-math";
import { aabb3D, boundsOf, intersectsAabb, rayAabb, type Aabb } from "../shared/spatial/aabb.js";
import { rayTriangle, closestOnTriangle } from "./triangle.js";
import {
  triangleNormal,
  type TriangleSurface,
  type TriangleVertices,
  type SurfaceRayHit,
  type SurfaceNearest,
} from "./mesh.js";
/** Row-major samples. Columns increase along X, rows along Z; triangles use an upward winding. */
export class HeightField implements TriangleSurface {
  readonly kind = "heightfield";
  readonly triangleCount: number;
  readonly bounds: Aabb;
  readonly spacing: Vector2;
  private readonly heights: Float64Array;
  constructor(
    readonly columns: number,
    readonly rows: number,
    values: ArrayLike<number>,
    spacing: Vector2 = [1, 1],
  ) {
    integer(columns, 2, 1e7, "heightfield columns");
    integer(rows, 2, 1e7, "heightfield rows");
    checkVector(spacing, 2, "sample spacing");
    this.spacing = [positive(spacing[0], "column spacing"), positive(spacing[1], "row spacing")];
    if (values.length !== rows * columns) throw new RangeError("Height sample count mismatch");
    this.heights = Float64Array.from(values);
    let lo = Infinity,
      hi = -Infinity;
    for (const n of this.heights) {
      if (!Number.isFinite(n)) throw new TypeError("Non-finite height");
      lo = Math.min(lo, n);
      hi = Math.max(hi, n);
    }
    this.triangleCount = 2 * (columns - 1) * (rows - 1);
    this.bounds = Object.freeze(
      aabb3D([0, lo, 0], [(columns - 1) * spacing[0], hi, (rows - 1) * spacing[1]]),
    );
  }
  samples(): Float64Array {
    return this.heights.slice();
  }
  private sample(x: number, z: number): Vector3 {
    return [x * this.spacing[0], this.heights[z * this.columns + x]!, z * this.spacing[1]];
  }
  triangle(id: number): TriangleVertices {
    integer(id, 0, this.triangleCount - 1, "height triangle");
    const cell = Math.floor(id / 2),
      x = cell % (this.columns - 1),
      z = Math.floor(cell / (this.columns - 1)),
      a = this.sample(x, z),
      c = this.sample(x + 1, z + 1);
    return id % 2 ? [a, c, this.sample(x + 1, z)] : [a, this.sample(x, z + 1), c];
  }
  query(bounds: Aabb, visit: (id: number, triangle: TriangleVertices) => void | boolean): void {
    if (!intersectsAabb(this.bounds, bounds)) return;
    const x0 = Math.max(0, Math.ceil(bounds.minX / this.spacing[0]) - 1),
      x1 = Math.min(this.columns - 2, Math.floor(bounds.maxX / this.spacing[0])),
      z0 = Math.max(0, Math.ceil(bounds.minZ / this.spacing[1]) - 1),
      z1 = Math.min(this.rows - 2, Math.floor(bounds.maxZ / this.spacing[1]));
    for (let z = z0; z <= z1; z++)
      for (let x = x0; x <= x1; x++)
        for (let j = 0; j < 2; j++) {
          const id = 2 * (z * (this.columns - 1) + x) + j,
            t = this.triangle(id);
          if (intersectsAabb(bounds, boundsOf(t)) && visit(id, t) === false) return;
        }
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
    const start = rayAabb(this.bounds, origin, d, limit);
    if (start === Infinity) return;
    const p = Vector3.add(origin, Vector3.scale(d, start)),
      [sx, sz] = this.spacing,
      stepX = Math.sign(d[0]),
      stepZ = Math.sign(d[2]),
      u = p[0] / sx,
      w = p[2] / sz;
    let x = Math.max(0, Math.min(this.columns - 2, Math.floor(u))),
      z = Math.max(0, Math.min(this.rows - 2, Math.floor(w)));
    // The DDA never crosses a grid line parallel to the ray, so a ray lying on an interior line
    // must also test the cell on its lower side.
    const spanX = !stepX && x > 0 && u === x ? 1 : 0,
      spanZ = !stepZ && z > 0 && w === z ? 1 : 0;
    const tdx = stepX ? sx / Math.abs(d[0]) : Infinity,
      tdz = stepZ ? sz / Math.abs(d[2]) : Infinity;
    let tx = stepX ? ((x + Number(stepX > 0)) * sx - origin[0]) / d[0] : Infinity,
      tz = stepZ ? ((z + Number(stepZ > 0)) * sz - origin[2]) / d[2] : Infinity,
      hit: SurfaceRayHit | undefined;
    while (x >= 0 && x < this.columns - 1 && z >= 0 && z < this.rows - 1) {
      for (let cz = z - spanZ; cz <= z; cz++)
        for (let cx = x - spanX; cx <= x; cx++)
          for (let j = 0; j < 2; j++) {
            const id = 2 * (cz * (this.columns - 1) + cx) + j,
              tri = this.triangle(id),
              dist =
                !accept || accept(id)
                  ? rayTriangle(origin, d, ...tri, hit?.distance ?? limit)
                  : undefined;
            if (
              dist !== undefined &&
              (!hit || dist < hit.distance || (id < hit.triangle && dist === hit.distance))
            )
              hit = {
                triangle: id,
                distance: dist,
                point: Vector3.add(origin, Vector3.scale(d, dist)),
                normal: triangleNormal(tri),
              };
          }
      const next = Math.min(tx, tz);
      if (next === Infinity || next > (hit?.distance ?? limit)) break;
      if (tx <= next) {
        x += stepX;
        tx += tdx;
      }
      if (tz <= next) {
        z += stepZ;
        tz += tdz;
      }
    }
    return hit;
  }
  nearest(
    point: Vector3,
    limit = Infinity,
    accept?: (id: number) => boolean,
  ): SurfaceNearest | undefined {
    checkVector(point, 3, "point");
    if (!(limit >= 0)) throw new RangeError("Invalid distance limit");
    let best = limit,
      hit: SurfaceNearest | undefined;
    const b = Number.isFinite(limit)
      ? aabb3D(
          [point[0] - limit, point[1] - limit, point[2] - limit],
          [point[0] + limit, point[1] + limit, point[2] + limit],
        )
      : this.bounds;
    this.query(b, (id, tri) => {
      if (accept && !accept(id)) return;
      const v = closestOnTriangle(...tri, point).point,
        d = Vector3.length(Vector3.subtract(v, point));
      if (d < best || (d === best && (!hit || id < hit.triangle))) {
        best = d;
        hit = { triangle: id, distance: d, point: v, normal: triangleNormal(tri) };
      }
    });
    return hit;
  }
}
