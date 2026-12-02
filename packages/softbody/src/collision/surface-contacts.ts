import {
  StaticBvh,
  boundsOf,
  aabb3D,
  closestOnTriangle,
  triangleNormal,
  type TriangleVertices,
} from "@ningy/physics-geometry";
import { Vector3 } from "@ningy/physics-math";
import { nonnegative } from "@ningy/physics-core";
import type { ParticleSystem3D, ParticleId } from "@ningy/physics-particles";
export type SurfaceTriangle = readonly [number, number, number];
type Fields = ParticleSystem3D["data"]["fields"];
function vec(f: Fields, i: number, velocity = false): Vector3 {
  return velocity ? [f.vx[i]!, f.vy[i]!, f.vz[i]!] : [f.x[i]!, f.y[i]!, f.z[i]!];
}
function apply(f: Fields, i: number, n: Vector3, d: number, velocity = false): void {
  const x = velocity ? f.vx : f.x,
    y = velocity ? f.vy : f.y,
    z = velocity ? f.vz : f.z;
  x[i] = x[i]! + n[0] * d;
  y[i] = y[i]! + n[1] * d;
  z[i] = z[i]! + n[2] * d;
}
export interface SurfaceContactOptions {
  readonly thickness?: number;
  readonly friction?: number;
  readonly restitution?: number;
}
/** Two-way contact between a point mass and a barycentric point on a moving triangle. */
export class SurfaceContacts {
  private tree: StaticBvh | undefined;
  solve(
    surface: ParticleSystem3D,
    members: readonly (ParticleId | undefined)[],
    faces: readonly SurfaceTriangle[],
    other: ParticleSystem3D,
    options: SurfaceContactOptions = {},
    exclude?: (particle: number, face: SurfaceTriangle) => boolean,
  ): number {
    const thickness = nonnegative(options.thickness ?? 0, "surface thickness"),
      mu = nonnegative(options.friction ?? 0.3, "surface friction"),
      e = nonnegative(options.restitution ?? 0, "surface restitution");
    if (e > 1) throw new RangeError("Invalid restitution");
    if (!faces.length || !other.size) return 0;
    const f = surface.data.fields,
      p = other.data.fields,
      indices = faces.map(
        (t) => t.map((i) => surface.row(members[i]!)) as [number, number, number],
      );
    const triangle = (id: number): TriangleVertices => {
        const [a, b, c] = indices[id]!;
        return [vec(f, a), vec(f, b), vec(f, c)];
      },
      boxes = indices.map((_, i) => boundsOf(triangle(i)));
    if (this.tree?.size === faces.length) this.tree.refit(boxes);
    else this.tree = new StaticBvh(boxes);
    let contacts = 0;
    for (let i = 0; i < other.size; i++) {
      const center = vec(p, i),
        radius = p.radius[i]! + thickness,
        query = aabb3D(
          [center[0] - radius, center[1] - radius, center[2] - radius],
          [center[0] + radius, center[1] + radius, center[2] + radius],
        );
      this.tree.query(query, (id) => {
        if (exclude?.(other.index.keyAt(i), faces[id]!)) return;
        const t = triangle(id),
          r = indices[id]!,
          pos = vec(p, i),
          w = closestOnTriangle(...t, pos),
          delta = Vector3.subtract(pos, w.point),
          distance = Vector3.length(delta);
        if (distance >= radius) return;
        let denom = p.invMass[i]!,
          surfaceSpeed: Vector3 = [0, 0, 0];
        for (let n = 0; n < 3; n++) {
          denom += f.invMass[r[n]!]! * w.weights[n]! ** 2;
          surfaceSpeed = Vector3.add(
            surfaceSpeed,
            Vector3.scale(vec(f, r[n]!, true), w.weights[n]!),
          );
        }
        if (!denom) return;
        const relative = Vector3.subtract(vec(p, i, true), surfaceSpeed);
        let normal: Vector3;
        if (distance > 1e-12 * Math.max(radius, 1e-12)) normal = Vector3.scale(delta, 1 / distance);
        else {
          const cross = Vector3.cross(Vector3.subtract(t[1], t[0]), Vector3.subtract(t[2], t[0]));
          if (!Vector3.length(cross)) return;
          normal = triangleNormal(t);
          if (Vector3.dot(normal, relative) > 0) normal = Vector3.scale(normal, -1);
        }
        const correction = (radius - distance) / denom,
          speed = Vector3.dot(normal, relative),
          jn = speed < 0 ? (-(1 + e) * speed) / denom : 0;
        apply(p, i, normal, p.invMass[i]! * correction);
        for (let n = 0; n < 3; n++)
          apply(f, r[n]!, normal, -f.invMass[r[n]!]! * w.weights[n]! * correction);
        if (jn > 0) {
          const slip = Vector3.subtract(relative, Vector3.scale(normal, speed)),
            mag = Vector3.length(slip),
            impulse = Vector3.add(
              Vector3.scale(normal, jn),
              Vector3.scale(slip, mag ? -Math.min(mu * jn, mag / denom) / mag : 0),
            );
          apply(p, i, impulse, p.invMass[i]!, true);
          for (let n = 0; n < 3; n++)
            apply(f, r[n]!, impulse, -f.invMass[r[n]!]! * w.weights[n]!, true);
        }
        contacts++;
      });
    }
    return contacts;
  }
}
