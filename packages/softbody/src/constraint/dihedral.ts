import { Vector3, wrapAngle } from "@ningy/physics-math";
import type { ParticleId, ParticleSystem3D } from "@ningy/physics-particles";
import type { SurfaceTriangle } from "../collision/surface-contacts.js";
type Quad = readonly [number, number, number, number];
export interface Hinge {
  readonly vertices: Quad;
  readonly rest: number;
  lambda: number;
}
/** Signed dihedral and its nodal gradients for oriented faces (a,b,c) and (b,a,d). */
export function dihedral(
  a: Vector3,
  b: Vector3,
  c: Vector3,
  d: Vector3,
): { angle: number; gradients: readonly Vector3[] } | undefined {
  const e = Vector3.subtract(b, a),
    len = Vector3.length(e);
  if (!len) return;
  const n1 = Vector3.cross(e, Vector3.subtract(c, a)),
    n2 = Vector3.cross(Vector3.subtract(a, b), Vector3.subtract(d, b)),
    l1 = Vector3.dot(n1, n1),
    l2 = Vector3.dot(n2, n2);
  if (!l1 || !l2) return;
  const angle = Math.atan2(Vector3.dot(Vector3.cross(n1, n2), e) / len, Vector3.dot(n1, n2)),
    gc = Vector3.scale(n1, -len / l1),
    gd = Vector3.scale(n2, -len / l2);
  const tc = Vector3.dot(Vector3.subtract(c, a), e) / (len * len),
    td = Vector3.dot(Vector3.subtract(d, a), e) / (len * len),
    ga = Vector3.add(Vector3.scale(gc, tc - 1), Vector3.scale(gd, td - 1)),
    gb = Vector3.add(Vector3.scale(gc, -tc), Vector3.scale(gd, -td));
  return { angle, gradients: [ga, gb, gc, gd] };
}
export function surfaceHinges(
  points: readonly Vector3[],
  faces: readonly SurfaceTriangle[],
): Hinge[] {
  const edges = new Map<string, readonly [number, number, number] | null>(),
    hinges: Hinge[] = [];
  for (const f of faces) {
    for (let k = 0; k < 3; k++) {
      const a = f[k]!,
        b = f[(k + 1) % 3]!,
        c = f[(k + 2) % 3]!,
        key = Math.min(a, b) + "/" + Math.max(a, b),
        old = edges.get(key);
      if (old === undefined) {
        edges.set(key, [a, b, c]);
        continue;
      }
      if (!old || old[0] !== b || old[1] !== a)
        throw new RangeError("Non-manifold or inconsistently wound surface edge");
      const vertices: Quad = [old[0], old[1], old[2], c],
        bend = dihedral(
          points[vertices[0]]!,
          points[vertices[1]]!,
          points[vertices[2]]!,
          points[c]!,
        );
      if (!bend) throw new RangeError("Degenerate surface hinge");
      hinges.push({ vertices, rest: bend.angle, lambda: 0 });
      edges.set(key, null);
    }
  }
  return hinges;
}
export function bendSurface(
  p: ParticleSystem3D,
  members: readonly ParticleId[],
  hinges: readonly Hinge[],
  compliance: number,
  dt: number,
  passes: number,
): void {
  const f = p.data.fields,
    alpha = compliance / (dt * dt);
  for (const e of hinges) e.lambda = 0;
  for (let pass = 0; pass < passes; pass++)
    for (const e of hinges) {
      const r = e.vertices.map((i) => p.row(members[i]!)),
        v = r.map((i) => [f.x[i]!, f.y[i]!, f.z[i]!] as Vector3),
        bend = dihedral(v[0]!, v[1]!, v[2]!, v[3]!);
      if (!bend) continue;
      let den = 0;
      for (let j = 0; j < 4; j++)
        den += f.invMass[r[j]!]! * Vector3.dot(bend.gradients[j]!, bend.gradients[j]!);
      if (!den) continue;
      const dl = (-wrapAngle(bend.angle - e.rest) - alpha * e.lambda) / (den + alpha);
      e.lambda += dl;
      for (let j = 0; j < 4; j++) {
        const i = r[j]!,
          w = f.invMass[i]! * dl,
          g = bend.gradients[j]!,
          x = w * g[0],
          y = w * g[1],
          z = w * g[2];
        f.x[i] = f.x[i]! + x;
        f.y[i] = f.y[i]! + y;
        f.z[i] = f.z[i]! + z;
        f.vx[i] = f.vx[i]! + x / dt;
        f.vy[i] = f.vy[i]! + y / dt;
        f.vz[i] = f.vz[i]! + z / dt;
      }
    }
}
