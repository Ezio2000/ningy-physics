import { orthonormalBasis, Vector3 } from "@ningy/physics-math";
import { supportPoint } from "@ningy/physics-geometry";
import type { ContactGeometry, ContactVisitor } from "../shared/colliders.js";
import { ConvexProxy, type ConvexSupport } from "./support.js";
import type { ConvexWitness } from "./gjk.js";
export class PointSupport implements ConvexSupport {
  readonly margin = 0;
  readonly radius = 0;
  constructor(
    readonly dimension: 2 | 3,
    public x = 0,
    public y = 0,
    public z = 0,
  ) {}
  support(_x: number, _y: number, _z: number, out: ReturnType<typeof supportPoint>): void {
    out.x = out.y = out.z = out.feature = 0;
  }
}
export interface PlaneSurface {
  readonly position: Vector3;
  readonly normal: Vector3;
}
export function planeWitness(a: ConvexSupport, plane: PlaneSurface): ConvexWitness {
  const n = plane.normal,
    p = supportPoint();
  a.support(-n[0], -n[1], -n[2], p);
  const x = p.x - a.margin * n[0],
    y = p.y - a.margin * n[1],
    z = p.z - a.margin * n[2];
  const d =
      (a.x - plane.position[0] + x) * n[0] +
      (a.y - plane.position[1] + y) * n[1] +
      (a.z - plane.position[2] + z) * n[2],
    pointA: Vector3 = [a.x + x, a.y + y, a.z + z];
  return {
    distance: d,
    normal: [-n[0], -n[1], -n[2]],
    pointA,
    pointB: [pointA[0] - n[0] * d, pointA[1] - n[1] * d, pointA[2] - n[2] * d],
    lowerBound: d,
    featureA: p.feature,
    featureB: 0,
    iterations: 0,
    penetrationIterations: 0,
    converged: true,
  };
}
export function writeContact(
  w: ConvexWitness,
  a: ConvexSupport,
  b: Vector3,
  out: ContactGeometry,
): void {
  [out.nx, out.ny, out.nz] = w.normal;
  out.depth = Math.max(0, -w.distance);
  out.rax = w.pointA[0] - a.x;
  out.ray = w.pointA[1] - a.y;
  out.raz = w.pointA[2] - a.z;
  out.rbx = w.pointB[0] - b[0];
  out.rby = w.pointB[1] - b[1];
  out.rbz = w.pointB[2] - b[2];
  // Pair Cantor coding keeps features independent of changing contact order.
  const s = w.featureA + w.featureB;
  out.feature = (s * (s + 1)) / 2 + w.featureB;
}
/** Perturbed tangents recover the extent of a planar support patch. Rounded contacts collapse to one witness. */
export function convexPlaneContacts(
  a: ConvexProxy,
  plane: PlaneSurface,
  out: ContactGeometry,
  visit: ContactVisitor,
  margin = 0,
): void {
  const hit = planeWitness(a, plane);
  if (hit.distance > margin) return;
  const n = plane.normal;
  const [u, v] =
    a.dimension === 2 ? [[n[1], -n[0], 0] as Vector3, [0, 0, 0] as Vector3] : orthonormalBasis(n);
  const sample = supportPoint(),
    seen: Vector3[] = [],
    skin = a.margin,
    tolerance = 1e-8 * a.radius;
  let count = 0;
  const directions =
    a.dimension === 2
      ? [u, Vector3.scale(u, -1)]
      : [u, Vector3.scale(u, -1), v, Vector3.scale(v, -1)];
  for (let i = 0; i < directions.length; i++) {
    const t = directions[i]!;
    a.support(-n[0] + 1e-9 * t[0], -n[1] + 1e-9 * t[1], -n[2] + 1e-9 * t[2], sample);
    const x = sample.x - skin * n[0],
      y = sample.y - skin * n[1],
      z = sample.z - skin * n[2],
      gap =
        (a.x - plane.position[0] + x) * n[0] +
        (a.y - plane.position[1] + y) * n[1] +
        (a.z - plane.position[2] + z) * n[2];
    if (
      gap > margin + tolerance ||
      gap > hit.distance + tolerance ||
      seen.some((p) => Math.hypot(x - p[0], y - p[1], z - p[2]) <= tolerance)
    )
      continue;
    seen.push([x, y, z]);
    out.nx = -n[0];
    out.ny = -n[1];
    out.nz = -n[2];
    out.depth = Math.max(0, -gap);
    out.rax = x;
    out.ray = y;
    out.raz = z;
    out.rbx = a.x - plane.position[0] + x - gap * n[0];
    out.rby = a.y - plane.position[1] + y - gap * n[1];
    out.rbz = a.z - plane.position[2] + z - gap * n[2];
    out.feature = sample.feature * 5 + i;
    visit(out);
    count++;
  }
  if (!count) {
    writeContact(hit, a, plane.position, out);
    visit(out);
  }
}
