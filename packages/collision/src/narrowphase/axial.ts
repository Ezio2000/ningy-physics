import { Vector3, orthonormalBasis } from "@ningy/physics-math";
import { supportPoint, type SupportPoint } from "@ningy/physics-geometry";
import { ConvexProxy, type ConvexSupport } from "./support.js";
import type { ConvexWitness } from "./gjk.js";
function revolved(p: ConvexSupport): p is ConvexProxy {
  return (
    p instanceof ConvexProxy &&
    p.dimension === 3 &&
    (p.shape.kind === "cylinder" ||
      p.shape.kind === "cone" ||
      p.shape.kind === "capsule" ||
      p.shape.kind === "sphere")
  );
}
class Meridian implements ConvexSupport {
  readonly dimension = 2;
  readonly z = 0;
  readonly radius: number;
  readonly margin: number;
  private readonly local = supportPoint();
  constructor(
    private readonly source: ConvexProxy,
    readonly x: number,
    readonly y: number,
    private readonly radial: Vector3,
    private readonly axis: Vector3,
  ) {
    this.radius = source.radius;
    this.margin = source.margin;
  }
  support(x: number, y: number, _z: number, out: SupportPoint): void {
    const n = this.radial,
      u = this.axis,
      p = this.local;
    this.source.support(x * n[0] + y * u[0], x * n[1] + y * u[1], x * n[2] + y * u[2], p);
    out.x = p.x * n[0] + p.y * n[1] + p.z * n[2];
    out.y = p.x * u[0] + p.y * u[1] + p.z * u[2];
    out.z = 0;
    out.feature = p.feature;
  }
}
/** Rotational symmetry gives an exact meridian cross section for parallel bodies of revolution. */
export function axialQuery(
  a: ConvexSupport,
  b: ConvexSupport,
  measure: (a: ConvexSupport, b: ConvexSupport) => ConvexWitness,
): ConvexWitness | undefined {
  if (!revolved(a) || !revolved(b) || (a.margin && b.margin)) return;
  if (a.center[0] || a.center[2] || b.center[0] || b.center[2]) return;
  const sa = a.shape.kind === "sphere",
    sb = b.shape.kind === "sphere",
    aa: Vector3 = [a.axes[3]!, a.axes[4]!, a.axes[5]!],
    ba: Vector3 = [b.axes[3]!, b.axes[4]!, b.axes[5]!];
  if (!sa && !sb && Vector3.length(Vector3.cross(aa, ba)) > 1e-13) return;
  const axis = sa ? ba : aa,
    offset: Vector3 = [b.x - a.x, b.y - a.y, b.z - a.z],
    y = Vector3.dot(axis, offset),
    side = Vector3.subtract(offset, Vector3.scale(axis, y)),
    size = Vector3.length(side),
    radial =
      size > 1e-13 * Math.max(a.radius, b.radius, size)
        ? Vector3.scale(side, 1 / size)
        : orthonormalBasis(axis)[0];
  const hit = measure(
      new Meridian(a, 0, 0, radial, axis),
      new Meridian(b, Vector3.dot(offset, radial), y, radial, axis),
    ),
    origin: Vector3 = [a.x, a.y, a.z];
  const map = (p: Vector3) => Vector3.add(Vector3.scale(radial, p[0]), Vector3.scale(axis, p[1]));
  return {
    ...hit,
    normal: map(hit.normal),
    pointA: Vector3.add(origin, map(hit.pointA)),
    pointB: Vector3.add(origin, map(hit.pointB)),
  };
}
