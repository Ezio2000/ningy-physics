import { checkVector, type Vector3 } from "@ningy/physics-math";
import type { SupportPoint } from "@ningy/physics-geometry";
import { ConvexQuery, type ConvexWitness } from "../narrowphase/gjk.js";
import type { ConvexSupport } from "../narrowphase/support.js";
class MovingSupport implements ConvexSupport {
  x: number;
  y: number;
  z: number;
  get radius() {
    return this.source.radius;
  }
  get margin() {
    return this.source.margin;
  }
  get dimension() {
    return this.source.dimension;
  }
  constructor(private readonly source: ConvexSupport) {
    this.x = source.x;
    this.y = source.y;
    this.z = source.z;
  }
  support(x: number, y: number, z: number, out: SupportPoint): void {
    this.source.support(x, y, z, out);
  }
}
export interface ConvexCastHit {
  readonly fraction: number;
  readonly contact: ConvexWitness;
}
/** Translate A relative to B through one displacement. Uses the lower separating bound at each sample. */
export function castConvex(
  a: ConvexSupport,
  b: ConvexSupport,
  displacement: Vector3,
  query = new ConvexQuery(),
): ConvexCastHit | undefined {
  checkVector(displacement, 3, "displacement");
  if (a.dimension === 2 && displacement[2] !== 0)
    throw new RangeError("Planar displacement has a spatial component");
  const moving = new MovingSupport(a);
  let t = 0;
  for (let i = 0; i <= query.iterations; i++) {
    const hit = query.distance(moving, b);
    if (hit.distance <= query.tolerance) return { fraction: t, contact: hit };
    const closing =
      displacement[0] * hit.normal[0] +
      displacement[1] * hit.normal[1] +
      displacement[2] * hit.normal[2];
    if (closing <= 0) return;
    const step = hit.lowerBound / closing;
    if (!hit.converged && step <= 0) throw new Error("Unresolved separating distance during cast");
    const next = t + step;
    if (next === t) return { fraction: t, contact: hit };
    if (next > 1 + 8 * Number.EPSILON) return;
    t = Math.min(next, 1);
    moving.x = a.x + t * displacement[0];
    moving.y = a.y + t * displacement[1];
    moving.z = a.z + t * displacement[2];
  }
  throw new Error("Convex cast did not converge");
}
