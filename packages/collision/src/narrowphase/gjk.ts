import { axialQuery } from "./axial.js";
import { positive, integer } from "@ningy/physics-core";
import type { Vector3 } from "@ningy/physics-math";
import { Simplex } from "./simplex.js";
import { penetration } from "./epa.js";
import { SupportPair, vertex, type ConvexSupport, type MinkowskiVertex } from "./support.js";
export interface ConvexQueryOptions {
  readonly tolerance?: number;
  readonly iterations?: number;
  readonly penetrationTolerance?: number;
  readonly penetrationIterations?: number;
}
export interface ConvexWitness {
  readonly subshapeB?: number;
  /** Positive separation, negative penetration. The normal points from A towards B. */
  readonly distance: number;
  readonly normal: Vector3;
  readonly pointA: Vector3;
  readonly pointB: Vector3;
  readonly featureA: number;
  readonly featureB: number;
  readonly iterations: number;
  readonly penetrationIterations: number;
  readonly converged: boolean;
  /** Separating-plane lower bound used for conservative motion advancement. */ readonly lowerBound: number;
}
function witness(
  pair: SupportPair,
  points: readonly MinkowskiVertex[],
  weights: ArrayLike<number>,
  count: number,
  normal: Vector3,
  core: number,
  lower: number,
  iterations: number,
  epa: number,
  converged: boolean,
): ConvexWitness {
  let ax = 0,
    ay = 0,
    az = 0,
    bx = 0,
    by = 0,
    bz = 0,
    fa = 0,
    fb = 0,
    best = -Infinity;
  for (let i = 0; i < count; i++) {
    const v = points[i]!,
      w = weights[i]!;
    ax += w * v.ax;
    ay += w * v.ay;
    az += w * v.az;
    bx += w * v.bx;
    by += w * v.by;
    bz += w * v.bz;
    if (w > best) {
      best = w;
      fa = v.fa;
      fb = v.fb;
    }
  }
  const a = pair.a,
    b = pair.b,
    r = a.margin,
    s = b.margin;
  return {
    distance: core - r - s,
    lowerBound: lower - r - s,
    normal,
    pointA: [a.x + ax + r * normal[0], a.y + ay + r * normal[1], a.z + az + r * normal[2]],
    pointB: [b.x + bx - s * normal[0], b.y + by - s * normal[1], b.z + bz - s * normal[2]],
    featureA: fa,
    featureB: fb,
    iterations,
    penetrationIterations: epa,
    converged,
  };
}
/** GJK distance and EPA penetration with paired support witnesses. Reuse one workspace for sequential queries. */
export class ConvexQuery {
  private readonly simplex = new Simplex();
  private readonly next = vertex();
  private pair: SupportPair | undefined;
  readonly tolerance: number;
  readonly iterations: number;
  readonly penetrationTolerance: number;
  readonly penetrationIterations: number;
  constructor(options: ConvexQueryOptions = {}) {
    this.tolerance = positive(options.tolerance ?? 1e-8, "GJK tolerance");
    this.iterations = integer(options.iterations ?? 96, 1, 4096, "GJK iterations");
    this.penetrationTolerance = positive(options.penetrationTolerance ?? 1e-6, "EPA tolerance");
    this.penetrationIterations = integer(
      options.penetrationIterations ?? 192,
      1,
      4096,
      "EPA iterations",
    );
  }
  distance(a: ConvexSupport, b: ConvexSupport): ConvexWitness {
    return axialQuery(a, b, this.measure) ?? this.measure(a, b);
  }
  private readonly measure = (a: ConvexSupport, b: ConvexSupport): ConvexWitness => {
    if (a.dimension !== b.dimension) throw new RangeError("Convex query dimensions differ");
    const pair = (this.pair ??= new SupportPair(a, b));
    pair.a = a;
    pair.b = b;
    const s = this.simplex;
    s.size = 1;
    let x = b.x - a.x,
      y = b.y - a.y,
      z = b.z - a.z;
    if (x === 0 && y === 0 && z === 0) x = 1;
    pair.write(x, y, z, s.points[0]!);
    let iteration = 0;
    for (;;) {
      s.reduce();
      const d = Math.hypot(s.x, s.y, s.z);
      if (d <= this.tolerance * 1e-3 || s.size === a.dimension + 1) {
        const p = penetration(pair, s, this.penetrationTolerance, this.penetrationIterations);
        return witness(
          pair,
          p.points,
          p.weights,
          p.points.length,
          p.normal,
          -p.depth,
          -p.depth,
          iteration,
          p.iterations,
          p.converged,
        );
      }
      x = -s.x / d;
      y = -s.y / d;
      z = -s.z / d;
      pair.write(x, y, z, this.next);
      const lower = Math.max(0, -(x * this.next.x + y * this.next.y + z * this.next.z)),
        gap = d - lower;
      const converged =
        gap <= this.tolerance ||
        s.duplicate(this.next, Number.EPSILON * Math.max(a.radius, b.radius, d));
      if (converged || iteration >= this.iterations)
        return witness(
          pair,
          s.points,
          s.weights,
          s.size,
          [x, y, z],
          d,
          Math.min(d, lower),
          iteration,
          0,
          converged,
        );
      const target = s.points[s.size++]!;
      Object.assign(target, this.next);
      iteration++;
    }
  };
}
