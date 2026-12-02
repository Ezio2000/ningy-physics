import { integer, type StateValue } from "@ningy/physics-core";
import { checkVector, Vector3, type Transform3D } from "@ningy/physics-math";
import type { Shape2D, Shape3D } from "@ningy/physics-geometry";
import { type ContactGeometry, type ContactVisitor } from "../contact/geometry.js";
import type { ColliderStore } from "../shared/colliders.js";
export interface DispatchShape {
  readonly key: number;
  readonly type: string;
  readonly parameters?: StateValue;
  readonly shape: Shape2D | Shape3D;
  readonly pose: Transform3D;
  readonly center: Vector3;
}
/** Normal points from the first shape to the second. Points are in world coordinates; distance is signed. */
export interface PairWitness {
  readonly normal: Vector3;
  readonly pointA: Vector3;
  readonly pointB: Vector3;
  readonly distance: number;
  readonly feature: number;
  readonly subshapeA?: number;
  readonly subshapeB?: number;
}
export interface PairAlgorithm {
  distance(a: DispatchShape, b: DispatchShape): PairWitness;
  manifold?(
    a: DispatchShape,
    b: DispatchShape,
    witness: PairWitness,
    emit: (point: PairWitness) => void,
  ): void;
}
export interface PairRule {
  readonly algorithm: PairAlgorithm;
  readonly reversed: boolean;
}
export class CollisionDispatch {
  private readonly table = new Map<string, Map<string, PairRule>>();
  get size() {
    return this.table.size;
  }
  register(first: string, second: string, algorithm: PairAlgorithm): void {
    if (!first || !second || this.match(first, second) || typeof algorithm.distance !== "function")
      throw new RangeError("Invalid or duplicate collision rule");
    const put = (a: string, b: string, reversed: boolean) => {
      let row = this.table.get(a);
      if (!row) {
        row = new Map();
        this.table.set(a, row);
      }
      row.set(b, { algorithm, reversed });
    };
    put(first, second, false);
    if (first !== second) put(second, first, true);
  }
  match(first: string, second: string): PairRule | undefined {
    return this.table.get(first)?.get(second);
  }
}
export function validateWitness(p: PairWitness, d: number): PairWitness {
  if (!Number.isFinite(p.distance)) throw new RangeError("Invalid pair distance");
  integer(p.feature, 0, Number.MAX_SAFE_INTEGER, "pair feature");
  integer(p.subshapeA ?? 0, 0, Number.MAX_SAFE_INTEGER, "first subshape");
  integer(p.subshapeB ?? 0, 0, Number.MAX_SAFE_INTEGER, "second subshape");
  for (const v of [p.normal, p.pointA, p.pointB]) checkVector(v, 3, "pair witness");
  if (
    Math.abs(Math.hypot(...p.normal) - 1) > 1e-7 ||
    (d === 2 && (p.normal[2] || p.pointA[2] || p.pointB[2]))
  )
    throw new RangeError("Invalid pair witness direction");
  return p;
}
export function writePatch(
  rule: PairRule,
  A: DispatchShape,
  B: DispatchShape,
  w: PairWitness,
  d: number,
  out: ContactGeometry,
  margin: number,
  emit: ContactVisitor,
) {
  const add = (sample: PairWitness) => {
    const p = validateWitness(sample, d);
    if (p.distance > margin) return;
    const rev = rule.reversed,
      n = rev ? Vector3.scale(p.normal, -1) : p.normal;
    out.a = A.key;
    out.b = B.key;
    [out.nx, out.ny, out.nz] = n;
    [out.rax, out.ray, out.raz] = Vector3.subtract(rev ? p.pointB : p.pointA, A.center);
    [out.rbx, out.rby, out.rbz] = Vector3.subtract(rev ? p.pointA : p.pointB, B.center);
    out.depth = Math.max(0, -p.distance);
    out.feature = p.feature;
    out.subshapeA = (rev ? p.subshapeB : p.subshapeA) ?? 0;
    out.subshapeB = (rev ? p.subshapeA : p.subshapeB) ?? 0;
    emit(out);
  };
  if (rule.algorithm.manifold)
    rule.algorithm.manifold(rule.reversed ? B : A, rule.reversed ? A : B, w, add);
  else add(w);
}
export function discreteRule(
  rule: PairRule,
  store: ColliderStore,
  a: number,
  b: number,
  out: ContactGeometry,
  margin: number,
  emit: ContactVisitor,
): void {
  const A = store.dispatchShape(a),
    B = store.dispatchShape(b),
    w = validateWitness(
      rule.algorithm.distance(rule.reversed ? B : A, rule.reversed ? A : B),
      store.dimension,
    );
  if (w.distance <= margin) writePatch(rule, A, B, w, store.dimension, out, margin, emit);
}
