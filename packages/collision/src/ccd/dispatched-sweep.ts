import type { SparseIndex } from "@ningy/physics-core";
import { Vector3 } from "@ningy/physics-math";
import { createContactGeometry, type ContactGeometry } from "../contact/geometry.js";
import type { ColliderStore } from "../shared/colliders.js";
import {
  approaching,
  departureProbe,
  type ConvexImpact,
  type RotationPath,
  type SweepSettings,
} from "./box-sweep.js";
import type { SweepMotion } from "./linear-sweep.js";
import {
  validateWitness,
  writePatch,
  type DispatchShape,
  type PairRule,
} from "../narrowphase/dispatch.js";
/** Conservative advancement uses the installed pair's signed distance and the same angular trajectory as the bodies. */
export function continuousRule(
  rule: PairRule,
  store: ColliderStore,
  a: number,
  b: number,
  index: SparseIndex,
  motion: SweepMotion,
  path: RotationPath,
  limit: number,
  settings: SweepSettings,
): ConvexImpact | undefined {
  const A = store.dispatchShape(a),
    B = store.dispatchShape(b),
    ia = index.rowOf(A.key),
    ib = index.rowOf(B.key),
    q = new Float64Array(4);
  const velocity = (i: number): Vector3 => [motion.vx[i]!, motion.vy[i]!, motion.vz?.[i] ?? 0],
    va = velocity(ia),
    vb = velocity(ib),
    rel = Vector3.subtract(vb, va);
  const angular =
      store.data.fields.radius[a]! * path.angularSweepBound(ia, limit) +
      store.data.fields.radius[b]! * path.angularSweepBound(ib, limit),
    tol = settings.toiTolerance + (settings.ccdSlop ?? 0);
  const pose = (row: number, body: number, base: DispatchShape, v: Vector3, time: number) => {
    path.predictOrientation(body, time, q);
    return store.dispatchShape(row, {
      position: Vector3.add(base.center, Vector3.scale(v, time)),
      orientation: [q[0]!, q[1]!, q[2]!, q[3]!],
    });
  };
  let t = 0,
    leaving = false;
  for (let i = 0; i < settings.toiIterations; i++) {
    const first = t ? pose(a, ia, A, va, t) : A,
      second = t ? pose(b, ib, B, vb, t) : B,
      w = validateWitness(
        rule.algorithm.distance(rule.reversed ? second : first, rule.reversed ? first : second),
        store.dimension,
      );
    if (w.distance <= tol) {
      const p = createContactGeometry(),
        points: ContactGeometry[] = [];
      store.mixContact(a, b, p);
      writePatch(rule, first, second, w, store.dimension, p, tol, (c) => points.push({ ...c }));
      if (!points.length) return;
      if (leaving || (t === 0 && !approaching(points, motion, ia, ib, ...rel))) {
        if (!angular || t >= limit) return;
        leaving = true;
        t = departureProbe(t, limit, angular, tol);
        continue;
      }
      return { time: t, contacts: points, clamped: false };
    }
    leaving = false;
    const closing = angular - (rule.reversed ? -1 : 1) * Vector3.dot(rel, w.normal);
    if (closing <= 0) return;
    const next = t + (w.distance - (settings.ccdSlop ?? 0)) / closing;
    if (next > limit) return;
    if (next <= t) break;
    t = next;
  }
  return { time: t, contacts: [], clamped: true };
}
