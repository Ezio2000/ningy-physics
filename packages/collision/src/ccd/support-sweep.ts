import type { SparseIndex } from "@ningy/physics-core";
import { expandedAabb, sweptAabb, type Aabb } from "@ningy/physics-geometry";
import {
  conjugate,
  multiplyQuaternion,
  rotateVector,
  Vector3,
  type Quaternion,
} from "@ningy/physics-math";
import { convexContacts } from "../narrowphase/contact-patch.js";
import {
  convexPlaneContacts,
  planeWitness,
  type PlaneSurface,
} from "../narrowphase/convex-contact.js";
import type { ConvexProxy } from "../narrowphase/support.js";
import { boundsAt } from "../broadphase/proxy-bounds.js";
import { subshapePairAllowed, visitCollider } from "../midphase/aggregate-contact.js";
import { convexBounds } from "../midphase/compound-collider.js";
import {
  createContactGeometry,
  type ContactGeometry,
  type ColliderStore,
} from "../shared/colliders.js";
import type { SweepMotion } from "./linear-sweep.js";
import {
  approaching,
  departureProbe,
  type RotationPath,
  type SweepSettings,
  type ConvexImpact,
} from "./box-sweep.js";
import { coreVertices, rotatingPlaneTime } from "./rotating-plane.js";
class RigidPath {
  readonly q = new Float64Array(4);
  readonly initial: Quaternion;
  readonly speed: number;
  readonly reach: number;
  constructor(
    readonly row: number,
    readonly center: Vector3,
    readonly velocity: Vector3,
    readonly angular: number,
    readonly radius: number,
    readonly path: RotationPath,
    limit: number,
  ) {
    path.predictOrientation(row, 0, this.q);
    this.initial = conjugate([this.q[0]!, this.q[1]!, this.q[2]!, this.q[3]!]);
    this.speed = Vector3.length(velocity);
    this.reach = Math.min(2, angular * limit) * radius;
  }
  poseLeaf(src: ConvexProxy, out: ConvexProxy, time: number): void {
    if (!time || !this.angular) {
      out.x = src.x + this.velocity[0] * time;
      out.y = src.y + this.velocity[1] * time;
      out.z = src.z + this.velocity[2] * time;
      out.axes.set(src.axes);
      return;
    }
    this.path.predictOrientation(this.row, time, this.q);
    const change = multiplyQuaternion(
        [this.q[0]!, this.q[1]!, this.q[2]!, this.q[3]!],
        this.initial,
      ),
      offset = rotateVector(change, [
        src.x - this.center[0],
        src.y - this.center[1],
        src.z - this.center[2],
      ]);
    out.x = this.center[0] + time * this.velocity[0] + offset[0];
    out.y = this.center[1] + time * this.velocity[1] + offset[1];
    out.z = this.center[2] + time * this.velocity[2] + offset[2];
    for (let i = 0; i < 9; i += 3)
      out.axes.set(rotateVector(change, [src.axes[i]!, src.axes[i + 1]!, src.axes[i + 2]!]), i);
  }
  offset(p: ConvexProxy, t: number): Vector3 {
    return [
      p.x - this.center[0] - this.velocity[0] * t,
      p.y - this.center[1] - this.velocity[1] * t,
      p.z - this.center[2] - this.velocity[2] * t,
    ];
  }
  leafSpeed(p: ConvexProxy): number {
    return (
      this.angular *
      (p.radius -
        p.margin +
        Math.hypot(p.x - this.center[0], p.y - this.center[1], p.z - this.center[2]))
    );
  }
}
/** Continuous GJK on actual integrator trajectories, including off-center compound leaves. */
export class SupportSweep {
  search(
    store: ColliderStore,
    a: number,
    b: number,
    index: SparseIndex,
    motion: SweepMotion,
    path: RotationPath,
    limit: number,
    settings: SweepSettings,
    overrideA?: ConvexProxy,
    overrideB?: ConvexProxy,
  ): ConvexImpact | undefined {
    const f = store.data.fields,
      keyA = store.index.keyAt(a),
      keyB = store.index.keyAt(b),
      make = (row: number, key: number) => {
        const i = index.rowOf(key);
        return new RigidPath(
          i,
          [f.x[row]!, f.y[row]!, f.z[row]!],
          [motion.vx[i]!, motion.vy[i]!, motion.vz?.[i] ?? 0],
          path.angularSweepBound(i, limit),
          f.radius[row]!,
          path,
          limit,
        );
      };
    const A = make(a, keyA),
      B = make(b, keyB),
      plane = f.radius[b] === 0 ? store.planeAt(b) : undefined,
      rel = Vector3.subtract(B.velocity, A.velocity);
    const relativeBounds = (box: Aabb, v: Vector3, angular: number) =>
      expandedAabb(sweptAabb(box, Vector3.scale(v, limit)), angular + settings.toiTolerance);
    const initial = plane ? undefined : relativeBounds(boundsAt(f, b), rel, A.reach + B.reach);
    let earliest: ConvexImpact | undefined;
    const scan = (
      first: ConvexProxy,
      ida: number,
      second: ConvexProxy | undefined,
      idb: number,
    ) => {
      if (!subshapePairAllowed(store, a, ida, b, idb)) return;
      const result = this.leaves(
        store,
        a,
        b,
        first,
        second,
        ida,
        idb,
        plane,
        A,
        B,
        rel,
        motion,
        Math.min(earliest?.time ?? limit, limit),
        settings,
      );
      if (
        result &&
        (!earliest ||
          result.time < earliest.time ||
          (result.time === earliest.time && earliest.clamped && !result.clamped))
      )
        earliest = result;
    };
    const visitFirst = (first: ConvexProxy, ida: number) => {
      if (plane) scan(first, ida, undefined, 0);
      else if (overrideB) scan(first, ida, overrideB, 0);
      else
        visitCollider(
          store,
          b,
          relativeBounds(convexBounds(first), Vector3.scale(rel, -1), A.reach + B.reach),
          a,
          (second, idb) => scan(first, ida, second, idb),
        );
    };
    if (overrideA) visitFirst(overrideA, 0);
    else visitCollider(store, a, initial, b, visitFirst);
    return earliest;
  }
  private leaves(
    store: ColliderStore,
    a: number,
    b: number,
    first: ConvexProxy,
    second: ConvexProxy | undefined,
    idA: number,
    idB: number,
    plane: PlaneSurface | undefined,
    A: RigidPath,
    B: RigidPath,
    rel: Vector3,
    motion: SweepMotion,
    limit: number,
    settings: SweepSettings,
  ): ConvexImpact | undefined {
    const pa = first.copy(),
      pb = second?.copy(),
      out = createContactGeometry(),
      angular = A.leafSpeed(first) + (second ? B.leafSpeed(second) : 0);
    out.a = store.index.keyAt(a);
    out.b = store.index.keyAt(b);
    out.subshapeA = idA;
    out.subshapeB = idB;
    store.mixContact(a, b, out);
    let t = 0,
      leaving = false;
    if (plane && angular && A.path.hasConstantSpin?.(A.row)) {
      const vertices = coreVertices(first, A.center);
      if (vertices) {
        const n = plane.normal,
          ia = A.row;
        t = rotatingPlaneTime(
          vertices,
          n,
          [motion.wx?.[ia] ?? 0, motion.wy?.[ia] ?? 0, motion.wz?.[ia] ?? motion.omega?.[ia] ?? 0],
          Vector3.dot(Vector3.subtract(A.center, plane.position), n) -
            first.margin -
            (settings.ccdSlop ?? 0),
          -Vector3.dot(rel, n),
          limit,
        );
        if (!Number.isFinite(t)) return;
      }
    }
    for (let i = 0; i < settings.toiIterations; i++) {
      A.poseLeaf(first, pa, t);
      if (pb && second) B.poseLeaf(second, pb, t);
      const w = pb ? store.convexQuery.distance(pa, pb) : planeWitness(pa, plane!);
      if (w.distance <= settings.toiTolerance) {
        const contacts: ContactGeometry[] = [],
          da = A.offset(pa, t),
          db = pb ? B.offset(pb, t) : ([0, 0, 0] as const);
        const capture = (p: Readonly<ContactGeometry>) => {
          contacts.push({
            ...p,
            rax: p.rax + da[0],
            ray: p.ray + da[1],
            raz: p.raz + da[2],
            rbx: p.rbx + db[0],
            rby: p.rby + db[1],
            rbz: p.rbz + db[2],
          });
        };
        if (plane) convexPlaneContacts(pa, plane, out, capture, settings.toiTolerance);
        else convexContacts(pa, pb!, w, out, capture);
        if (store.hooks.modify) {
          let n = 0;
          for (const p of contacts) {
            const value = store.modified(p);
            if (value && !value.sensor) contacts[n++] = value;
          }
          contacts.length = n;
          if (!n) return;
        }
        if (leaving || (t === 0 && !approaching(contacts, motion, A.row, B.row, ...rel))) {
          if (!angular || t >= limit) return;
          leaving = true;
          t = departureProbe(t, limit, angular, settings.toiTolerance);
          continue;
        }
        return { time: t, contacts, clamped: false };
      }
      leaving = false;
      const closing = angular - Vector3.dot(rel, w.normal);
      if (closing <= 0) return;
      const h = w.lowerBound / closing;
      if (!(h > 0) || t + h === t) break;
      if (t + h > limit) return;
      t += h;
    }
    return { time: t, contacts: [], clamped: true };
  }
}
