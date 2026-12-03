import {
  ConstraintRows,
  refreshContactArms,
  witnessSeparation,
  type ContactBatch,
  type Jacobian,
} from "@ningy/physics-constraints";
import { Bodies2D, Bodies3D } from "@ningy/physics-dynamics";
import { orthonormalBasis, Symmetric3, Vector3 } from "@ningy/physics-math";
import { RigidRowSolver, type FrictionCone, type ConstraintConvergence } from "./rigid-rows.js";
import type { SolverSettings } from "../shared/settings.js";
function jacobian(n: Vector3, ra: Vector3, rb: Vector3): Jacobian {
  return {
    linearA: Vector3.scale(n, -1),
    angularA: Vector3.scale(Vector3.cross(ra, n), -1),
    linearB: n,
    angularB: Vector3.cross(rb, n),
  };
}
const zero: Vector3 = [0, 0, 0],
  spinZ: Vector3 = [0, 0, 1];
/** Principal directions of the material friction ellipse restricted to the contact plane. */
function frictionBasis(n: Vector3, planar: boolean, m: Symmetric3 | undefined) {
  let [u, v] = planar ? [[-n[1], n[0], 0] as Vector3, zero] : orthonormalBasis(n);
  if (!m) return { u, v, su: 1, sv: 1 };
  const a = Vector3.dot(u, Symmetric3.apply(m, u));
  if (planar) return { u, v, su: 1 / Math.sqrt(a), sv: 1 };
  const mv = Symmetric3.apply(m, v),
    b = Vector3.dot(u, mv),
    d = Vector3.dot(v, mv),
    angle = 0.5 * Math.atan2(2 * b, a - d),
    c = Math.cos(angle),
    s = Math.sin(angle),
    old = u;
  u = Vector3.add(Vector3.scale(old, c), Vector3.scale(v, s));
  v = Vector3.subtract(Vector3.scale(v, c), Vector3.scale(old, s));
  return {
    u,
    v,
    su: 1 / Math.sqrt(Vector3.dot(u, Symmetric3.apply(m, u))),
    sv: 1 / Math.sqrt(Vector3.dot(v, Symmetric3.apply(m, v))),
  };
}
function supportDepths(b: Bodies2D | Bodies3D, batch: ContactBatch): Int32Array {
  const n = b.size,
    c = batch.data.fields,
    levels = new Int32Array(n).fill(-1),
    neighbors: number[][] = Array.from({ length: n }, () => []),
    queue: number[] = [];
  for (let i = 0; i < n; i++)
    if (!b.data.fields.invMass[i]) {
      levels[i] = 0;
      queue.push(i);
    }
  for (let i = 0; i < batch.size; i++)
    if (!c.sensor[i]) {
      const a = c.a[i]!,
        b = c.b[i]!;
      neighbors[a]!.push(b);
      neighbors[b]!.push(a);
    }
  for (let j = 0; j < queue.length; j++) {
    const row = queue[j]!;
    for (const other of neighbors[row]!)
      if (levels[other]! < 0) {
        levels[other] = levels[row]! + 1;
        queue.push(other);
      }
  }
  return levels;
}
function pointVelocity(b: Bodies2D | Bodies3D, i: number, offset: Vector3): Vector3 {
  if (b instanceof Bodies2D) {
    const f = b.data.fields,
      w = f.omega[i]!;
    return [f.vx[i]! - w * offset[1], f.vy[i]! + w * offset[0], 0];
  }
  const f = b.data.fields;
  return Vector3.add(
    [f.vx[i]!, f.vy[i]!, f.vz[i]!],
    Vector3.cross([f.wx[i]!, f.wy[i]!, f.wz[i]!], offset),
  );
}
export function usesRowContactSolver(s: SolverSettings): boolean {
  return (
    s.solverStrategy === "jacobi" ||
    s.shockPropagation ||
    s.contactCompliance > 0 ||
    s.relaxation !== 1 ||
    s.convergenceThreshold > 0 ||
    s.frictionModel !== "cone"
  );
}
export class ContactRowSolver {
  readonly rows: ConstraintRows;
  constructor(options?: import("@ningy/physics-memory").ColumnOptions) {
    this.rows = new ConstraintRows(options);
  }
  private readonly cones: FrictionCone[] = [];
  private readonly slots: number[] = [];
  private readonly u: Vector3[] = [];
  private readonly v: Vector3[] = [];
  solve(
    b: Bodies2D | Bodies3D,
    batch: ContactBatch,
    solver: RigidRowSolver,
    s: SolverSettings,
    ratio: number,
    dt: number,
  ): ConstraintConvergence {
    const rows = this.rows,
      c = batch.data.fields,
      planar = b instanceof Bodies2D;
    rows.clear();
    this.cones.length = 0;
    for (let i = 0; i < batch.size; i++) {
      this.slots[i] = -1;
      const a = c.a[i]!,
        j = c.b[i]!,
        f = b.data.fields;
      if (c.sensor[i] || ((!f.invMass[a] || f.sleeping[a]) && (!f.invMass[j] || f.sleeping[j]))) {
        c.normalMass[i] = 0;
        continue;
      }
      const n: Vector3 = [c.nx[i]!, c.ny[i]!, c.nz[i]!],
        ra: Vector3 = [c.rax[i]!, c.ray[i]!, c.raz[i]!],
        rb: Vector3 = [c.rbx[i]!, c.rby[i]!, c.rbz[i]!];
      const mat = batch.materialAt(i),
        compliance = s.contactCompliance + (mat?.compliance ?? 0),
        threshold = typeof mat?.threshold === "number" ? mat.threshold : s.restitutionThreshold;
      const speed = Vector3.dot(
          n,
          Vector3.subtract(pointVelocity(b, j, rb), pointVelocity(b, a, ra)),
        ),
        bounce =
          s.restitutionModel === "newton" && speed < -threshold ? -speed * c.restitution[i]! : 0,
        bias =
          compliance > 0
            ? Math.min(s.maximumBiasVelocity, Math.max(0, c.depth[i]! - s.penetrationSlop) / dt)
            : s.splitImpulse
              ? 0
              : Math.min(
                  s.maximumBiasVelocity,
                  (s.baumgarteFactor * Math.max(0, c.depth[i]! - s.penetrationSlop)) / dt,
                );
      const gap = witnessSeparation(c, i, b.data.fields, a, j) - c.targetSeparation[i]!,
        normalTarget =
          gap > 1e-10
            ? -gap / dt
            : Math.max(
                bounce,
                compliance > 0
                  ? speed + (bias * dt) / (dt + (mat?.damping ?? 0) * compliance)
                  : bias,
              );
      const add = (
        dir: Vector3,
        channel: number,
        target: number,
        warm: number,
        lower: number,
        soft: number,
        angularOnly = false,
      ) =>
        rows.append({
          ...(angularOnly
            ? { linearA: zero, linearB: zero, angularA: Vector3.scale(dir, -1), angularB: dir }
            : jacobian(dir, ra, rb)),
          a,
          b: j,
          joint: i,
          channel,
          target,
          lower,
          upper: Infinity,
          error: 0,
          softness: soft,
          impulse: warm,
          positional: false,
        });
      const normal = add(
        n,
        0,
        normalTarget,
        c.normalImpulse[i]!,
        0,
        compliance / (dt * (dt + (mat?.damping ?? 0) * compliance)),
      );
      this.slots[i] = normal;
      c.targetVelocity[i] = normalTarget;
      if (s.frictionModel !== "none") {
        const { u, v, su, sv } = frictionBasis(n, planar, mat?.metric),
          surface = mat?.surface ?? zero,
          t: Vector3 = [c.tx[i]!, c.ty[i]!, c.tz[i]!];
        this.u[i] = u;
        this.v[i] = v;
        const first = add(u, 1, Vector3.dot(surface, u), Vector3.dot(u, t), -Infinity, 0),
          second = planar
            ? undefined
            : add(v, 2, Vector3.dot(surface, v), Vector3.dot(v, t), -Infinity, 0);
        this.cones.push({
          normal,
          u: first,
          ...(second === undefined ? {} : { v: second }),
          coefficient: c.friction[i]!,
          staticCoefficient: mat?.staticFriction ?? c.friction[i]!,
          scaleU: su,
          scaleV: sv,
          pyramid: s.frictionModel === "pyramid",
        });
        if (mat?.rollingFriction) {
          const roll = add(planar ? spinZ : u, 3, 0, 0, -Infinity, 0, true);
          this.cones.push({
            normal,
            u: roll,
            ...(planar ? {} : { v: add(v, 4, 0, 0, -Infinity, 0, true) }),
            coefficient: mat.rollingFriction * mat.radius,
            pyramid: false,
          });
        }
        if (mat?.spinningFriction && !planar)
          this.cones.push({
            normal,
            u: add(n, 5, 0, 0, -Infinity, 0, true),
            coefficient: mat.spinningFriction * mat.radius,
            pyramid: false,
          });
      }
    }
    const result = solver.solveVelocity(rows, {
      method: s.solverStrategy === "jacobi" ? "jacobi" : "pgs",
      iterations: s.velocityIterations,
      relaxation: s.relaxation,
      tolerance: s.convergenceThreshold,
      warmFactor: s.warmStarting ? s.warmStartFactor * ratio : 0,
      cones: this.cones,
    });
    const r = rows.data.fields;
    for (let i = 0; i < batch.size; i++) {
      const slot = this.slots[i]!;
      if (slot < 0) continue;
      c.normalMass[i] = r.mass[slot]!;
      c.normalImpulse[i] = r.impulse[slot]!;
      if (s.contactCompliance > 0 || batch.materialAt(i)?.compliance)
        solver.driftImpulse(rows, slot, dt);
      if (s.frictionModel === "none") {
        c.tx[i] = c.ty[i] = c.tz[i] = 0;
        continue;
      }
      const u = this.u[i]!,
        v = this.v[i]!,
        x = r.impulse[slot + 1]!,
        y = planar ? 0 : r.impulse[slot + 2]!;
      c.tx[i] = x * u[0] + y * v[0];
      c.ty[i] = x * u[1] + y * v[1];
      c.tz[i] = x * u[2] + y * v[2];
    }
    if (!s.splitImpulse || s.contactCompliance > 0) return result;
    const levels = s.shockPropagation ? supportDepths(b, batch) : undefined;
    for (let pass = 0; pass < s.positionIterations; pass++) {
      rows.clear();
      for (let i = 0; i < batch.size; i++) {
        if (this.slots[i]! < 0 || batch.materialAt(i)?.compliance) continue;
        const a = c.a[i]!,
          j = c.b[i]!,
          f = b.data.fields;
        refreshContactArms(c, i, f, a, j);
        const error = witnessSeparation(c, i, f, a, j) - c.targetSeparation[i]! + s.penetrationSlop;
        if (error >= 0) continue;
        const n: Vector3 = [c.nx[i]!, c.ny[i]!, c.nz[i]!],
          ra: Vector3 = [c.rax[i]!, c.ray[i]!, c.raz[i]!],
          rb: Vector3 = [c.rbx[i]!, c.rby[i]!, c.rbz[i]!];
        const la = levels?.[a] ?? -1,
          lb = levels?.[j] ?? -1;
        rows.append({
          ...jacobian(n, ra, rb),
          a,
          b: j,
          joint: i,
          channel: 0,
          error,
          target: 0,
          lower: 0,
          upper: Infinity,
          softness: 0,
          impulse: 0,
          positional: true,
          scaleA: la >= 0 && lb > la ? s.shockFactor : 1,
          scaleB: lb >= 0 && la > lb ? s.shockFactor : 1,
        });
      }
      if (!rows.size) break;
      solver.project(rows, s.positionCorrection, s.maxCorrection, true);
    }
    return result;
  }
}
