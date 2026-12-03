import { StrictMath } from "@ningy/physics-core";
import {
  CONTACT_SENSOR,
  CONTACT_TOUCHING,
  type ColliderStore3,
  type ContactStore3,
  MAX_MANIFOLD_POINTS,
} from "@ningy/physics-collision";
import type { Entity } from "@ningy/physics-core";
import { type SoaColumns, SoaStore } from "@ningy/physics-memory";
import type { SolverBodyColumns3 } from "../../shared/solver-bodies.js";

const P = MAX_MANIFOLD_POINTS;

/**
 * Per-step contact constraint rows, one per touching manifold. Built by
 * {@link prepareContactConstraints3}, consumed by a contact solver and
 * written back with {@link storeContactImpulses3}.
 *
 * Non-penetration acts per point. For contact point p (midpoint of the
 * witnesses) with offsets rA = p − cA, rB = p − cB and direction d, the
 * velocity Jacobian is J = [−d, −(rA×d), d, rB×d] and the effective mass is
 * m_eff = 1 / (mA⁻¹ + mB⁻¹ + (I_A⁻¹(rA×d))·(rA×d) + (I_B⁻¹(rB×d))·(rB×d)).
 * Using one point for both bodies keeps each impulse pair collinear, so
 * contacts conserve angular momentum.
 *
 * Friction acts on the patch (as in PhysX and Bepu): two tangent rows at the
 * centroid of the points, bounded by μ·Σλn, and a twist row about the
 * normal, J = [0, −n, 0, n], bounded by μ·Σλn·r̄ with r̄ the mean distance
 * of the points from the centroid. Per-point friction rows exert torques on
 * every Gauss–Seidel update and make tall stacks lean; patch friction
 * does not, and it costs three rows instead of eight.
 */
export const CONTACT_CONSTRAINT_SCHEMA3 = {
  contactRow: "i32",
  bodyA: "i32",
  bodyB: "i32",
  /** 1 when the body is simulated this step, 0 to treat it as immovable. */
  massScaleA: "f64",
  massScaleB: "f64",
  pointCount: "u8",
  normal: { type: "f64", components: 3 },
  tangent1: { type: "f64", components: 3 },
  tangent2: { type: "f64", components: 3 },
  friction: "f64",
  restitution: "f64",
  /** Patch centroid offsets and friction rows. */
  centerA: { type: "f64", components: 3 },
  centerB: { type: "f64", components: 3 },
  tangentMass: { type: "f64", components: 2 },
  twistMass: "f64",
  twistRadius: "f64",
  tangentImpulse: { type: "f64", components: 2 },
  twistImpulse: "f64",
  rA: { type: "f64", components: 3 * P },
  rB: { type: "f64", components: 3 * P },
  /** Offsets in the body frames, to track the anchors while positions are corrected. */
  localA: { type: "f64", components: 3 * P },
  localB: { type: "f64", components: 3 * P },
  separation: { type: "f64", components: P },
  normalMass: { type: "f64", components: P },
  /** Normal relative velocity at preparation; negative when approaching. */
  relativeVelocity: { type: "f64", components: P },
  normalImpulse: { type: "f64", components: P },
  maxNormalImpulse: { type: "f64", components: P },
} as const;

export type ContactConstraintColumns3 = SoaColumns<typeof CONTACT_CONSTRAINT_SCHEMA3>;

export class ContactConstraintStore3 {
  private readonly store = new SoaStore(CONTACT_CONSTRAINT_SCHEMA3, { initialCapacity: 256 });

  get columns(): ContactConstraintColumns3 {
    return this.store.columns;
  }

  get size(): number {
    return this.store.size;
  }

  /** Appends an uninitialized row; `prepareContactConstraints3` writes every field the solver reads. */
  push(): number {
    return this.store.pushUninitialized();
  }

  clear(): void {
    this.store.clear();
  }
}

/**
 * Builds constraint rows for every touching, non-sensor contact with at
 * least one simulated body, and loads warm-start impulses scaled by
 * `warmStartFactor` (0 disables warm starting).
 *
 * Bodies not simulated this step (static, kinematic, or asleep) get a mass
 * scale of 0 and act as immovable; kinematic velocities still enter the
 * relative velocity.
 */
export function prepareContactConstraints3(
  out: ContactConstraintStore3,
  contacts: ContactStore3,
  colliders: ColliderStore3,
  bodies: SolverBodyColumns3,
  isSimulated: (bodyRow: number) => boolean,
  warmStartFactor: number,
): void {
  out.clear();
  const cc = contacts.columns;
  const colliderBodyRow = colliders.columns.bodyRow;
  const {
    position,
    orientation,
    linearVelocity: v,
    angularVelocity: w,
    inverseMass,
    inverseInertiaWorld: s,
  } = bodies;
  for (let contact = 0; contact < contacts.size; contact++) {
    const flags = cc.flags[contact]!;
    const pointCount = cc.pointCount[contact]!;
    if ((flags & CONTACT_TOUCHING) === 0 || (flags & CONTACT_SENSOR) !== 0 || pointCount === 0)
      continue;
    const a = colliderBodyRow[colliders.rowOf(cc.colliderA[contact]! as Entity)]!;
    const b = colliderBodyRow[colliders.rowOf(cc.colliderB[contact]! as Entity)]!;
    const scaleA = isSimulated(a) ? 1 : 0;
    const scaleB = isSimulated(b) ? 1 : 0;
    if (scaleA === 0 && scaleB === 0) continue;
    const row = out.push();
    const k = out.columns;
    k.contactRow[row] = contact;
    k.bodyA[row] = a;
    k.bodyB[row] = b;
    k.massScaleA[row] = scaleA;
    k.massScaleB[row] = scaleB;
    k.pointCount[row] = pointCount;
    k.friction[row] = cc.friction[contact]!;
    k.restitution[row] = cc.restitution[contact]!;
    const nx = cc.normal[contact * 3]!;
    const ny = cc.normal[contact * 3 + 1]!;
    const nz = cc.normal[contact * 3 + 2]!;
    // Tangent basis (Duff et al. 2017). It is discontinuous across n.z = 0,
    // so friction warm starting goes through a world-space impulse vector
    // and never relies on the basis staying the same between steps.
    const sign = nz >= 0 ? 1 : -1;
    const ta = -1 / (sign + nz);
    const tb = nx * ny * ta;
    const t1x = 1 + sign * nx * nx * ta;
    const t1y = sign * tb;
    const t1z = -sign * nx;
    const t2x = tb;
    const t2y = sign + ny * ny * ta;
    const t2z = -ny;
    setVec(k.normal, row, nx, ny, nz);
    setVec(k.tangent1, row, t1x, t1y, t1z);
    setVec(k.tangent2, row, t2x, t2y, t2z);
    const mA = inverseMass[a]! * scaleA;
    const mB = inverseMass[b]! * scaleB;
    for (let p = 0; p < pointCount; p++) {
      const ci = contact * P + p;
      const ri = (row * P + p) * 3;
      const px = 0.5 * (cc.pointA[ci * 3]! + cc.pointB[ci * 3]!);
      const py = 0.5 * (cc.pointA[ci * 3 + 1]! + cc.pointB[ci * 3 + 1]!);
      const pz = 0.5 * (cc.pointA[ci * 3 + 2]! + cc.pointB[ci * 3 + 2]!);
      const rax = px - position[a * 3]!;
      const ray = py - position[a * 3 + 1]!;
      const raz = pz - position[a * 3 + 2]!;
      const rbx = px - position[b * 3]!;
      const rby = py - position[b * 3 + 1]!;
      const rbz = pz - position[b * 3 + 2]!;
      k.rA[ri] = rax;
      k.rA[ri + 1] = ray;
      k.rA[ri + 2] = raz;
      k.rB[ri] = rbx;
      k.rB[ri + 1] = rby;
      k.rB[ri + 2] = rbz;
      toLocal(orientation, a, rax, ray, raz, k.localA, ri);
      toLocal(orientation, b, rbx, rby, rbz, k.localB, ri);
      const pi = row * P + p;
      k.separation[pi] = cc.separation[ci]!;
      k.normalMass[pi] = effectiveMass(
        s,
        a,
        scaleA,
        mA,
        rax,
        ray,
        raz,
        s,
        b,
        scaleB,
        mB,
        rbx,
        rby,
        rbz,
        nx,
        ny,
        nz,
      );
      // Relative velocity of B with respect to A at the contact point.
      const dvx =
        v[b * 3]! +
        w[b * 3 + 1]! * rbz -
        w[b * 3 + 2]! * rby -
        (v[a * 3]! + w[a * 3 + 1]! * raz - w[a * 3 + 2]! * ray);
      const dvy =
        v[b * 3 + 1]! +
        w[b * 3 + 2]! * rbx -
        w[b * 3]! * rbz -
        (v[a * 3 + 1]! + w[a * 3 + 2]! * rax - w[a * 3]! * raz);
      const dvz =
        v[b * 3 + 2]! +
        w[b * 3]! * rby -
        w[b * 3 + 1]! * rbx -
        (v[a * 3 + 2]! + w[a * 3]! * ray - w[a * 3 + 1]! * rax);
      k.relativeVelocity[pi] = dvx * nx + dvy * ny + dvz * nz;
      k.normalImpulse[pi] = warmStartFactor * cc.normalImpulse[ci]!;
      k.maxNormalImpulse[pi] = 0;
    }
    preparePatchFriction(
      k,
      row,
      cc,
      contact,
      bodies,
      a,
      b,
      scaleA,
      scaleB,
      mA,
      mB,
      warmStartFactor,
    );
  }
}

/**
 * Centroid friction rows of constraint `row`: offsets of the point centroid,
 * tangent and twist effective masses, the twist radius r̄, and warm-start
 * impulses projected from the stored world-space friction impulse.
 */
function preparePatchFriction(
  k: ContactConstraintColumns3,
  row: number,
  cc: ContactStore3["columns"],
  contact: number,
  bodies: SolverBodyColumns3,
  a: number,
  b: number,
  scaleA: number,
  scaleB: number,
  mA: number,
  mB: number,
  warmStartFactor: number,
): void {
  const count = k.pointCount[row]!;
  let cx = 0;
  let cy = 0;
  let cz = 0;
  for (let p = 0; p < count; p++) {
    const ri = (row * P + p) * 3;
    cx += k.rA[ri]!;
    cy += k.rA[ri + 1]!;
    cz += k.rA[ri + 2]!;
  }
  cx /= count;
  cy /= count;
  cz /= count;
  let radius = 0;
  for (let p = 0; p < count; p++) {
    const ri = (row * P + p) * 3;
    radius += StrictMath.hypot(k.rA[ri]! - cx, k.rA[ri + 1]! - cy, k.rA[ri + 2]! - cz);
  }
  k.twistRadius[row] = radius / count;
  // Centroid relative to A is (cx, cy, cz); relative to B it shifts by cA − cB.
  const { position, inverseInertiaWorld: s } = bodies;
  const bx = cx + position[a * 3]! - position[b * 3]!;
  const by = cy + position[a * 3 + 1]! - position[b * 3 + 1]!;
  const bz = cz + position[a * 3 + 2]! - position[b * 3 + 2]!;
  setVec(k.centerA, row, cx, cy, cz);
  setVec(k.centerB, row, bx, by, bz);
  const t1x = k.tangent1[row * 3]!;
  const t1y = k.tangent1[row * 3 + 1]!;
  const t1z = k.tangent1[row * 3 + 2]!;
  const t2x = k.tangent2[row * 3]!;
  const t2y = k.tangent2[row * 3 + 1]!;
  const t2z = k.tangent2[row * 3 + 2]!;
  k.tangentMass[row * 2] = effectiveMass(
    s,
    a,
    scaleA,
    mA,
    cx,
    cy,
    cz,
    s,
    b,
    scaleB,
    mB,
    bx,
    by,
    bz,
    t1x,
    t1y,
    t1z,
  );
  k.tangentMass[row * 2 + 1] = effectiveMass(
    s,
    a,
    scaleA,
    mA,
    cx,
    cy,
    cz,
    s,
    b,
    scaleB,
    mB,
    bx,
    by,
    bz,
    t2x,
    t2y,
    t2z,
  );
  const nx = k.normal[row * 3]!;
  const ny = k.normal[row * 3 + 1]!;
  const nz = k.normal[row * 3 + 2]!;
  const twist = scaleA * quadratic(s, a, nx, ny, nz) + scaleB * quadratic(s, b, nx, ny, nz);
  k.twistMass[row] = twist > 0 ? 1 / twist : 0;
  // Project the stored world-space friction impulse onto this step's tangents.
  const fx = cc.frictionImpulse[contact * 3]!;
  const fy = cc.frictionImpulse[contact * 3 + 1]!;
  const fz = cc.frictionImpulse[contact * 3 + 2]!;
  k.tangentImpulse[row * 2] = warmStartFactor * (fx * t1x + fy * t1y + fz * t1z);
  k.tangentImpulse[row * 2 + 1] = warmStartFactor * (fx * t2x + fy * t2y + fz * t2z);
  k.twistImpulse[row] = warmStartFactor * cc.twistImpulse[contact]!;
}

/** Writes accumulated impulses back to the persistent contacts for the next step's warm start. */
export function storeContactImpulses3(
  constraints: ContactConstraintStore3,
  contacts: ContactStore3,
): void {
  const k = constraints.columns;
  const cc = contacts.columns;
  for (let row = 0; row < constraints.size; row++) {
    const contact = k.contactRow[row]!;
    for (let p = 0; p < k.pointCount[row]!; p++) {
      cc.normalImpulse[contact * P + p] = k.normalImpulse[row * P + p]!;
    }
    const l1 = k.tangentImpulse[row * 2]!;
    const l2 = k.tangentImpulse[row * 2 + 1]!;
    for (let a = 0; a < 3; a++) {
      cc.frictionImpulse[contact * 3 + a] =
        l1 * k.tangent1[row * 3 + a]! + l2 * k.tangent2[row * 3 + a]!;
    }
    cc.twistImpulse[contact] = k.twistImpulse[row]!;
  }
}

function setVec(column: Float64Array, row: number, x: number, y: number, z: number): void {
  column[row * 3] = x;
  column[row * 3 + 1] = y;
  column[row * 3 + 2] = z;
}

/** Writes R(q)ᵀ·(x, y, z) for body `body` into `out[offset..]`. */
function toLocal(
  orientation: Float64Array,
  body: number,
  x: number,
  y: number,
  z: number,
  out: Float64Array,
  offset: number,
): void {
  const qx = -orientation[body * 4]!;
  const qy = -orientation[body * 4 + 1]!;
  const qz = -orientation[body * 4 + 2]!;
  const qw = orientation[body * 4 + 3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[offset] = x + qw * tx + qy * tz - qz * ty;
  out[offset + 1] = y + qw * ty + qz * tx - qx * tz;
  out[offset + 2] = z + qw * tz + qx * ty - qy * tx;
}

/** (I⁻¹·u)·u for packed symmetric I⁻¹ of `body`. */
function quadratic(s: Float64Array, body: number, ux: number, uy: number, uz: number): number {
  const k = body * 6;
  const ix = s[k]! * ux + s[k + 3]! * uy + s[k + 4]! * uz;
  const iy = s[k + 3]! * ux + s[k + 1]! * uy + s[k + 5]! * uz;
  const iz = s[k + 4]! * ux + s[k + 5]! * uy + s[k + 2]! * uz;
  return ix * ux + iy * uy + iz * uz;
}

/** Effective mass along direction d; zero when both bodies are immovable along it. */
export function effectiveMass(
  inertiaA: Float64Array,
  a: number,
  scaleA: number,
  mA: number,
  rax: number,
  ray: number,
  raz: number,
  inertiaB: Float64Array,
  b: number,
  scaleB: number,
  mB: number,
  rbx: number,
  rby: number,
  rbz: number,
  dx: number,
  dy: number,
  dz: number,
): number {
  const angularA =
    scaleA * quadratic(inertiaA, a, ray * dz - raz * dy, raz * dx - rax * dz, rax * dy - ray * dx);
  const angularB =
    scaleB * quadratic(inertiaB, b, rby * dz - rbz * dy, rbz * dx - rbx * dz, rbx * dy - rby * dx);
  const k = mA + mB + angularA + angularB;
  return k > 0 ? 1 / k : 0;
}
