import {
  CONTACT_SENSOR,
  CONTACT_TOUCHING,
  type ColliderStore2,
  type ContactStore2,
  MAX_MANIFOLD_POINTS2,
} from "@ningy/physics-collision";
import type { Entity } from "@ningy/physics-core";
import { type SoaColumns, SoaStore } from "@ningy/physics-memory";
import type { SolverBodyColumns2 } from "../../shared/solver-bodies.js";

const P = MAX_MANIFOLD_POINTS2;

/**
 * Condition-number bound of the 2×2 normal block (Box2D): above it the two
 * points are nearly redundant and the block inverse is unreliable, so the
 * points are solved sequentially instead.
 */
const MAX_BLOCK_CONDITION = 1000;

/**
 * Per-step 2D contact constraint rows. For point p with offsets rA, rB and
 * direction d, the planar Jacobian is J = [−d, −(rA×d), d, rB×d] with the
 * scalar cross product, and m_eff = 1 / (mA⁻¹ + mB⁻¹ + iA⁻¹(rA×d)² + iB⁻¹(rB×d)²).
 * Two-point manifolds also store the normal block K (k11, k12, k22) and its
 * inverse for the block solver.
 */
export const CONTACT_CONSTRAINT_SCHEMA2 = {
  contactRow: "i32",
  bodyA: "i32",
  bodyB: "i32",
  massScaleA: "f64",
  massScaleB: "f64",
  pointCount: "u8",
  normal: { type: "f64", components: 2 },
  friction: "f64",
  restitution: "f64",
  rA: { type: "f64", components: 2 * P },
  rB: { type: "f64", components: 2 * P },
  localA: { type: "f64", components: 2 * P },
  localB: { type: "f64", components: 2 * P },
  separation: { type: "f64", components: P },
  normalMass: { type: "f64", components: P },
  tangentMass: { type: "f64", components: P },
  relativeVelocity: { type: "f64", components: P },
  normalImpulse: { type: "f64", components: P },
  tangentImpulse: { type: "f64", components: P },
  maxNormalImpulse: { type: "f64", components: P },
  /** k11, k12, k22 of the normal block. */
  blockK: { type: "f64", components: 3 },
  /** Inverse of the normal block (i11, i12, i22). */
  blockInverse: { type: "f64", components: 3 },
  isBlock: "u8",
} as const;

export type ContactConstraintColumns2 = SoaColumns<typeof CONTACT_CONSTRAINT_SCHEMA2>;

export class ContactConstraintStore2 {
  private readonly store = new SoaStore(CONTACT_CONSTRAINT_SCHEMA2, { initialCapacity: 256 });

  get columns(): ContactConstraintColumns2 {
    return this.store.columns;
  }

  get size(): number {
    return this.store.size;
  }

  /** Appends an uninitialized row; preparation writes every field the solver reads. */
  push(): number {
    return this.store.pushUninitialized();
  }

  clear(): void {
    this.store.clear();
  }
}

/**
 * Builds 2D constraint rows for touching, non-sensor contacts with at least
 * one simulated body, with warm-start impulses scaled by `warmStartFactor`.
 * Immovable bodies (static, kinematic, asleep) get a mass scale of 0.
 */
export function prepareContactConstraints2(
  out: ContactConstraintStore2,
  contacts: ContactStore2,
  colliders: ColliderStore2,
  bodies: SolverBodyColumns2,
  isSimulated: (bodyRow: number) => boolean,
  warmStartFactor: number,
): void {
  out.clear();
  const cc = contacts.columns;
  const bodyRow = colliders.columns.bodyRow;
  const {
    position,
    rotation,
    linearVelocity: v,
    angularVelocity: w,
    inverseMass,
    inverseInertia,
  } = bodies;
  for (let contact = 0; contact < contacts.size; contact++) {
    const flags = cc.flags[contact]!;
    const count = cc.pointCount[contact]!;
    if ((flags & CONTACT_TOUCHING) === 0 || (flags & CONTACT_SENSOR) !== 0 || count === 0) continue;
    const a = bodyRow[colliders.rowOf(cc.colliderA[contact]! as Entity)]!;
    const b = bodyRow[colliders.rowOf(cc.colliderB[contact]! as Entity)]!;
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
    k.pointCount[row] = count;
    k.friction[row] = cc.friction[contact]!;
    k.restitution[row] = cc.restitution[contact]!;
    const nx = cc.normal[contact * 2]!;
    const ny = cc.normal[contact * 2 + 1]!;
    k.normal[row * 2] = nx;
    k.normal[row * 2 + 1] = ny;
    // Tangent t = n × 1 = (ny, −nx).
    const tx = ny;
    const ty = -nx;
    const mA = inverseMass[a]! * scaleA;
    const mB = inverseMass[b]! * scaleB;
    const iA = inverseInertia[a]! * scaleA;
    const iB = inverseInertia[b]! * scaleB;
    const cosA = rotation[a * 2]!;
    const sinA = rotation[a * 2 + 1]!;
    const cosB = rotation[b * 2]!;
    const sinB = rotation[b * 2 + 1]!;
    for (let p = 0; p < count; p++) {
      const ci = contact * P + p;
      const pi = row * P + p;
      const px = 0.5 * (cc.pointA[ci * 2]! + cc.pointB[ci * 2]!);
      const py = 0.5 * (cc.pointA[ci * 2 + 1]! + cc.pointB[ci * 2 + 1]!);
      const rax = px - position[a * 2]!;
      const ray = py - position[a * 2 + 1]!;
      const rbx = px - position[b * 2]!;
      const rby = py - position[b * 2 + 1]!;
      k.rA[pi * 2] = rax;
      k.rA[pi * 2 + 1] = ray;
      k.rB[pi * 2] = rbx;
      k.rB[pi * 2 + 1] = rby;
      k.localA[pi * 2] = cosA * rax + sinA * ray;
      k.localA[pi * 2 + 1] = -sinA * rax + cosA * ray;
      k.localB[pi * 2] = cosB * rbx + sinB * rby;
      k.localB[pi * 2 + 1] = -sinB * rbx + cosB * rby;
      k.separation[pi] = cc.separation[ci]!;
      const rnA = rax * ny - ray * nx;
      const rnB = rbx * ny - rby * nx;
      const kn = mA + mB + iA * rnA * rnA + iB * rnB * rnB;
      k.normalMass[pi] = kn > 0 ? 1 / kn : 0;
      const rtA = rax * ty - ray * tx;
      const rtB = rbx * ty - rby * tx;
      const kt = mA + mB + iA * rtA * rtA + iB * rtB * rtB;
      k.tangentMass[pi] = kt > 0 ? 1 / kt : 0;
      // Relative normal velocity at the point: vB + ωB × rB − vA − ωA × rA.
      const dvx = v[b * 2]! - w[b]! * rby - v[a * 2]! + w[a]! * ray;
      const dvy = v[b * 2 + 1]! + w[b]! * rbx - v[a * 2 + 1]! - w[a]! * rax;
      k.relativeVelocity[pi] = dvx * nx + dvy * ny;
      k.normalImpulse[pi] = warmStartFactor * cc.normalImpulse[ci]!;
      k.tangentImpulse[pi] = warmStartFactor * cc.tangentImpulse[ci]!;
      k.maxNormalImpulse[pi] = 0;
    }
    k.isBlock[row] = 0;
    if (count === 2) {
      const rn1A = k.rA[row * 4]! * ny - k.rA[row * 4 + 1]! * nx;
      const rn1B = k.rB[row * 4]! * ny - k.rB[row * 4 + 1]! * nx;
      const rn2A = k.rA[row * 4 + 2]! * ny - k.rA[row * 4 + 3]! * nx;
      const rn2B = k.rB[row * 4 + 2]! * ny - k.rB[row * 4 + 3]! * nx;
      const k11 = mA + mB + iA * rn1A * rn1A + iB * rn1B * rn1B;
      const k22 = mA + mB + iA * rn2A * rn2A + iB * rn2B * rn2B;
      const k12 = mA + mB + iA * rn1A * rn2A + iB * rn1B * rn2B;
      const det = k11 * k22 - k12 * k12;
      if (k11 * k11 < MAX_BLOCK_CONDITION * det) {
        k.isBlock[row] = 1;
        k.blockK[row * 3] = k11;
        k.blockK[row * 3 + 1] = k12;
        k.blockK[row * 3 + 2] = k22;
        k.blockInverse[row * 3] = k22 / det;
        k.blockInverse[row * 3 + 1] = -k12 / det;
        k.blockInverse[row * 3 + 2] = k11 / det;
      }
    }
  }
}

/** Writes accumulated impulses back to the persistent contacts for warm starting. */
export function storeContactImpulses2(
  constraints: ContactConstraintStore2,
  contacts: ContactStore2,
): void {
  const k = constraints.columns;
  const cc = contacts.columns;
  for (let row = 0; row < constraints.size; row++) {
    const contact = k.contactRow[row]!;
    for (let p = 0; p < k.pointCount[row]!; p++) {
      cc.normalImpulse[contact * P + p] = k.normalImpulse[row * P + p]!;
      cc.tangentImpulse[contact * P + p] = k.tangentImpulse[row * P + p]!;
    }
  }
}
