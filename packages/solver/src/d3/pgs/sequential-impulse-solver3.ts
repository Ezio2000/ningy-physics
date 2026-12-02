import {
  type ContactConstraintStore3,
  MAX_CONSTRAINT_POINTS,
  type SolverBodyColumns3,
} from "@ningy/physics-constraints";
import type { ContactSolverSettings } from "../../shared/solver-schema.js";

const P = MAX_CONSTRAINT_POINTS;

/**
 * Contact solver strategy. A world calls the phases in this order each step:
 * warm start → velocity iterations → restitution → (integrate positions) →
 * position iterations. Implementations may differ in iteration scheme
 * (Gauss–Seidel, Jacobi, graph-coloured batches) behind this contract.
 */
export interface ContactSolver3 {
  warmStart(constraints: ContactConstraintStore3, bodies: SolverBodyColumns3): void;
  solveVelocities(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    inverseDt: number,
    settings: ContactSolverSettings,
  ): void;
  applyRestitution(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): void;
  /** Runs the position iterations; returns the smallest separation seen in the last sweep. */
  solvePositions(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): number;
}

/**
 * Sequential impulses (projected Gauss–Seidel on accumulated impulses,
 * Catto 2005) with Box2D-style stabilization.
 *
 * Velocity phase, per constraint row: patch friction (tangents at the point
 * centroid and twist about the normal) first, then non-penetration per
 * point, so the normal constraints have the final say. Points are swept in
 * alternating order on successive iterations (symmetric Gauss–Seidel).
 * Accumulated impulses are clamped (λn ≥ 0, ‖λt‖ ≤ μΣλn, |λtwist| ≤ μΣλn·r̄)
 * instead of per-iteration deltas, which is what makes warm starting
 * converge. Speculative points (separation s > 0) only stop approach faster
 * than s/dt, so bodies close the gap within the step.
 *
 * Restitution (after Box2D v3): points that were approaching faster than the
 * threshold and received impulse get a separating velocity −e·v_n⁰, applied
 * after friction and contact have converged so it does not fight them.
 *
 * Position phase: nonlinear Gauss–Seidel (Catto 2009). The separation is
 * re-evaluated from the moved bodies, and a Baumgarte fraction of the
 * penetration beyond the slop is removed by direct position impulses, so
 * stabilization adds no kinetic energy.
 */
export class SequentialImpulseSolver3 implements ContactSolver3 {
  warmStart(constraints: ContactConstraintStore3, bodies: SolverBodyColumns3): void {
    const k = constraints.columns;
    const { linearVelocity: v, angularVelocity: w } = bodies;
    for (let row = 0; row < constraints.size; row++) {
      const body = loadBodies(k, row, bodies);
      const nx = k.normal[row * 3]!;
      const ny = k.normal[row * 3 + 1]!;
      const nz = k.normal[row * 3 + 2]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const ln = k.normalImpulse[pi]!;
        applyImpulse(body, k.rA, k.rB, pi * 3, ln * nx, ln * ny, ln * nz);
      }
      const l1 = k.tangentImpulse[row * 2]!;
      const l2 = k.tangentImpulse[row * 2 + 1]!;
      applyImpulse(
        body,
        k.centerA,
        k.centerB,
        row * 3,
        l1 * k.tangent1[row * 3]! + l2 * k.tangent2[row * 3]!,
        l1 * k.tangent1[row * 3 + 1]! + l2 * k.tangent2[row * 3 + 1]!,
        l1 * k.tangent1[row * 3 + 2]! + l2 * k.tangent2[row * 3 + 2]!,
      );
      const twist = k.twistImpulse[row]!;
      applyAngularImpulse(body, twist * nx, twist * ny, twist * nz);
      storeBodies(body, v, w);
    }
  }

  solveVelocities(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    inverseDt: number,
    settings: ContactSolverSettings,
  ): void {
    const k = constraints.columns;
    const { linearVelocity: v, angularVelocity: w } = bodies;
    const isCone = settings.frictionModel === "cone";
    for (let iteration = 0; iteration < settings.velocityIterations; iteration++) {
      // Alternate the point order (symmetric Gauss–Seidel) so no point of a
      // manifold is systematically solved first, which biases the impulse
      // split and tilts resting bodies.
      const isReverse = (iteration & 1) === 1;
      const rows = constraints.size;
      for (let r = 0; r < rows; r++) {
        const row = isReverse ? rows - 1 - r : r;
        const body = loadBodies(k, row, bodies);
        const count = k.pointCount[row]!;
        const nx = k.normal[row * 3]!;
        const ny = k.normal[row * 3 + 1]!;
        const nz = k.normal[row * 3 + 2]!;
        let totalNormal = 0;
        for (let p = 0; p < count; p++) totalNormal += k.normalImpulse[row * P + p]!;
        const limit = k.friction[row]! * totalNormal;

        // Patch friction at the centroid, bounded by μ·Σλn.
        const t1x = k.tangent1[row * 3]!;
        const t1y = k.tangent1[row * 3 + 1]!;
        const t1z = k.tangent1[row * 3 + 2]!;
        const t2x = k.tangent2[row * 3]!;
        const t2y = k.tangent2[row * 3 + 1]!;
        const t2z = k.tangent2[row * 3 + 2]!;
        relativeVelocity(body, k.centerA, k.centerB, row * 3);
        const old1 = k.tangentImpulse[row * 2]!;
        const old2 = k.tangentImpulse[row * 2 + 1]!;
        let new1 = old1 - k.tangentMass[row * 2]! * (DV[0]! * t1x + DV[1]! * t1y + DV[2]! * t1z);
        let new2 =
          old2 - k.tangentMass[row * 2 + 1]! * (DV[0]! * t2x + DV[1]! * t2y + DV[2]! * t2z);
        if (isCone) {
          const magnitudeSquared = new1 * new1 + new2 * new2;
          if (magnitudeSquared > limit * limit) {
            const scale = limit / Math.sqrt(magnitudeSquared);
            new1 *= scale;
            new2 *= scale;
          }
        } else {
          new1 = Math.max(-limit, Math.min(limit, new1));
          new2 = Math.max(-limit, Math.min(limit, new2));
        }
        k.tangentImpulse[row * 2] = new1;
        k.tangentImpulse[row * 2 + 1] = new2;
        const d1 = new1 - old1;
        const d2 = new2 - old2;
        applyImpulse(
          body,
          k.centerA,
          k.centerB,
          row * 3,
          d1 * t1x + d2 * t2x,
          d1 * t1y + d2 * t2y,
          d1 * t1z + d2 * t2z,
        );

        // Twist friction about the normal, bounded by μ·Σλn·r̄.
        const pv = body.v;
        const twistVelocity =
          (pv[9]! - pv[3]!) * nx + (pv[10]! - pv[4]!) * ny + (pv[11]! - pv[5]!) * nz;
        const twistLimit = limit * k.twistRadius[row]!;
        const oldTwist = k.twistImpulse[row]!;
        const newTwist = Math.max(
          -twistLimit,
          Math.min(twistLimit, oldTwist - k.twistMass[row]! * twistVelocity),
        );
        k.twistImpulse[row] = newTwist;
        const dTwist = newTwist - oldTwist;
        applyAngularImpulse(body, dTwist * nx, dTwist * ny, dTwist * nz);

        // Non-penetration per point; speculative points only stop approach faster than s/dt.
        for (let q = 0; q < count; q++) {
          const p = isReverse ? count - 1 - q : q;
          const pi = row * P + p;
          relativeVelocity(body, k.rA, k.rB, pi * 3);
          const vn = DV[0]! * nx + DV[1]! * ny + DV[2]! * nz;
          const separation = k.separation[pi]!;
          const bias = separation > 0 ? separation * inverseDt : 0;
          const old = k.normalImpulse[pi]!;
          const next = Math.max(old - k.normalMass[pi]! * (vn + bias), 0);
          k.normalImpulse[pi] = next;
          if (next > k.maxNormalImpulse[pi]!) k.maxNormalImpulse[pi] = next;
          const delta = next - old;
          applyImpulse(body, k.rA, k.rB, pi * 3, delta * nx, delta * ny, delta * nz);
        }
        storeBodies(body, v, w);
      }
    }
  }

  applyRestitution(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): void {
    const k = constraints.columns;
    const { linearVelocity: v, angularVelocity: w } = bodies;
    const threshold = -settings.restitutionThreshold;
    for (let row = 0; row < constraints.size; row++) {
      const restitution = k.restitution[row]!;
      if (restitution === 0) continue;
      const body = loadBodies(k, row, bodies);
      const nx = k.normal[row * 3]!;
      const ny = k.normal[row * 3 + 1]!;
      const nz = k.normal[row * 3 + 2]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const approach = k.relativeVelocity[pi]!;
        if (approach > threshold || k.maxNormalImpulse[pi] === 0) continue;
        relativeVelocity(body, k.rA, k.rB, pi * 3);
        const vn = DV[0]! * nx + DV[1]! * ny + DV[2]! * nz;
        const old = k.normalImpulse[pi]!;
        const next = Math.max(old - k.normalMass[pi]! * (vn + restitution * approach), 0);
        k.normalImpulse[pi] = next;
        const delta = next - old;
        applyImpulse(body, k.rA, k.rB, pi * 3, delta * nx, delta * ny, delta * nz);
      }
      storeBodies(body, v, w);
    }
  }

  solvePositions(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): number {
    const k = constraints.columns;
    const { position, orientation, inverseMass, inverseInertiaWorld } = bodies;
    const slop = settings.penetrationSlop;
    let minSeparation = 0;
    for (let iteration = 0; iteration < settings.positionIterations; iteration++) {
      minSeparation = 0;
      for (let row = 0; row < constraints.size; row++) {
        const a = k.bodyA[row]!;
        const b = k.bodyB[row]!;
        const sA = k.massScaleA[row]!;
        const sB = k.massScaleB[row]!;
        const mA = inverseMass[a]! * sA;
        const mB = inverseMass[b]! * sB;
        const nx = k.normal[row * 3]!;
        const ny = k.normal[row * 3 + 1]!;
        const nz = k.normal[row * 3 + 2]!;
        for (let p = 0; p < k.pointCount[row]!; p++) {
          const pi = row * P + p;
          rotate(orientation, a, k.localA, pi * 3, RA);
          rotate(orientation, b, k.localB, pi * 3, RB);
          const dx = position[b * 3]! + RB[0]! - position[a * 3]! - RA[0]!;
          const dy = position[b * 3 + 1]! + RB[1]! - position[a * 3 + 1]! - RA[1]!;
          const dz = position[b * 3 + 2]! + RB[2]! - position[a * 3 + 2]! - RA[2]!;
          const separation = k.separation[pi]! + dx * nx + dy * ny + dz * nz;
          if (separation < minSeparation) minSeparation = separation;
          const correction = Math.max(
            -settings.maxCorrection,
            Math.min(0, settings.baumgarte * (separation + slop)),
          );
          if (correction === 0) continue;
          const kA = sA * angularTerm(inverseInertiaWorld, a, RA, nx, ny, nz);
          const kB = sB * angularTerm(inverseInertiaWorld, b, RB, nx, ny, nz);
          const effective = mA + mB + kA + kB;
          if (effective <= 0) continue;
          const impulse = -correction / effective;
          const px = impulse * nx;
          const py = impulse * ny;
          const pz = impulse * nz;
          position[a * 3] = position[a * 3]! - mA * px;
          position[a * 3 + 1] = position[a * 3 + 1]! - mA * py;
          position[a * 3 + 2] = position[a * 3 + 2]! - mA * pz;
          position[b * 3] = position[b * 3]! + mB * px;
          position[b * 3 + 1] = position[b * 3 + 1]! + mB * py;
          position[b * 3 + 2] = position[b * 3 + 2]! + mB * pz;
          if (sA > 0) rotateBy(orientation, inverseInertiaWorld, a, RA, -px, -py, -pz);
          if (sB > 0) rotateBy(orientation, inverseInertiaWorld, b, RB, px, py, pz);
        }
      }
      if (minSeparation >= -3 * slop) break;
    }
    return minSeparation;
  }
}

/**
 * Velocities and scaled inverse masses of one constraint row's bodies,
 * cached in a module-level record so the inner loops avoid repeated column
 * reads. Not re-entrant.
 */
interface BodyPair {
  a: number;
  b: number;
  mA: number;
  mB: number;
  iA: Float64Array;
  iB: Float64Array;
  v: Float64Array;
}

const PAIR: BodyPair = {
  a: 0,
  b: 0,
  mA: 0,
  mB: 0,
  iA: new Float64Array(6),
  iB: new Float64Array(6),
  // vA, wA, vB, wB
  v: new Float64Array(12),
};
const DV = new Float64Array(3);
const RA = new Float64Array(3);
const RB = new Float64Array(3);

function loadBodies(
  k: ContactConstraintStore3["columns"],
  row: number,
  bodies: SolverBodyColumns3,
): BodyPair {
  const pair = PAIR;
  const a = k.bodyA[row]!;
  const b = k.bodyB[row]!;
  const sA = k.massScaleA[row]!;
  const sB = k.massScaleB[row]!;
  pair.a = a;
  pair.b = b;
  pair.mA = bodies.inverseMass[a]! * sA;
  pair.mB = bodies.inverseMass[b]! * sB;
  const s = bodies.inverseInertiaWorld;
  for (let i = 0; i < 6; i++) {
    pair.iA[i] = s[a * 6 + i]! * sA;
    pair.iB[i] = s[b * 6 + i]! * sB;
  }
  const v = pair.v;
  for (let i = 0; i < 3; i++) {
    v[i] = bodies.linearVelocity[a * 3 + i]!;
    v[3 + i] = bodies.angularVelocity[a * 3 + i]!;
    v[6 + i] = bodies.linearVelocity[b * 3 + i]!;
    v[9 + i] = bodies.angularVelocity[b * 3 + i]!;
  }
  return pair;
}

function storeBodies(pair: BodyPair, linear: Float64Array, angular: Float64Array): void {
  const v = pair.v;
  for (let i = 0; i < 3; i++) {
    linear[pair.a * 3 + i] = v[i]!;
    angular[pair.a * 3 + i] = v[3 + i]!;
    linear[pair.b * 3 + i] = v[6 + i]!;
    angular[pair.b * 3 + i] = v[9 + i]!;
  }
}

/** DV = (vB + ωB×rB) − (vA + ωA×rA). */
function relativeVelocity(
  pair: BodyPair,
  rA: Float64Array,
  rB: Float64Array,
  offset: number,
): void {
  const v = pair.v;
  const rax = rA[offset]!;
  const ray = rA[offset + 1]!;
  const raz = rA[offset + 2]!;
  const rbx = rB[offset]!;
  const rby = rB[offset + 1]!;
  const rbz = rB[offset + 2]!;
  DV[0] = v[6]! + v[10]! * rbz - v[11]! * rby - (v[0]! + v[4]! * raz - v[5]! * ray);
  DV[1] = v[7]! + v[11]! * rbx - v[9]! * rbz - (v[1]! + v[5]! * rax - v[3]! * raz);
  DV[2] = v[8]! + v[9]! * rby - v[10]! * rbx - (v[2]! + v[3]! * ray - v[4]! * rax);
}

/** Applies impulse (px, py, pz) to B and its negation to A at offsets rA, rB. */
function applyImpulse(
  pair: BodyPair,
  rA: Float64Array,
  rB: Float64Array,
  offset: number,
  px: number,
  py: number,
  pz: number,
): void {
  const v = pair.v;
  const mA = pair.mA;
  const mB = pair.mB;
  v[0] = v[0]! - mA * px;
  v[1] = v[1]! - mA * py;
  v[2] = v[2]! - mA * pz;
  v[6] = v[6]! + mB * px;
  v[7] = v[7]! + mB * py;
  v[8] = v[8]! + mB * pz;
  const rax = rA[offset]!;
  const ray = rA[offset + 1]!;
  const raz = rA[offset + 2]!;
  const rbx = rB[offset]!;
  const rby = rB[offset + 1]!;
  const rbz = rB[offset + 2]!;
  // Angular impulses rA×P and rB×P through the world inverse inertia.
  const ax = ray * pz - raz * py;
  const ay = raz * px - rax * pz;
  const az = rax * py - ray * px;
  const bx = rby * pz - rbz * py;
  const by = rbz * px - rbx * pz;
  const bz = rbx * py - rby * px;
  const iA = pair.iA;
  const iB = pair.iB;
  v[3] = v[3]! - (iA[0]! * ax + iA[3]! * ay + iA[4]! * az);
  v[4] = v[4]! - (iA[3]! * ax + iA[1]! * ay + iA[5]! * az);
  v[5] = v[5]! - (iA[4]! * ax + iA[5]! * ay + iA[2]! * az);
  v[9] = v[9]! + (iB[0]! * bx + iB[3]! * by + iB[4]! * bz);
  v[10] = v[10]! + (iB[3]! * bx + iB[1]! * by + iB[5]! * bz);
  v[11] = v[11]! + (iB[4]! * bx + iB[5]! * by + iB[2]! * bz);
}

/** Applies angular impulse (x, y, z) to B and its negation to A. */
function applyAngularImpulse(pair: BodyPair, x: number, y: number, z: number): void {
  const v = pair.v;
  const iA = pair.iA;
  const iB = pair.iB;
  v[3] = v[3]! - (iA[0]! * x + iA[3]! * y + iA[4]! * z);
  v[4] = v[4]! - (iA[3]! * x + iA[1]! * y + iA[5]! * z);
  v[5] = v[5]! - (iA[4]! * x + iA[5]! * y + iA[2]! * z);
  v[9] = v[9]! + (iB[0]! * x + iB[3]! * y + iB[4]! * z);
  v[10] = v[10]! + (iB[3]! * x + iB[1]! * y + iB[5]! * z);
  v[11] = v[11]! + (iB[4]! * x + iB[5]! * y + iB[2]! * z);
}

/** out = R(q_body)·local[offset..]. */
function rotate(
  orientation: Float64Array,
  body: number,
  local: Float64Array,
  offset: number,
  out: Float64Array,
): void {
  const qx = orientation[body * 4]!;
  const qy = orientation[body * 4 + 1]!;
  const qz = orientation[body * 4 + 2]!;
  const qw = orientation[body * 4 + 3]!;
  const x = local[offset]!;
  const y = local[offset + 1]!;
  const z = local[offset + 2]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[0] = x + qw * tx + qy * tz - qz * ty;
  out[1] = y + qw * ty + qz * tx - qx * tz;
  out[2] = z + qw * tz + qx * ty - qy * tx;
}

/** (I⁻¹(r×n))·(r×n) for body `body`. */
function angularTerm(
  s: Float64Array,
  body: number,
  r: Float64Array,
  nx: number,
  ny: number,
  nz: number,
): number {
  const ux = r[1]! * nz - r[2]! * ny;
  const uy = r[2]! * nx - r[0]! * nz;
  const uz = r[0]! * ny - r[1]! * nx;
  const k = body * 6;
  return (
    (s[k]! * ux + s[k + 3]! * uy + s[k + 4]! * uz) * ux +
    (s[k + 3]! * ux + s[k + 1]! * uy + s[k + 5]! * uz) * uy +
    (s[k + 4]! * ux + s[k + 5]! * uy + s[k + 2]! * uz) * uz
  );
}

/**
 * Rotates body `body` by the small angle θ = I⁻¹(r × P):
 * q ← normalize(q + ½·(θ, 0)·q).
 */
function rotateBy(
  orientation: Float64Array,
  s: Float64Array,
  body: number,
  r: Float64Array,
  px: number,
  py: number,
  pz: number,
): void {
  const ux = r[1]! * pz - r[2]! * py;
  const uy = r[2]! * px - r[0]! * pz;
  const uz = r[0]! * py - r[1]! * px;
  const k = body * 6;
  const hx = 0.5 * (s[k]! * ux + s[k + 3]! * uy + s[k + 4]! * uz);
  const hy = 0.5 * (s[k + 3]! * ux + s[k + 1]! * uy + s[k + 5]! * uz);
  const hz = 0.5 * (s[k + 4]! * ux + s[k + 5]! * uy + s[k + 2]! * uz);
  const j = body * 4;
  const qx = orientation[j]!;
  const qy = orientation[j + 1]!;
  const qz = orientation[j + 2]!;
  const qw = orientation[j + 3]!;
  const nx = qx + hx * qw + hy * qz - hz * qy;
  const ny = qy + hy * qw + hz * qx - hx * qz;
  const nz = qz + hz * qw + hx * qy - hy * qx;
  const nw = qw - hx * qx - hy * qy - hz * qz;
  const inverseLength = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
  orientation[j] = nx * inverseLength;
  orientation[j + 1] = ny * inverseLength;
  orientation[j + 2] = nz * inverseLength;
  orientation[j + 3] = nw * inverseLength;
}
