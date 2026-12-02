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
  /**
   * One velocity sweep; `iteration` (0-based) selects the sweep order, so a
   * caller interleaving other constraints (joints) per sweep gets the same
   * result as {@link solveVelocities}.
   */
  solveVelocityIteration(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    inverseDt: number,
    settings: ContactSolverSettings,
    iteration: number,
  ): void;
  /** One position sweep; returns the smallest separation seen. */
  solvePositionIteration(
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
 *
 * Performance: the velocity phases keep the row's twelve body velocities and
 * both scaled world inverse inertias in local variables and write the
 * velocities back once per row, with impulse application written inline.
 * Caching them in shared typed scratch instead costs a memory round trip on
 * every access (measured in the commit introducing this layout).
 */
export class SequentialImpulseSolver3 implements ContactSolver3 {
  warmStart(constraints: ContactConstraintStore3, bodies: SolverBodyColumns3): void {
    const k = constraints.columns;
    const {
      rA,
      rB,
      centerA,
      centerB,
      tangent1,
      tangent2,
      normalImpulse,
      tangentImpulse,
      twistImpulse,
    } = k;
    const { linearVelocity: v, angularVelocity: w, inverseMass, inverseInertiaWorld: s } = bodies;
    for (let row = 0; row < constraints.size; row++) {
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const sA = k.massScaleA[row]!;
      const sB = k.massScaleB[row]!;
      const nx = k.normal[row * 3]!;
      const ny = k.normal[row * 3 + 1]!;
      const nz = k.normal[row * 3 + 2]!;
      // Sum the linear impulse P and the angular impulses Σ r×Pᵢ of every
      // stored impulse, then apply each body's inverse inertia once.
      let px = 0;
      let py = 0;
      let pz = 0;
      const twist = twistImpulse[row]!;
      let lax = twist * nx;
      let lay = twist * ny;
      let laz = twist * nz;
      let lbx = lax;
      let lby = lay;
      let lbz = laz;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const ln = normalImpulse[pi]!;
        const qx = ln * nx;
        const qy = ln * ny;
        const qz = ln * nz;
        px += qx;
        py += qy;
        pz += qz;
        const o = pi * 3;
        lax += rA[o + 1]! * qz - rA[o + 2]! * qy;
        lay += rA[o + 2]! * qx - rA[o]! * qz;
        laz += rA[o]! * qy - rA[o + 1]! * qx;
        lbx += rB[o + 1]! * qz - rB[o + 2]! * qy;
        lby += rB[o + 2]! * qx - rB[o]! * qz;
        lbz += rB[o]! * qy - rB[o + 1]! * qx;
      }
      const l1 = tangentImpulse[row * 2]!;
      const l2 = tangentImpulse[row * 2 + 1]!;
      const o = row * 3;
      const qx = l1 * tangent1[o]! + l2 * tangent2[o]!;
      const qy = l1 * tangent1[o + 1]! + l2 * tangent2[o + 1]!;
      const qz = l1 * tangent1[o + 2]! + l2 * tangent2[o + 2]!;
      px += qx;
      py += qy;
      pz += qz;
      lax += centerA[o + 1]! * qz - centerA[o + 2]! * qy;
      lay += centerA[o + 2]! * qx - centerA[o]! * qz;
      laz += centerA[o]! * qy - centerA[o + 1]! * qx;
      lbx += centerB[o + 1]! * qz - centerB[o + 2]! * qy;
      lby += centerB[o + 2]! * qx - centerB[o]! * qz;
      lbz += centerB[o]! * qy - centerB[o + 1]! * qx;
      const mA = inverseMass[a]! * sA;
      const mB = inverseMass[b]! * sB;
      v[a * 3] = v[a * 3]! - mA * px;
      v[a * 3 + 1] = v[a * 3 + 1]! - mA * py;
      v[a * 3 + 2] = v[a * 3 + 2]! - mA * pz;
      v[b * 3] = v[b * 3]! + mB * px;
      v[b * 3 + 1] = v[b * 3 + 1]! + mB * py;
      v[b * 3 + 2] = v[b * 3 + 2]! + mB * pz;
      // Symmetric inverse inertia rows: (xx, xy, xz), (xy, yy, yz), (xz, yz, zz)
      // stored as [xx, yy, zz, xy, xz, yz].
      const ia = a * 6;
      const ib = b * 6;
      w[a * 3] = w[a * 3]! - sA * (s[ia]! * lax + s[ia + 3]! * lay + s[ia + 4]! * laz);
      w[a * 3 + 1] = w[a * 3 + 1]! - sA * (s[ia + 3]! * lax + s[ia + 1]! * lay + s[ia + 5]! * laz);
      w[a * 3 + 2] = w[a * 3 + 2]! - sA * (s[ia + 4]! * lax + s[ia + 5]! * lay + s[ia + 2]! * laz);
      w[b * 3] = w[b * 3]! + sB * (s[ib]! * lbx + s[ib + 3]! * lby + s[ib + 4]! * lbz);
      w[b * 3 + 1] = w[b * 3 + 1]! + sB * (s[ib + 3]! * lbx + s[ib + 1]! * lby + s[ib + 5]! * lbz);
      w[b * 3 + 2] = w[b * 3 + 2]! + sB * (s[ib + 4]! * lbx + s[ib + 5]! * lby + s[ib + 2]! * lbz);
    }
  }

  solveVelocities(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    inverseDt: number,
    settings: ContactSolverSettings,
  ): void {
    for (let iteration = 0; iteration < settings.velocityIterations; iteration++) {
      this.solveVelocityIteration(constraints, bodies, inverseDt, settings, iteration);
    }
  }

  solveVelocityIteration(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    inverseDt: number,
    settings: ContactSolverSettings,
    iteration: number,
  ): void {
    const k = constraints.columns;
    const {
      rA,
      rB,
      centerA,
      centerB,
      tangent1,
      tangent2,
      separation,
      normalMass,
      tangentMass,
      twistMass,
      twistRadius,
      normalImpulse,
      tangentImpulse,
      twistImpulse,
      maxNormalImpulse,
    } = k;
    const { linearVelocity: v, angularVelocity: w, inverseMass, inverseInertiaWorld: s } = bodies;
    const isCone = settings.frictionModel === "cone";
    const rows = constraints.size;
    // Alternate the point order (symmetric Gauss–Seidel) so no point of a
    // manifold is systematically solved first, which biases the impulse
    // split and tilts resting bodies.
    const isReverse = (iteration & 1) === 1;
    for (let r = 0; r < rows; r++) {
      const row = isReverse ? rows - 1 - r : r;
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const sA = k.massScaleA[row]!;
      const sB = k.massScaleB[row]!;
      const mA = inverseMass[a]! * sA;
      const mB = inverseMass[b]! * sB;
      // Scaled world inverse inertias [xx, yy, zz, xy, xz, yz].
      const a0 = s[a * 6]! * sA;
      const a1 = s[a * 6 + 1]! * sA;
      const a2 = s[a * 6 + 2]! * sA;
      const a3 = s[a * 6 + 3]! * sA;
      const a4 = s[a * 6 + 4]! * sA;
      const a5 = s[a * 6 + 5]! * sA;
      const b0 = s[b * 6]! * sB;
      const b1 = s[b * 6 + 1]! * sB;
      const b2 = s[b * 6 + 2]! * sB;
      const b3 = s[b * 6 + 3]! * sB;
      const b4 = s[b * 6 + 4]! * sB;
      const b5 = s[b * 6 + 5]! * sB;
      let vax = v[a * 3]!;
      let vay = v[a * 3 + 1]!;
      let vaz = v[a * 3 + 2]!;
      let wax = w[a * 3]!;
      let way = w[a * 3 + 1]!;
      let waz = w[a * 3 + 2]!;
      let vbx = v[b * 3]!;
      let vby = v[b * 3 + 1]!;
      let vbz = v[b * 3 + 2]!;
      let wbx = w[b * 3]!;
      let wby = w[b * 3 + 1]!;
      let wbz = w[b * 3 + 2]!;
      const count = k.pointCount[row]!;
      const nx = k.normal[row * 3]!;
      const ny = k.normal[row * 3 + 1]!;
      const nz = k.normal[row * 3 + 2]!;
      let totalNormal = 0;
      for (let p = 0; p < count; p++) totalNormal += normalImpulse[row * P + p]!;
      const limit = k.friction[row]! * totalNormal;

      // Patch friction at the centroid, bounded by μ·Σλn.
      {
        const o = row * 3;
        const t1x = tangent1[o]!;
        const t1y = tangent1[o + 1]!;
        const t1z = tangent1[o + 2]!;
        const t2x = tangent2[o]!;
        const t2y = tangent2[o + 1]!;
        const t2z = tangent2[o + 2]!;
        const cax = centerA[o]!;
        const cay = centerA[o + 1]!;
        const caz = centerA[o + 2]!;
        const cbx = centerB[o]!;
        const cby = centerB[o + 1]!;
        const cbz = centerB[o + 2]!;
        // dv = (vB + ωB×cB) − (vA + ωA×cA)
        const dvx = vbx + wby * cbz - wbz * cby - (vax + way * caz - waz * cay);
        const dvy = vby + wbz * cbx - wbx * cbz - (vay + waz * cax - wax * caz);
        const dvz = vbz + wbx * cby - wby * cbx - (vaz + wax * cay - way * cax);
        const old1 = tangentImpulse[row * 2]!;
        const old2 = tangentImpulse[row * 2 + 1]!;
        let new1 = old1 - tangentMass[row * 2]! * (dvx * t1x + dvy * t1y + dvz * t1z);
        let new2 = old2 - tangentMass[row * 2 + 1]! * (dvx * t2x + dvy * t2y + dvz * t2z);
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
        tangentImpulse[row * 2] = new1;
        tangentImpulse[row * 2 + 1] = new2;
        const d1 = new1 - old1;
        const d2 = new2 - old2;
        const qx = d1 * t1x + d2 * t2x;
        const qy = d1 * t1y + d2 * t2y;
        const qz = d1 * t1z + d2 * t2z;
        vax -= mA * qx;
        vay -= mA * qy;
        vaz -= mA * qz;
        vbx += mB * qx;
        vby += mB * qy;
        vbz += mB * qz;
        const ux = cay * qz - caz * qy;
        const uy = caz * qx - cax * qz;
        const uz = cax * qy - cay * qx;
        wax -= a0 * ux + a3 * uy + a4 * uz;
        way -= a3 * ux + a1 * uy + a5 * uz;
        waz -= a4 * ux + a5 * uy + a2 * uz;
        const ex = cby * qz - cbz * qy;
        const ey = cbz * qx - cbx * qz;
        const ez = cbx * qy - cby * qx;
        wbx += b0 * ex + b3 * ey + b4 * ez;
        wby += b3 * ex + b1 * ey + b5 * ez;
        wbz += b4 * ex + b5 * ey + b2 * ez;
      }

      // Twist friction about the normal, bounded by μ·Σλn·r̄.
      {
        const twistVelocity = (wbx - wax) * nx + (wby - way) * ny + (wbz - waz) * nz;
        const twistLimit = limit * twistRadius[row]!;
        const oldTwist = twistImpulse[row]!;
        const newTwist = Math.max(
          -twistLimit,
          Math.min(twistLimit, oldTwist - twistMass[row]! * twistVelocity),
        );
        twistImpulse[row] = newTwist;
        const d = newTwist - oldTwist;
        const ux = d * nx;
        const uy = d * ny;
        const uz = d * nz;
        wax -= a0 * ux + a3 * uy + a4 * uz;
        way -= a3 * ux + a1 * uy + a5 * uz;
        waz -= a4 * ux + a5 * uy + a2 * uz;
        wbx += b0 * ux + b3 * uy + b4 * uz;
        wby += b3 * ux + b1 * uy + b5 * uz;
        wbz += b4 * ux + b5 * uy + b2 * uz;
      }

      // Non-penetration per point; speculative points only stop approach faster than s/dt.
      for (let q = 0; q < count; q++) {
        const pi = row * P + (isReverse ? count - 1 - q : q);
        const o = pi * 3;
        const rax = rA[o]!;
        const ray = rA[o + 1]!;
        const raz = rA[o + 2]!;
        const rbx = rB[o]!;
        const rby = rB[o + 1]!;
        const rbz = rB[o + 2]!;
        const vn =
          (vbx + wby * rbz - wbz * rby - (vax + way * raz - waz * ray)) * nx +
          (vby + wbz * rbx - wbx * rbz - (vay + waz * rax - wax * raz)) * ny +
          (vbz + wbx * rby - wby * rbx - (vaz + wax * ray - way * rax)) * nz;
        const sep = separation[pi]!;
        const bias = sep > 0 ? sep * inverseDt : 0;
        const old = normalImpulse[pi]!;
        const next = Math.max(old - normalMass[pi]! * (vn + bias), 0);
        normalImpulse[pi] = next;
        if (next > maxNormalImpulse[pi]!) maxNormalImpulse[pi] = next;
        const d = next - old;
        const qx = d * nx;
        const qy = d * ny;
        const qz = d * nz;
        vax -= mA * qx;
        vay -= mA * qy;
        vaz -= mA * qz;
        vbx += mB * qx;
        vby += mB * qy;
        vbz += mB * qz;
        const ux = ray * qz - raz * qy;
        const uy = raz * qx - rax * qz;
        const uz = rax * qy - ray * qx;
        wax -= a0 * ux + a3 * uy + a4 * uz;
        way -= a3 * ux + a1 * uy + a5 * uz;
        waz -= a4 * ux + a5 * uy + a2 * uz;
        const ex = rby * qz - rbz * qy;
        const ey = rbz * qx - rbx * qz;
        const ez = rbx * qy - rby * qx;
        wbx += b0 * ex + b3 * ey + b4 * ez;
        wby += b3 * ex + b1 * ey + b5 * ez;
        wbz += b4 * ex + b5 * ey + b2 * ez;
      }
      v[a * 3] = vax;
      v[a * 3 + 1] = vay;
      v[a * 3 + 2] = vaz;
      w[a * 3] = wax;
      w[a * 3 + 1] = way;
      w[a * 3 + 2] = waz;
      v[b * 3] = vbx;
      v[b * 3 + 1] = vby;
      v[b * 3 + 2] = vbz;
      w[b * 3] = wbx;
      w[b * 3 + 1] = wby;
      w[b * 3 + 2] = wbz;
    }
  }

  applyRestitution(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): void {
    const k = constraints.columns;
    const { rA, rB, normalMass, normalImpulse, maxNormalImpulse, relativeVelocity } = k;
    const { linearVelocity: v, angularVelocity: w, inverseMass, inverseInertiaWorld: s } = bodies;
    const threshold = -settings.restitutionThreshold;
    for (let row = 0; row < constraints.size; row++) {
      const restitution = k.restitution[row]!;
      if (restitution === 0) continue;
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const sA = k.massScaleA[row]!;
      const sB = k.massScaleB[row]!;
      const mA = inverseMass[a]! * sA;
      const mB = inverseMass[b]! * sB;
      const ia = a * 6;
      const ib = b * 6;
      const nx = k.normal[row * 3]!;
      const ny = k.normal[row * 3 + 1]!;
      const nz = k.normal[row * 3 + 2]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const approach = relativeVelocity[pi]!;
        if (approach > threshold || maxNormalImpulse[pi] === 0) continue;
        // Rarely taken (bouncing contacts only), so velocities are read and
        // written per point instead of being cached per row.
        const o = pi * 3;
        const rax = rA[o]!;
        const ray = rA[o + 1]!;
        const raz = rA[o + 2]!;
        const rbx = rB[o]!;
        const rby = rB[o + 1]!;
        const rbz = rB[o + 2]!;
        const wax = w[a * 3]!;
        const way = w[a * 3 + 1]!;
        const waz = w[a * 3 + 2]!;
        const wbx = w[b * 3]!;
        const wby = w[b * 3 + 1]!;
        const wbz = w[b * 3 + 2]!;
        const vn =
          (v[b * 3]! + wby * rbz - wbz * rby - (v[a * 3]! + way * raz - waz * ray)) * nx +
          (v[b * 3 + 1]! + wbz * rbx - wbx * rbz - (v[a * 3 + 1]! + waz * rax - wax * raz)) * ny +
          (v[b * 3 + 2]! + wbx * rby - wby * rbx - (v[a * 3 + 2]! + wax * ray - way * rax)) * nz;
        const old = normalImpulse[pi]!;
        const next = Math.max(old - normalMass[pi]! * (vn + restitution * approach), 0);
        normalImpulse[pi] = next;
        const d = next - old;
        const qx = d * nx;
        const qy = d * ny;
        const qz = d * nz;
        v[a * 3] = v[a * 3]! - mA * qx;
        v[a * 3 + 1] = v[a * 3 + 1]! - mA * qy;
        v[a * 3 + 2] = v[a * 3 + 2]! - mA * qz;
        v[b * 3] = v[b * 3]! + mB * qx;
        v[b * 3 + 1] = v[b * 3 + 1]! + mB * qy;
        v[b * 3 + 2] = v[b * 3 + 2]! + mB * qz;
        const ux = ray * qz - raz * qy;
        const uy = raz * qx - rax * qz;
        const uz = rax * qy - ray * qx;
        w[a * 3] = wax - sA * (s[ia]! * ux + s[ia + 3]! * uy + s[ia + 4]! * uz);
        w[a * 3 + 1] = way - sA * (s[ia + 3]! * ux + s[ia + 1]! * uy + s[ia + 5]! * uz);
        w[a * 3 + 2] = waz - sA * (s[ia + 4]! * ux + s[ia + 5]! * uy + s[ia + 2]! * uz);
        const ex = rby * qz - rbz * qy;
        const ey = rbz * qx - rbx * qz;
        const ez = rbx * qy - rby * qx;
        w[b * 3] = wbx + sB * (s[ib]! * ex + s[ib + 3]! * ey + s[ib + 4]! * ez);
        w[b * 3 + 1] = wby + sB * (s[ib + 3]! * ex + s[ib + 1]! * ey + s[ib + 5]! * ez);
        w[b * 3 + 2] = wbz + sB * (s[ib + 4]! * ex + s[ib + 5]! * ey + s[ib + 2]! * ez);
      }
    }
  }

  solvePositions(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): number {
    let minSeparation = 0;
    for (let iteration = 0; iteration < settings.positionIterations; iteration++) {
      minSeparation = this.solvePositionIteration(constraints, bodies, settings);
      if (minSeparation >= -3 * settings.penetrationSlop) break;
    }
    return minSeparation;
  }

  solvePositionIteration(
    constraints: ContactConstraintStore3,
    bodies: SolverBodyColumns3,
    settings: ContactSolverSettings,
  ): number {
    const k = constraints.columns;
    const { position, orientation, inverseMass, inverseInertiaWorld } = bodies;
    const slop = settings.penetrationSlop;
    let minSeparation = 0;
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
    return minSeparation;
  }
}

// Rotated anchors of the position phase (runs a few sweeps per step, so
// the scratch round trip is not worth inlining). Not re-entrant.
const RA = new Float64Array(3);
const RB = new Float64Array(3);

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
