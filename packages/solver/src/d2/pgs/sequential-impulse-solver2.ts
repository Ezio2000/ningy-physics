import type { ContactConstraintStore2, SolverBodyColumns2 } from "@ningy/physics-constraints";
import type { ContactSolverSettings } from "../../shared/solver-schema.js";

const P = 2;

/** 2D contact solver strategy; same phases as `ContactSolver3`. */
export interface ContactSolver2 {
  warmStart(constraints: ContactConstraintStore2, bodies: SolverBodyColumns2): void;
  solveVelocities(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    inverseDt: number,
    settings: ContactSolverSettings,
  ): void;
  applyRestitution(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): void;
  solvePositions(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): number;
  /**
   * One velocity sweep; `iteration` (0-based) selects the sweep order, so a
   * caller interleaving other constraints (joints) per sweep gets the same
   * result as {@link solveVelocities}.
   */
  solveVelocityIteration(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    inverseDt: number,
    settings: ContactSolverSettings,
    iteration: number,
  ): void;
  /** One position sweep; returns the smallest separation seen. */
  solvePositionIteration(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): number;
}

/**
 * Planar sequential impulses (Box2D v2.4 contact solver).
 *
 * Friction is solved per point first (the tangent is unique in 2D), then
 * the normal constraints. A two-point manifold with a well-conditioned
 * normal block solves both normals exactly as a 2×2 mixed linear
 * complementarity problem by enumerating the four sign cases (both active,
 * either one, none), which removes the ordering bias that makes stacks
 * rock; otherwise points are swept in alternating order. Restitution and
 * nonlinear Gauss–Seidel position correction follow the 3D solver.
 *
 * Performance: the velocity phases keep the two bodies' velocities of the
 * current row in local variables and write them back once per row (as
 * Box2D does), so the impulse application is repeated inline rather than
 * factored into helpers. Helpers would need shared mutable state: module
 * `let` doubles are boxed on every store and typed scratch adds a memory
 * round trip. On a 40-row pyramid (1644 rows, Node 22) one row-iteration
 * costs 127 ns with locals, 435 ns with typed scratch and 784 ns with
 * module `let`s.
 */
export class SequentialImpulseSolver2 implements ContactSolver2 {
  warmStart(constraints: ContactConstraintStore2, bodies: SolverBodyColumns2): void {
    const k = constraints.columns;
    const { rA, rB, normalImpulse, tangentImpulse } = k;
    const { linearVelocity: v, angularVelocity: w, inverseMass, inverseInertia } = bodies;
    for (let row = 0; row < constraints.size; row++) {
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const mA = inverseMass[a]! * k.massScaleA[row]!;
      const mB = inverseMass[b]! * k.massScaleB[row]!;
      const iA = inverseInertia[a]! * k.massScaleA[row]!;
      const iB = inverseInertia[b]! * k.massScaleB[row]!;
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      let vax = v[a * 2]!;
      let vay = v[a * 2 + 1]!;
      let wa = w[a]!;
      let vbx = v[b * 2]!;
      let vby = v[b * 2 + 1]!;
      let wb = w[b]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const ln = normalImpulse[pi]!;
        const lt = tangentImpulse[pi]!;
        // Impulse = λn·n + λt·t with t = (ny, −nx).
        const px = ln * nx + lt * ny;
        const py = ln * ny - lt * nx;
        vax -= mA * px;
        vay -= mA * py;
        wa -= iA * (rA[pi * 2]! * py - rA[pi * 2 + 1]! * px);
        vbx += mB * px;
        vby += mB * py;
        wb += iB * (rB[pi * 2]! * py - rB[pi * 2 + 1]! * px);
      }
      v[a * 2] = vax;
      v[a * 2 + 1] = vay;
      w[a] = wa;
      v[b * 2] = vbx;
      v[b * 2 + 1] = vby;
      w[b] = wb;
    }
  }

  solveVelocities(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    inverseDt: number,
    settings: ContactSolverSettings,
  ): void {
    for (let iteration = 0; iteration < settings.velocityIterations; iteration++) {
      this.solveVelocityIteration(constraints, bodies, inverseDt, settings, iteration);
    }
  }

  solveVelocityIteration(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    inverseDt: number,
    settings: ContactSolverSettings,
    iteration: number,
  ): void {
    const k = constraints.columns;
    const {
      rA,
      rB,
      separation,
      normalMass,
      tangentMass,
      normalImpulse,
      tangentImpulse,
      maxNormalImpulse,
      blockK,
      blockInverse,
    } = k;
    const { linearVelocity: v, angularVelocity: w, inverseMass, inverseInertia } = bodies;
    const isBlockEnabled = settings.blockSolving;
    const rows = constraints.size;
    const isReverse = (iteration & 1) === 1;
    for (let r = 0; r < rows; r++) {
      const row = isReverse ? rows - 1 - r : r;
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const mA = inverseMass[a]! * k.massScaleA[row]!;
      const mB = inverseMass[b]! * k.massScaleB[row]!;
      const iA = inverseInertia[a]! * k.massScaleA[row]!;
      const iB = inverseInertia[b]! * k.massScaleB[row]!;
      let vax = v[a * 2]!;
      let vay = v[a * 2 + 1]!;
      let wa = w[a]!;
      let vbx = v[b * 2]!;
      let vby = v[b * 2 + 1]!;
      let wb = w[b]!;
      const count = k.pointCount[row]!;
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      const friction = k.friction[row]!;

      // Friction first, bounded by the current normal impulse (t = (ny, −nx)).
      for (let p = 0; p < count; p++) {
        const pi = row * P + p;
        const rax = rA[pi * 2]!;
        const ray = rA[pi * 2 + 1]!;
        const rbx = rB[pi * 2]!;
        const rby = rB[pi * 2 + 1]!;
        const vt = (vbx - wb * rby - vax + wa * ray) * ny - (vby + wb * rbx - vay - wa * rax) * nx;
        const old = tangentImpulse[pi]!;
        const limit = friction * normalImpulse[pi]!;
        const next = Math.max(-limit, Math.min(limit, old - tangentMass[pi]! * vt));
        tangentImpulse[pi] = next;
        const px = (next - old) * ny;
        const py = -(next - old) * nx;
        vax -= mA * px;
        vay -= mA * py;
        wa -= iA * (rax * py - ray * px);
        vbx += mB * px;
        vby += mB * py;
        wb += iB * (rbx * py - rby * px);
      }

      if (count === 2 && isBlockEnabled && k.isBlock[row] === 1) {
        // Two-point block: find x ≥ 0 with w = K x + b ≥ 0 and x·w = 0,
        // b = vₙ + bias − K·a for old impulses a (Box2D v2.4). The four
        // active sets are tried in order; the first consistent one wins.
        const p1 = row * P;
        const p2 = p1 + 1;
        const r1ax = rA[p1 * 2]!;
        const r1ay = rA[p1 * 2 + 1]!;
        const r1bx = rB[p1 * 2]!;
        const r1by = rB[p1 * 2 + 1]!;
        const r2ax = rA[p2 * 2]!;
        const r2ay = rA[p2 * 2 + 1]!;
        const r2bx = rB[p2 * 2]!;
        const r2by = rB[p2 * 2 + 1]!;
        const a1 = normalImpulse[p1]!;
        const a2 = normalImpulse[p2]!;
        const k11 = blockK[row * 3]!;
        const k12 = blockK[row * 3 + 1]!;
        const k22 = blockK[row * 3 + 2]!;
        const vn1 =
          (vbx - wb * r1by - vax + wa * r1ay) * nx + (vby + wb * r1bx - vay - wa * r1ax) * ny;
        const vn2 =
          (vbx - wb * r2by - vax + wa * r2ay) * nx + (vby + wb * r2bx - vay - wa * r2ax) * ny;
        const s1 = separation[p1]!;
        const s2 = separation[p2]!;
        const b1 = vn1 + (s1 > 0 ? s1 * inverseDt : 0) - (k11 * a1 + k12 * a2);
        const b2 = vn2 + (s2 > 0 ? s2 * inverseDt : 0) - (k12 * a1 + k22 * a2);
        // Case 1: both active, x = −K⁻¹ b.
        let x1 = -(blockInverse[row * 3]! * b1 + blockInverse[row * 3 + 1]! * b2);
        let x2 = -(blockInverse[row * 3 + 1]! * b1 + blockInverse[row * 3 + 2]! * b2);
        let isSolved = x1 >= 0 && x2 >= 0;
        if (!isSolved) {
          // Case 2: only the first is active.
          x1 = -b1 / k11;
          x2 = 0;
          isSolved = x1 >= 0 && k12 * x1 + b2 >= 0;
        }
        if (!isSolved) {
          // Case 3: only the second is active.
          x1 = 0;
          x2 = -b2 / k22;
          isSolved = x2 >= 0 && k12 * x2 + b1 >= 0;
        }
        if (!isSolved) {
          // Case 4: neither; consistent when both points separate.
          x1 = 0;
          x2 = 0;
          isSolved = b1 >= 0 && b2 >= 0;
        }
        if (isSolved) {
          const d1 = x1 - a1;
          const d2 = x2 - a2;
          normalImpulse[p1] = x1;
          normalImpulse[p2] = x2;
          if (x1 > maxNormalImpulse[p1]!) maxNormalImpulse[p1] = x1;
          if (x2 > maxNormalImpulse[p2]!) maxNormalImpulse[p2] = x2;
          // Both impulses act along n: P = (d1 + d2)·n, torques r × (dᵢ n).
          const px = (d1 + d2) * nx;
          const py = (d1 + d2) * ny;
          vax -= mA * px;
          vay -= mA * py;
          wa -= iA * (d1 * (r1ax * ny - r1ay * nx) + d2 * (r2ax * ny - r2ay * nx));
          vbx += mB * px;
          vby += mB * py;
          wb += iB * (d1 * (r1bx * ny - r1by * nx) + d2 * (r2bx * ny - r2by * nx));
        }
      } else {
        for (let q = 0; q < count; q++) {
          const pi = row * P + (isReverse ? count - 1 - q : q);
          const rax = rA[pi * 2]!;
          const ray = rA[pi * 2 + 1]!;
          const rbx = rB[pi * 2]!;
          const rby = rB[pi * 2 + 1]!;
          const vn =
            (vbx - wb * rby - vax + wa * ray) * nx + (vby + wb * rbx - vay - wa * rax) * ny;
          const s = separation[pi]!;
          const bias = s > 0 ? s * inverseDt : 0;
          const old = normalImpulse[pi]!;
          const next = Math.max(old - normalMass[pi]! * (vn + bias), 0);
          normalImpulse[pi] = next;
          if (next > maxNormalImpulse[pi]!) maxNormalImpulse[pi] = next;
          const px = (next - old) * nx;
          const py = (next - old) * ny;
          vax -= mA * px;
          vay -= mA * py;
          wa -= iA * (rax * py - ray * px);
          vbx += mB * px;
          vby += mB * py;
          wb += iB * (rbx * py - rby * px);
        }
      }
      v[a * 2] = vax;
      v[a * 2 + 1] = vay;
      w[a] = wa;
      v[b * 2] = vbx;
      v[b * 2 + 1] = vby;
      w[b] = wb;
    }
  }

  applyRestitution(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): void {
    const k = constraints.columns;
    const { rA, rB, normalMass, normalImpulse, maxNormalImpulse, relativeVelocity } = k;
    const { linearVelocity: v, angularVelocity: w, inverseMass, inverseInertia } = bodies;
    const threshold = -settings.restitutionThreshold;
    for (let row = 0; row < constraints.size; row++) {
      const restitution = k.restitution[row]!;
      if (restitution === 0) continue;
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const mA = inverseMass[a]! * k.massScaleA[row]!;
      const mB = inverseMass[b]! * k.massScaleB[row]!;
      const iA = inverseInertia[a]! * k.massScaleA[row]!;
      const iB = inverseInertia[b]! * k.massScaleB[row]!;
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      let vax = v[a * 2]!;
      let vay = v[a * 2 + 1]!;
      let wa = w[a]!;
      let vbx = v[b * 2]!;
      let vby = v[b * 2 + 1]!;
      let wb = w[b]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const approach = relativeVelocity[pi]!;
        if (approach > threshold || maxNormalImpulse[pi] === 0) continue;
        const rax = rA[pi * 2]!;
        const ray = rA[pi * 2 + 1]!;
        const rbx = rB[pi * 2]!;
        const rby = rB[pi * 2 + 1]!;
        const vn = (vbx - wb * rby - vax + wa * ray) * nx + (vby + wb * rbx - vay - wa * rax) * ny;
        const old = normalImpulse[pi]!;
        const next = Math.max(old - normalMass[pi]! * (vn + restitution * approach), 0);
        normalImpulse[pi] = next;
        const px = (next - old) * nx;
        const py = (next - old) * ny;
        vax -= mA * px;
        vay -= mA * py;
        wa -= iA * (rax * py - ray * px);
        vbx += mB * px;
        vby += mB * py;
        wb += iB * (rbx * py - rby * px);
      }
      v[a * 2] = vax;
      v[a * 2 + 1] = vay;
      w[a] = wa;
      v[b * 2] = vbx;
      v[b * 2 + 1] = vby;
      w[b] = wb;
    }
  }

  solvePositions(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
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
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): number {
    const k = constraints.columns;
    const { position, rotation, inverseMass, inverseInertia } = bodies;
    const slop = settings.penetrationSlop;
    let minSeparation = 0;
    for (let row = 0; row < constraints.size; row++) {
      const a = k.bodyA[row]!;
      const b = k.bodyB[row]!;
      const mA = inverseMass[a]! * k.massScaleA[row]!;
      const mB = inverseMass[b]! * k.massScaleB[row]!;
      const iA = inverseInertia[a]! * k.massScaleA[row]!;
      const iB = inverseInertia[b]! * k.massScaleB[row]!;
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const cA = rotation[a * 2]!;
        const sA = rotation[a * 2 + 1]!;
        const cB = rotation[b * 2]!;
        const sB = rotation[b * 2 + 1]!;
        const lax = k.localA[pi * 2]!;
        const lay = k.localA[pi * 2 + 1]!;
        const lbx = k.localB[pi * 2]!;
        const lby = k.localB[pi * 2 + 1]!;
        const rax = cA * lax - sA * lay;
        const ray = sA * lax + cA * lay;
        const rbx = cB * lbx - sB * lby;
        const rby = sB * lbx + cB * lby;
        const dx = position[b * 2]! + rbx - position[a * 2]! - rax;
        const dy = position[b * 2 + 1]! + rby - position[a * 2 + 1]! - ray;
        const separation = k.separation[pi]! + dx * nx + dy * ny;
        if (separation < minSeparation) minSeparation = separation;
        const correction = Math.max(
          -settings.maxCorrection,
          Math.min(0, settings.baumgarte * (separation + slop)),
        );
        if (correction === 0) continue;
        const rnA = rax * ny - ray * nx;
        const rnB = rbx * ny - rby * nx;
        const effective = mA + mB + iA * rnA * rnA + iB * rnB * rnB;
        if (effective <= 0) continue;
        const impulse = -correction / effective;
        const px = impulse * nx;
        const py = impulse * ny;
        position[a * 2] = position[a * 2]! - mA * px;
        position[a * 2 + 1] = position[a * 2 + 1]! - mA * py;
        position[b * 2] = position[b * 2]! + mB * px;
        position[b * 2 + 1] = position[b * 2 + 1]! + mB * py;
        rotateBy(rotation, a, -iA * (rax * py - ray * px));
        rotateBy(rotation, b, iB * (rbx * py - rby * px));
      }
    }
    return minSeparation;
  }
}

/** Rotates body `body` by the small angle θ: (c, s) ← normalize((c − θs, s + θc)). */
function rotateBy(rotation: Float64Array, body: number, theta: number): void {
  if (theta === 0) return;
  const c = rotation[body * 2]!;
  const s = rotation[body * 2 + 1]!;
  const nc = c - theta * s;
  const ns = s + theta * c;
  const inverseLength = 1 / Math.sqrt(nc * nc + ns * ns);
  rotation[body * 2] = nc * inverseLength;
  rotation[body * 2 + 1] = ns * inverseLength;
}
