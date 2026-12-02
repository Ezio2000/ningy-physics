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
 */
export class SequentialImpulseSolver2 implements ContactSolver2 {
  warmStart(constraints: ContactConstraintStore2, bodies: SolverBodyColumns2): void {
    const k = constraints.columns;
    for (let row = 0; row < constraints.size; row++) {
      load(k, row, bodies);
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const ln = k.normalImpulse[pi]!;
        const lt = k.tangentImpulse[pi]!;
        // Impulse = λn·n + λt·t with t = (ny, −nx).
        apply(k.rA, k.rB, pi * 2, ln * nx + lt * ny, ln * ny - lt * nx);
      }
      store(bodies);
    }
  }

  solveVelocities(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    inverseDt: number,
    settings: ContactSolverSettings,
  ): void {
    const k = constraints.columns;
    for (let iteration = 0; iteration < settings.velocityIterations; iteration++) {
      const isReverse = (iteration & 1) === 1;
      const rows = constraints.size;
      for (let r = 0; r < rows; r++) {
        const row = isReverse ? rows - 1 - r : r;
        load(k, row, bodies);
        const count = k.pointCount[row]!;
        const nx = k.normal[row * 2]!;
        const ny = k.normal[row * 2 + 1]!;
        const friction = k.friction[row]!;
        for (let p = 0; p < count; p++) {
          const pi = row * P + p;
          relativeVelocity(k.rA, k.rB, pi * 2);
          const vt = DV_X * ny - DV_Y * nx;
          const old = k.tangentImpulse[pi]!;
          const limit = friction * k.normalImpulse[pi]!;
          const next = Math.max(-limit, Math.min(limit, old - k.tangentMass[pi]! * vt));
          k.tangentImpulse[pi] = next;
          const d = next - old;
          apply(k.rA, k.rB, pi * 2, d * ny, -d * nx);
        }
        if (count === 2 && k.isBlock[row] === 1 && settings.blockSolving) {
          solveBlock(k, row, nx, ny, inverseDt);
        } else {
          for (let q = 0; q < count; q++) {
            const p = isReverse ? count - 1 - q : q;
            solveNormalPoint(k, row * P + p, nx, ny, inverseDt);
          }
        }
        store(bodies);
      }
    }
  }

  applyRestitution(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): void {
    const k = constraints.columns;
    const threshold = -settings.restitutionThreshold;
    for (let row = 0; row < constraints.size; row++) {
      const restitution = k.restitution[row]!;
      if (restitution === 0) continue;
      load(k, row, bodies);
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const pi = row * P + p;
        const approach = k.relativeVelocity[pi]!;
        if (approach > threshold || k.maxNormalImpulse[pi] === 0) continue;
        relativeVelocity(k.rA, k.rB, pi * 2);
        const vn = DV_X * nx + DV_Y * ny;
        const old = k.normalImpulse[pi]!;
        const next = Math.max(old - k.normalMass[pi]! * (vn + restitution * approach), 0);
        k.normalImpulse[pi] = next;
        const d = next - old;
        apply(k.rA, k.rB, pi * 2, d * nx, d * ny);
      }
      store(bodies);
    }
  }

  solvePositions(
    constraints: ContactConstraintStore2,
    bodies: SolverBodyColumns2,
    settings: ContactSolverSettings,
  ): number {
    const k = constraints.columns;
    const { position, rotation, inverseMass, inverseInertia } = bodies;
    const slop = settings.penetrationSlop;
    let minSeparation = 0;
    for (let iteration = 0; iteration < settings.positionIterations; iteration++) {
      minSeparation = 0;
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
      if (minSeparation >= -3 * slop) break;
    }
    return minSeparation;
  }
}

// Velocities and scaled inverse masses of the current row's bodies, cached
// in module-level variables so the inner loops avoid column reads. Not re-entrant.
let A = 0;
let B = 0;
let MA = 0;
let MB = 0;
let IA = 0;
let IB = 0;
let VAX = 0;
let VAY = 0;
let WA = 0;
let VBX = 0;
let VBY = 0;
let WB = 0;
let DV_X = 0;
let DV_Y = 0;

function load(
  k: ContactConstraintStore2["columns"],
  row: number,
  bodies: SolverBodyColumns2,
): void {
  A = k.bodyA[row]!;
  B = k.bodyB[row]!;
  const sA = k.massScaleA[row]!;
  const sB = k.massScaleB[row]!;
  MA = bodies.inverseMass[A]! * sA;
  MB = bodies.inverseMass[B]! * sB;
  IA = bodies.inverseInertia[A]! * sA;
  IB = bodies.inverseInertia[B]! * sB;
  VAX = bodies.linearVelocity[A * 2]!;
  VAY = bodies.linearVelocity[A * 2 + 1]!;
  WA = bodies.angularVelocity[A]!;
  VBX = bodies.linearVelocity[B * 2]!;
  VBY = bodies.linearVelocity[B * 2 + 1]!;
  WB = bodies.angularVelocity[B]!;
}

function store(bodies: SolverBodyColumns2): void {
  bodies.linearVelocity[A * 2] = VAX;
  bodies.linearVelocity[A * 2 + 1] = VAY;
  bodies.angularVelocity[A] = WA;
  bodies.linearVelocity[B * 2] = VBX;
  bodies.linearVelocity[B * 2 + 1] = VBY;
  bodies.angularVelocity[B] = WB;
}

/** (DV_X, DV_Y) = vB + ωB × rB − vA − ωA × rA. */
function relativeVelocity(rA: Float64Array, rB: Float64Array, offset: number): void {
  DV_X = VBX - WB * rB[offset + 1]! - VAX + WA * rA[offset + 1]!;
  DV_Y = VBY + WB * rB[offset]! - VAY - WA * rA[offset]!;
}

/** Applies impulse (px, py) to B and its negation to A at offsets rA, rB. */
function apply(rA: Float64Array, rB: Float64Array, offset: number, px: number, py: number): void {
  VAX -= MA * px;
  VAY -= MA * py;
  WA -= IA * (rA[offset]! * py - rA[offset + 1]! * px);
  VBX += MB * px;
  VBY += MB * py;
  WB += IB * (rB[offset]! * py - rB[offset + 1]! * px);
}

function solveNormalPoint(
  k: ContactConstraintStore2["columns"],
  pi: number,
  nx: number,
  ny: number,
  inverseDt: number,
): void {
  relativeVelocity(k.rA, k.rB, pi * 2);
  const vn = DV_X * nx + DV_Y * ny;
  const separation = k.separation[pi]!;
  const bias = separation > 0 ? separation * inverseDt : 0;
  const old = k.normalImpulse[pi]!;
  const next = Math.max(old - k.normalMass[pi]! * (vn + bias), 0);
  k.normalImpulse[pi] = next;
  if (next > k.maxNormalImpulse[pi]!) k.maxNormalImpulse[pi] = next;
  const d = next - old;
  apply(k.rA, k.rB, pi * 2, d * nx, d * ny);
}

/**
 * Two-point normal block: find x ≥ 0 with w = K x + b ≥ 0 and x·w = 0, where
 * b = v_n(current) + bias − K·a and a the old impulses (Box2D v2.4). The four
 * cases are tried in order; the first consistent one is applied.
 */
function solveBlock(
  k: ContactConstraintStore2["columns"],
  row: number,
  nx: number,
  ny: number,
  inverseDt: number,
): void {
  const p1 = row * P;
  const p2 = p1 + 1;
  const a1 = k.normalImpulse[p1]!;
  const a2 = k.normalImpulse[p2]!;
  const k11 = k.blockK[row * 3]!;
  const k12 = k.blockK[row * 3 + 1]!;
  const k22 = k.blockK[row * 3 + 2]!;
  relativeVelocity(k.rA, k.rB, p1 * 2);
  const vn1 = DV_X * nx + DV_Y * ny;
  relativeVelocity(k.rA, k.rB, p2 * 2);
  const vn2 = DV_X * nx + DV_Y * ny;
  const s1 = k.separation[p1]!;
  const s2 = k.separation[p2]!;
  const b1 = vn1 + (s1 > 0 ? s1 * inverseDt : 0) - (k11 * a1 + k12 * a2);
  const b2 = vn2 + (s2 > 0 ? s2 * inverseDt : 0) - (k12 * a1 + k22 * a2);
  let x1: number;
  let x2: number;
  // Case 1: both constraints active, x = −K⁻¹ b.
  x1 = -(k.blockInverse[row * 3]! * b1 + k.blockInverse[row * 3 + 1]! * b2);
  x2 = -(k.blockInverse[row * 3 + 1]! * b1 + k.blockInverse[row * 3 + 2]! * b2);
  if (!(x1 >= 0 && x2 >= 0)) {
    // Case 2: only the first is active.
    x1 = -b1 / k11;
    x2 = 0;
    if (!(x1 >= 0 && k12 * x1 + b2 >= 0)) {
      // Case 3: only the second is active.
      x1 = 0;
      x2 = -b2 / k22;
      if (!(x2 >= 0 && k12 * x2 + b1 >= 0)) {
        // Case 4: neither; valid when both relative velocities separate.
        x1 = 0;
        x2 = 0;
        if (!(b1 >= 0 && b2 >= 0)) return;
      }
    }
  }
  const d1 = x1 - a1;
  const d2 = x2 - a2;
  apply(k.rA, k.rB, p1 * 2, d1 * nx, d1 * ny);
  apply(k.rA, k.rB, p2 * 2, d2 * nx, d2 * ny);
  k.normalImpulse[p1] = x1;
  k.normalImpulse[p2] = x2;
  if (x1 > k.maxNormalImpulse[p1]!) k.maxNormalImpulse[p1] = x1;
  if (x2 > k.maxNormalImpulse[p2]!) k.maxNormalImpulse[p2] = x2;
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
