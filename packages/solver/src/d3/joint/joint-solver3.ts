import {
  JOINT3_DISTANCE,
  JOINT3_FIXED,
  JOINT3_MOUSE,
  JOINT3_PRISMATIC,
  JOINT3_REVOLUTE,
  JOINT3_SPHERICAL,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  type JointColumns3,
  type JointStore3,
  type SolverBodyColumns3,
  addPointAngularTerm,
  invertSymmetric3,
  jointFrames3,
  relativeRotationVector,
  rotateVector,
  symmetricForm,
  twistAngle,
} from "@ningy/physics-constraints";
import type { JointPositionSettings } from "../../shared/joint-settings.js";

/**
 * 3D joint solving: the 2D design (Box2D v2.4 rigid rows with nonlinear
 * Gauss–Seidel position correction, Box2D v3 soft springs, speculative
 * limits) lifted to three dimensions with block rows:
 *
 * - spherical: 3×3 point block;
 * - revolute: axial spring / motor / limits about the hinge axis, the 2×2
 *   hinge block (relative angular velocity along two perpendiculars), then
 *   the point block;
 * - prismatic: axial spring / motor / limits, the 3×3 angular lock, then the
 *   2×2 perpendicular block (arm rA + d so the axis turns with body A);
 * - fixed: angular lock then point block, each rigid or soft;
 * - distance: as in 2D along the anchor direction;
 * - mouse: soft rotation damping and soft point row on body B, the latter
 *   clamped to `maxMotorForce`.
 *
 * Blocks of one joint are solved one after another (block Gauss–Seidel)
 * rather than as one 5- or 6-dimensional system; with warm starting and the
 * position sweep the coupling converges in the iterations the contacts
 * need anyway. Position iterations use the world inverse inertia of the
 * start of the step.
 */
export function warmStartJoints3(joints: JointStore3, bodies: SolverBodyColumns3): void {
  const j = joints.columns;
  for (let row = 0; row < joints.size; row++) {
    const type = j.type[row]!;
    const r3 = row * 3;
    const axial =
      j.springImpulse[row]! + j.motorImpulse[row]! + j.lowerImpulse[row]! - j.upperImpulse[row]!;
    const ax = j.axis[r3]!;
    const ay = j.axis[r3 + 1]!;
    const az = j.axis[r3 + 2]!;
    const px = j.impulse[r3]!;
    const py = j.impulse[r3 + 1]!;
    const pz = j.impulse[r3 + 2]!;
    const lx = j.angularImpulse[r3]!;
    const ly = j.angularImpulse[r3 + 1]!;
    const lz = j.angularImpulse[r3 + 2]!;
    switch (type) {
      case JOINT3_DISTANCE: {
        const total = px + axial;
        apply(j, row, bodies, total * ax, total * ay, total * az, 0, 0, 0);
        break;
      }
      case JOINT3_REVOLUTE:
        apply(j, row, bodies, px, py, pz, lx + axial * ax, ly + axial * ay, lz + axial * az);
        break;
      case JOINT3_PRISMATIC:
        apply(j, row, bodies, px + axial * ax, py + axial * ay, pz + axial * az, lx, ly, lz);
        break;
      case JOINT3_MOUSE:
        applyMouse(j, row, bodies, px, py, pz);
        if (j.massScaleB[row]! > 0) {
          addInertiaProduct(
            bodies.inverseInertiaWorld,
            j.rowB[row]!,
            lx,
            ly,
            lz,
            bodies.angularVelocity,
          );
        }
        break;
      default:
        apply(j, row, bodies, px, py, pz, lx, ly, lz);
    }
  }
}

/** One velocity sweep over all joints. `h` is the (sub)step. */
export function solveJointVelocities3(
  joints: JointStore3,
  bodies: SolverBodyColumns3,
  h: number,
): void {
  const j = joints.columns;
  const inverseH = 1 / h;
  for (let row = 0; row < joints.size; row++) {
    switch (j.type[row]) {
      case JOINT3_SPHERICAL:
        solvePoint(j, row, bodies, false);
        break;
      case JOINT3_REVOLUTE:
        solveAxialRows(j, row, bodies, h, inverseH, true);
        solveHinge(j, row, bodies);
        solvePoint(j, row, bodies, false);
        break;
      case JOINT3_PRISMATIC:
        solveAxialRows(j, row, bodies, h, inverseH, false);
        solveAngularLock(j, row, bodies, false);
        solvePerpendicular(j, row, bodies);
        break;
      case JOINT3_FIXED:
        solveAngularLock(j, row, bodies, j.angularHertz[row]! > 0);
        solvePoint(j, row, bodies, j.hertz[row]! > 0);
        break;
      case JOINT3_DISTANCE:
        solveDistance(j, row, bodies, h, inverseH);
        break;
      default:
        solveMouse(j, row, bodies, h);
    }
  }
}

/**
 * One nonlinear Gauss–Seidel sweep: re-evaluates each joint's error from
 * the current poses and removes it by position impulses. Returns true when
 * every error is within the slops.
 */
export function solveJointPositions3(
  joints: JointStore3,
  bodies: SolverBodyColumns3,
  settings: JointPositionSettings,
): boolean {
  const j = joints.columns;
  let linearError = 0;
  let angularError = 0;
  for (let row = 0; row < joints.size; row++) {
    const type = j.type[row]!;
    const flags = j.flags[row]!;
    switch (type) {
      case JOINT3_SPHERICAL:
        linearError = Math.max(linearError, correctPoint(j, row, bodies));
        break;
      case JOINT3_REVOLUTE:
        angularError = Math.max(angularError, correctHinge(j, row, bodies, settings));
        if ((flags & JOINT_LIMIT) !== 0) {
          angularError = Math.max(angularError, correctTwistLimit(j, row, bodies, settings));
        }
        linearError = Math.max(linearError, correctPoint(j, row, bodies));
        break;
      case JOINT3_PRISMATIC:
        angularError = Math.max(angularError, correctAngularLock(j, row, bodies, settings));
        linearError = Math.max(linearError, correctPrismatic(j, row, bodies, settings));
        break;
      case JOINT3_FIXED:
        if (j.angularHertz[row] === 0) {
          angularError = Math.max(angularError, correctAngularLock(j, row, bodies, settings));
        }
        if (j.hertz[row] === 0) linearError = Math.max(linearError, correctPoint(j, row, bodies));
        break;
      case JOINT3_DISTANCE: {
        const isRigid = (flags & (JOINT_SPRING | JOINT_LIMIT)) === 0;
        if (isRigid || (flags & JOINT_LIMIT) !== 0) {
          linearError = Math.max(linearError, correctDistance(j, row, bodies, settings, isRigid));
        }
        break;
      }
      default:
      // Mouse joints are soft only.
    }
  }
  return linearError <= settings.linearSlop && angularError <= settings.angularSlop;
}

// ------------------------------------------------------------ velocity rows

/** Scratch of the velocity rows; not re-entrant. */
const S = new Float64Array(6);

/**
 * Relative velocity of B's anchor w.r.t. A's: vB + ωB×rB − vA − ωA×rA,
 * written to S[0..2].
 */
function pointVelocity(j: JointColumns3, row: number, bodies: SolverBodyColumns3): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  const r3 = row * 3;
  const rax = j.rA[r3]!;
  const ray = j.rA[r3 + 1]!;
  const raz = j.rA[r3 + 2]!;
  const rbx = j.rB[r3]!;
  const rby = j.rB[r3 + 1]!;
  const rbz = j.rB[r3 + 2]!;
  const wax = w[a * 3]!;
  const way = w[a * 3 + 1]!;
  const waz = w[a * 3 + 2]!;
  const wbx = w[b * 3]!;
  const wby = w[b * 3 + 1]!;
  const wbz = w[b * 3 + 2]!;
  S[0] = v[b * 3]! + wby * rbz - wbz * rby - v[a * 3]! - (way * raz - waz * ray);
  S[1] = v[b * 3 + 1]! + wbz * rbx - wbx * rbz - v[a * 3 + 1]! - (waz * rax - wax * raz);
  S[2] = v[b * 3 + 2]! + wbx * rby - wby * rbx - v[a * 3 + 2]! - (wax * ray - way * rax);
}

/** Relative angular velocity ωB − ωA into S[3..5]. */
function angularVelocity(j: JointColumns3, row: number, bodies: SolverBodyColumns3): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const w = bodies.angularVelocity;
  S[3] = w[b * 3]! - w[a * 3]!;
  S[4] = w[b * 3 + 1]! - w[a * 3 + 1]!;
  S[5] = w[b * 3 + 2]! - w[a * 3 + 2]!;
}

/**
 * Applies linear impulse P at the anchors (−P to A at rA, +P to B at rB)
 * and angular impulse L (−L to A, +L to B).
 */
function apply(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  px: number,
  py: number,
  pz: number,
  lx: number,
  ly: number,
  lz: number,
): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const r3 = row * 3;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  const I = bodies.inverseInertiaWorld;
  if (sA > 0) {
    const mA = bodies.inverseMass[a]!;
    v[a * 3] = v[a * 3]! - mA * px;
    v[a * 3 + 1] = v[a * 3 + 1]! - mA * py;
    v[a * 3 + 2] = v[a * 3 + 2]! - mA * pz;
    const rx = j.rA[r3]!;
    const ry = j.rA[r3 + 1]!;
    const rz = j.rA[r3 + 2]!;
    addInertiaProduct(
      I,
      a,
      -(ry * pz - rz * py + lx),
      -(rz * px - rx * pz + ly),
      -(rx * py - ry * px + lz),
      w,
    );
  }
  if (sB > 0) {
    const mB = bodies.inverseMass[b]!;
    v[b * 3] = v[b * 3]! + mB * px;
    v[b * 3 + 1] = v[b * 3 + 1]! + mB * py;
    v[b * 3 + 2] = v[b * 3 + 2]! + mB * pz;
    const rx = j.rB[r3]!;
    const ry = j.rB[r3 + 1]!;
    const rz = j.rB[r3 + 2]!;
    addInertiaProduct(
      I,
      b,
      ry * pz - rz * py + lx,
      rz * px - rx * pz + ly,
      rx * py - ry * px + lz,
      w,
    );
  }
}

/** w[body] += I⁻¹(body)·(x, y, z). */
function addInertiaProduct(
  I: Float64Array,
  body: number,
  x: number,
  y: number,
  z: number,
  w: Float64Array,
): void {
  const k = body * 6;
  w[body * 3] = w[body * 3]! + I[k]! * x + I[k + 3]! * y + I[k + 4]! * z;
  w[body * 3 + 1] = w[body * 3 + 1]! + I[k + 3]! * x + I[k + 1]! * y + I[k + 5]! * z;
  w[body * 3 + 2] = w[body * 3 + 2]! + I[k + 4]! * x + I[k + 5]! * y + I[k + 2]! * z;
}

/** out = S·(x, y, z) for the packed symmetric S at `o`, into S[0..2] of the scratch. */
function symmetricProduct(m: Float64Array, o: number, x: number, y: number, z: number): void {
  S[0] = m[o]! * x + m[o + 3]! * y + m[o + 4]! * z;
  S[1] = m[o + 3]! * x + m[o + 1]! * y + m[o + 5]! * z;
  S[2] = m[o + 4]! * x + m[o + 5]! * y + m[o + 2]! * z;
}

/** Point block λ = −K⁻¹·(Ċ + bias) (soft: Box2D v3 softness on the start-of-step separation). */
function solvePoint(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  isSoft: boolean,
): void {
  const r3 = row * 3;
  pointVelocity(j, row, bodies);
  const biasRate = isSoft ? j.springSoftness[r3]! : 0;
  const massScale = isSoft ? j.springSoftness[r3 + 1]! : 1;
  const impulseScale = isSoft ? j.springSoftness[r3 + 2]! : 0;
  const cx = S[0]! + biasRate * j.linearError[r3]!;
  const cy = S[1]! + biasRate * j.linearError[r3 + 1]!;
  const cz = S[2]! + biasRate * j.linearError[r3 + 2]!;
  symmetricProduct(j.linearInverse, row * 6, cx, cy, cz);
  const px = -massScale * S[0]! - impulseScale * j.impulse[r3]!;
  const py = -massScale * S[1]! - impulseScale * j.impulse[r3 + 1]!;
  const pz = -massScale * S[2]! - impulseScale * j.impulse[r3 + 2]!;
  j.impulse[r3] = j.impulse[r3]! + px;
  j.impulse[r3 + 1] = j.impulse[r3 + 1]! + py;
  j.impulse[r3 + 2] = j.impulse[r3 + 2]! + pz;
  apply(j, row, bodies, px, py, pz, 0, 0, 0);
}

/** Angular lock λ = −(IA + IB)⁻¹·(ωB − ωA + bias), rigid or soft. */
function solveAngularLock(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  isSoft: boolean,
): void {
  const r3 = row * 3;
  angularVelocity(j, row, bodies);
  const biasRate = isSoft ? j.angularSoftness[r3]! : 0;
  const massScale = isSoft ? j.angularSoftness[r3 + 1]! : 1;
  const impulseScale = isSoft ? j.angularSoftness[r3 + 2]! : 0;
  symmetricProduct(
    j.angularInverse,
    row * 6,
    S[3]! + biasRate * j.angularError[r3]!,
    S[4]! + biasRate * j.angularError[r3 + 1]!,
    S[5]! + biasRate * j.angularError[r3 + 2]!,
  );
  const lx = -massScale * S[0]! - impulseScale * j.angularImpulse[r3]!;
  const ly = -massScale * S[1]! - impulseScale * j.angularImpulse[r3 + 1]!;
  const lz = -massScale * S[2]! - impulseScale * j.angularImpulse[r3 + 2]!;
  j.angularImpulse[r3] = j.angularImpulse[r3]! + lx;
  j.angularImpulse[r3 + 1] = j.angularImpulse[r3 + 1]! + ly;
  j.angularImpulse[r3 + 2] = j.angularImpulse[r3 + 2]! + lz;
  apply(j, row, bodies, 0, 0, 0, lx, ly, lz);
}

/** Hinge rows: relative angular velocity along both perpendiculars of the axis vanishes. */
function solveHinge(j: JointColumns3, row: number, bodies: SolverBodyColumns3): void {
  const r3 = row * 3;
  const r6 = row * 6;
  const p = j.perpendicular;
  angularVelocity(j, row, bodies);
  const c1 = p[r6]! * S[3]! + p[r6 + 1]! * S[4]! + p[r6 + 2]! * S[5]!;
  const c2 = p[r6 + 3]! * S[3]! + p[r6 + 4]! * S[4]! + p[r6 + 5]! * S[5]!;
  const k = j.angularInverse;
  const l1 = -(k[r6]! * c1 + k[r6 + 1]! * c2);
  const l2 = -(k[r6 + 1]! * c1 + k[r6 + 2]! * c2);
  const lx = l1 * p[r6]! + l2 * p[r6 + 3]!;
  const ly = l1 * p[r6 + 1]! + l2 * p[r6 + 4]!;
  const lz = l1 * p[r6 + 2]! + l2 * p[r6 + 5]!;
  j.angularImpulse[r3] = j.angularImpulse[r3]! + lx;
  j.angularImpulse[r3 + 1] = j.angularImpulse[r3 + 1]! + ly;
  j.angularImpulse[r3 + 2] = j.angularImpulse[r3 + 2]! + lz;
  apply(j, row, bodies, 0, 0, 0, lx, ly, lz);
}

/** Prismatic perpendicular rows: anchor velocity along both perpendiculars vanishes. */
function solvePerpendicular(j: JointColumns3, row: number, bodies: SolverBodyColumns3): void {
  const r3 = row * 3;
  const r6 = row * 6;
  const p = j.perpendicular;
  pointVelocity(j, row, bodies);
  const c1 = p[r6]! * S[0]! + p[r6 + 1]! * S[1]! + p[r6 + 2]! * S[2]!;
  const c2 = p[r6 + 3]! * S[0]! + p[r6 + 4]! * S[1]! + p[r6 + 5]! * S[2]!;
  const k = j.linearInverse;
  const l1 = -(k[r6]! * c1 + k[r6 + 1]! * c2);
  const l2 = -(k[r6 + 1]! * c1 + k[r6 + 2]! * c2);
  const px = l1 * p[r6]! + l2 * p[r6 + 3]!;
  const py = l1 * p[r6 + 1]! + l2 * p[r6 + 4]!;
  const pz = l1 * p[r6 + 2]! + l2 * p[r6 + 5]!;
  j.impulse[r3] = j.impulse[r3]! + px;
  j.impulse[r3 + 1] = j.impulse[r3 + 1]! + py;
  j.impulse[r3 + 2] = j.impulse[r3 + 2]! + pz;
  apply(j, row, bodies, px, py, pz, 0, 0, 0);
}

/** Velocity of the joint coordinate: a·(ωB − ωA) (angular) or a·(anchor velocity) (linear). */
function axialVelocity(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  isAngular: boolean,
): number {
  const r3 = row * 3;
  if (isAngular) angularVelocity(j, row, bodies);
  else pointVelocity(j, row, bodies);
  const o = isAngular ? 3 : 0;
  return j.axis[r3]! * S[o]! + j.axis[r3 + 1]! * S[o + 1]! + j.axis[r3 + 2]! * S[o + 2]!;
}

/** Applies a scalar impulse λ along the axis, as torque (angular) or as a force at the anchors. */
function applyAxial(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  impulse: number,
  isAngular: boolean,
): void {
  const r3 = row * 3;
  const x = impulse * j.axis[r3]!;
  const y = impulse * j.axis[r3 + 1]!;
  const z = impulse * j.axis[r3 + 2]!;
  if (isAngular) apply(j, row, bodies, 0, 0, 0, x, y, z);
  else apply(j, row, bodies, x, y, z, 0, 0, 0);
}

/** Spring, motor and speculative limits of a revolute (angular) or prismatic (linear) joint. */
function solveAxialRows(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  h: number,
  inverseH: number,
  isAngular: boolean,
): void {
  const flags = j.flags[row]!;
  const mass = j.axialMass[row]!;
  if (mass === 0 || (flags & (JOINT_SPRING | JOINT_MOTOR | JOINT_LIMIT)) === 0) return;
  const coordinate = j.coordinate[row]!;
  const r3 = row * 3;
  if ((flags & JOINT_SPRING) !== 0 && j.hertz[row]! > 0) {
    // Distance springs rest at `length`; hinge and slider springs at 0.
    const rest = j.type[row] === JOINT3_DISTANCE ? j.length[row]! : 0;
    const cdot = axialVelocity(j, row, bodies, isAngular);
    const impulse =
      -j.springSoftness[r3 + 1]! * mass * (cdot + j.springSoftness[r3]! * (coordinate - rest)) -
      j.springSoftness[r3 + 2]! * j.springImpulse[row]!;
    j.springImpulse[row] = j.springImpulse[row]! + impulse;
    applyAxial(j, row, bodies, impulse, isAngular);
  }
  if ((flags & JOINT_MOTOR) !== 0) {
    const cdot = axialVelocity(j, row, bodies, isAngular);
    const old = j.motorImpulse[row]!;
    const max = h * j.maxMotorForce[row]!;
    const next = clamp(old + mass * (j.motorSpeed[row]! - cdot), -max, max);
    j.motorImpulse[row] = next;
    applyAxial(j, row, bodies, next - old, isAngular);
  }
  if ((flags & JOINT_LIMIT) !== 0) {
    {
      const C = coordinate - j.lower[row]!;
      const bias = C > 0 ? C * inverseH : 0;
      const cdot = axialVelocity(j, row, bodies, isAngular);
      const old = j.lowerImpulse[row]!;
      const next = Math.max(0, old - mass * (cdot + bias));
      j.lowerImpulse[row] = next;
      applyAxial(j, row, bodies, next - old, isAngular);
    }
    {
      const C = j.upper[row]! - coordinate;
      const bias = C > 0 ? C * inverseH : 0;
      const cdot = -axialVelocity(j, row, bodies, isAngular);
      const old = j.upperImpulse[row]!;
      const next = Math.max(0, old - mass * (cdot + bias));
      j.upperImpulse[row] = next;
      applyAxial(j, row, bodies, -(next - old), isAngular);
    }
  }
}

function solveDistance(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  h: number,
  inverseH: number,
): void {
  const flags = j.flags[row]!;
  // Without spring or limits the length is rigid; a limit alone makes a rope.
  solveAxialRows(j, row, bodies, h, inverseH, false);
  if ((flags & (JOINT_SPRING | JOINT_LIMIT)) === 0) {
    const impulse = -j.axialMass[row]! * axialVelocity(j, row, bodies, false);
    j.impulse[row * 3] = j.impulse[row * 3]! + impulse;
    applyAxial(j, row, bodies, impulse, false);
  }
}

/**
 * Mouse joint (Box2D v3): a soft angular block without bias first damps
 * body B's rotation, so a body dragged by a corner does not keep tumbling,
 * then the soft point row pulls the anchor to the target with at most
 * `maxMotorForce`.
 */
function solveMouse(j: JointColumns3, row: number, bodies: SolverBodyColumns3, h: number): void {
  if (j.massScaleB[row] === 0) return;
  const r3 = row * 3;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  {
    const massScale = j.springSoftness[r3 + 1]!;
    const impulseScale = j.springSoftness[r3 + 2]!;
    symmetricProduct(j.angularInverse, row * 6, w[b * 3]!, w[b * 3 + 1]!, w[b * 3 + 2]!);
    const lx = -massScale * S[0]! - impulseScale * j.angularImpulse[r3]!;
    const ly = -massScale * S[1]! - impulseScale * j.angularImpulse[r3 + 1]!;
    const lz = -massScale * S[2]! - impulseScale * j.angularImpulse[r3 + 2]!;
    j.angularImpulse[r3] = j.angularImpulse[r3]! + lx;
    j.angularImpulse[r3 + 1] = j.angularImpulse[r3 + 1]! + ly;
    j.angularImpulse[r3 + 2] = j.angularImpulse[r3 + 2]! + lz;
    addInertiaProduct(bodies.inverseInertiaWorld, b, lx, ly, lz, w);
  }
  const rbx = j.rB[r3]!;
  const rby = j.rB[r3 + 1]!;
  const rbz = j.rB[r3 + 2]!;
  const biasRate = j.springSoftness[r3]!;
  const massScale = j.springSoftness[r3 + 1]!;
  const impulseScale = j.springSoftness[r3 + 2]!;
  const cx = v[b * 3]! + w[b * 3 + 1]! * rbz - w[b * 3 + 2]! * rby + biasRate * j.linearError[r3]!;
  const cy =
    v[b * 3 + 1]! + w[b * 3 + 2]! * rbx - w[b * 3]! * rbz + biasRate * j.linearError[r3 + 1]!;
  const cz =
    v[b * 3 + 2]! + w[b * 3]! * rby - w[b * 3 + 1]! * rbx + biasRate * j.linearError[r3 + 2]!;
  symmetricProduct(j.linearInverse, row * 6, cx, cy, cz);
  const oldX = j.impulse[r3]!;
  const oldY = j.impulse[r3 + 1]!;
  const oldZ = j.impulse[r3 + 2]!;
  let x = oldX - massScale * S[0]! - impulseScale * oldX;
  let y = oldY - massScale * S[1]! - impulseScale * oldY;
  let z = oldZ - massScale * S[2]! - impulseScale * oldZ;
  const max = h * j.maxMotorForce[row]!;
  const magnitude = Math.sqrt(x * x + y * y + z * z);
  if (magnitude > max) {
    const scale = max / magnitude;
    x *= scale;
    y *= scale;
    z *= scale;
  }
  j.impulse[r3] = x;
  j.impulse[r3 + 1] = y;
  j.impulse[r3 + 2] = z;
  applyMouse(j, row, bodies, x - oldX, y - oldY, z - oldZ);
}

function applyMouse(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  px: number,
  py: number,
  pz: number,
): void {
  if (j.massScaleB[row] === 0) return;
  const b = j.rowB[row]!;
  const r3 = row * 3;
  const mB = bodies.inverseMass[b]!;
  const v = bodies.linearVelocity;
  v[b * 3] = v[b * 3]! + mB * px;
  v[b * 3 + 1] = v[b * 3 + 1]! + mB * py;
  v[b * 3 + 2] = v[b * 3 + 2]! + mB * pz;
  const rx = j.rB[r3]!;
  const ry = j.rB[r3 + 1]!;
  const rz = j.rB[r3 + 2]!;
  addInertiaProduct(
    bodies.inverseInertiaWorld,
    b,
    ry * pz - rz * py,
    rz * px - rx * pz,
    rx * py - ry * px,
    bodies.angularVelocity,
  );
}

// ------------------------------------------------------------ position rows

/**
 * Position-sweep scratch: current arms and separation
 * [rAx, rAy, rAz, rBx, rBy, rBz, dx, dy, dz], frames FA, FB (8), a 3×3
 * block (6) and a vector (3). The position sweep is not re-entrant.
 */
const G = new Float64Array(9);
const F = new Float64Array(8);
const K = new Float64Array(6);
const E = new Float64Array(3);

function currentGeometry(j: JointColumns3, row: number, bodies: SolverBodyColumns3): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const r3 = row * 3;
  const { position, orientation } = bodies;
  rotateVector(orientation, a * 4, j.frameA[r3]!, j.frameA[r3 + 1]!, j.frameA[r3 + 2]!, G, 0);
  rotateVector(orientation, b * 4, j.frameB[r3]!, j.frameB[r3 + 1]!, j.frameB[r3 + 2]!, G, 3);
  for (let i = 0; i < 3; i++) {
    G[6 + i] = position[b * 3 + i]! + G[3 + i]! - position[a * 3 + i]! - G[i]!;
  }
}

/**
 * Moves the bodies by position impulse P at arms (rAx..) / (rBx..) plus
 * angular impulse L: Δx = ∓m·P, Δθ = ∓I⁻¹(r × P + L).
 */
function move(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  rax: number,
  ray: number,
  raz: number,
  rbx: number,
  rby: number,
  rbz: number,
  px: number,
  py: number,
  pz: number,
  lx: number,
  ly: number,
  lz: number,
): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const p = bodies.position;
  const I = bodies.inverseInertiaWorld;
  if (j.massScaleA[row]! > 0) {
    const mA = bodies.inverseMass[a]!;
    p[a * 3] = p[a * 3]! - mA * px;
    p[a * 3 + 1] = p[a * 3 + 1]! - mA * py;
    p[a * 3 + 2] = p[a * 3 + 2]! - mA * pz;
    rotateBody(
      bodies.orientation,
      I,
      a,
      -(ray * pz - raz * py + lx),
      -(raz * px - rax * pz + ly),
      -(rax * py - ray * px + lz),
    );
  }
  if (j.massScaleB[row]! > 0) {
    const mB = bodies.inverseMass[b]!;
    p[b * 3] = p[b * 3]! + mB * px;
    p[b * 3 + 1] = p[b * 3 + 1]! + mB * py;
    p[b * 3 + 2] = p[b * 3 + 2]! + mB * pz;
    rotateBody(
      bodies.orientation,
      I,
      b,
      rby * pz - rbz * py + lx,
      rbz * px - rbx * pz + ly,
      rbx * py - rby * px + lz,
    );
  }
}

/** Rotates `body` by the rotation vector θ = I⁻¹·u: q ← normalize(q + ½(θ, 0)·q). */
function rotateBody(
  orientation: Float64Array,
  I: Float64Array,
  body: number,
  ux: number,
  uy: number,
  uz: number,
): void {
  const k = body * 6;
  const hx = 0.5 * (I[k]! * ux + I[k + 3]! * uy + I[k + 4]! * uz);
  const hy = 0.5 * (I[k + 3]! * ux + I[k + 1]! * uy + I[k + 5]! * uz);
  const hz = 0.5 * (I[k + 4]! * ux + I[k + 5]! * uy + I[k + 2]! * uz);
  const o = body * 4;
  const qx = orientation[o]!;
  const qy = orientation[o + 1]!;
  const qz = orientation[o + 2]!;
  const qw = orientation[o + 3]!;
  const nx = qx + hx * qw + hy * qz - hz * qy;
  const ny = qy + hy * qw + hz * qx - hx * qz;
  const nz = qz + hz * qw + hx * qy - hy * qx;
  const nw = qw - hx * qx - hy * qy - hz * qz;
  const inverseLength = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
  orientation[o] = nx * inverseLength;
  orientation[o + 1] = ny * inverseLength;
  orientation[o + 2] = nz * inverseLength;
  orientation[o + 3] = nw * inverseLength;
}

/** Point block on the current geometry: P = −K⁻¹·d. Returns |d|. */
function correctPoint(j: JointColumns3, row: number, bodies: SolverBodyColumns3): number {
  currentGeometry(j, row, bodies);
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const m = bodies.inverseMass[a]! * sA + bodies.inverseMass[b]! * sB;
  K[0] = m;
  K[1] = m;
  K[2] = m;
  K[3] = 0;
  K[4] = 0;
  K[5] = 0;
  addPointAngularTerm(bodies.inverseInertiaWorld, a * 6, sA, G[0]!, G[1]!, G[2]!, K, 0);
  addPointAngularTerm(bodies.inverseInertiaWorld, b * 6, sB, G[3]!, G[4]!, G[5]!, K, 0);
  invertSymmetric3(K, 0);
  const dx = G[6]!;
  const dy = G[7]!;
  const dz = G[8]!;
  const px = -(K[0]! * dx + K[3]! * dy + K[4]! * dz);
  const py = -(K[3]! * dx + K[1]! * dy + K[5]! * dz);
  const pz = -(K[4]! * dx + K[5]! * dy + K[2]! * dz);
  move(j, row, bodies, G[0]!, G[1]!, G[2]!, G[3]!, G[4]!, G[5]!, px, py, pz, 0, 0, 0);
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
}

/** Writes the angular lock block (IA + IB)⁻¹ of the joint into K. */
function angularLockBlock(j: JointColumns3, row: number, bodies: SolverBodyColumns3): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const I = bodies.inverseInertiaWorld;
  for (let i = 0; i < 6; i++) K[i] = I[a * 6 + i]! * sA + I[b * 6 + i]! * sB;
  invertSymmetric3(K, 0);
}

/** Removes the relative rotation of the joint frames: L = −(IA + IB)⁻¹·e, |e| clamped. */
function correctAngularLock(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  settings: JointPositionSettings,
): number {
  jointFrames3(j, row, bodies.orientation, j.rowA[row]!, j.rowB[row]!, F);
  relativeRotationVector(F, E, 0);
  const ex = E[0]!;
  const ey = E[1]!;
  const ez = E[2]!;
  const error = Math.sqrt(ex * ex + ey * ey + ez * ez);
  if (error === 0) return 0;
  const scale = Math.min(1, settings.maxAngularCorrection / error);
  angularLockBlock(j, row, bodies);
  const lx = -scale * (K[0]! * ex + K[3]! * ey + K[4]! * ez);
  const ly = -scale * (K[3]! * ex + K[1]! * ey + K[5]! * ez);
  const lz = -scale * (K[4]! * ex + K[5]! * ey + K[2]! * ez);
  move(j, row, bodies, 0, 0, 0, 0, 0, 0, 0, 0, 0, lx, ly, lz);
  return error;
}

/** Aligns the hinge axes: e = a × b projected on the axis perpendiculars. */
function correctHinge(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  settings: JointPositionSettings,
): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  jointFrames3(j, row, bodies.orientation, a, b, F);
  rotateVector(F, 0, 1, 0, 0, G, 0);
  rotateVector(F, 4, 1, 0, 0, G, 3);
  // e = a × b: the rotation vector (perpendicular to a) taking a to b.
  let ex = G[1]! * G[5]! - G[2]! * G[4]!;
  let ey = G[2]! * G[3]! - G[0]! * G[5]!;
  let ez = G[0]! * G[4]! - G[1]! * G[3]!;
  const error = Math.sqrt(ex * ex + ey * ey + ez * ez);
  if (error === 0) return 0;
  if (error > settings.maxAngularCorrection) {
    const scale = settings.maxAngularCorrection / error;
    ex *= scale;
    ey *= scale;
    ez *= scale;
  }
  rotateVector(F, 0, 0, 1, 0, G, 0);
  rotateVector(F, 0, 0, 0, 1, G, 3);
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const I = bodies.inverseInertiaWorld;
  const form = (u: number, v: number) =>
    symmetricForm(I, a * 6, sA, G[u]!, G[u + 1]!, G[u + 2]!, G[v]!, G[v + 1]!, G[v + 2]!) +
    symmetricForm(I, b * 6, sB, G[u]!, G[u + 1]!, G[u + 2]!, G[v]!, G[v + 1]!, G[v + 2]!);
  const k11 = form(0, 0);
  const k12 = form(0, 3);
  const k22 = form(3, 3);
  const det = k11 * k22 - k12 * k12;
  if (det === 0) return error;
  const c1 = G[0]! * ex + G[1]! * ey + G[2]! * ez;
  const c2 = G[3]! * ex + G[4]! * ey + G[5]! * ez;
  const l1 = -(k22 * c1 - k12 * c2) / det;
  const l2 = -(k11 * c2 - k12 * c1) / det;
  move(
    j,
    row,
    bodies,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    l1 * G[0]! + l2 * G[3]!,
    l1 * G[1]! + l2 * G[4]!,
    l1 * G[2]! + l2 * G[5]!,
  );
  return error;
}

/** Pushes the hinge twist back inside [lower, upper] about the current axis. */
function correctTwistLimit(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  settings: JointPositionSettings,
): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  jointFrames3(j, row, bodies.orientation, a, b, F);
  const C = limitError(
    twistAngle(F),
    j.lower[row]!,
    j.upper[row]!,
    settings.angularSlop,
    settings.maxAngularCorrection,
  );
  if (C === 0) return 0;
  rotateVector(F, 0, 1, 0, 0, E, 0);
  const I = bodies.inverseInertiaWorld;
  const k =
    symmetricForm(I, a * 6, j.massScaleA[row]!, E[0]!, E[1]!, E[2]!, E[0]!, E[1]!, E[2]!) +
    symmetricForm(I, b * 6, j.massScaleB[row]!, E[0]!, E[1]!, E[2]!, E[0]!, E[1]!, E[2]!);
  if (k <= 0) return 0;
  const impulse = -C / k;
  move(
    j,
    row,
    bodies,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    impulse * E[0]!,
    impulse * E[1]!,
    impulse * E[2]!,
  );
  return Math.abs(C);
}

/** Removes the slider's perpendicular offset, then its limit violation. Returns the linear error. */
function correctPrismatic(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  settings: JointPositionSettings,
): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const I = bodies.inverseInertiaWorld;
  const m = bodies.inverseMass[a]! * sA + bodies.inverseMass[b]! * sB;
  currentGeometry(j, row, bodies);
  jointFrames3(j, row, bodies.orientation, a, b, F);
  // Arms: A's centre to B's anchor (rA + d), and rB.
  const rax = G[0]! + G[6]!;
  const ray = G[1]! + G[7]!;
  const raz = G[2]! + G[8]!;
  const rbx = G[3]!;
  const rby = G[4]!;
  const rbz = G[5]!;
  const dx = G[6]!;
  const dy = G[7]!;
  const dz = G[8]!;
  rotateVector(F, 0, 0, 1, 0, G, 0);
  rotateVector(F, 0, 0, 0, 1, G, 3);
  rotateVector(F, 0, 1, 0, 0, E, 0);
  const c1 = G[0]! * dx + G[1]! * dy + G[2]! * dz;
  const c2 = G[3]! * dx + G[4]! * dy + G[5]! * dz;
  // Effective mass of the two perpendicular rows.
  const crossA = (o: number, i: number) =>
    i === 0
      ? ray * G[o + 2]! - raz * G[o + 1]!
      : i === 1
        ? raz * G[o]! - rax * G[o + 2]!
        : rax * G[o + 1]! - ray * G[o]!;
  const crossB = (o: number, i: number) =>
    i === 0
      ? rby * G[o + 2]! - rbz * G[o + 1]!
      : i === 1
        ? rbz * G[o]! - rbx * G[o + 2]!
        : rbx * G[o + 1]! - rby * G[o]!;
  const form = (u: number, v: number) =>
    symmetricForm(
      I,
      a * 6,
      sA,
      crossA(u, 0),
      crossA(u, 1),
      crossA(u, 2),
      crossA(v, 0),
      crossA(v, 1),
      crossA(v, 2),
    ) +
    symmetricForm(
      I,
      b * 6,
      sB,
      crossB(u, 0),
      crossB(u, 1),
      crossB(u, 2),
      crossB(v, 0),
      crossB(v, 1),
      crossB(v, 2),
    );
  const k11 = m + form(0, 0);
  const k12 = form(0, 3);
  const k22 = m + form(3, 3);
  const det = k11 * k22 - k12 * k12;
  let error = Math.sqrt(c1 * c1 + c2 * c2);
  if (det !== 0) {
    const l1 = -(k22 * c1 - k12 * c2) / det;
    const l2 = -(k11 * c2 - k12 * c1) / det;
    move(
      j,
      row,
      bodies,
      rax,
      ray,
      raz,
      rbx,
      rby,
      rbz,
      l1 * G[0]! + l2 * G[3]!,
      l1 * G[1]! + l2 * G[4]!,
      l1 * G[2]! + l2 * G[5]!,
      0,
      0,
      0,
    );
  }
  if ((j.flags[row]! & JOINT_LIMIT) !== 0) {
    currentGeometry(j, row, bodies);
    const ax = E[0]!;
    const ay = E[1]!;
    const az = E[2]!;
    const C = limitError(
      G[6]! * ax + G[7]! * ay + G[8]! * az,
      j.lower[row]!,
      j.upper[row]!,
      settings.linearSlop,
      settings.maxLinearCorrection,
    );
    if (C !== 0) {
      const ux = G[0]! + G[6]!;
      const uy = G[1]! + G[7]!;
      const uz = G[2]! + G[8]!;
      const cax = uy * az - uz * ay;
      const cay = uz * ax - ux * az;
      const caz = ux * ay - uy * ax;
      const cbx = G[4]! * az - G[5]! * ay;
      const cby = G[5]! * ax - G[3]! * az;
      const cbz = G[3]! * ay - G[4]! * ax;
      const k =
        m +
        symmetricForm(I, a * 6, sA, cax, cay, caz, cax, cay, caz) +
        symmetricForm(I, b * 6, sB, cbx, cby, cbz, cbx, cby, cbz);
      if (k > 0) {
        const impulse = -C / k;
        move(
          j,
          row,
          bodies,
          ux,
          uy,
          uz,
          G[3]!,
          G[4]!,
          G[5]!,
          impulse * ax,
          impulse * ay,
          impulse * az,
          0,
          0,
          0,
        );
        error = Math.max(error, Math.abs(C));
      }
    }
  }
  return error;
}

function correctDistance(
  j: JointColumns3,
  row: number,
  bodies: SolverBodyColumns3,
  settings: JointPositionSettings,
  isRigid: boolean,
): number {
  currentGeometry(j, row, bodies);
  const dx = G[6]!;
  const dy = G[7]!;
  const dz = G[8]!;
  const length = Math.sqrt(dx * dx + dy * dy + dz * dz);
  if (length < 1e-12) return 0;
  const C = isRigid
    ? clamp(length - j.length[row]!, -settings.maxLinearCorrection, settings.maxLinearCorrection)
    : limitError(length, j.lower[row]!, j.upper[row]!, 0, settings.maxLinearCorrection);
  if (C === 0) return 0;
  const ux = dx / length;
  const uy = dy / length;
  const uz = dz / length;
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const I = bodies.inverseInertiaWorld;
  const cax = G[1]! * uz - G[2]! * uy;
  const cay = G[2]! * ux - G[0]! * uz;
  const caz = G[0]! * uy - G[1]! * ux;
  const cbx = G[4]! * uz - G[5]! * uy;
  const cby = G[5]! * ux - G[3]! * uz;
  const cbz = G[3]! * uy - G[4]! * ux;
  const k =
    bodies.inverseMass[a]! * sA +
    bodies.inverseMass[b]! * sB +
    symmetricForm(I, a * 6, sA, cax, cay, caz, cax, cay, caz) +
    symmetricForm(I, b * 6, sB, cbx, cby, cbz, cbx, cby, cbz);
  if (k <= 0) return 0;
  const impulse = -C / k;
  move(
    j,
    row,
    bodies,
    G[0]!,
    G[1]!,
    G[2]!,
    G[3]!,
    G[4]!,
    G[5]!,
    impulse * ux,
    impulse * uy,
    impulse * uz,
    0,
    0,
    0,
  );
  return Math.abs(C);
}

/**
 * Position error past a [lower, upper] limit, with `slop` tolerated and the
 * correction clamped to `max`; 0 inside the limits.
 */
function limitError(
  value: number,
  lower: number,
  upper: number,
  slop: number,
  max: number,
): number {
  if (value < lower) return clamp(value - lower + slop, -max, 0);
  if (value > upper) return clamp(value - upper - slop, 0, max);
  return 0;
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}
