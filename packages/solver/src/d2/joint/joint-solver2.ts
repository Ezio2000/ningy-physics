import { StrictMath } from "@ningy/physics-core";
import {
  JOINT2_DISTANCE,
  JOINT2_MOUSE,
  JOINT2_PRISMATIC,
  JOINT2_REVOLUTE,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  type JointColumns2,
  type JointStore2,
  type SolverBodyColumns2,
  relativeAngle2,
  wrapAngle,
  writeInverse2,
} from "@ningy/physics-constraints";

import type { JointPositionSettings } from "../../shared/joint-settings.js";

/**
 * 2D joint solving (Box2D v2.4 rows with v3 soft springs and speculative
 * limits). The world interleaves one joint sweep before each contact sweep,
 * so joints and contacts converge together.
 *
 * Velocity rows per type, in order:
 * - distance: spring and/or limits, motor; without spring and limits a rigid length;
 * - revolute: angular spring, motor, lower/upper limits, then the 2×2 point block;
 * - prismatic: axial spring, motor, limits, then the perpendicular/angle block;
 * - weld: angular row then the point block, each rigid or soft;
 * - mouse: soft rotation damping and soft point row on body B, the latter
 *   clamped to `maxMotorForce`.
 * Limits only add bias for the gap to the limit (speculative); penetration
 * past a limit and drift of rigid rows are removed by the nonlinear
 * Gauss–Seidel position sweep, which re-evaluates the geometry.
 */
export function warmStartJoints2(joints: JointStore2, bodies: SolverBodyColumns2): void {
  const j = joints.columns;
  for (let row = 0; row < joints.size; row++) {
    const type = j.type[row]!;
    const i0 = j.impulse[row * 3]!;
    const i1 = j.impulse[row * 3 + 1]!;
    const axial =
      j.springImpulse[row]! + j.motorImpulse[row]! + j.lowerImpulse[row]! - j.upperImpulse[row]!;
    if (type === JOINT2_DISTANCE) {
      const total = i0 + axial;
      applyPoint(j, row, bodies, total * j.axis[row * 2]!, total * j.axis[row * 2 + 1]!, 0);
    } else if (type === JOINT2_REVOLUTE) {
      applyPoint(j, row, bodies, i0, i1, axial);
    } else if (type === JOINT2_PRISMATIC) {
      applyPrismatic(j, row, bodies, i0, i1, axial);
    } else if (type === JOINT2_MOUSE) {
      applyMouse(j, row, bodies, i0, i1);
      const b = j.rowB[row]!;
      bodies.angularVelocity[b] =
        bodies.angularVelocity[b]! +
        bodies.inverseInertia[b]! * j.massScaleB[row]! * j.impulse[row * 3 + 2]!;
    } else {
      applyPoint(j, row, bodies, i0, i1, j.impulse[row * 3 + 2]!);
    }
  }
}

/** One velocity sweep over all joints. `h` is the (sub)step. */
export function solveJointVelocities2(
  joints: JointStore2,
  bodies: SolverBodyColumns2,
  h: number,
): void {
  const j = joints.columns;
  const inverseH = 1 / h;
  for (let row = 0; row < joints.size; row++) {
    switch (j.type[row]) {
      case JOINT2_DISTANCE:
        solveDistance(j, row, bodies, h, inverseH);
        break;
      case JOINT2_REVOLUTE:
        solveRevolute(j, row, bodies, h, inverseH);
        break;
      case JOINT2_PRISMATIC:
        solvePrismatic(j, row, bodies, h, inverseH);
        break;
      case JOINT2_MOUSE:
        solveMouse(j, row, bodies, h);
        break;
      default:
        solveWeld(j, row, bodies);
    }
  }
}

/**
 * One nonlinear Gauss–Seidel sweep: re-evaluates each joint's positional
 * and angular error from the current poses and removes it by position
 * impulses. Returns true when every error is within the slops.
 */
export function solveJointPositions2(
  joints: JointStore2,
  bodies: SolverBodyColumns2,
  settings: JointPositionSettings,
): boolean {
  const j = joints.columns;
  let linearError = 0;
  let angularError = 0;
  for (let row = 0; row < joints.size; row++) {
    const type = j.type[row]!;
    const flags = j.flags[row]!;
    if (type === JOINT2_MOUSE) continue;
    if (type === JOINT2_DISTANCE) {
      const isRigid = (flags & (JOINT_SPRING | JOINT_LIMIT)) === 0;
      if (!isRigid && (flags & JOINT_LIMIT) === 0) continue;
      linearError = Math.max(linearError, correctDistance(j, row, bodies, settings, isRigid));
    } else if (type === JOINT2_REVOLUTE) {
      if ((flags & JOINT_LIMIT) !== 0) {
        angularError = Math.max(angularError, correctAngleLimit(j, row, bodies, settings));
      }
      linearError = Math.max(linearError, correctPoint(j, row, bodies));
    } else if (type === JOINT2_PRISMATIC) {
      linearError = Math.max(linearError, correctPrismatic(j, row, bodies, settings));
      angularError = Math.max(angularError, ANGULAR_ERROR[0]!);
    } else {
      if (j.angularHertz[row] === 0) {
        angularError = Math.max(angularError, correctWeldAngle(j, row, bodies, settings));
      }
      if (j.hertz[row] === 0) linearError = Math.max(linearError, correctPoint(j, row, bodies));
    }
  }
  return linearError <= settings.linearSlop && angularError <= settings.angularSlop;
}

// ------------------------------------------------------------ velocity rows

function solveDistance(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  h: number,
  inverseH: number,
): void {
  const flags = j.flags[row]!;
  const mass = j.axialMass[row]!;
  const ux = j.axis[row * 2]!;
  const uy = j.axis[row * 2 + 1]!;
  const length = j.coordinate[row]!;
  const lower = j.lower[row]!;
  const upper = j.upper[row]!;
  // Without spring or limits the length is rigid; a limit alone makes a rope.
  const isRigid = (flags & (JOINT_SPRING | JOINT_LIMIT)) === 0;
  if (!isRigid) {
    if ((flags & JOINT_SPRING) !== 0 && j.hertz[row]! > 0) {
      const s = row * 3;
      const C = length - j.length[row]!;
      const cdot = axialVelocity(j, row, bodies, ux, uy);
      const impulse =
        -j.springSoftness[s + 1]! * mass * (cdot + j.springSoftness[s]! * C) -
        j.springSoftness[s + 2]! * j.springImpulse[row]!;
      j.springImpulse[row] = j.springImpulse[row]! + impulse;
      applyPoint(j, row, bodies, impulse * ux, impulse * uy, 0);
    }
    if ((flags & JOINT_LIMIT) !== 0) {
      {
        const C = length - lower;
        const bias = C > 0 ? C * inverseH : 0;
        const cdot = axialVelocity(j, row, bodies, ux, uy);
        const old = j.lowerImpulse[row]!;
        const next = Math.max(0, old - mass * (cdot + bias));
        j.lowerImpulse[row] = next;
        applyPoint(j, row, bodies, (next - old) * ux, (next - old) * uy, 0);
      }
      {
        const C = upper - length;
        const bias = C > 0 ? C * inverseH : 0;
        const cdot = -axialVelocity(j, row, bodies, ux, uy);
        const old = j.upperImpulse[row]!;
        const next = Math.max(0, old - mass * (cdot + bias));
        j.upperImpulse[row] = next;
        applyPoint(j, row, bodies, -(next - old) * ux, -(next - old) * uy, 0);
      }
    }
  }
  if ((flags & JOINT_MOTOR) !== 0) {
    const cdot = axialVelocity(j, row, bodies, ux, uy);
    const old = j.motorImpulse[row]!;
    const max = h * j.maxMotorForce[row]!;
    const next = clamp(old + mass * (j.motorSpeed[row]! - cdot), -max, max);
    j.motorImpulse[row] = next;
    applyPoint(j, row, bodies, (next - old) * ux, (next - old) * uy, 0);
  }
  if (isRigid) {
    const cdot = axialVelocity(j, row, bodies, ux, uy);
    const impulse = -mass * cdot;
    j.impulse[row * 3] = j.impulse[row * 3]! + impulse;
    applyPoint(j, row, bodies, impulse * ux, impulse * uy, 0);
  }
}

/**
 * Revolute rows with both bodies' velocities in locals, written back once
 * (the most common joint: chains, ragdolls, wheels). Same rows and order as
 * the helper-based joints; see the module comment on per-row locals in the
 * contact solver for the measured cost of shared scratch.
 */
function solveRevolute(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  h: number,
  inverseH: number,
): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const mA = bodies.inverseMass[a]! * sA;
  const mB = bodies.inverseMass[b]! * sB;
  const iA = bodies.inverseInertia[a]! * sA;
  const iB = bodies.inverseInertia[b]! * sB;
  const vax = v[a * 2]!;
  const vay = v[a * 2 + 1]!;
  let wa = w[a]!;
  const vbx = v[b * 2]!;
  const vby = v[b * 2 + 1]!;
  let wb = w[b]!;
  const flags = j.flags[row]!;
  const mass = j.axialMass[row]!;
  if (mass > 0 && (flags & (JOINT_SPRING | JOINT_MOTOR | JOINT_LIMIT)) !== 0) {
    const angle = j.coordinate[row]!;
    if ((flags & JOINT_SPRING) !== 0 && j.hertz[row]! > 0) {
      const s = row * 3;
      const impulse =
        -j.springSoftness[s + 1]! * mass * (wb - wa + j.springSoftness[s]! * angle) -
        j.springSoftness[s + 2]! * j.springImpulse[row]!;
      j.springImpulse[row] = j.springImpulse[row]! + impulse;
      wa -= iA * impulse;
      wb += iB * impulse;
    }
    if ((flags & JOINT_MOTOR) !== 0) {
      const old = j.motorImpulse[row]!;
      const max = h * j.maxMotorForce[row]!;
      const next = clamp(old - mass * (wb - wa - j.motorSpeed[row]!), -max, max);
      j.motorImpulse[row] = next;
      wa -= iA * (next - old);
      wb += iB * (next - old);
    }
    if ((flags & JOINT_LIMIT) !== 0) {
      // Speculative limits: only the gap to the limit is biased.
      const lowerGap = angle - j.lower[row]!;
      const lowerBias = lowerGap > 0 ? lowerGap * inverseH : 0;
      const oldLower = j.lowerImpulse[row]!;
      const nextLower = Math.max(0, oldLower - mass * (wb - wa + lowerBias));
      j.lowerImpulse[row] = nextLower;
      wa -= iA * (nextLower - oldLower);
      wb += iB * (nextLower - oldLower);
      const upperGap = j.upper[row]! - angle;
      const upperBias = upperGap > 0 ? upperGap * inverseH : 0;
      const oldUpper = j.upperImpulse[row]!;
      const nextUpper = Math.max(0, oldUpper - mass * (wa - wb + upperBias));
      j.upperImpulse[row] = nextUpper;
      wa += iA * (nextUpper - oldUpper);
      wb -= iB * (nextUpper - oldUpper);
    }
  }
  // Point constraint: λ = −K⁻¹·Ċ with Ċ = vB + ωB×rB − vA − ωA×rA.
  const rax = j.rA[row * 2]!;
  const ray = j.rA[row * 2 + 1]!;
  const rbx = j.rB[row * 2]!;
  const rby = j.rB[row * 2 + 1]!;
  const cx = vbx - wb * rby - vax + wa * ray;
  const cy = vby + wb * rbx - vay - wa * rax;
  const k = row * 3;
  const px = -(j.blockInverse[k]! * cx + j.blockInverse[k + 1]! * cy);
  const py = -(j.blockInverse[k + 1]! * cx + j.blockInverse[k + 2]! * cy);
  j.impulse[row * 3] = j.impulse[row * 3]! + px;
  j.impulse[row * 3 + 1] = j.impulse[row * 3 + 1]! + py;
  v[a * 2] = vax - mA * px;
  v[a * 2 + 1] = vay - mA * py;
  w[a] = wa - iA * (rax * py - ray * px);
  v[b * 2] = vbx + mB * px;
  v[b * 2 + 1] = vby + mB * py;
  w[b] = wb + iB * (rbx * py - rby * px);
}

function solvePrismatic(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  h: number,
  inverseH: number,
): void {
  const flags = j.flags[row]!;
  const mass = j.axialMass[row]!;
  const translation = j.coordinate[row]!;
  if ((flags & JOINT_SPRING) !== 0 && j.hertz[row]! > 0) {
    const s = row * 3;
    const cdot = prismaticAxialVelocity(j, row, bodies);
    const impulse =
      -j.springSoftness[s + 1]! * mass * (cdot + j.springSoftness[s]! * translation) -
      j.springSoftness[s + 2]! * j.springImpulse[row]!;
    j.springImpulse[row] = j.springImpulse[row]! + impulse;
    applyPrismatic(j, row, bodies, 0, 0, impulse);
  }
  if ((flags & JOINT_MOTOR) !== 0) {
    const cdot = prismaticAxialVelocity(j, row, bodies);
    const old = j.motorImpulse[row]!;
    const max = h * j.maxMotorForce[row]!;
    const next = clamp(old + mass * (j.motorSpeed[row]! - cdot), -max, max);
    j.motorImpulse[row] = next;
    applyPrismatic(j, row, bodies, 0, 0, next - old);
  }
  if ((flags & JOINT_LIMIT) !== 0) solveLimits(j, row, bodies, translation, mass, inverseH, false);
  // Perpendicular and angular rows as one 2×2 block.
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  const px = -j.axis[row * 2 + 1]!;
  const py = j.axis[row * 2]!;
  const s1 = j.cross[row * 4 + 2]!;
  const s2 = j.cross[row * 4 + 3]!;
  const c1 =
    px * (v[b * 2]! - v[a * 2]!) + py * (v[b * 2 + 1]! - v[a * 2 + 1]!) + s2 * w[b]! - s1 * w[a]!;
  const c2 = w[b]! - w[a]!;
  const k = row * 3;
  const d1 = -(j.blockInverse[k]! * c1 + j.blockInverse[k + 1]! * c2);
  const d2 = -(j.blockInverse[k + 1]! * c1 + j.blockInverse[k + 2]! * c2);
  j.impulse[row * 3] = j.impulse[row * 3]! + d1;
  j.impulse[row * 3 + 1] = j.impulse[row * 3 + 1]! + d2;
  applyPrismatic(j, row, bodies, d1, d2, 0);
}

function solveWeld(j: JointColumns2, row: number, bodies: SolverBodyColumns2): void {
  const s = row * 3;
  // Angular row: rigid (softness (0, 1, 0) → plain λ = −m·Ċ) or soft.
  const mass = j.axialMass[row]!;
  if (mass > 0) {
    const isSoft = j.angularHertz[row]! > 0;
    const biasRate = isSoft ? j.angularSoftness[s]! : 0;
    const massScale = isSoft ? j.angularSoftness[s + 1]! : 1;
    const impulseScale = isSoft ? j.angularSoftness[s + 2]! : 0;
    const cdot = angularVelocity(j, row, bodies);
    const impulse =
      -massScale * mass * (cdot + biasRate * j.coordinate[row]!) -
      impulseScale * j.impulse[row * 3 + 2]!;
    j.impulse[row * 3 + 2] = j.impulse[row * 3 + 2]! + impulse;
    applyPoint(j, row, bodies, 0, 0, impulse);
  }
  const isSoft = j.hertz[row]! > 0;
  const biasRate = isSoft ? j.springSoftness[s]! : 0;
  const massScale = isSoft ? j.springSoftness[s + 1]! : 1;
  const impulseScale = isSoft ? j.springSoftness[s + 2]! : 0;
  const cx = pointVelocityX(j, row, bodies) + biasRate * j.linearError[row * 2]!;
  const cy = pointVelocityY(j, row, bodies) + biasRate * j.linearError[row * 2 + 1]!;
  const k = row * 3;
  const px =
    -massScale * (j.blockInverse[k]! * cx + j.blockInverse[k + 1]! * cy) -
    impulseScale * j.impulse[row * 3]!;
  const py =
    -massScale * (j.blockInverse[k + 1]! * cx + j.blockInverse[k + 2]! * cy) -
    impulseScale * j.impulse[row * 3 + 1]!;
  j.impulse[row * 3] = j.impulse[row * 3]! + px;
  j.impulse[row * 3 + 1] = j.impulse[row * 3 + 1]! + py;
  applyPoint(j, row, bodies, px, py, 0);
}

/**
 * Mouse joint (Box2D v3): a soft angular row without bias first damps body
 * B's rotation, so a body dragged by a corner does not keep tumbling, then
 * the soft point row pulls the anchor to the target with at most
 * `maxMotorForce`.
 */
function solveMouse(j: JointColumns2, row: number, bodies: SolverBodyColumns2, h: number): void {
  const b = j.rowB[row]!;
  if (j.massScaleB[row] === 0) return;
  const s = row * 3;
  {
    const damping =
      -j.axialMass[row]! * j.springSoftness[s + 1]! * bodies.angularVelocity[b]! -
      j.springSoftness[s + 2]! * j.impulse[row * 3 + 2]!;
    j.impulse[row * 3 + 2] = j.impulse[row * 3 + 2]! + damping;
    bodies.angularVelocity[b] = bodies.angularVelocity[b]! + bodies.inverseInertia[b]! * damping;
  }
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity[b]!;
  const rbx = j.rB[row * 2]!;
  const rby = j.rB[row * 2 + 1]!;
  const biasRate = j.springSoftness[s]!;
  const cx = v[b * 2]! - w * rby + biasRate * j.linearError[row * 2]!;
  const cy = v[b * 2 + 1]! + w * rbx + biasRate * j.linearError[row * 2 + 1]!;
  const k = row * 3;
  const massScale = j.springSoftness[s + 1]!;
  const impulseScale = j.springSoftness[s + 2]!;
  const oldX = j.impulse[row * 3]!;
  const oldY = j.impulse[row * 3 + 1]!;
  let nextX =
    oldX -
    massScale * (j.blockInverse[k]! * cx + j.blockInverse[k + 1]! * cy) -
    impulseScale * oldX;
  let nextY =
    oldY -
    massScale * (j.blockInverse[k + 1]! * cx + j.blockInverse[k + 2]! * cy) -
    impulseScale * oldY;
  const max = h * j.maxMotorForce[row]!;
  const magnitude = Math.sqrt(nextX * nextX + nextY * nextY);
  if (magnitude > max) {
    nextX *= max / magnitude;
    nextY *= max / magnitude;
  }
  j.impulse[row * 3] = nextX;
  j.impulse[row * 3 + 1] = nextY;
  applyMouse(j, row, bodies, nextX - oldX, nextY - oldY);
}

/**
 * Lower and upper limit rows of a revolute (angular) or prismatic (axial)
 * joint. Only the gap to a limit is biased (speculative), so a limit stops
 * the approach exactly at the limit without bounce.
 */
function solveLimits(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  coordinate: number,
  mass: number,
  inverseH: number,
  isAngular: boolean,
): void {
  {
    const C = coordinate - j.lower[row]!;
    const bias = C > 0 ? C * inverseH : 0;
    const cdot = isAngular
      ? angularVelocity(j, row, bodies)
      : prismaticAxialVelocity(j, row, bodies);
    const old = j.lowerImpulse[row]!;
    const next = Math.max(0, old - mass * (cdot + bias));
    j.lowerImpulse[row] = next;
    if (isAngular) applyPoint(j, row, bodies, 0, 0, next - old);
    else applyPrismatic(j, row, bodies, 0, 0, next - old);
  }
  {
    const C = j.upper[row]! - coordinate;
    const bias = C > 0 ? C * inverseH : 0;
    const cdot = -(isAngular
      ? angularVelocity(j, row, bodies)
      : prismaticAxialVelocity(j, row, bodies));
    const old = j.upperImpulse[row]!;
    const next = Math.max(0, old - mass * (cdot + bias));
    j.upperImpulse[row] = next;
    if (isAngular) applyPoint(j, row, bodies, 0, 0, -(next - old));
    else applyPrismatic(j, row, bodies, 0, 0, -(next - old));
  }
}

// --------------------------------------------------------- velocity helpers

function pointVelocityX(j: JointColumns2, row: number, bodies: SolverBodyColumns2): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  return v[b * 2]! - w[b]! * j.rB[row * 2 + 1]! - v[a * 2]! + w[a]! * j.rA[row * 2 + 1]!;
}

function pointVelocityY(j: JointColumns2, row: number, bodies: SolverBodyColumns2): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  return v[b * 2 + 1]! + w[b]! * j.rB[row * 2]! - v[a * 2 + 1]! - w[a]! * j.rA[row * 2]!;
}

function axialVelocity(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  ux: number,
  uy: number,
): number {
  return pointVelocityX(j, row, bodies) * ux + pointVelocityY(j, row, bodies) * uy;
}

function angularVelocity(j: JointColumns2, row: number, bodies: SolverBodyColumns2): number {
  return bodies.angularVelocity[j.rowB[row]!]! - bodies.angularVelocity[j.rowA[row]!]!;
}

function prismaticAxialVelocity(j: JointColumns2, row: number, bodies: SolverBodyColumns2): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  return (
    j.axis[row * 2]! * (v[b * 2]! - v[a * 2]!) +
    j.axis[row * 2 + 1]! * (v[b * 2 + 1]! - v[a * 2 + 1]!) +
    j.cross[row * 4 + 1]! * w[b]! -
    j.cross[row * 4]! * w[a]!
  );
}

/** Applies point impulse P at the anchors (−P to A, +P to B) plus angular impulse L to both. */
function applyPoint(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  px: number,
  py: number,
  angular: number,
): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const mA = bodies.inverseMass[a]! * sA;
  const mB = bodies.inverseMass[b]! * sB;
  const iA = bodies.inverseInertia[a]! * sA;
  const iB = bodies.inverseInertia[b]! * sB;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  v[a * 2] = v[a * 2]! - mA * px;
  v[a * 2 + 1] = v[a * 2 + 1]! - mA * py;
  w[a] = w[a]! - iA * (j.rA[row * 2]! * py - j.rA[row * 2 + 1]! * px + angular);
  v[b * 2] = v[b * 2]! + mB * px;
  v[b * 2 + 1] = v[b * 2 + 1]! + mB * py;
  w[b] = w[b]! + iB * (j.rB[row * 2]! * py - j.rB[row * 2 + 1]! * px + angular);
}

/** Prismatic impulse: perpendicular λ₁, angular λ₂ and axial λₐ. */
function applyPrismatic(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  perpendicular: number,
  angular: number,
  axial: number,
): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const mA = bodies.inverseMass[a]! * sA;
  const mB = bodies.inverseMass[b]! * sB;
  const iA = bodies.inverseInertia[a]! * sA;
  const iB = bodies.inverseInertia[b]! * sB;
  const ax = j.axis[row * 2]!;
  const ay = j.axis[row * 2 + 1]!;
  const px = perpendicular * -ay + axial * ax;
  const py = perpendicular * ax + axial * ay;
  const la = perpendicular * j.cross[row * 4 + 2]! + angular + axial * j.cross[row * 4]!;
  const lb = perpendicular * j.cross[row * 4 + 3]! + angular + axial * j.cross[row * 4 + 1]!;
  const v = bodies.linearVelocity;
  const w = bodies.angularVelocity;
  v[a * 2] = v[a * 2]! - mA * px;
  v[a * 2 + 1] = v[a * 2 + 1]! - mA * py;
  w[a] = w[a]! - iA * la;
  v[b * 2] = v[b * 2]! + mB * px;
  v[b * 2 + 1] = v[b * 2 + 1]! + mB * py;
  w[b] = w[b]! + iB * lb;
}

function applyMouse(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  px: number,
  py: number,
): void {
  const b = j.rowB[row]!;
  const sB = j.massScaleB[row]!;
  const mB = bodies.inverseMass[b]! * sB;
  const iB = bodies.inverseInertia[b]! * sB;
  bodies.linearVelocity[b * 2] = bodies.linearVelocity[b * 2]! + mB * px;
  bodies.linearVelocity[b * 2 + 1] = bodies.linearVelocity[b * 2 + 1]! + mB * py;
  bodies.angularVelocity[b] =
    bodies.angularVelocity[b]! + iB * (j.rB[row * 2]! * py - j.rB[row * 2 + 1]! * px);
}

// ------------------------------------------------------------ position rows

// Position-sweep scratch (anchor offsets and separation from the current
// poses: [rAx, rAy, rBx, rBy, dx, dy]). The position sweep is not re-entrant.
const GEOMETRY = new Float64Array(6);

function currentGeometry(j: JointColumns2, row: number, bodies: SolverBodyColumns2): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const { position, rotation } = bodies;
  const fax = j.frameA[row * 2]!;
  const fay = j.frameA[row * 2 + 1]!;
  const fbx = j.frameB[row * 2]!;
  const fby = j.frameB[row * 2 + 1]!;
  const rax = rotation[a * 2]! * fax - rotation[a * 2 + 1]! * fay;
  const ray = rotation[a * 2 + 1]! * fax + rotation[a * 2]! * fay;
  const rbx = rotation[b * 2]! * fbx - rotation[b * 2 + 1]! * fby;
  const rby = rotation[b * 2 + 1]! * fbx + rotation[b * 2]! * fby;
  GEOMETRY[0] = rax;
  GEOMETRY[1] = ray;
  GEOMETRY[2] = rbx;
  GEOMETRY[3] = rby;
  GEOMETRY[4] = position[b * 2]! + rbx - position[a * 2]! - rax;
  GEOMETRY[5] = position[b * 2 + 1]! + rby - position[a * 2 + 1]! - ray;
}

/** Applies position impulse P at the anchors and angular impulse L; rotations change by I⁻¹(r×P + L). */
function movePoint(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  px: number,
  py: number,
  angular: number,
): void {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const mA = bodies.inverseMass[a]! * sA;
  const mB = bodies.inverseMass[b]! * sB;
  const iA = bodies.inverseInertia[a]! * sA;
  const iB = bodies.inverseInertia[b]! * sB;
  const p = bodies.position;
  p[a * 2] = p[a * 2]! - mA * px;
  p[a * 2 + 1] = p[a * 2 + 1]! - mA * py;
  p[b * 2] = p[b * 2]! + mB * px;
  p[b * 2 + 1] = p[b * 2 + 1]! + mB * py;
  rotate(bodies.rotation, a, -iA * (GEOMETRY[0]! * py - GEOMETRY[1]! * px + angular));
  rotate(bodies.rotation, b, iB * (GEOMETRY[2]! * py - GEOMETRY[3]! * px + angular));
}

function correctPoint(j: JointColumns2, row: number, bodies: SolverBodyColumns2): number {
  currentGeometry(j, row, bodies);
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const mA = bodies.inverseMass[a]! * sA;
  const mB = bodies.inverseMass[b]! * sB;
  const iA = bodies.inverseInertia[a]! * sA;
  const iB = bodies.inverseInertia[b]! * sB;
  const rax = GEOMETRY[0]!;
  const ray = GEOMETRY[1]!;
  const rbx = GEOMETRY[2]!;
  const rby = GEOMETRY[3]!;
  const cx = GEOMETRY[4]!;
  const cy = GEOMETRY[5]!;
  const error = Math.sqrt(cx * cx + cy * cy);
  const k11 = mA + mB + iA * ray * ray + iB * rby * rby;
  const k12 = -iA * rax * ray - iB * rbx * rby;
  const k22 = mA + mB + iA * rax * rax + iB * rbx * rbx;
  writeInverse2(INVERSE, 0, k11, k12, k22);
  const px = -(INVERSE[0]! * cx + INVERSE[1]! * cy);
  const py = -(INVERSE[1]! * cx + INVERSE[2]! * cy);
  movePoint(j, row, bodies, px, py, 0);
  return error;
}

function correctAngleLimit(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  settings: JointPositionSettings,
): number {
  const mass = j.axialMass[row]!;
  if (mass === 0) return 0;
  const angle = wrapAngle(
    relativeAngle2(bodies.rotation, j.rowA[row]!, j.rowB[row]!) - j.referenceAngle[row]!,
  );
  const C = limitError(
    angle,
    j.lower[row]!,
    j.upper[row]!,
    settings.angularSlop,
    settings.maxAngularCorrection,
  );
  if (C === 0) return 0;
  currentGeometry(j, row, bodies);
  movePoint(j, row, bodies, 0, 0, -mass * C);
  return Math.abs(C);
}

function correctWeldAngle(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  settings: JointPositionSettings,
): number {
  const mass = j.axialMass[row]!;
  if (mass === 0) return 0;
  const angle = wrapAngle(
    relativeAngle2(bodies.rotation, j.rowA[row]!, j.rowB[row]!) - j.referenceAngle[row]!,
  );
  const C = clamp(angle, -settings.maxAngularCorrection, settings.maxAngularCorrection);
  currentGeometry(j, row, bodies);
  movePoint(j, row, bodies, 0, 0, -mass * C);
  return Math.abs(angle);
}

function correctDistance(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  settings: JointPositionSettings,
  isRigid: boolean,
): number {
  currentGeometry(j, row, bodies);
  const dx = GEOMETRY[4]!;
  const dy = GEOMETRY[5]!;
  const length = Math.sqrt(dx * dx + dy * dy);
  if (length < 1e-12) return 0;
  const C = isRigid
    ? clamp(length - j.length[row]!, -settings.maxLinearCorrection, settings.maxLinearCorrection)
    : limitError(length, j.lower[row]!, j.upper[row]!, 0, settings.maxLinearCorrection);
  if (C === 0) return 0;
  const ux = dx / length;
  const uy = dy / length;
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const crA = GEOMETRY[0]! * uy - GEOMETRY[1]! * ux;
  const crB = GEOMETRY[2]! * uy - GEOMETRY[3]! * ux;
  const k =
    (bodies.inverseMass[a]! + bodies.inverseInertia[a]! * crA * crA) * sA +
    (bodies.inverseMass[b]! + bodies.inverseInertia[b]! * crB * crB) * sB;
  if (k <= 0) return 0;
  const impulse = -C / k;
  movePoint(j, row, bodies, impulse * ux, impulse * uy, 0);
  return Math.abs(C);
}

/** Angular error of the last prismatic correction, read by the sweep. */
const ANGULAR_ERROR = new Float64Array(1);

function correctPrismatic(
  j: JointColumns2,
  row: number,
  bodies: SolverBodyColumns2,
  settings: JointPositionSettings,
): number {
  const a = j.rowA[row]!;
  const b = j.rowB[row]!;
  const sA = j.massScaleA[row]!;
  const sB = j.massScaleB[row]!;
  const mA = bodies.inverseMass[a]! * sA;
  const mB = bodies.inverseMass[b]! * sB;
  const iA = bodies.inverseInertia[a]! * sA;
  const iB = bodies.inverseInertia[b]! * sB;
  currentGeometry(j, row, bodies);
  const rotation = bodies.rotation;
  const lx = j.localAxisA[row * 2]!;
  const ly = j.localAxisA[row * 2 + 1]!;
  const ax = rotation[a * 2]! * lx - rotation[a * 2 + 1]! * ly;
  const ay = rotation[a * 2 + 1]! * lx + rotation[a * 2]! * ly;
  const dx = GEOMETRY[4]!;
  const dy = GEOMETRY[5]!;
  const pax = dx + GEOMETRY[0]!;
  const pay = dy + GEOMETRY[1]!;
  const rbx = GEOMETRY[2]!;
  const rby = GEOMETRY[3]!;
  const s1 = pax * ax + pay * ay; // (d + rA) × perp with perp = (−ay, ax)
  const s2 = rbx * ax + rby * ay;
  const c1 = -ay * dx + ax * dy;
  const c2 = wrapAngle(relativeAngle2(rotation, a, b) - j.referenceAngle[row]!);
  ANGULAR_ERROR[0] = Math.abs(c2);
  const k11 = mA + mB + iA * s1 * s1 + iB * s2 * s2;
  const k12 = iA * s1 + iB * s2;
  const angularSum = iA + iB;
  writeInverse2(INVERSE, 0, k11, k12, angularSum > 0 ? angularSum : 1);
  const d1 = -(INVERSE[0]! * c1 + INVERSE[1]! * c2);
  const d2 = -(INVERSE[1]! * c1 + INVERSE[2]! * c2);
  movePrismatic(bodies, a, b, mA, mB, iA, iB, -ay * d1, ax * d1, d1 * s1 + d2, d1 * s2 + d2);
  let error = Math.abs(c1);
  if ((j.flags[row]! & JOINT_LIMIT) !== 0) {
    currentGeometry(j, row, bodies);
    const translation = GEOMETRY[4]! * ax + GEOMETRY[5]! * ay;
    const C = limitError(
      translation,
      j.lower[row]!,
      j.upper[row]!,
      settings.linearSlop,
      settings.maxLinearCorrection,
    );
    if (C !== 0) {
      const a1 = (GEOMETRY[4]! + GEOMETRY[0]!) * ay - (GEOMETRY[5]! + GEOMETRY[1]!) * ax;
      const a2 = GEOMETRY[2]! * ay - GEOMETRY[3]! * ax;
      const k = mA + mB + iA * a1 * a1 + iB * a2 * a2;
      if (k > 0) {
        const impulse = -C / k;
        movePrismatic(
          bodies,
          a,
          b,
          mA,
          mB,
          iA,
          iB,
          impulse * ax,
          impulse * ay,
          impulse * a1,
          impulse * a2,
        );
        error = Math.max(error, Math.abs(C));
      }
    }
  }
  return error;
}

function movePrismatic(
  bodies: SolverBodyColumns2,
  a: number,
  b: number,
  mA: number,
  mB: number,
  iA: number,
  iB: number,
  px: number,
  py: number,
  la: number,
  lb: number,
): void {
  const p = bodies.position;
  p[a * 2] = p[a * 2]! - mA * px;
  p[a * 2 + 1] = p[a * 2 + 1]! - mA * py;
  p[b * 2] = p[b * 2]! + mB * px;
  p[b * 2 + 1] = p[b * 2 + 1]! + mB * py;
  rotate(bodies.rotation, a, -iA * la);
  rotate(bodies.rotation, b, iB * lb);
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

/** Rotates body `body` by θ exactly. */
function rotate(rotation: Float64Array, body: number, theta: number): void {
  if (theta === 0) return;
  const c = rotation[body * 2]!;
  const s = rotation[body * 2 + 1]!;
  const ct = StrictMath.cos(theta);
  const st = StrictMath.sin(theta);
  rotation[body * 2] = c * ct - s * st;
  rotation[body * 2 + 1] = s * ct + c * st;
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

const INVERSE = new Float64Array(3);
