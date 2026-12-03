import { StrictMath } from "@ningy/physics-core";
import {
  JOINT3_DISTANCE,
  JOINT3_FIXED,
  JOINT3_PRISMATIC,
  JOINT3_REVOLUTE,
  JOINT3_SPHERICAL,
  JOINT_LIMIT,
  JOINT_SPRING,
  jointFrames3,
  relativeRotationVector,
  rotateVector,
  twistAngle,
} from "@ningy/physics-constraints";
import { BODY_DYNAMIC } from "@ningy/physics-dynamics";
import { Vector3 } from "@ningy/physics-math";
import { type PhysicsWorld3D, worldSchema } from "@ningy/physics-world";

/** Largest joint errors of a world: anchor drift (m) and orientation drift (rad). */
export interface JointErrors {
  linear: number;
  angular: number;
}

const Q = new Float64Array(4);
const V = new Float64Array(3);
const FRAMES = new Float64Array(8);
const ANCHORS = new Float64Array(6);

/**
 * Angular velocity times inertia in body space: L_local = I·ω_local with I
 * the inverse of the packed local inverse inertia. Locked axes have zero
 * rows and columns; they get an identity row and column for the inversion
 * and contribute no momentum.
 */
function localAngularMomentum(
  inverseInertia: Float64Array,
  k: number,
  wx: number,
  wy: number,
  wz: number,
  out: Float64Array,
): void {
  const s = inverseInertia;
  const lockX = s[k]! <= 0;
  const lockY = s[k + 1]! <= 0;
  const lockZ = s[k + 2]! <= 0;
  const xx = lockX ? 1 : s[k]!;
  const yy = lockY ? 1 : s[k + 1]!;
  const zz = lockZ ? 1 : s[k + 2]!;
  const xy = lockX || lockY ? 0 : s[k + 3]!;
  const xz = lockX || lockZ ? 0 : s[k + 4]!;
  const yz = lockY || lockZ ? 0 : s[k + 5]!;
  // Inverse of the symmetric matrix by cofactors.
  const cxx = yy * zz - yz * yz;
  const cxy = xz * yz - xy * zz;
  const cxz = xy * yz - xz * yy;
  const inverseDet = 1 / (xx * cxx + xy * cxy + xz * cxz);
  const cyy = xx * zz - xz * xz;
  const cyz = xy * xz - xx * yz;
  const czz = xx * yy - xy * xy;
  out[0] = lockX ? 0 : (cxx * wx + cxy * wy + cxz * wz) * inverseDet;
  out[1] = lockY ? 0 : (cxy * wx + cyy * wy + cyz * wz) * inverseDet;
  out[2] = lockZ ? 0 : (cxz * wx + cyz * wy + czz * wz) * inverseDet;
}

/** Angular momentum of body `row` about its centre of mass, world frame, into V. */
function bodyAngularMomentum(world: PhysicsWorld3D, row: number): void {
  const b = world.bodies.columns;
  const o = row * 4;
  Q[0] = -b.orientation[o]!;
  Q[1] = -b.orientation[o + 1]!;
  Q[2] = -b.orientation[o + 2]!;
  Q[3] = b.orientation[o + 3]!;
  rotateVector(
    Q,
    0,
    b.angularVelocity[row * 3]!,
    b.angularVelocity[row * 3 + 1]!,
    b.angularVelocity[row * 3 + 2]!,
    V,
    0,
  );
  localAngularMomentum(b.inverseInertiaLocal, row * 6, V[0]!, V[1]!, V[2]!, V);
  rotateVector(b.orientation, o, V[0]!, V[1]!, V[2]!, V, 0);
}

/** Kinetic energy Σ ½mv² + ½ω·Iω of the dynamic bodies (J). */
export function kineticEnergy3(world: PhysicsWorld3D): number {
  const b = world.bodies.columns;
  let energy = 0;
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    const vx = b.linearVelocity[row * 3]!;
    const vy = b.linearVelocity[row * 3 + 1]!;
    const vz = b.linearVelocity[row * 3 + 2]!;
    energy += 0.5 * b.mass[row]! * (vx * vx + vy * vy + vz * vz);
    bodyAngularMomentum(world, row);
    energy +=
      0.5 *
      (V[0]! * b.angularVelocity[row * 3]! +
        V[1]! * b.angularVelocity[row * 3 + 1]! +
        V[2]! * b.angularVelocity[row * 3 + 2]!);
  }
  return energy;
}

/** Gravitational potential energy −Σ m·γ·g·x of the dynamic bodies (γ = gravity factor). */
export function potentialEnergy3(world: PhysicsWorld3D): number {
  const g = world.configuration.resolve(worldSchema).gravity;
  const b = world.bodies.columns;
  let energy = 0;
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    const mg = b.mass[row]! * b.gravityFactor[row]!;
    energy -=
      mg *
      (g[0]! * b.position[row * 3]! +
        g[1]! * b.position[row * 3 + 1]! +
        g[2]! * b.position[row * 3 + 2]!);
  }
  return energy;
}

/** Total linear momentum Σ m·v of the dynamic bodies. */
export function linearMomentum3(world: PhysicsWorld3D, out = new Vector3()): Vector3 {
  const b = world.bodies.columns;
  out.set(0, 0, 0);
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    const m = b.mass[row]!;
    out.x += m * b.linearVelocity[row * 3]!;
    out.y += m * b.linearVelocity[row * 3 + 1]!;
    out.z += m * b.linearVelocity[row * 3 + 2]!;
  }
  return out;
}

/** Total angular momentum about the world origin: Σ (x × m·v + I·ω). */
export function angularMomentum3(world: PhysicsWorld3D, out = new Vector3()): Vector3 {
  const b = world.bodies.columns;
  out.set(0, 0, 0);
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    const m = b.mass[row]!;
    const x = b.position[row * 3]!;
    const y = b.position[row * 3 + 1]!;
    const z = b.position[row * 3 + 2]!;
    const px = m * b.linearVelocity[row * 3]!;
    const py = m * b.linearVelocity[row * 3 + 1]!;
    const pz = m * b.linearVelocity[row * 3 + 2]!;
    bodyAngularMomentum(world, row);
    out.x += y * pz - z * py + V[0]!;
    out.y += z * px - x * pz + V[1]!;
    out.z += x * py - y * px + V[2]!;
  }
  return out;
}

/** World anchors of joint `row` into ANCHORS[0..2] (A) and ANCHORS[3..5] (B). */
function jointAnchors(world: PhysicsWorld3D, row: number, a: number, b: number): void {
  const j = world.joints.columns;
  const c = world.bodies.columns;
  for (const [body, local, o] of [
    [a, j.localAnchorA, 0],
    [b, j.localAnchorB, 3],
  ] as const) {
    // Anchor relative to the centre of mass, rotated, plus the centre.
    rotateVector(
      c.orientation,
      body * 4,
      local[row * 3]! - c.localCenter[body * 3]!,
      local[row * 3 + 1]! - c.localCenter[body * 3 + 1]!,
      local[row * 3 + 2]! - c.localCenter[body * 3 + 2]!,
      ANCHORS,
      o,
    );
    for (let i = 0; i < 3; i++) ANCHORS[o + i] = ANCHORS[o + i]! + c.position[body * 3 + i]!;
  }
}

/**
 * Largest constraint violation over all joints: anchor separation of
 * point joints, perpendicular offset of sliders, length error of rigid
 * distance joints and limit overshoot (linear); hinge misalignment, lock
 * rotation and angle-limit overshoot (angular). Soft rows and mouse joints
 * are skipped.
 */
export function jointErrors3(
  world: PhysicsWorld3D,
  out: JointErrors = { linear: 0, angular: 0 },
): JointErrors {
  out.linear = 0;
  out.angular = 0;
  const j = world.joints.columns;
  const orientation = world.bodies.columns.orientation;
  for (let row = 0; row < world.joints.size; row++) {
    const a = world.bodies.rowOf(j.bodyA[row]! as never);
    const b = world.bodies.rowOf(j.bodyB[row]! as never);
    if (a < 0 || b < 0) continue;
    const type = j.type[row]!;
    const flags = j.flags[row]!;
    jointAnchors(world, row, a, b);
    const dx = ANCHORS[3]! - ANCHORS[0]!;
    const dy = ANCHORS[4]! - ANCHORS[1]!;
    const dz = ANCHORS[5]! - ANCHORS[2]!;
    jointFrames3(j, row, orientation, a, b, FRAMES);
    if (type === JOINT3_SPHERICAL || type === JOINT3_REVOLUTE) {
      out.linear = Math.max(out.linear, StrictMath.hypot(dx, dy, dz));
    }
    if (type === JOINT3_FIXED) {
      if (j.hertz[row] === 0) out.linear = Math.max(out.linear, StrictMath.hypot(dx, dy, dz));
      if (j.angularHertz[row] === 0) {
        relativeRotationVector(FRAMES, V, 0);
        out.angular = Math.max(out.angular, StrictMath.hypot(V[0]!, V[1]!, V[2]!));
      }
    }
    if (type === JOINT3_REVOLUTE) {
      // Angle between the hinge axes.
      rotateVector(FRAMES, 0, 1, 0, 0, V, 0);
      const ax = V[0]!;
      const ay = V[1]!;
      const az = V[2]!;
      rotateVector(FRAMES, 4, 1, 0, 0, V, 0);
      const dot = ax * V[0]! + ay * V[1]! + az * V[2]!;
      out.angular = Math.max(out.angular, StrictMath.acos(Math.min(1, Math.max(-1, dot))));
      if ((flags & JOINT_LIMIT) !== 0) {
        const angle = twistAngle(FRAMES);
        out.angular = Math.max(out.angular, j.lower[row]! - angle, angle - j.upper[row]!);
      }
    }
    if (type === JOINT3_PRISMATIC) {
      relativeRotationVector(FRAMES, V, 0);
      out.angular = Math.max(out.angular, StrictMath.hypot(V[0]!, V[1]!, V[2]!));
      rotateVector(FRAMES, 0, 1, 0, 0, V, 0);
      const along = dx * V[0]! + dy * V[1]! + dz * V[2]!;
      out.linear = Math.max(
        out.linear,
        Math.sqrt(Math.max(0, dx * dx + dy * dy + dz * dz - along * along)),
      );
      if ((flags & JOINT_LIMIT) !== 0) {
        out.linear = Math.max(out.linear, j.lower[row]! - along, along - j.upper[row]!);
      }
    }
    if (type === JOINT3_DISTANCE) {
      const length = StrictMath.hypot(dx, dy, dz);
      if ((flags & (JOINT_SPRING | JOINT_LIMIT)) === 0) {
        out.linear = Math.max(out.linear, Math.abs(length - j.length[row]!));
      } else if ((flags & JOINT_LIMIT) !== 0) {
        out.linear = Math.max(out.linear, j.lower[row]! - length, length - j.upper[row]!);
      }
    }
  }
  return out;
}
