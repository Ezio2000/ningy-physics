import { StrictMath } from "@ningy/physics-core";
import {
  JOINT2_DISTANCE,
  JOINT2_PRISMATIC,
  JOINT2_REVOLUTE,
  JOINT2_WELD,
  JOINT_LIMIT,
  JOINT_SPRING,
  relativeAngle2,
  wrapAngle,
} from "@ningy/physics-constraints";
import { BODY_DYNAMIC } from "@ningy/physics-dynamics";
import { Vector2 } from "@ningy/physics-math";
import { type PhysicsWorld2D, worldSchema } from "@ningy/physics-world";
import type { JointErrors } from "./metrics3.js";

/** Kinetic energy Σ ½mv² + ½Iω² of the dynamic bodies (J per metre of depth). */
export function kineticEnergy2(world: PhysicsWorld2D): number {
  const b = world.bodies.columns;
  let energy = 0;
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    const vx = b.linearVelocity[row * 2]!;
    const vy = b.linearVelocity[row * 2 + 1]!;
    const w = b.angularVelocity[row]!;
    const inverseInertia = b.inverseInertia[row]!;
    energy += 0.5 * b.mass[row]! * (vx * vx + vy * vy);
    if (inverseInertia > 0) energy += (0.5 * w * w) / inverseInertia;
  }
  return energy;
}

/** Gravitational potential energy −Σ m·γ·g·x of the dynamic bodies. */
export function potentialEnergy2(world: PhysicsWorld2D): number {
  const g = world.configuration.resolve(worldSchema).gravity;
  const b = world.bodies.columns;
  let energy = 0;
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    energy -=
      b.mass[row]! *
      b.gravityFactor[row]! *
      (g[0]! * b.position[row * 2]! + g[1]! * b.position[row * 2 + 1]!);
  }
  return energy;
}

/** Total linear momentum Σ m·v of the dynamic bodies. */
export function linearMomentum2(world: PhysicsWorld2D, out = new Vector2()): Vector2 {
  const b = world.bodies.columns;
  out.set(0, 0);
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    out.x += b.mass[row]! * b.linearVelocity[row * 2]!;
    out.y += b.mass[row]! * b.linearVelocity[row * 2 + 1]!;
  }
  return out;
}

/** Total angular momentum about the origin: Σ (x × m·v + I·ω). */
export function angularMomentum2(world: PhysicsWorld2D): number {
  const b = world.bodies.columns;
  let total = 0;
  for (let row = 0; row < world.bodies.size; row++) {
    if (b.type[row] !== BODY_DYNAMIC) continue;
    const m = b.mass[row]!;
    total +=
      m *
      (b.position[row * 2]! * b.linearVelocity[row * 2 + 1]! -
        b.position[row * 2 + 1]! * b.linearVelocity[row * 2]!);
    const inverseInertia = b.inverseInertia[row]!;
    if (inverseInertia > 0) total += b.angularVelocity[row]! / inverseInertia;
  }
  return total;
}

/** World anchor of `local` (body origin frame) on body row `body`. */
function anchor(
  world: PhysicsWorld2D,
  body: number,
  local: Float64Array,
  row: number,
  out: Vector2,
): Vector2 {
  const c = world.bodies.columns;
  const cos = c.rotation[body * 2]!;
  const sin = c.rotation[body * 2 + 1]!;
  const lx = local[row * 2]! - c.localCenter[body * 2]!;
  const ly = local[row * 2 + 1]! - c.localCenter[body * 2 + 1]!;
  return out.set(
    c.position[body * 2]! + cos * lx - sin * ly,
    c.position[body * 2 + 1]! + sin * lx + cos * ly,
  );
}

const A = new Vector2();
const B = new Vector2();

/** Largest joint violations of a 2D world; see `jointErrors3` for the definitions. */
export function jointErrors2(
  world: PhysicsWorld2D,
  out: JointErrors = { linear: 0, angular: 0 },
): JointErrors {
  out.linear = 0;
  out.angular = 0;
  const j = world.joints.columns;
  const rotation = world.bodies.columns.rotation;
  for (let row = 0; row < world.joints.size; row++) {
    const a = world.bodies.rowOf(j.bodyA[row]! as never);
    const b = world.bodies.rowOf(j.bodyB[row]! as never);
    if (a < 0 || b < 0) continue;
    const type = j.type[row]!;
    const flags = j.flags[row]!;
    anchor(world, a, j.localAnchorA, row, A);
    anchor(world, b, j.localAnchorB, row, B);
    const dx = B.x - A.x;
    const dy = B.y - A.y;
    const angle = wrapAngle(relativeAngle2(rotation, a, b) - j.referenceAngle[row]!);
    if (type === JOINT2_REVOLUTE) {
      out.linear = Math.max(out.linear, StrictMath.hypot(dx, dy));
      if ((flags & JOINT_LIMIT) !== 0) {
        out.angular = Math.max(out.angular, j.lower[row]! - angle, angle - j.upper[row]!);
      }
    } else if (type === JOINT2_WELD) {
      if (j.hertz[row] === 0) out.linear = Math.max(out.linear, StrictMath.hypot(dx, dy));
      if (j.angularHertz[row] === 0) out.angular = Math.max(out.angular, Math.abs(angle));
    } else if (type === JOINT2_PRISMATIC) {
      const cos = rotation[a * 2]!;
      const sin = rotation[a * 2 + 1]!;
      const ax = cos * j.localAxisA[row * 2]! - sin * j.localAxisA[row * 2 + 1]!;
      const ay = sin * j.localAxisA[row * 2]! + cos * j.localAxisA[row * 2 + 1]!;
      const along = dx * ax + dy * ay;
      out.linear = Math.max(out.linear, Math.abs(-ay * dx + ax * dy));
      out.angular = Math.max(out.angular, Math.abs(angle));
      if ((flags & JOINT_LIMIT) !== 0) {
        out.linear = Math.max(out.linear, j.lower[row]! - along, along - j.upper[row]!);
      }
    } else if (type === JOINT2_DISTANCE) {
      const length = StrictMath.hypot(dx, dy);
      if ((flags & (JOINT_SPRING | JOINT_LIMIT)) === 0) {
        out.linear = Math.max(out.linear, Math.abs(length - j.length[row]!));
      } else if ((flags & JOINT_LIMIT) !== 0) {
        out.linear = Math.max(out.linear, j.lower[row]! - length, length - j.upper[row]!);
      }
    }
  }
  return out;
}
