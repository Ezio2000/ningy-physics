import type { Vector3Like } from "@ningy/physics-math";
import { BODY_AWAKE, BODY_DYNAMIC, BODY_STATIC } from "../../shared/body-type.js";
import { type RigidBodyStore3, rotateSymmetric } from "../body/rigid-body-store3.js";

/**
 * Semi-implicit (symplectic) Euler velocity update for awake dynamic bodies:
 *
 *   v ← (v + dt·(g·k + F/m)) / (1 + dt·c_lin)
 *   ω ← (ω + dt·I⁻¹_world·τ) / (1 + dt·c_ang)
 *
 * The damping form is the implicit solution of dv/dt = −c·v, unconditionally
 * stable for any c·dt. Speeds are then clamped to the per-body limits.
 * Gyroscopic torque is omitted, as in most real-time engines; it is small
 * for compact bodies and its explicit form adds energy.
 */
export function integrateVelocities3(
  bodies: RigidBodyStore3,
  gravity: Vector3Like,
  dt: number,
): void {
  const c = bodies.columns;
  const n = bodies.size;
  const { linearVelocity: v, angularVelocity: w, force: f, torque: t, inverseInertiaWorld: s } = c;
  const gx = gravity.x;
  const gy = gravity.y;
  const gz = gravity.z;
  for (let row = 0; row < n; row++) {
    if (c.type[row] !== BODY_DYNAMIC || (c.flags[row]! & BODY_AWAKE) === 0) continue;
    const i = row * 3;
    const k = row * 6;
    const inverseMass = c.inverseMass[row]!;
    const g = c.gravityFactor[row]!;
    const linearScale = 1 / (1 + dt * c.linearDamping[row]!);
    const angularScale = 1 / (1 + dt * c.angularDamping[row]!);
    let vx = (v[i]! + dt * (gx * g + inverseMass * f[i]!)) * linearScale;
    let vy = (v[i + 1]! + dt * (gy * g + inverseMass * f[i + 1]!)) * linearScale;
    let vz = (v[i + 2]! + dt * (gz * g + inverseMass * f[i + 2]!)) * linearScale;
    const tx = t[i]!;
    const ty = t[i + 1]!;
    const tz = t[i + 2]!;
    let wx = (w[i]! + dt * (s[k]! * tx + s[k + 3]! * ty + s[k + 4]! * tz)) * angularScale;
    let wy = (w[i + 1]! + dt * (s[k + 3]! * tx + s[k + 1]! * ty + s[k + 5]! * tz)) * angularScale;
    let wz = (w[i + 2]! + dt * (s[k + 4]! * tx + s[k + 5]! * ty + s[k + 2]! * tz)) * angularScale;
    const maxLinear = c.maxLinearSpeed[row]!;
    const linearSquared = vx * vx + vy * vy + vz * vz;
    if (linearSquared > maxLinear * maxLinear) {
      const scale = maxLinear / Math.sqrt(linearSquared);
      vx *= scale;
      vy *= scale;
      vz *= scale;
    }
    const maxAngular = c.maxAngularSpeed[row]!;
    const angularSquared = wx * wx + wy * wy + wz * wz;
    if (angularSquared > maxAngular * maxAngular) {
      const scale = maxAngular / Math.sqrt(angularSquared);
      wx *= scale;
      wy *= scale;
      wz *= scale;
    }
    v[i] = vx;
    v[i + 1] = vy;
    v[i + 2] = vz;
    w[i] = wx;
    w[i + 1] = wy;
    w[i + 2] = wz;
  }
}

/**
 * Advances positions and orientations of awake non-static bodies with the
 * velocities just solved, then refreshes their world inverse inertia:
 *
 *   x ← x + dt·v,   q ← normalize(q + ½·dt·(ω, 0)·q)
 */
export function integratePositions3(bodies: RigidBodyStore3, dt: number): void {
  const c = bodies.columns;
  const n = bodies.size;
  const { position: x, orientation: q, linearVelocity: v, angularVelocity: w } = c;
  const halfDt = 0.5 * dt;
  for (let row = 0; row < n; row++) {
    if (c.type[row] === BODY_STATIC || (c.flags[row]! & BODY_AWAKE) === 0) continue;
    const i = row * 3;
    const j = row * 4;
    x[i] = x[i]! + dt * v[i]!;
    x[i + 1] = x[i + 1]! + dt * v[i + 1]!;
    x[i + 2] = x[i + 2]! + dt * v[i + 2]!;
    const hx = halfDt * w[i]!;
    const hy = halfDt * w[i + 1]!;
    const hz = halfDt * w[i + 2]!;
    const qx = q[j]!;
    const qy = q[j + 1]!;
    const qz = q[j + 2]!;
    const qw = q[j + 3]!;
    const nx = qx + hx * qw + hy * qz - hz * qy;
    const ny = qy + hy * qw + hz * qx - hx * qz;
    const nz = qz + hz * qw + hx * qy - hy * qx;
    const nw = qw - hx * qx - hy * qy - hz * qz;
    const inverseLength = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
    q[j] = nx * inverseLength;
    q[j + 1] = ny * inverseLength;
    q[j + 2] = nz * inverseLength;
    q[j + 3] = nw * inverseLength;
    rotateSymmetric(q, c.inverseInertiaLocal, c.inverseInertiaWorld, row);
  }
}

/** Recomputes world inverse inertia of every body (after external pose edits or restores). */
export function updateWorldInertias3(bodies: RigidBodyStore3): void {
  const c = bodies.columns;
  for (let row = 0; row < bodies.size; row++) {
    rotateSymmetric(c.orientation, c.inverseInertiaLocal, c.inverseInertiaWorld, row);
  }
}

/** Clears accumulated forces and torques; called once per step after integration. */
export function clearForces3(bodies: RigidBodyStore3): void {
  const n = bodies.size * 3;
  bodies.columns.force.fill(0, 0, n);
  bodies.columns.torque.fill(0, 0, n);
}
