import type { Vector2Like } from "@ningy/physics-math";
import { BODY_AWAKE, BODY_DYNAMIC, BODY_STATIC } from "../../shared/body-type.js";
import type { RigidBodyStore2 } from "../body/rigid-body-store2.js";

/**
 * Semi-implicit Euler velocity update for awake dynamic 2D bodies, with the
 * same implicit damping and speed limits as the 3D kernel:
 *   v ← (v + dt·(g·k + F/m)) / (1 + dt·c_lin),  ω ← (ω + dt·τ/I) / (1 + dt·c_ang).
 */
export function integrateVelocities2(
  bodies: RigidBodyStore2,
  gravity: Vector2Like,
  dt: number,
): void {
  const c = bodies.columns;
  const n = bodies.size;
  const { linearVelocity: v, angularVelocity: w, force: f, torque: t } = c;
  for (let row = 0; row < n; row++) {
    if (c.type[row] !== BODY_DYNAMIC || (c.flags[row]! & BODY_AWAKE) === 0) continue;
    const i = row * 2;
    const inverseMass = c.inverseMass[row]!;
    const g = c.gravityFactor[row]!;
    const linearScale = 1 / (1 + dt * c.linearDamping[row]!);
    let vx = (v[i]! + dt * (gravity.x * g + inverseMass * f[i]!)) * linearScale;
    let vy = (v[i + 1]! + dt * (gravity.y * g + inverseMass * f[i + 1]!)) * linearScale;
    let omega =
      (w[row]! + dt * c.inverseInertia[row]! * t[row]!) / (1 + dt * c.angularDamping[row]!);
    const maxLinear = c.maxLinearSpeed[row]!;
    const speedSquared = vx * vx + vy * vy;
    if (speedSquared > maxLinear * maxLinear) {
      const scale = maxLinear / Math.sqrt(speedSquared);
      vx *= scale;
      vy *= scale;
    }
    const maxAngular = c.maxAngularSpeed[row]!;
    if (omega > maxAngular) omega = maxAngular;
    else if (omega < -maxAngular) omega = -maxAngular;
    v[i] = vx;
    v[i + 1] = vy;
    w[row] = omega;
  }
}

/**
 * Advances positions and rotations of awake non-static bodies:
 * x ← x + dt·v and (c, s) ← normalize((c, s) + dt·ω·(−s, c)), the planar
 * analogue of first-order quaternion integration.
 */
export function integratePositions2(bodies: RigidBodyStore2, dt: number): void {
  const c = bodies.columns;
  const n = bodies.size;
  const { position: x, rotation: q, linearVelocity: v, angularVelocity: w } = c;
  for (let row = 0; row < n; row++) {
    if (c.type[row] === BODY_STATIC || (c.flags[row]! & BODY_AWAKE) === 0) continue;
    const i = row * 2;
    x[i] = x[i]! + dt * v[i]!;
    x[i + 1] = x[i + 1]! + dt * v[i + 1]!;
    const h = dt * w[row]!;
    const cos = q[i]!;
    const sin = q[i + 1]!;
    const nc = cos - h * sin;
    const ns = sin + h * cos;
    const inverseLength = 1 / Math.sqrt(nc * nc + ns * ns);
    q[i] = nc * inverseLength;
    q[i + 1] = ns * inverseLength;
  }
}

export function clearForces2(bodies: RigidBodyStore2): void {
  const n = bodies.size;
  bodies.columns.force.fill(0, 0, 2 * n);
  bodies.columns.torque.fill(0, 0, n);
}
