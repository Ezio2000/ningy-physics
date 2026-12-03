import type { Vector3Like } from "@ningy/physics-math";
import { BODY_AWAKE, BODY_DYNAMIC } from "../../shared/body-type.js";
import type { RigidBodyStore3 } from "../body/rigid-body-store3.js";

/**
 * Accelerates awake dynamic bodies before velocity integration: `apply`
 * adds the field's velocity change over `dt` to each body (Δv = F·m⁻¹·dt).
 * Fields write velocities, not the force accumulators, because those hold
 * forces applied through the world API for a whole fixed step, while fields
 * run once per substep. Any number of fields compose additively; world
 * gravity is applied by the integrator itself.
 */
export interface ForceField3 {
  apply(bodies: RigidBodyStore3, dt: number): void;
}

/** Calls `visit(row, i)` for each awake dynamic body, with `i = 3·row`. */
function forEachAwakeDynamic(
  bodies: RigidBodyStore3,
  visit: (row: number, i: number) => void,
): void {
  const { type, flags } = bodies.columns;
  for (let row = 0; row < bodies.size; row++) {
    if (type[row] === BODY_DYNAMIC && (flags[row]! & BODY_AWAKE) !== 0) visit(row, row * 3);
  }
}

/**
 * Uniform acceleration field (wind, conveyor-like pushes): F = m·a, so all
 * bodies accelerate equally regardless of mass.
 */
export class UniformAccelerationField3 implements ForceField3 {
  constructor(readonly acceleration: Vector3Like) {}

  apply(bodies: RigidBodyStore3, dt: number): void {
    const v = bodies.columns.linearVelocity;
    const x = this.acceleration.x * dt;
    const y = this.acceleration.y * dt;
    const z = this.acceleration.z * dt;
    forEachAwakeDynamic(bodies, (_row, i) => {
      v[i] = v[i]! + x;
      v[i + 1] = v[i + 1]! + y;
      v[i + 2] = v[i + 2]! + z;
    });
  }
}

/**
 * Newtonian point attractor: F = m·μ·r̂ / max(|r|, r_min)², with μ = G·M the
 * source's gravitational parameter. `minRadius` softens the singularity at
 * the centre.
 */
export class PointGravityField3 implements ForceField3 {
  constructor(
    readonly center: Vector3Like,
    readonly gravitationalParameter: number,
    readonly minRadius = 0.1,
  ) {}

  apply(bodies: RigidBodyStore3, dt: number): void {
    const { linearVelocity: v, position } = bodies.columns;
    const minRadiusSquared = this.minRadius * this.minRadius;
    forEachAwakeDynamic(bodies, (_row, i) => {
      const dx = this.center.x - position[i]!;
      const dy = this.center.y - position[i + 1]!;
      const dz = this.center.z - position[i + 2]!;
      const distanceSquared = Math.max(dx * dx + dy * dy + dz * dz, minRadiusSquared);
      const scale =
        (this.gravitationalParameter * dt) / (distanceSquared * Math.sqrt(distanceSquared));
      v[i] = v[i]! + dx * scale;
      v[i + 1] = v[i + 1]! + dy * scale;
      v[i + 2] = v[i + 2]! + dz * scale;
    });
  }
}

/**
 * Drag relative to a moving medium: F = −k₁·u − k₂·|u|·u with u = v − v_medium.
 * The linear term models viscous drag, the quadratic term turbulent drag.
 */
export class DragField3 implements ForceField3 {
  constructor(
    readonly linearCoefficient: number,
    readonly quadraticCoefficient = 0,
    readonly mediumVelocity: Vector3Like = { x: 0, y: 0, z: 0 },
  ) {}

  apply(bodies: RigidBodyStore3, dt: number): void {
    const { inverseMass, linearVelocity: v } = bodies.columns;
    const medium = this.mediumVelocity;
    forEachAwakeDynamic(bodies, (row, i) => {
      const ux = v[i]! - medium.x;
      const uy = v[i + 1]! - medium.y;
      const uz = v[i + 2]! - medium.z;
      const k =
        (this.linearCoefficient +
          this.quadraticCoefficient * Math.sqrt(ux * ux + uy * uy + uz * uz)) *
        inverseMass[row]! *
        dt;
      v[i] = v[i]! - k * ux;
      v[i + 1] = v[i + 1]! - k * uy;
      v[i + 2] = v[i + 2]! - k * uz;
    });
  }
}

/**
 * Radial impulse at the centres of mass of bodies within `radius` of
 * `center`, decreasing linearly to zero at the radius. Applies to dynamic
 * bodies and wakes sleeping ones.
 */
export function applyExplosionImpulse3(
  bodies: RigidBodyStore3,
  center: Vector3Like,
  radius: number,
  impulse: number,
): void {
  const { type, position, linearVelocity, inverseMass } = bodies.columns;
  for (let row = 0; row < bodies.size; row++) {
    if (type[row] !== BODY_DYNAMIC) continue;
    const i = row * 3;
    const dx = position[i]! - center.x;
    const dy = position[i + 1]! - center.y;
    const dz = position[i + 2]! - center.z;
    const distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
    if (distance >= radius || distance === 0) continue;
    const scale = (impulse * (1 - distance / radius) * inverseMass[row]!) / distance;
    bodies.setAwake(row, true);
    linearVelocity[i] = linearVelocity[i]! + dx * scale;
    linearVelocity[i + 1] = linearVelocity[i + 1]! + dy * scale;
    linearVelocity[i + 2] = linearVelocity[i + 2]! + dz * scale;
  }
}
