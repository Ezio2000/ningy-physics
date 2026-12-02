import type { Vector3Like } from "@ningy/physics-math";
import { BODY_AWAKE, BODY_DYNAMIC } from "../../shared/body-type.js";
import type { RigidBodyStore3 } from "../body/rigid-body-store3.js";

/**
 * Contributes forces to awake dynamic bodies before velocity integration.
 * Fields write into the force/torque accumulators, so any number of them
 * compose additively; world gravity is applied by the integrator itself.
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

  apply(bodies: RigidBodyStore3): void {
    const { force, mass } = bodies.columns;
    const { x, y, z } = this.acceleration;
    forEachAwakeDynamic(bodies, (row, i) => {
      const m = mass[row]!;
      force[i] = force[i]! + m * x;
      force[i + 1] = force[i + 1]! + m * y;
      force[i + 2] = force[i + 2]! + m * z;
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

  apply(bodies: RigidBodyStore3): void {
    const { force, mass, position } = bodies.columns;
    const minRadiusSquared = this.minRadius * this.minRadius;
    forEachAwakeDynamic(bodies, (row, i) => {
      const dx = this.center.x - position[i]!;
      const dy = this.center.y - position[i + 1]!;
      const dz = this.center.z - position[i + 2]!;
      const distanceSquared = Math.max(dx * dx + dy * dy + dz * dz, minRadiusSquared);
      const scale =
        (mass[row]! * this.gravitationalParameter) / (distanceSquared * Math.sqrt(distanceSquared));
      force[i] = force[i]! + dx * scale;
      force[i + 1] = force[i + 1]! + dy * scale;
      force[i + 2] = force[i + 2]! + dz * scale;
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

  apply(bodies: RigidBodyStore3): void {
    const { force, linearVelocity: v } = bodies.columns;
    const medium = this.mediumVelocity;
    forEachAwakeDynamic(bodies, (_row, i) => {
      const ux = v[i]! - medium.x;
      const uy = v[i + 1]! - medium.y;
      const uz = v[i + 2]! - medium.z;
      const k =
        this.linearCoefficient + this.quadraticCoefficient * Math.sqrt(ux * ux + uy * uy + uz * uz);
      force[i] = force[i]! - k * ux;
      force[i + 1] = force[i + 1]! - k * uy;
      force[i + 2] = force[i + 2]! - k * uz;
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
