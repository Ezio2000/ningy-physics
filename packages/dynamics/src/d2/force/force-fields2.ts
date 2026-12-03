import type { Vector2Like } from "@ningy/physics-math";
import { BODY_AWAKE, BODY_DYNAMIC } from "../../shared/body-type.js";
import type { RigidBodyStore2 } from "../body/rigid-body-store2.js";

/**
 * Accelerates awake dynamic 2D bodies before velocity integration by adding
 * the velocity change over `dt` (see `ForceField3` for why fields write
 * velocities rather than the force accumulators).
 */
export interface ForceField2 {
  apply(bodies: RigidBodyStore2, dt: number): void;
}

/** Uniform acceleration (wind, conveyor-like pushes): F = m·a. */
export class UniformAccelerationField2 implements ForceField2 {
  constructor(readonly acceleration: Vector2Like) {}

  apply(bodies: RigidBodyStore2, dt: number): void {
    const { type, flags, linearVelocity: v } = bodies.columns;
    const x = this.acceleration.x * dt;
    const y = this.acceleration.y * dt;
    for (let row = 0; row < bodies.size; row++) {
      if (type[row] !== BODY_DYNAMIC || (flags[row]! & BODY_AWAKE) === 0) continue;
      v[row * 2] = v[row * 2]! + x;
      v[row * 2 + 1] = v[row * 2 + 1]! + y;
    }
  }
}
