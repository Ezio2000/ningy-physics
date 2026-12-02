import type { Vector2Like } from "@ningy/physics-math";
import { BODY_AWAKE, BODY_DYNAMIC } from "../../shared/body-type.js";
import type { RigidBodyStore2 } from "../body/rigid-body-store2.js";

/** Contributes forces to awake dynamic 2D bodies before velocity integration. */
export interface ForceField2 {
  apply(bodies: RigidBodyStore2, dt: number): void;
}

/** Uniform acceleration (wind, conveyor-like pushes): F = m·a. */
export class UniformAccelerationField2 implements ForceField2 {
  constructor(readonly acceleration: Vector2Like) {}

  apply(bodies: RigidBodyStore2): void {
    const { type, flags, force, mass } = bodies.columns;
    for (let row = 0; row < bodies.size; row++) {
      if (type[row] !== BODY_DYNAMIC || (flags[row]! & BODY_AWAKE) === 0) continue;
      force[row * 2] = force[row * 2]! + mass[row]! * this.acceleration.x;
      force[row * 2 + 1] = force[row * 2 + 1]! + mass[row]! * this.acceleration.y;
    }
  }
}
