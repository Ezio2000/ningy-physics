import { Articulation } from "@ningy/physics-articulation";
import type { PhysicsWorld3D, PhysicsExtension } from "@ningy/physics-world";
import type { StateValue } from "@ningy/physics-core";

class ArticulationConnection implements PhysicsExtension {
  readonly kind = "articulation";
  readonly stage = "after-substep";
  constructor(
    readonly world: PhysicsWorld3D,
    readonly name: string,
    public articulation: Articulation,
  ) {}
  step(dt: number): void {
    this.articulation.step(dt, { gravity: this.world.effectiveSettings.gravity });
  }
  capture(): StateValue {
    return this.articulation.captureState();
  }
  restore(state: StateValue): void {
    this.articulation = Articulation.fromState(state);
  }
}
/** Advance reduced coordinates once per rigid substep under the effective world gravity. */
export function connectArticulation(
  world: PhysicsWorld3D,
  name: string,
  articulation: Articulation,
): () => void {
  return world.addExtension(new ArticulationConnection(world, name, articulation));
}
export function connectedArticulation(world: PhysicsWorld3D, name: string): Articulation {
  const extension = world.getExtension(name);
  if (!(extension instanceof ArticulationConnection))
    throw new RangeError("Unknown articulation " + name);
  return extension.articulation;
}
