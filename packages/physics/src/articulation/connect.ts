import { Articulation } from "@ningy/physics-articulation";
import type { PhysicsWorld3D, PhysicsExtension, SavedExtension } from "@ningy/physics-world";
import type { StateValue } from "@ningy/physics-core";

import { ArticulationContacts } from "./contacts.js";
class ArticulationConnection implements PhysicsExtension {
  private contacts: ArticulationContacts;
  readonly kind = "articulation";
  readonly stage = "after-substep";
  constructor(
    readonly world: PhysicsWorld3D,
    readonly name: string,
    public articulation: Articulation,
  ) {
    this.contacts = new ArticulationContacts(world, articulation);
  }
  step(dt: number): void {
    this.articulation.step(dt, { gravity: this.world.effectiveSettings.gravity });
    this.contacts.solve(dt);
  }
  capture(): StateValue {
    return this.articulation.captureState();
  }
  restore(state: StateValue): void {
    this.articulation = Articulation.fromState(state);
    this.contacts = new ArticulationContacts(this.world, this.articulation);
  }
}
/** Advance reduced coordinates once per rigid substep under the effective world gravity. */
export function connectArticulation(
  world: PhysicsWorld3D,
  name: string,
  articulation: Articulation,
): () => void {
  return world.addExtension(
    new ArticulationConnection(world, name, articulation),
    restoreArticulationConnection,
  );
}
export function restoreArticulationConnection(world: PhysicsWorld3D, entry: SavedExtension): void {
  connectArticulation(world, entry.name, Articulation.fromState(entry.state));
}
export function connectedArticulation(world: PhysicsWorld3D, name: string): Articulation {
  const extension = world.getExtension(name);
  if (!(extension instanceof ArticulationConnection))
    throw new RangeError("Unknown articulation " + name);
  return extension.articulation;
}
