import { Buoyancy } from "../fluid/buoyancy.js";
import { installSoftConnection } from "../softbody/connect.js";
import { RaycastVehicle } from "@ningy/physics-vehicle";
import { CapsuleCharacter } from "@ningy/physics-character";
import { Articulation } from "@ningy/physics-articulation";
import type { PhysicsWorld3D, SavedExtension } from "@ningy/physics-world";
import { connectArticulation } from "../articulation/connect.js";
import { restoreParticleConnection } from "../particles/connect.js";
type Loader = (world: PhysicsWorld3D, entry: SavedExtension) => void;
const factories: ReadonlyMap<string, Loader> = new Map<string, Loader>([
  [
    "character",
    (world, e) => {
      CapsuleCharacter.installSaved(world, e.name, e.state);
    },
  ],
  [
    "vehicle",
    (world, e) => {
      RaycastVehicle.installSaved(world, e.name, e.state);
    },
  ],
  ["soft-surface-contact", installSoftConnection],
  ["rigid-particle-attachment", installSoftConnection],
  ["buoyancy", Buoyancy.installSaved],
  ["particle-group", restoreParticleConnection],
  ["group-contacts", restoreParticleConnection],
  [
    "articulation",
    (world, e) => {
      connectArticulation(world, e.name, Articulation.fromState(e.state));
    },
  ],
]);
export function restoreStandardExtensions(
  world: PhysicsWorld3D,
  entries: readonly SavedExtension[],
): void {
  for (const e of entries) {
    const install = factories.get(e.kind);
    if (!install) throw new Error("Supply a loader for extension " + e.kind);
    install(world, e);
  }
}
