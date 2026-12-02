import {
  openWorld as decodeWorld,
  ReplayTimeline as ArchiveTimeline,
  type Archive,
  type RestoreOptions,
  type RigidWorld,
} from "@ningy/physics-serialization";
import { restorePlanarExtensions } from "../particles/planar.js";
import { restoreStandardExtensions } from "./extensions.js";
export * from "@ningy/physics-serialization";
/** Restore a standard Ningy world. Additional executable stages may supply their own factory. */
export function openWorld(archive: Archive, options: RestoreOptions = {}): RigidWorld {
  return decodeWorld(archive, {
    ...options,
    extensions2D: options.extensions2D ?? restorePlanarExtensions,
    extensions3D: options.extensions3D ?? restoreStandardExtensions,
  });
}

export { restoreStandardExtensions } from "./extensions.js";

/** Replays the same built-in physical domains that the aggregate archive reader restores. */
export class ReplayTimeline extends ArchiveTimeline {
  constructor(world: RigidWorld, capacity = 120) {
    super(world, capacity, openWorld);
  }
}
