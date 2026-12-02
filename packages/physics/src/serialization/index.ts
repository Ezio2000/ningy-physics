import {
  openWorld as decodeWorld,
  type Archive,
  type RestoreOptions,
  type RigidWorld,
} from "@ningy/physics-serialization";
import { restoreStandardExtensions } from "./extensions.js";
export * from "@ningy/physics-serialization";
/** Restore a standard Ningy world. Additional executable stages may supply their own factory. */
export function openWorld(archive: Archive, options: RestoreOptions = {}): RigidWorld {
  return decodeWorld(archive, {
    ...options,
    extensions3D: options.extensions3D ?? restoreStandardExtensions,
  });
}

export { restoreStandardExtensions } from "./extensions.js";
