/**
 * @ningy/physics — unified entry point.
 *
 * Re-exports the 3D and 2D world APIs with factories, the configuration API,
 * world state (snapshots, encoding, rollback and replay) and the common math
 * value types. The `./d3` and `./d2` subpaths expose one
 * dimension each. Sub-packages (`@ningy/physics-ecs`, `@ningy/physics-math`,
 * …) remain individually installable for finer control.
 */
export * from "./d3/index.js";
export * from "./d2/index.js";
export * from "./configuration/index.js";
export { Vector2, Vector3, Quaternion, Matrix3, Transform3 } from "@ningy/physics-math";
export {
  World as EcsWorld,
  defineObjectComponent,
  defineSoaComponent,
  defineTag,
} from "@ningy/physics-ecs";
export { ContractError, ValidationError, StrictMath } from "@ningy/physics-core";
export {
  type PhysicsWorldState,
  type WorldStateExtension,
  encodeWorldState,
  decodeWorldState,
  RollbackSession,
  replay,
  type RollbackOptions,
  type ApplyInput,
} from "@ningy/physics-world";
