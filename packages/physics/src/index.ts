/**
 * @ningy/physics — unified entry point.
 *
 * Re-exports the 3D world API with factories, the configuration API and the
 * common math value types. Sub-packages (`@ningy/physics-ecs`,
 * `@ningy/physics-math`, …) remain individually installable for finer
 * control. The 2D world is not implemented yet.
 */
export * from "./d3/index.js";
export * from "./configuration/index.js";
export { Vector3, Quaternion, Matrix3, Transform3 } from "@ningy/physics-math";
export {
  World as EcsWorld,
  defineObjectComponent,
  defineSoaComponent,
  defineTag,
} from "@ningy/physics-ecs";
export { ContractError, ValidationError } from "@ningy/physics-core";
