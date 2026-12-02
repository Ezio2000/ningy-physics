export {
  ConfigurationStore,
  ParameterRegistry,
  PresetRegistry,
  ChangeTracker,
  defineSchema,
  boolean,
  float,
  integer,
  enumeration,
  vector,
  range,
  bitmask,
  curve,
  type ParameterSchema,
  type ParameterDefinition,
  type ParameterChange,
  type Preset,
  type ConfigurationDocument,
  type ScopeTarget,
} from "@ningy/physics-config";
export { worldSchema, sleepSchema } from "@ningy/physics-world";
export { solverSchema } from "@ningy/physics-solver";
export { collisionSchema, materialSchema } from "@ningy/physics-collision";
export { bodySchema } from "@ningy/physics-dynamics";
