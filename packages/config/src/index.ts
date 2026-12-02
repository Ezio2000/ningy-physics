export {
  type ScopeLevel,
  type OverrideLevel,
  type UpdatePolicy,
  type CurvePoints,
  type ParameterValue,
  type ParameterKind,
  type ParameterMetadata,
  type NumericMetadata,
  type ParameterDefinition,
  type ValueOf,
  boolean,
  float,
  integer,
  enumeration,
  vector,
  range,
  bitmask,
  curve,
  evaluateCurve,
  parameterValuesEqual,
} from "./schema/parameter-type.js";
export {
  type ParameterMap,
  type ParameterSchema,
  type SchemaValues,
  type SchemaPatch,
  type SchemaOptions,
  defineSchema,
  requireParameter,
} from "./schema/parameter-schema.js";
export { ParameterRegistry, type ParameterDescriptor } from "./schema/parameter-registry.js";
export { PresetRegistry, type Preset, type ConfigurationPatch } from "./preset/preset-registry.js";
export type {
  ObjectKey,
  ParameterChange,
  ConfigurationObserver,
} from "./runtime/parameter-change.js";
export { ChangeTracker } from "./runtime/change-tracker.js";
export {
  ConfigurationStore,
  type ScopeTarget,
  type ConfigurationDocument,
  DOCUMENT_FORMAT,
} from "./configuration/configuration-store.js";
