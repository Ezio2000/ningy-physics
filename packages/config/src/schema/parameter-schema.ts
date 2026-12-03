import { ValidationError } from "@ningy/physics-core";
import type { ParameterDefinition, ParameterValue, ValueOf } from "./parameter-type.js";

export type ParameterMap = Readonly<Record<string, ParameterDefinition>>;

/** Effective values of every parameter of a schema. */
export type SchemaValues<P extends ParameterMap> = { readonly [K in keyof P]: ValueOf<P[K]> };

/** Partial values used to override a schema at one level. */
export type SchemaPatch<P extends ParameterMap> = { readonly [K in keyof P]?: ValueOf<P[K]> };

/**
 * Named group of parameters owned by one module (e.g. "solver"). Modules
 * define and register their own schemas, so new subsystems add parameters
 * without changing the configuration system.
 */
export interface ParameterSchema<P extends ParameterMap = ParameterMap> {
  readonly id: string;
  readonly version: number;
  readonly parameters: P;
  /** Values of every parameter at its default. */
  readonly defaults: SchemaValues<P>;
  /**
   * Cross-parameter invariant checked on resolved values after each change
   * (e.g. dynamic friction ≤ static friction). Returns an error message or
   * `undefined`.
   */
  validate?(values: SchemaValues<P>): string | undefined;
}

export interface SchemaOptions<P extends ParameterMap> {
  readonly version?: number;
  readonly validate?: (values: SchemaValues<P>) => string | undefined;
}

const SCHEMA_ID = /^[a-z][a-z0-9-]*$/;

export function defineSchema<const P extends ParameterMap>(
  id: string,
  parameters: P,
  options: SchemaOptions<P> = {},
): ParameterSchema<P> {
  if (!SCHEMA_ID.test(id)) throw new RangeError(`Schema id "${id}" must be kebab-case`);
  const defaults: Record<string, ParameterValue> = {};
  for (const [key, definition] of Object.entries(parameters)) defaults[key] = definition.default;
  const schema: ParameterSchema<P> = {
    id,
    version: options.version ?? 1,
    parameters,
    defaults: Object.freeze(defaults) as SchemaValues<P>,
    ...(options.validate ? { validate: options.validate } : {}),
  };
  const message = schema.validate?.(schema.defaults);
  if (message !== undefined)
    throw new RangeError(`Schema "${id}" defaults are invalid: ${message}`);
  return Object.freeze(schema);
}

/** Looks up a parameter definition or throws a `ValidationError` naming the path. */
export function requireParameter(
  schema: ParameterSchema,
  key: string,
  path: string,
): ParameterDefinition {
  const definition = schema.parameters[key];
  if (definition === undefined) throw new ValidationError(path, `unknown parameter "${key}"`);
  return definition;
}
