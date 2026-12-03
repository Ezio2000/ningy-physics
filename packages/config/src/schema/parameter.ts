import { completeMetadata, numericGuide } from "./metadata.js";
import { finite, integer } from "@ningy/physics-core";

export type Scope = "engine" | "preset" | "world" | "system" | "group" | "object";
export type UpdatePolicy = "immediate" | "next-step" | "rebuild" | "restart";
export type ParameterDomain =
  | "engine"
  | "world"
  | "system"
  | "body"
  | "collider"
  | "material"
  | "constraint"
  | "joint"
  | "island"
  | "particle-group"
  | "soft-body"
  | "fluid-group"
  | "vehicle"
  | "character"
  | "compute-backend";
export interface Metadata {
  readonly id?: string;
  readonly name?: string;
  readonly category?: string;
  readonly version?: number;
  readonly mutability?: "runtime" | "initialization" | "read-only";
  readonly domains?: readonly ParameterDomain[];
  readonly displayRange?: readonly [number, number];
  readonly description: string;
  readonly unit?: string;
  readonly scopes?: readonly Scope[];
  readonly updatePolicy?: UpdatePolicy;
  readonly step?: number;
  readonly recommendedRange?: readonly [number, number];
}
/** Schema parsers validate and take ownership of input values. Returned values must be immutable. */
export interface Parameter<T> extends Metadata {
  readonly type: string;
  readonly defaultValue: T;
  readonly parse: (input: unknown) => T;
}
export interface NumericParameter extends Parameter<number> {
  readonly min: number;
  readonly max: number;
  readonly step: number;
  readonly recommendedRange: readonly [number, number];
  readonly displayRange: readonly [number, number];
}
export function numberParameter(
  defaultValue: number,
  min: number,
  max: number,
  meta: Metadata,
  kind: "float" | "integer" = "float",
): NumericParameter {
  if (!Number.isFinite(min) || !Number.isFinite(max) || min > max)
    throw new RangeError("Invalid parameter range");
  const parse = (input: unknown): number => {
    if (typeof input !== "number") throw new TypeError(meta.description + " requires a number");
    if (kind === "integer") return integer(input, min, max, meta.description);
    finite(input, meta.description);
    if (input < min || input > max)
      throw new RangeError(meta.description + " is outside its range");
    return input;
  };
  const value = parse(defaultValue);
  return Object.freeze({
    ...completeMetadata(meta),
    ...numericGuide(value, min, max, kind, meta),
    type: kind,
    min,
    max,
    defaultValue: value,
    parse,
  });
}
export function booleanParameter(defaultValue: boolean, meta: Metadata): Parameter<boolean> {
  const parse = (input: unknown) => {
    if (typeof input !== "boolean") throw new TypeError(meta.description + " requires a boolean");
    return input;
  };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "boolean",
    defaultValue: parse(defaultValue),
    parse,
  });
}
export function enumParameter<T extends string>(
  values: readonly T[],
  defaultValue: T,
  meta: Metadata,
): Parameter<T> & { readonly choices: readonly T[] } {
  const allowed = new Set<string>(values);
  const parse = (input: unknown): T => {
    if (typeof input !== "string" || !allowed.has(input))
      throw new RangeError("Unknown " + meta.description);
    return input as T;
  };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "enum",
    choices: Object.freeze([...values]),
    defaultValue: parse(defaultValue),
    parse,
  });
}
export function vectorParameter<T extends readonly number[]>(
  defaultValue: T,
  meta: Metadata,
): Parameter<T> {
  const dimension = defaultValue.length;
  const parse = (input: unknown): T => {
    if (!Array.isArray(input) || input.length !== dimension)
      throw new RangeError(meta.description + " has the wrong dimension");
    const copy: number[] = [];
    for (const v of input) {
      if (typeof v !== "number") throw new TypeError("Expected vector coordinates");
      copy.push(finite(v, meta.description));
    }
    return Object.freeze(copy) as unknown as T;
  };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "vector",
    defaultValue: parse(defaultValue),
    parse,
  });
}
export type Schema = Readonly<Record<string, Parameter<unknown>>>;
export type Values<S extends Schema> = { readonly [K in keyof S]: ReturnType<S[K]["parse"]> };
export type Patch<S extends Schema> = { -readonly [K in keyof S]?: Values<S>[K] };

/** A recommended starting interval, the editor interval, and its increment. Hard bounds and the parser are unchanged. */
export type NumericGuide = readonly [
  recommendedRange: readonly [number, number],
  displayRange: readonly [number, number],
  step: number,
];
type NumericKey<S extends Schema> = Extract<
  { [K in keyof S]: S[K] extends NumericParameter ? K : never }[keyof S],
  string
>;
export function withNumericGuides<S extends Schema>(
  schema: S,
  guides: Partial<Record<NumericKey<S>, NumericGuide>>,
): S {
  const result: Record<string, Parameter<unknown>> = { ...schema };
  for (const key of Object.keys(guides) as NumericKey<S>[]) {
    const p: Parameter<unknown> | undefined = schema[key];
    const g = guides[key]!;
    if (
      !p ||
      (p.type !== "integer" && p.type !== "float") ||
      !("min" in p) ||
      !("max" in p) ||
      typeof p.min !== "number" ||
      typeof p.max !== "number" ||
      typeof p.defaultValue !== "number"
    )
      throw new TypeError("Guide requires a numeric parameter: " + key);
    result[key] = Object.freeze({
      ...p,
      ...numericGuide(p.defaultValue, p.min, p.max, p.type, {
        ...p,
        recommendedRange: g[0],
        displayRange: g[1],
        step: g[2],
      }),
    });
  }
  return Object.freeze(result) as S;
}
