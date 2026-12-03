import { ValidationError } from "@ningy/physics-core";

/** Configuration levels, from least to most specific (after engine defaults). */
export type ScopeLevel = "preset" | "world" | "system" | "group" | "object";

/** Levels that may override a parameter besides the defaults; presets follow `world`. */
export type OverrideLevel = Exclude<ScopeLevel, "preset">;

/**
 * When a committed change takes effect in a running simulation:
 * - `immediate`: applied as soon as it is committed (the world is idle between steps).
 * - `next-step`: applied at the start of the next step.
 * - `rebuild`: applied at the next step after rebuilding dependent caches or spatial indices.
 * - `restart`: only read when the owning system or world is (re)initialized.
 */
export type UpdatePolicy = "immediate" | "next-step" | "rebuild" | "restart";

/** A curve as `[x, y]` control points with strictly increasing x, interpolated linearly. */
export type CurvePoints = readonly (readonly [number, number])[];

/** Every value a parameter can hold. Arrays are frozen. */
export type ParameterValue = boolean | number | string | readonly number[] | CurvePoints;

export type ParameterKind =
  "boolean" | "integer" | "float" | "enum" | "vector" | "range" | "bitmask" | "curve";

/** Descriptive metadata shared by all parameter kinds. */
export interface ParameterMetadata {
  /** Human-readable name; defaults to the key in tools. */
  readonly name?: string;
  readonly description: string;
  readonly category?: string;
  /** Unit symbol, e.g. "m", "s", "kg/m^3", "1/s"; omitted for dimensionless values. */
  readonly unit?: string;
  /** Levels allowed to override the value. Defaults to `["world", "system"]`. */
  readonly scopes?: readonly OverrideLevel[];
  /** Defaults to `next-step`. */
  readonly update?: UpdatePolicy;
  /** Schema version that introduced the parameter. */
  readonly since?: number;
}

/** Numeric ranges: physically legal bounds, recommended working range and tool display range. */
export interface NumericMetadata extends ParameterMetadata {
  readonly min?: number;
  readonly max?: number;
  readonly recommended?: readonly [number, number];
  readonly display?: readonly [number, number];
  readonly step?: number;
}

/**
 * Complete description of one tunable parameter. `parse` is the trust
 * boundary: it validates an unknown value and returns it in canonical,
 * frozen form, or throws `ValidationError`.
 */
export interface ParameterDefinition<
  T extends ParameterValue = ParameterValue,
> extends NumericMetadata {
  readonly kind: ParameterKind;
  readonly default: T;
  /** Allowed values of an `enum` parameter. */
  readonly options?: readonly string[];
  /** Component count of `vector` parameters. */
  readonly length?: number;
  parse(value: unknown, path: string): T;
}

/** Value type of a parameter definition. */
export type ValueOf<D> = D extends ParameterDefinition<infer T> ? T : never;

function requireFinite(value: unknown, path: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new ValidationError(path, `expected a finite number, got ${describe(value)}`);
  }
  return value;
}

function requireBounds(value: number, meta: NumericMetadata, path: string): number {
  if (meta.min !== undefined && value < meta.min) {
    throw new ValidationError(path, `${value} is below the minimum ${meta.min}`);
  }
  if (meta.max !== undefined && value > meta.max) {
    throw new ValidationError(path, `${value} is above the maximum ${meta.max}`);
  }
  return value;
}

function describe(value: unknown): string {
  if (Array.isArray(value)) return "an array";
  return value === null ? "null" : typeof value;
}

function define<T extends ParameterValue>(
  kind: ParameterKind,
  meta: NumericMetadata & { readonly default: T },
  parse: (value: unknown, path: string) => T,
  extra: { readonly options?: readonly string[]; readonly length?: number } = {},
): ParameterDefinition<T> {
  // Store the parsed default: `parse` returns the canonical frozen copy, so the
  // definition does not alias an array the caller can still mutate.
  const definition: ParameterDefinition<T> = {
    ...meta,
    ...extra,
    kind,
    default: parse(meta.default, "default"),
    parse,
  };
  return Object.freeze(definition);
}

export function boolean(
  meta: ParameterMetadata & { readonly default: boolean },
): ParameterDefinition<boolean> {
  return define("boolean", meta, (value, path) => {
    if (typeof value !== "boolean")
      throw new ValidationError(path, `expected a boolean, got ${describe(value)}`);
    return value;
  });
}

export function float(
  meta: NumericMetadata & { readonly default: number },
): ParameterDefinition<number> {
  return define("float", meta, (value, path) =>
    requireBounds(requireFinite(value, path), meta, path),
  );
}

export function integer(
  meta: NumericMetadata & { readonly default: number },
): ParameterDefinition<number> {
  return define("integer", meta, (value, path) => {
    const n = requireFinite(value, path);
    if (!Number.isInteger(n)) throw new ValidationError(path, `expected an integer, got ${n}`);
    return requireBounds(n, meta, path);
  });
}

/** Parameter restricted to a fixed set of string options. */
export function enumeration<const O extends readonly string[]>(
  options: O,
  meta: ParameterMetadata & { readonly default: O[number] },
): ParameterDefinition<O[number]> {
  return define(
    "enum",
    meta,
    (value, path) => {
      if (typeof value !== "string" || !options.includes(value)) {
        throw new ValidationError(path, `expected one of ${options.join(", ")}`);
      }
      return value as O[number];
    },
    { options: Object.freeze([...options]) },
  );
}

/** Fixed-length numeric tuple, e.g. a gravity vector; bounds apply per component. */
export function vector(
  length: number,
  meta: NumericMetadata & { readonly default: readonly number[] },
): ParameterDefinition<readonly number[]> {
  return define(
    "vector",
    meta,
    (value, path) => {
      if (!Array.isArray(value) || value.length !== length) {
        throw new ValidationError(path, `expected an array of ${length} numbers`);
      }
      return Object.freeze(
        value.map((c, i) =>
          requireBounds(requireFinite(c, `${path}[${i}]`), meta, `${path}[${i}]`),
        ),
      );
    },
    { length },
  );
}

/** Interval `[low, high]` with `low <= high`; bounds apply to both ends. */
export function range(
  meta: NumericMetadata & { readonly default: readonly [number, number] },
): ParameterDefinition<readonly number[]> {
  return define("range", meta, (value, path) => {
    if (!Array.isArray(value) || value.length !== 2) {
      throw new ValidationError(path, "expected [low, high]");
    }
    const low = requireBounds(requireFinite(value[0], `${path}[0]`), meta, `${path}[0]`);
    const high = requireBounds(requireFinite(value[1], `${path}[1]`), meta, `${path}[1]`);
    if (low > high) throw new ValidationError(path, `low ${low} exceeds high ${high}`);
    return Object.freeze([low, high]);
  });
}

/** Unsigned 32-bit mask, e.g. collision layers. */
export function bitmask(
  meta: ParameterMetadata & { readonly default: number },
): ParameterDefinition<number> {
  return define("bitmask", { ...meta, min: 0, max: 0xffffffff }, (value, path) => {
    const n = requireFinite(value, path);
    if (!Number.isInteger(n) || n < 0 || n > 0xffffffff) {
      throw new ValidationError(path, "expected an unsigned 32-bit integer");
    }
    return n;
  });
}

/** Piecewise-linear curve given by control points with strictly increasing x. */
export function curve(
  meta: NumericMetadata & { readonly default: CurvePoints },
): ParameterDefinition<CurvePoints> {
  return define("curve", meta, (value, path) => {
    if (!Array.isArray(value) || value.length === 0) {
      throw new ValidationError(path, "expected a non-empty array of [x, y] points");
    }
    let previousX = -Infinity;
    const points = value.map((point, i) => {
      if (!Array.isArray(point) || point.length !== 2) {
        throw new ValidationError(`${path}[${i}]`, "expected [x, y]");
      }
      const x = requireFinite(point[0], `${path}[${i}][0]`);
      const y = requireBounds(
        requireFinite(point[1], `${path}[${i}][1]`),
        meta,
        `${path}[${i}][1]`,
      );
      if (x <= previousX) throw new ValidationError(`${path}[${i}]`, "x must increase strictly");
      previousX = x;
      return Object.freeze([x, y] as const);
    });
    return Object.freeze(points);
  });
}

/** Evaluates a curve at `x`, clamping outside the control points. */
export function evaluateCurve(points: CurvePoints, x: number): number {
  const first = points[0]!;
  if (x <= first[0]) return first[1];
  for (let i = 1; i < points.length; i++) {
    const [x1, y1] = points[i]!;
    if (x <= x1) {
      const [x0, y0] = points[i - 1]!;
      return y0 + ((y1 - y0) * (x - x0)) / (x1 - x0);
    }
  }
  return points[points.length - 1]![1];
}

/** Structural equality of parameter values (arrays compared element-wise). */
export function parameterValuesEqual(
  a: ParameterValue | undefined,
  b: ParameterValue | undefined,
): boolean {
  if (a === b) return true;
  if (!Array.isArray(a) || !Array.isArray(b) || a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    if (!parameterValuesEqual(a[i] as ParameterValue, b[i] as ParameterValue)) return false;
  }
  return true;
}
