import { completeMetadata } from "./metadata.js";
import { finite, integer, stateRecord, hasOwnKey } from "@ningy/physics-core";
import type { Metadata, Parameter, Schema, Values } from "./parameter.js";
export type NumericRange = readonly [number, number];
export function rangeParameter(
  value: NumericRange,
  limits: NumericRange,
  meta: Metadata,
): Parameter<NumericRange> {
  if (!Number.isFinite(limits[0]) || !Number.isFinite(limits[1]) || limits[0] > limits[1])
    throw new RangeError("Invalid range limits");
  const parse = (raw: unknown): NumericRange => {
    if (
      !Array.isArray(raw) ||
      raw.length !== 2 ||
      raw.some((x) => typeof x !== "number" || !Number.isFinite(x)) ||
      raw[0] < limits[0] ||
      raw[1] > limits[1] ||
      raw[0] > raw[1]
    )
      throw new RangeError("Invalid " + meta.description);
    return Object.freeze([raw[0], raw[1]] as const);
  };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "range",
    defaultValue: parse(value),
    parse,
  });
}
export function bitMaskParameter(value: number, meta: Metadata): Parameter<number> {
  const parse = (raw: unknown) => {
    if (typeof raw !== "number") throw new TypeError("Expected a bit mask");
    return integer(raw, 0, 0xffffffff, "mask");
  };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "bit-mask",
    defaultValue: parse(value),
    parse,
  });
}
export type ParameterCurve = readonly (readonly [number, number])[];
export function curveParameter(value: ParameterCurve, meta: Metadata): Parameter<ParameterCurve> {
  const parse = (raw: unknown): ParameterCurve => {
    if (!Array.isArray(raw) || !raw.length) throw new RangeError("Empty curve");
    let previous = -Infinity;
    return Object.freeze(
      raw.map((k: unknown) => {
        if (
          !Array.isArray(k) ||
          k.length !== 2 ||
          typeof k[0] !== "number" ||
          typeof k[1] !== "number" ||
          !Number.isFinite(k[0]) ||
          k[0] <= previous
        )
          throw new TypeError("Invalid curve knot");
        previous = k[0];
        return Object.freeze([k[0], finite(k[1], "curve value")] as const);
      }),
    );
  };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "curve",
    defaultValue: parse(value),
    parse,
  });
}
export function evaluateCurve(curve: ParameterCurve, x: number): number {
  finite(x, "curve argument");
  let lo = 0,
    hi = curve.length - 1;
  if (x <= curve[0]![0]) return curve[0]![1];
  if (x >= curve[hi]![0]) return curve[hi]![1];
  while (hi - lo > 1) {
    const mid = (lo + hi) >>> 1;
    if (curve[mid]![0] <= x) lo = mid;
    else hi = mid;
  }
  const [a, v] = curve[lo]!,
    [b, w] = curve[hi]!;
  return v + ((w - v) * (x - a)) / (b - a);
}
export function structuredParameter<S extends Schema>(
  schema: S,
  meta: Metadata,
): Parameter<Values<S>> {
  const fields = Object.freeze({ ...schema }),
    parse = (raw: unknown): Values<S> => {
      const r = stateRecord(raw);
      for (const k of Object.keys(r))
        if (!hasOwnKey(fields, k)) throw new RangeError("Unknown nested parameter " + k);
      const result: Record<string, unknown> = {};
      for (const [k, p] of Object.entries(fields))
        result[k] = hasOwnKey(r, k) ? p.parse(r[k]) : p.defaultValue;
      return Object.freeze(result) as Values<S>;
    };
  return Object.freeze({
    ...completeMetadata(meta),
    type: "structured",
    fields,
    defaultValue: parse({}),
    parse,
  });
}
