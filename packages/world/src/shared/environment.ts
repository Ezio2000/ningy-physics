import { enumParameter, numberParameter, type Parameter } from "@ningy/physics-config";
import { stateRecord, stateArray } from "@ningy/physics-core";
export const environmentParameters = {
  simulationMode: enumParameter(["realtime", "manual"] as const, "realtime", {
    description: "Advance from the host clock or by explicit ticks",
  }),
  determinismMode: enumParameter(["native", "ordered"] as const, "native", {
    description: "Contact traversal in broad-phase order or stable entity order",
  }),
  boundsPolicy: enumParameter(["report", "clamp"] as const, "report", {
    description: "Report or constrain centers outside world bounds",
  }),
  lengthScale: numberParameter(1, 1e-12, 1e12, { description: "Meters per host length unit" }),
  massScale: numberParameter(1, 1e-12, 1e12, { description: "Kilograms per host mass unit" }),
  timeUnitScale: numberParameter(1, 1e-12, 1e12, { description: "Seconds per host clock unit" }),
};
export interface WorldBounds<V extends readonly number[]> {
  readonly min: V;
  readonly max: V;
}
export function boundsParameter<V extends readonly number[]>(
  dimension: number,
): Parameter<WorldBounds<V> | null> {
  return {
    type: "structure",
    description: "Center-of-mass world bounds in meters; null is unbounded",
    defaultValue: null,
    parse(value) {
      if (value === null) return null;
      const s = stateRecord(value),
        min = stateArray(s.min),
        max = stateArray(s.max);
      if (
        min.length !== dimension ||
        max.length !== dimension ||
        min.some(
          (n, i) =>
            typeof n !== "number" ||
            !Number.isFinite(n) ||
            typeof max[i] !== "number" ||
            !Number.isFinite(max[i]) ||
            n >= (max[i] as number),
        )
      )
        throw new RangeError("Invalid world bounds");
      return Object.freeze({
        min: Object.freeze([...min]) as unknown as V,
        max: Object.freeze([...max]) as unknown as V,
      });
    },
  };
}
