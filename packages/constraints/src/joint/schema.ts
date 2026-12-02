import { numberParameter, type Parameter } from "@ningy/physics-config";
import { positive } from "@ningy/physics-core";
const cap: Parameter<number> = {
  type: "limit",
  description: "Break force, or unlimited",
  unit: "N",
  defaultValue: Infinity,
  parse(v) {
    if (v === null || v === "unlimited" || v === Infinity) return Infinity;
    if (typeof v !== "number") throw new TypeError("Expected break force");
    return positive(v, "break force");
  },
};
export const distanceJointParameters = {
  length: numberParameter(1, Number.MIN_VALUE, Number.MAX_VALUE, {
    description: "Rest length",
    unit: "m",
  }),
  compliance: numberParameter(0, 0, Number.MAX_VALUE, {
    description: "Axial compliance",
    unit: "m/N",
  }),
  damping: numberParameter(0, 0, Number.MAX_VALUE, {
    description: "Axial velocity damping",
    unit: "1/s",
  }),
  breakForce: cap,
};
export const jointParameters = {
  ...distanceJointParameters,
  frequency: numberParameter(0, 0, 1e7, { description: "Natural spring frequency", unit: "Hz" }),
  dampingRatio: numberParameter(1, 0, 1e7, { description: "Fraction of critical damping" }),
  stiffness: numberParameter(0, 0, Number.MAX_VALUE, {
    description: "Spring stiffness",
    unit: "N/m",
  }),
  breakTorque: { ...cap, description: "Break torque, or unlimited", unit: "N m" },
  priority: numberParameter(0, 0, 65535, { description: "Joint solve order" }, "integer"),
};
