import { enumParameter, numberParameter, type Parameter } from "@ningy/physics-config";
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
  swingLimit: numberParameter(Math.PI / 4, 0, Math.PI, {
    description: "Maximum cone swing angle",
    unit: "rad",
  }),
  ratio: numberParameter(1, -Number.MAX_VALUE, Number.MAX_VALUE, {
    description: "Transmission coordinate ratio",
  }),
  frequency: numberParameter(0, 0, 1e7, { description: "Natural spring frequency", unit: "Hz" }),
  dampingRatio: numberParameter(1, 0, 1e7, { description: "Fraction of critical damping" }),
  stiffness: numberParameter(0, 0, Number.MAX_VALUE, {
    description: "Spring stiffness",
    unit: "N/m",
  }),
  breakTorque: { ...cap, description: "Break torque, or unlimited", unit: "N m" },
  priority: numberParameter(0, 0, 65535, { description: "Joint solve order" }, "integer"),
};

const coordinate = (unit: string, description: string) =>
  numberParameter(0, -Number.MAX_VALUE, Number.MAX_VALUE, { unit, description });
function axisSchema(unit: string) {
  return {
    mode: enumParameter(["free", "limited", "locked"] as const, "free", {
      description: "Coordinate freedom",
    }),
    lower: coordinate(unit, "Lower coordinate limit"),
    upper: coordinate(unit, "Upper coordinate limit"),
    target: coordinate(unit, "Lock coordinate"),
  };
}
function driveSchema(angular: boolean) {
  const unit = angular ? "rad" : "m",
    effort = angular ? "N·m" : "N";
  return {
    position: coordinate(unit, "Servo target position"),
    velocity: coordinate(unit + "/s", "Motor target velocity"),
    maximum: {
      type: "limit",
      unit: effort,
      description: "Maximum motor effort, or unlimited",
      defaultValue: Infinity,
      parse(v: unknown) {
        if (v === Infinity || v === null || v === "unlimited") return Infinity;
        if (typeof v !== "number" || !Number.isFinite(v) || v < 0)
          throw new RangeError("Invalid maximum motor effort");
        return v;
      },
    },
    frequency: jointParameters.frequency,
    dampingRatio: jointParameters.dampingRatio,
    stiffness: numberParameter(0, 0, Number.MAX_VALUE, {
      unit: effort + "/" + unit,
      description: "Drive spring stiffness",
    }),
    damping: numberParameter(0, 0, Number.MAX_VALUE, {
      unit: effort + "·s/" + unit,
      description: "Drive damping",
    }),
  };
}
export const linearAxisParameters = axisSchema("m"),
  angularAxisParameters = axisSchema("rad");
export const linearDriveParameters = driveSchema(false),
  angularDriveParameters = driveSchema(true);
