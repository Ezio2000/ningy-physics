import { numberParameter, vectorParameter, type Parameter } from "@ningy/physics-config";
import { type Vector2, type Vector3, type Symmetric3 } from "@ningy/physics-math";
import { validateInertia3D } from "../d3/inertia.js";

const positive = (unit: string, description: string) =>
  numberParameter(1, Number.MIN_VALUE, Number.MAX_VALUE, {
    unit,
    description,
    scopes: ["group", "object"],
  });
const mass = positive("kg", "Mass when specified directly");
const scalarInertia = positive("kg·m²", "Inertia about the center of mass");
export const planarMassParameters = {
  mass,
  density: positive("kg/m²", "Mass per area"),
  inertia: scalarInertia,
  centerOfMass: vectorParameter([0, 0] as Vector2, {
    unit: "m",
    description: "Local center, inferred from geometry until overridden",
  }),
};
const spatialInertia: Parameter<number | Symmetric3> = {
  type: "tensor",
  unit: "kg·m²",
  description: "Principal scalar or symmetric tensor xx, yy, zz, xy, xz, yz",
  defaultValue: Object.freeze([1, 1, 1, 0, 0, 0] as const),
  parse(value) {
    if (typeof value === "number") return scalarInertia.parse(value);
    if (
      !Array.isArray(value) ||
      value.length !== 6 ||
      value.some((x) => typeof x !== "number" || !Number.isFinite(x))
    )
      throw new RangeError("Expected six finite inertia components");
    const tensor = Object.freeze([...value]) as unknown as Symmetric3;
    validateInertia3D(tensor);
    return tensor;
  },
};
export const spatialMassParameters = {
  mass,
  density: positive("kg/m³", "Mass per volume"),
  inertia: spatialInertia,
  centerOfMass: vectorParameter([0, 0, 0] as Vector3, {
    unit: "m",
    description: "Local center, inferred from geometry until overridden",
  }),
};
