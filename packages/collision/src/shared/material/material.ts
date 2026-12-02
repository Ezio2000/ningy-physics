import { defineSchema, enumeration, float } from "@ningy/physics-config";

/** How the material values of two touching colliders combine. */
export type CombineMode = "average" | "geometric-mean" | "minimum" | "maximum" | "multiply";

const COMBINE_MODES = ["average", "geometric-mean", "minimum", "maximum", "multiply"] as const;

export function combineMaterialValues(a: number, b: number, mode: CombineMode): number {
  switch (mode) {
    case "average":
      return 0.5 * (a + b);
    case "geometric-mean":
      return Math.sqrt(a * b);
    case "minimum":
      return Math.min(a, b);
    case "maximum":
      return Math.max(a, b);
    case "multiply":
      return a * b;
  }
}

/**
 * Surface material of colliders. World-level values are the defaults for
 * new colliders; object-level overrides target one collider. The combine
 * modes are global so that every pair combines its values the same way.
 */
export const materialSchema = defineSchema("material", {
  density: float({
    default: 1000,
    min: 0,
    recommended: [10, 20000],
    unit: "kg/m^3 (3D), kg/m^2 (2D)",
    description:
      "Mass per unit volume (3D) or per unit area (2D) used to derive body mass properties.",
    scopes: ["world", "object"],
    update: "immediate",
  }),
  friction: float({
    default: 0.6,
    min: 0,
    recommended: [0, 1.5],
    display: [0, 2],
    description: "Coulomb friction coefficient.",
    scopes: ["world", "object"],
  }),
  restitution: float({
    default: 0,
    min: 0,
    max: 1,
    description: "Coefficient of restitution (0 inelastic, 1 elastic).",
    scopes: ["world", "object"],
  }),
  frictionCombine: enumeration(COMBINE_MODES, {
    default: "geometric-mean",
    description: "How the friction of two colliders combines.",
    scopes: ["world"],
  }),
  restitutionCombine: enumeration(COMBINE_MODES, {
    default: "maximum",
    description: "How the restitution of two colliders combines.",
    scopes: ["world"],
  }),
});
