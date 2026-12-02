import {
  enumParameter,
  numberParameter,
  booleanParameter,
  type Values,
} from "@ningy/physics-config";
const scalar = (v: number, max: number, description: string, unit: string) =>
  numberParameter(v, 0, max, { description, unit });
export const deformableParameters = {
  method: enumParameter(["xpbd", "pbd", "fem", "mass-spring", "shape-matching"] as const, "xpbd", {
    description: "Volumetric material model",
  }),
  youngModulus: scalar(2500, 1e12, "Young modulus", "Pa"),
  poissonRatio: scalar(0.3, 0.499, "Poisson ratio", "1"),
  stretchCompliance: scalar(1e-5, 1e6, "Principal stretch compliance", "1/Pa"),
  shearCompliance: scalar(1e-5, 1e6, "Shear compliance", "1/Pa"),
  volumeCompliance: scalar(1e-6, 1e6, "Volume compliance", "1/Pa"),
  stiffness: scalar(0.9, 1, "Per-step PBD or shape-matching stiffness", "1"),
  springStiffness: scalar(350, 1e12, "Edge spring stiffness", "N/m"),
  damping: scalar(1, 1e6, "Edge damping for mass springs", "N s/m"),
  pressure: numberParameter(0, -1e9, 1e9, { description: "Outward material pressure", unit: "Pa" }),
  drag: scalar(0, 1e6, "Velocity drag per unit mass", "1/s"),
  iterations: numberParameter(
    8,
    1,
    256,
    { description: "Projection sweeps per substep" },
    "integer",
  ),
  yieldStrain: scalar(0.12, 1e6, "Plastic yield strain", "1"),
  plasticRate: scalar(0, 1e6, "Plastic creep rate beyond yield", "1/s"),
  fractureEnabled: booleanParameter(false, { description: "Erode failed tetrahedra" }),
  fractureStrain: scalar(0.7, 1e6, "Element fracture strain", "1"),
  selfCollision: booleanParameter(false, {
    description: "Resolve nonadjacent vertex and surface triangle contact",
  }),
  collisionThickness: scalar(0.02, 1e4, "Self-contact clearance", "m"),
};
export type DeformableSettings = Values<typeof deformableParameters>;
