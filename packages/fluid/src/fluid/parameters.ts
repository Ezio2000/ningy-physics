import { enumParameter, numberParameter } from "@ningy/physics-config";
export const fluidParameters = {
  method: enumParameter(["sph", "pbf"] as const, "sph", { description: "Fluid solver" }),
  smoothingRadius: numberParameter(0.2, 1e-6, 1e6, {
    description: "Kernel support radius",
    unit: "m",
  }),
  restDensity: numberParameter(1000, 1e-9, 1e12, {
    description: "Rest mass density",
    unit: "kg/m³",
  }),
  pressureStiffness: numberParameter(20, 0, 1e12, {
    description: "Pressure derivative with respect to density",
    unit: "m²/s²",
  }),
  viscosity: numberParameter(0.01, 0, 1e9, { description: "Dynamic viscosity", unit: "Pa s" }),
  densityIterations: numberParameter(
    4,
    1,
    128,
    { description: "PBF density iterations" },
    "integer",
  ),
  densityCompliance: numberParameter(0, 0, 1e9, { description: "Density constraint compliance" }),
  relaxation: numberParameter(0.5, 0.01, 1, { description: "Jacobi density relaxation" }),
};
