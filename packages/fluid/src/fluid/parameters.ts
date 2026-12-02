import { withNumericGuides } from "@ningy/physics-config";
import { enumParameter, numberParameter } from "@ningy/physics-config";
export const fluidParameters = withNumericGuides(
  {
    kernel: enumParameter(["poly6", "wendland-c2", "cubic-spline"] as const, "poly6", {
      description: "Normalized density kernel",
    }),
    neighborSearchRadius: numberParameter(0, 0, 1e6, {
      description: "Neighbor cutoff (zero uses kernel support)",
      unit: "m",
    }),
    maximumNeighbors: numberParameter(
      0,
      0,
      65535,
      { description: "Symmetric neighbor cap per particle (zero is unlimited)" },
      "integer",
    ),
    boundaryFriction: numberParameter(0.2, 0, Number.MAX_VALUE, {
      description: "Default wall Coulomb friction coefficient",
    }),
    surfaceTension: numberParameter(0, 0, 1e7, {
      description: "Pair cohesion surface energy",
      unit: "N/m",
    }),
    vorticityStrength: numberParameter(0, 0, 1e6, {
      description: "Vorticity confinement rate",
      unit: "1/s",
    }),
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
    densityCompliance: numberParameter(0, 0, 1e9, {
      description: "Density constraint compliance",
      unit: "1/(N·m)",
    }),
    relaxation: numberParameter(0.5, 0.01, 1, { description: "Jacobi density relaxation" }),
  },
  {
    restDensity: [[500, 1500], [10, 2500], 1],
    smoothingRadius: [[0.05, 0.4], [0.001, 1], 0.001],
    viscosity: [[0, 0.1], [0, 1], 0.001],
    surfaceTension: [[0, 0.1], [0, 1], 0.001],
    vorticityStrength: [[0, 2], [0, 10], 0.01],
    maximumNeighbors: [[0, 64], [0, 128], 1],
    neighborSearchRadius: [[0, 0.4], [0, 1], 0.001],
    boundaryFriction: [[0, 0.8], [0, 2], 0.01],
    densityIterations: [[2, 8], [1, 20], 1],
    densityCompliance: [[0, 0.00001], [0, 0.001], 0.000001],
    relaxation: [[0.25, 1], [0.05, 1], 0.01],
  },
);
