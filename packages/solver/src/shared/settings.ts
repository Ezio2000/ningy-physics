import { withNumericGuides } from "@ningy/physics-config";
import {
  enumParameter,
  numberParameter,
  booleanParameter,
  type Values,
} from "@ningy/physics-config";
export const advancedSolverParameters = withNumericGuides(
  {
    solverStrategy: enumParameter(["pgs", "jacobi", "tgs"] as const, "pgs", {
      description: "Rigid constraint solver",
    }),
    temporalSubsteps: numberParameter(
      4,
      2,
      64,
      { description: "TGS time slices per integration substep" },
      "integer",
    ),
    temporalIterations: numberParameter(
      1,
      1,
      32,
      { description: "TGS velocity sweeps per slice" },
      "integer",
    ),
    relaxation: numberParameter(1, 0.01, 1, { description: "Projected row relaxation factor" }),
    convergenceThreshold: numberParameter(0, 0, 1e3, {
      description: "Stop at projected velocity residual (zero runs fixed iterations)",
      unit: "m/s",
    }),
    splitImpulse: booleanParameter(true, {
      description: "Correct displacement independently of physical velocity",
    }),
    baumgarteFactor: numberParameter(0.2, 0, 1, {
      description: "Fractional velocity bias for constraint drift",
    }),
    maximumBiasVelocity: numberParameter(10, 0, 1e8, {
      description: "Maximum stabilization velocity",
      unit: "m/s",
    }),
    contactCompliance: numberParameter(0, 0, 1e6, {
      description: "Contact normal compliance",
      unit: "m/N",
    }),
    shockPropagation: booleanParameter(false, {
      description: "Scale support mass in position stabilization",
    }),
    shockFactor: numberParameter(0.25, 0.001, 1, {
      description: "Effective inverse mass of a supporting body during shock stabilization",
    }),
    frictionModel: enumParameter(["cone", "pyramid", "none"] as const, "cone", {
      description: "Coulomb tangent projection",
    }),
    restitutionModel: enumParameter(["newton", "none"] as const, "newton", {
      description: "Normal impact restitution model",
    }),
  },
  {
    temporalSubsteps: [[2, 8], [2, 16], 1],
    temporalIterations: [[1, 4], [1, 12], 1],
    baumgarteFactor: [[0.1, 0.3], [0, 1], 0.01],
    convergenceThreshold: [[0, 0.001], [0, 0.02], 0.00001],
    relaxation: [[0.5, 1], [0.1, 1], 0.02],
    maximumBiasVelocity: [[2, 12], [0, 50], 0.1],
    contactCompliance: [[0, 0.001], [0, 0.01], 0.00001],
    shockFactor: [[0.1, 0.5], [0.001, 1], 0.01],
  },
);
export const solverParameters = withNumericGuides(
  {
    ...advancedSolverParameters,
    velocityIterations: numberParameter(
      8,
      1,
      256,
      { description: "Velocity iterations", updatePolicy: "next-step" },
      "integer",
    ),
    positionIterations: numberParameter(
      4,
      0,
      256,
      { description: "Position iterations", updatePolicy: "next-step" },
      "integer",
    ),
    blockSolving: booleanParameter(true, {
      description: "Solve coupled manifold normal impulses",
      updatePolicy: "next-step",
    }),
    warmStarting: booleanParameter(true, {
      description: "Reuse contact impulses",
      updatePolicy: "next-step",
    }),
    warmStartFactor: numberParameter(1, 0, 1, { description: "Fraction of the previous impulse" }),
    penetrationSlop: numberParameter(0.001, 0, Number.MAX_VALUE, {
      description: "Allowed penetration",
      unit: "m",
    }),
    positionCorrection: numberParameter(0.8, 0, 1, {
      description: "Fraction of penetration removed per iteration",
    }),
    maxCorrection: numberParameter(0.2, 0, Number.MAX_VALUE, {
      description: "Maximum correction per iteration",
      unit: "m",
    }),
    restitutionThreshold: numberParameter(1, 0, Number.MAX_VALUE, {
      description: "Minimum restitution approach speed",
      unit: "m/s",
    }),
  },
  {
    velocityIterations: [[4, 20], [1, 48], 1],
    positionIterations: [[2, 8], [0, 24], 1],
    warmStartFactor: [[0.7, 1], [0, 1], 0.01],
    positionCorrection: [[0.25, 0.85], [0, 1], 0.01],
    penetrationSlop: [[0.0005, 0.005], [0, 0.05], 0.0001],
    maxCorrection: [[0.02, 0.2], [0, 1], 0.01],
    restitutionThreshold: [[0.2, 2], [0, 8], 0.05],
  },
);
export type SolverSettings = Values<typeof solverParameters>;
