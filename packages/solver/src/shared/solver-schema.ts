import { boolean, defineSchema, enumeration, float, integer } from "@ningy/physics-config";

/** Contact solver parameters (world or system level). */
export const solverSchema = defineSchema("solver", {
  strategy: enumeration(["sequential-impulse"], {
    default: "sequential-impulse",
    description: "Contact solver algorithm.",
    update: "restart",
  }),
  velocityIterations: integer({
    default: 8,
    min: 1,
    max: 255,
    recommended: [4, 20],
    description: "Gauss–Seidel sweeps over velocity constraints per step.",
  }),
  positionIterations: integer({
    default: 3,
    min: 0,
    max: 255,
    recommended: [1, 8],
    description:
      "Nonlinear Gauss–Seidel sweeps that remove penetration; 0 disables position correction.",
  }),
  warmStarting: boolean({
    default: true,
    description: "Start each step from the previous step's impulses.",
  }),
  warmStartFactor: float({
    default: 1,
    min: 0,
    max: 1,
    description: "Fraction of the previous impulses applied when warm starting.",
  }),
  baumgarte: float({
    default: 0.2,
    min: 0,
    max: 1,
    recommended: [0.1, 0.3],
    description: "Fraction of the penetration removed per position iteration.",
  }),
  penetrationSlop: float({
    default: 0.005,
    min: 0,
    recommended: [0.001, 0.02],
    unit: "m",
    description: "Penetration tolerated without correction; prevents jitter at rest.",
  }),
  maxCorrection: float({
    default: 0.2,
    min: 0,
    unit: "m",
    description: "Largest position correction per contact per iteration.",
  }),
  angularSlop: float({
    default: (2 * Math.PI) / 180,
    min: 0,
    unit: "rad",
    description: "Joint angular error tolerated without position correction.",
  }),
  maxAngularCorrection: float({
    default: (8 * Math.PI) / 180,
    min: 0,
    unit: "rad",
    description: "Largest joint angular correction per position iteration.",
  }),
  restitutionThreshold: float({
    default: 1,
    min: 0,
    unit: "m/s",
    description: "Approach speed below which collisions are treated as inelastic.",
  }),
  blockSolving: boolean({
    default: true,
    description:
      "2D: solve the two normal constraints of a two-point manifold together as an exact 2×2 block.",
  }),
  frictionModel: enumeration(["cone", "pyramid"], {
    default: "cone",
    description:
      "Friction clamping: isotropic circular cone, or independent clamping per tangent (pyramid).",
  }),
});

/** Resolved solver settings read by solver kernels. */
export interface ContactSolverSettings {
  readonly velocityIterations: number;
  readonly positionIterations: number;
  readonly baumgarte: number;
  readonly penetrationSlop: number;
  readonly maxCorrection: number;
  readonly restitutionThreshold: number;
  readonly frictionModel: "cone" | "pyramid";
  readonly blockSolving: boolean;
}
