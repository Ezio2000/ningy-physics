import { numberParameter, booleanParameter, type Values } from "@ningy/physics-config";
export const solverParameters = {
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
};
export type SolverSettings = Values<typeof solverParameters>;
