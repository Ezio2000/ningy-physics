/**
 * Names of the built-in simulation stages in execution order (2D and 3D). Extension
 * stages are ordinary ECS systems added to `world.pipeline` with `after` /
 * `before` constraints referring to these names, e.g. a buoyancy stage with
 * `after: [STAGE.forces], before: [STAGE.integrateVelocities]`.
 */
export const STAGE = {
  configuration: "physics.configuration",
  forces: "physics.forces",
  integrateVelocities: "physics.integrate-velocities",
  collisionBounds: "physics.collision-bounds",
  broadPhase: "physics.broad-phase",
  narrowPhase: "physics.narrow-phase",
  prepareConstraints: "physics.prepare-constraints",
  solveVelocities: "physics.solve-velocities",
  integratePositions: "physics.integrate-positions",
  solvePositions: "physics.solve-positions",
  continuous: "physics.continuous",
  sleep: "physics.sleep",
  finalize: "physics.finalize",
} as const;
