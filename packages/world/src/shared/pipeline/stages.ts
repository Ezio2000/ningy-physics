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
  broadPhase: "physics.broad-phase",
  narrowPhase: "physics.narrow-phase",
  prepareConstraints: "physics.prepare-constraints",
  solveVelocities: "physics.solve-velocities",
  integratePositions: "physics.integrate-positions",
  solvePositions: "physics.solve-positions",
  continuous: "physics.continuous",
  /**
   * Refreshes collider poses and broad-phase bounds from the final body
   * poses of the substep: queries between steps and the next substep's
   * broad phase both read them.
   */
  collisionBounds: "physics.collision-bounds",
  sleep: "physics.sleep",
  finalize: "physics.finalize",
} as const;
