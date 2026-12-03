import type { PhysicsWorld2D, PhysicsWorld3D } from "@ningy/physics-world";
/** Sample finite-mass mechanical state. Use outside the solver loop, at the desired reporting frequency. */
export function sampleWorld(world: PhysicsWorld2D | PhysicsWorld3D) {
  const gravity = world.configuration.resolve().gravity,
    momentum = Array<number>(gravity.length).fill(0);
  const angular = [0, 0, 0];
  let kineticEnergy = 0,
    potentialEnergy = 0,
    maxPenetration = 0,
    dynamicBodies = 0,
    contactConstraints = 0;
  for (const id of world.getBodyIds()) {
    const { inverseMass, gravityFactor } = world.getMassProperties(id);
    if (inverseMass === 0) continue;
    dynamicBodies++;
    const state = world.getBody(id),
      mass = 1 / inverseMass;
    for (let i = 0; i < gravity.length; i++) {
      const v = state.velocity[i]!;
      momentum[i] = momentum[i]! + mass * v;
      kineticEnergy += 0.5 * mass * v * v;
      potentialEnergy -= mass * gravityFactor * gravity[i]! * state.position[i]!;
    }
    const w = state.angularVelocity,
      l = world.getAngularMomentum(id);
    if (typeof l === "number" && typeof w === "number") {
      kineticEnergy += 0.5 * l * w;
      angular[2] =
        angular[2]! +
        l +
        mass * (state.position[0] * state.velocity[1] - state.position[1] * state.velocity[0]);
    } else if (typeof l !== "number" && typeof w !== "number") {
      kineticEnergy += 0.5 * (l[0] * w[0] + l[1] * w[1] + l[2] * w[2]);
      for (let i = 0; i < 3; i++) {
        const j = (i + 1) % 3,
          k = (i + 2) % 3;
        angular[i] =
          angular[i]! +
          l[i]! +
          mass *
            (state.position[j]! * state.velocity[k]! - state.position[k]! * state.velocity[j]!);
      }
    }
  }
  for (const contact of world.getContacts())
    if (!contact.sensor) {
      maxPenetration = Math.max(maxPenetration, contact.penetration);
      contactConstraints++;
    }
  return {
    colliders: world.colliderCount,
    buffers: world.bufferStatistics,
    timings: world.stepTimings,
    parameterChanges: world.configuration.parameters.committedTransactions,
    bodies: world.bodyCount,
    dynamicBodies,
    activeBodies: dynamicBodies - world.sleepingBodyCount,
    sleepingBodies: world.sleepingBodyCount,
    islands: world.islandCount,
    contacts: world.contactCount,
    solver: world.solverStatistics,
    candidates: world.candidateCount,
    joints: world.jointCount,
    constraints: world.jointCount + contactConstraints,
    kineticEnergy,
    potentialEnergy,
    linearMomentum: momentum,
    angularMomentum: gravity.length === 2 ? angular[2]! : angular,
    maxPenetration,
    maxJointError: world.maxJointError(),
    speculativeContacts: world.speculativeContacts,
    toiEvents: world.toiEvents,
    ccdClampedTime: world.ccdClampedTime,
  };
}
