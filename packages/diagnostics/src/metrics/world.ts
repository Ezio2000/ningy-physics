import type { PhysicsWorld2D, PhysicsWorld3D } from "@ningy/physics-world";
/** Sample finite-mass mechanical state. Use outside the solver loop, at the desired reporting frequency. */
export function sampleWorld(world: PhysicsWorld2D | PhysicsWorld3D) {
  const gravity = world.configuration.resolve().gravity,
    momentum = Array<number>(gravity.length).fill(0);
  let kineticEnergy = 0,
    potentialEnergy = 0,
    maxPenetration = 0,
    dynamicBodies = 0;
  for (const id of world.getBodyIds()) {
    const { inverseMass, inverseInertia, gravityFactor } = world.getMassProperties(id);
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
    const w = state.angularVelocity;
    kineticEnergy +=
      (0.5 * (typeof w === "number" ? w * w : w[0] * w[0] + w[1] * w[1] + w[2] * w[2])) /
      inverseInertia;
  }
  for (const contact of world.getContacts())
    if (!contact.sensor) maxPenetration = Math.max(maxPenetration, contact.penetration);
  return {
    bodies: world.bodyCount,
    dynamicBodies,
    contacts: world.contactCount,
    candidates: world.candidateCount,
    joints: world.jointCount,
    kineticEnergy,
    potentialEnergy,
    linearMomentum: momentum,
    maxPenetration,
    maxJointError: world.maxJointError(),
    toiEvents: world.toiEvents,
    ccdClampedTime: world.ccdClampedTime,
  };
}
