import { createWorld2D, ConstraintRegistry } from "@ningy/physics";
import { pathToFileURL } from "node:url";
const zero = [0, 0, 0];
export function rackWorld(count = 1) {
  const types = new ConstraintRegistry();
  types.register(
    "rack-and-pinion",
    1,
    (v) => {
      if (typeof v !== "number" || v <= 0) throw new TypeError("Expected a positive pitch radius");
      return v;
    },
    (radius, _frame, emit) =>
      emit({
        channel: 0,
        linearA: zero,
        angularA: [0, 0, radius],
        linearB: [-1, 0, 0],
        angularB: zero,
      }),
  );
  const world = createWorld2D(
      { timeStep: 1 / 120, gravity: [0, 0], sleepingEnabled: false },
      { constraintRegistry: types },
    ),
    pairs = [];
  for (let i = 0; i < count; i++) {
    const pinion = world.createBody({
        mass: 1,
        inertia: 2,
        angularVelocity: 3,
        position: [0, i * 2],
      }),
      rack = world.createBody({ mass: 2, position: [1, i * 2] });
    world.createConstraint({
      bodyA: pinion,
      bodyB: rack,
      type: "rack-and-pinion",
      parameters: 0.5,
    });
    pairs.push([pinion, rack]);
  }
  return { world, pairs };
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url) {
  const {
    world,
    pairs: [[pinion, rack]],
  } = rackWorld();
  world.step();
  console.log({
    pinionRadPerSecond: world.getBody(pinion).angularVelocity,
    rackMetersPerSecond: world.getBody(rack).velocity[0],
  });
}
