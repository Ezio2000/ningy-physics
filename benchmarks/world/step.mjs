import { createWorld3D, sphere, halfSpace3D } from "@ningy/physics";
import { measure } from "../../tools/benchmark/sample.mjs";

/** Spatially separated spheres resting on the same half-space give a repeatable n-contact workload. */
export function benchmarkWorld(count, hz = 60, preset = "default") {
  const world = createWorld3D({ timeStep: 1 / hz, sleepingEnabled: false });
  world.applyPreset(preset);
  world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const shape = sphere(0.5);
  for (let i = 0; i < count; i++) world.createBody({ shape, position: [2 * i, 0.5, 0] });
  const result = measure("world.support", { dynamicBodies: count, hz, preset }, () => world.step());
  if (world.contactCount !== count) throw new Error("Scene lost a support contact");
  return result;
}
