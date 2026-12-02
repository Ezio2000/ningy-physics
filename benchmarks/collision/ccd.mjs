import { createWorld3D, sphere, box3D } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkCcd() {
  return ["discrete", "speculative", "sweep"].map((ccdMode) => {
    const w = createWorld3D({ ccdMode, gravity: [0, 0, 0], timeStep: 0.02 });
    w.createBody({ type: "static", shape: box3D([0.01, 100, 1]) });
    const bodies = Array.from({ length: 32 }, (_, i) =>
      w.createBody({ shape: sphere(0.1), position: [-2, i, 0], velocity: [200, 0, 0] }),
    );
    const result = measure("ccd." + ccdMode, { spheres: 32, speed: 200, hz: 50 }, () => {
      bodies.forEach((b, i) => {
        w.setPosition(b, [-2, i, 0]);
        w.setLinearVelocity(b, [200, 0, 0]);
      });
      w.step();
    });
    return {
      ...result,
      passed: bodies.filter((b) => w.getBody(b).position[0] > 0).length,
      predictions: w.speculativeContacts,
      toi: w.toiEvents,
      clamped: w.ccdClampedTime,
    };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify({ environment: environment(), cases: benchmarkCcd() }, null, 2));
