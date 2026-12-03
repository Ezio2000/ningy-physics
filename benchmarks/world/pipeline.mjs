import { createWorld3D, sphere, halfSpace3D } from "@ningy/physics";
import { measure, environment } from "../../tools/benchmark/sample.mjs";
import { performance } from "node:perf_hooks";
import { pathToFileURL } from "node:url";
export function benchmarkPipeline() {
  return ["engine", "stages", "events"].map((mode) => {
    const w = createWorld3D({ timeStep: 1 / 120, sleepingEnabled: false });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    for (let i = 0; i < 128; i++) w.createBody({ shape: sphere(0.2), position: [i, 0.2, 0] });
    if (mode !== "engine") w.startProfiling(() => performance.now());
    if (mode === "events") w.events.listen(() => {});
    const r = measure("pipeline." + mode, { spheres: 128, hz: 120 }, () => w.step());
    return { ...r, last: w.stepTimings, events: mode === "events" ? w.events.drain().length : 0 };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify({ environment: environment(), cases: benchmarkPipeline() }, null, 2));
