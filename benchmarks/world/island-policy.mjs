import { createWorld2D } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkIslandSettings(n = 256) {
  return [0, Math.ceil(n / 32), n].map((anchors) => {
    const world = createWorld2D({ gravity: [0, 0], timeStep: 1 / 120 });
    const ids = Array.from({ length: n }, (_, i) =>
      world.createBody({ position: [i, 0], velocity: [0.2, 0] }),
    );
    for (let a = 0; a < anchors; a++)
      world.configureIsland(ids[Math.floor((a * n) / anchors)], { sleepDelay: 0.2 });
    const result = measure("islands.sleep-policy", { islands: n, anchors, hz: 120 }, () =>
      world.step(),
    );
    return { ...result, sleeping: world.sleepingBodyCount };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify({ environment: environment(), cases: benchmarkIslandSettings() }, null, 2),
  );
