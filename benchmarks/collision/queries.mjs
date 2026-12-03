import { createWorld3D, sphere } from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkQueries(side = 100) {
  const world = createWorld3D({ gravity: [0, 0, 0] }),
    n = side * side,
    shape = sphere(0.4);
  for (let i = 0; i < n; i++)
    world.createBody({
      type: "static",
      shape,
      position: [2 * (i % side), 2 * Math.floor(i / side), 0],
    });
  const requests = Array.from({ length: 256 }, (_, i) => {
    const k = (i * 9973) % n;
    return {
      kind: "ray",
      origin: [(k % side) * 2, Math.floor(k / side) * 2, 4],
      direction: [0, 0, -1],
      limit: 8,
    };
  });
  let count = 0;
  const result = measure("query.rays", { colliders: n, queries: requests.length }, () => {
    count = world.queries.batch(requests).filter(Boolean).length;
  });
  if (count !== requests.length) throw new Error("Query lost target");
  return {
    ...result,
    queriesPerSecond: (requests.length * 1000) / result.p50,
    statistics: world.queryStatistics,
  };
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify({ environment: environment(), cases: [benchmarkQueries()] }, null, 2));
