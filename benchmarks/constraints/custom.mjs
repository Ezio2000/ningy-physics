import { rackWorld } from "../../examples/constraints/rack.mjs";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkConstraints(count = 100) {
  const { world, pairs } = rackWorld(count);
  const sample = measure("constraint.rack", { constraints: count, hz: 120 }, () => {
    for (const [id] of pairs) world.applyTorque(id, 2);
    world.step();
  });
  const error = Math.max(
    ...pairs.map(([a, b]) =>
      Math.abs(0.5 * world.getBody(a).angularVelocity - world.getBody(b).velocity[0]),
    ),
  );
  return { ...sample, maxSpeedError: error, rowsPerSecond: (1000 * count) / sample.p50 };
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify({ environment: environment(), cases: [benchmarkConstraints()] }, null, 2),
  );
