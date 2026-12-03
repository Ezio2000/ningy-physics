import { createWorld3D } from "@ningy/physics";
import { measure, environment } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkPrecision() {
  return ["float64", "mixed", "float32"].map((storagePrecision) => {
    const n = 1000,
      w = createWorld3D({
        gravity: [0, -10, 0],
        timeStep: 1 / 120,
        memory: { storagePrecision, initialBodyCapacity: n },
        sleepingEnabled: false,
      });
    const ids = Array.from({ length: n }, (_, i) =>
      w.createBody({ position: [1e6 + i, 10, 0], velocity: [0.3, 0, 0] }),
    );
    const r = measure("rigid." + storagePrecision, { bodies: n, hz: 120, initialX: 1e6 }, () =>
      w.step(),
    );
    const t = w.time,
      v = w.getBody(ids[0]);
    return {
      ...r,
      bodyBytes: w.bufferStatistics.bodies.usedBytes,
      horizontalError: Math.abs(v.position[0] - (1e6 + t * 0.3)),
      verticalError: Math.abs(v.position[1] - (10 - 5 * t * (t + 1 / 120))),
    };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify({ environment: environment(), cases: benchmarkPrecision() }, null, 2));
