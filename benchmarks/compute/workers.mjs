import { javascriptBackend } from "@ningy/physics-compute";
import { nodePool } from "../../examples/compute/node-pool.mjs";
import { measureAsync } from "../../tools/benchmark/sample.mjs";
export async function benchmarkWorkers(count) {
  const p = {
      x: new Float64Array(count),
      y: new Float64Array(count),
      vx: Float64Array.from({ length: count }, (_, i) => (i % 7) * 0.01),
      vy: new Float64Array(count).fill(-0.125),
    },
    ref = { ...p, x: p.x.slice(), y: p.y.slice() },
    m = Float64Array.from({ length: count }, (_, i) => (i % 17 ? 1 : 0)),
    pool = nodePool({ workerCount: 3, batchSize: 1024, parallelThreshold: 0 });
  try {
    const r = await measureAsync("compute.workers", { count, workers: 3, batchSize: 1024 }, () =>
      pool.advance(p, count, 1 / 120, m),
    );
    for (let i = 0; i < r.repetitions + r.warmup; i++)
      javascriptBackend.advance(ref, count, 1 / 120, m);
    let maxError = 0;
    for (let i = 0; i < count; i++)
      maxError = Math.max(maxError, Math.abs(ref.x[i] - p.x[i]), Math.abs(ref.y[i] - p.y[i]));
    if (maxError !== 0) throw new Error("Worker integration diverged");
    return { ...r, maxError, scheduling: pool.statistics() };
  } finally {
    await pool.dispose();
  }
}
