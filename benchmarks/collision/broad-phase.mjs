import {
  SweepAndPrune,
  DynamicAabbTree,
  SpatialHash,
  UniformGrid,
  BvhBroadPhase,
  StaticDynamicPartition,
} from "@ningy/physics-collision";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export function benchmarkBroadPhases(n = 10000) {
  let seed = 987;
  const random = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 2 ** 32;
  const coord = () => Float64Array.from({ length: n }, () => random() * Math.cbrt(n) * 1.5),
    extent = () => new Float64Array(n).fill(0.5);
  const f = {
      x: coord(),
      y: coord(),
      z: coord(),
      extentX: extent(),
      extentY: extent(),
      extentZ: extent(),
      motion: Float64Array.from({ length: n }, (_, i) => (i % 10 === 0 ? 2 : 0)),
    },
    rows = Array.from({ length: n }, (_, i) => i);
  return [
    new SweepAndPrune(),
    new DynamicAabbTree(),
    new SpatialHash(),
    new UniformGrid(),
    new BvhBroadPhase(),
    new StaticDynamicPartition(),
  ].map((p) => {
    let pairs = 0;
    const sample = measure("broadphase." + p.constructor.name, { n, staticFraction: 0.9 }, () => {
      pairs = 0;
      p.pairs(f, rows, () => pairs++);
    });
    return { ...sample, pairs };
  });
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify({ environment: environment(), cases: benchmarkBroadPhases() }, null, 2),
  );
