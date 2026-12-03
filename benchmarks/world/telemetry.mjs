import { performance, PerformanceObserver } from "node:perf_hooks";
import {
  createWorld3D,
  sphere,
  halfSpace3D,
  WorldProfiler,
  visitDebugGeometry,
} from "@ningy/physics";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
export async function benchmarkTelemetry() {
  const w = createWorld3D({
    timeStep: 1 / 120,
    sleepingEnabled: false,
    collision: { broadPhaseStrategy: "dynamic-aabb-tree" },
  });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  for (let i = 0; i < 256; i++) w.createBody({ position: [i, 0.25, 0], shape: sphere(0.25) });
  const pauses = [],
    record = (list) => {
      for (const e of list) pauses.push(e.duration);
    },
    observer = new PerformanceObserver((list) => record(list.getEntries()));
  observer.observe({ entryTypes: ["gc"] });
  w.startProfiling(() => performance.now());
  const profiler = new WorldProfiler(w);
  for (let i = 0; i < 100; i++) {
    w.step();
    profiler.sample();
  }
  const heapStart = process.memoryUsage();
  let segments = 0;
  const dynamics = measure("telemetry.sample", { bodies: 257, hz: 120 }, () => {
      w.step();
      profiler.sample();
    }),
    geometry = measure("debug.geometry", { bodies: 257, hz: 120 }, () => {
      segments = 0;
      visitDebugGeometry(w, () => segments++, { layers: ["shape", "contact", "bvh", "island"] });
    }),
    heapEnd = process.memoryUsage(),
    metrics = profiler.sample();
  await new Promise((resolve) => setImmediate(resolve));
  await new Promise((resolve) => setImmediate(resolve));
  record(observer.takeRecords());
  observer.disconnect();
  return {
    environment: environment(),
    cases: [dynamics, geometry],
    segments,
    heapStart,
    heapEnd,
    gcPausesMs: pauses,
    metrics,
  };
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(JSON.stringify(await benchmarkTelemetry(), null, 2));
