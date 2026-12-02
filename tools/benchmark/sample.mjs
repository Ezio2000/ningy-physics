import { performance } from "node:perf_hooks";
import { cpus, release, platform, arch, totalmem } from "node:os";

export function environment() {
  return {
    cpu: cpus()[0]?.model,
    os: platform() + " " + release() + " " + arch(),
    memoryGiB: totalmem() / 2 ** 30,
    node: process.version,
    v8: process.versions.v8,
  };
}

/** Report nearest-rank percentiles without rounding the recorded samples. */
export function measure(name, parameters, operation, warmup = 12, repetitions = 40) {
  for (let i = 0; i < warmup; i++) operation();
  const samples = [];
  for (let i = 0; i < repetitions; i++) {
    const begin = performance.now();
    operation();
    samples.push(performance.now() - begin);
  }
  return summarize(name, parameters, samples, warmup);
}
export async function measureAsync(name, parameters, operation, warmup = 12, repetitions = 40) {
  for (let i = 0; i < warmup; i++) await operation();
  const samples = [];
  for (let i = 0; i < repetitions; i++) {
    const start = performance.now();
    await operation();
    samples.push(performance.now() - start);
  }
  return summarize(name, parameters, samples, warmup);
}
function summarize(name, parameters, samples, warmup) {
  const repetitions = samples.length;
  const sorted = [...samples].sort((a, b) => a - b);
  const quantile = (p) => sorted[Math.ceil(p * sorted.length) - 1];
  return {
    name,
    parameters,
    warmup,
    repetitions,
    p50: quantile(0.5),
    p95: quantile(0.95),
    p99: quantile(0.99),
    samples,
  };
}
