/**
 * Minimal benchmark harness. Each case runs `warmup` untimed iterations so
 * the JIT reaches steady state, then `samples` timed iterations; results are
 * reported as percentiles of per-iteration wall time. Heap growth across the
 * timed iterations hints at allocation in hot paths.
 */
export interface BenchmarkCase {
  readonly name: string;
  /** Builds the state for this case; its return value is passed to `run`. */
  setup(): unknown;
  /** One timed iteration. */
  run(state: unknown): void;
  readonly warmup?: number;
  readonly samples?: number;
  /** Work items per iteration, for throughput reporting (e.g. entities). */
  readonly items?: number;
  /** Releases resources of the state (workers) after the samples. */
  teardown?(state: unknown): void;
}

export interface BenchmarkResult {
  readonly name: string;
  readonly samples: number;
  readonly mean: number;
  readonly p50: number;
  readonly p95: number;
  readonly p99: number;
  readonly max: number;
  readonly itemsPerSecond: number | undefined;
  readonly heapDeltaMb: number;
}

function percentile(sorted: readonly number[], p: number): number {
  const index = Math.min(sorted.length - 1, Math.max(0, Math.ceil(p * sorted.length) - 1));
  return sorted[index]!;
}

export function runCase(benchmark: BenchmarkCase): BenchmarkResult {
  const state = benchmark.setup();
  const warmup = benchmark.warmup ?? 20;
  const samples = benchmark.samples ?? 100;
  for (let i = 0; i < warmup; i++) benchmark.run(state);
  const times: number[] = [];
  const heapBefore = process.memoryUsage().heapUsed;
  for (let i = 0; i < samples; i++) {
    const start = performance.now();
    benchmark.run(state);
    times.push(performance.now() - start);
  }
  const heapDeltaMb = (process.memoryUsage().heapUsed - heapBefore) / (1024 * 1024);
  benchmark.teardown?.(state);
  const sorted = [...times].sort((a, b) => a - b);
  const mean = times.reduce((sum, t) => sum + t, 0) / times.length;
  return {
    name: benchmark.name,
    samples,
    mean,
    p50: percentile(sorted, 0.5),
    p95: percentile(sorted, 0.95),
    p99: percentile(sorted, 0.99),
    max: sorted[sorted.length - 1]!,
    itemsPerSecond: benchmark.items === undefined ? undefined : (benchmark.items / mean) * 1000,
    heapDeltaMb,
  };
}

export function formatResults(results: readonly BenchmarkResult[]): string {
  const header = "| case | mean ms | p50 ms | p95 ms | p99 ms | max ms | items/s | heap Δ MB |";
  const rule = "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |";
  const rows = results.map(
    (r) =>
      `| ${r.name} | ${r.mean.toFixed(3)} | ${r.p50.toFixed(3)} | ${r.p95.toFixed(3)} | ${r.p99.toFixed(3)} | ${r.max.toFixed(3)} | ${
        r.itemsPerSecond === undefined ? "" : Math.round(r.itemsPerSecond).toLocaleString("en-US")
      } | ${r.heapDeltaMb.toFixed(2)} |`,
  );
  return [header, rule, ...rows].join("\n");
}
