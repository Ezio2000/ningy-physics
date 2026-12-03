import type { ConfigurationDocument, ConfigurationStore } from "@ningy/physics-config";
import { type Clock, defaultClock } from "@ningy/physics-world";
import { percentile } from "../profiler/stage-profiler.js";
import type { MetricFunction, MetricSummary } from "../monitor/world-monitor.js";

/** The world features the lab drives; both physics worlds satisfy it. */
export interface LabWorld {
  simulate(): void;
  readonly configuration: ConfigurationStore;
}

/** One configuration to evaluate: presets and / or direct configuration. */
export interface LabVariant<W> {
  readonly name: string;
  /** Presets applied before `configure` (replacing the scene's presets). */
  readonly preset?: string | readonly string[];
  /** Applies explicit configuration, e.g. `(world) => world.configure({ ... })`. */
  readonly configure?: (world: W) => void;
}

export interface LabOptions<W extends LabWorld> {
  /** Builds a fresh scene; called once per variant, so it must be deterministic. */
  readonly scene: () => W;
  readonly variants: readonly LabVariant<W>[];
  /** Fixed steps simulated per variant. */
  readonly steps: number;
  /** Metrics sampled after every step. */
  readonly metrics: Readonly<Record<string, MetricFunction<W>>>;
  /** Wall clock for step timing (default: high-resolution timer). */
  readonly clock?: Clock;
}

/** Wall time per step in milliseconds (machine dependent, unlike the metrics). */
export interface StepTiming {
  readonly meanMs: number;
  readonly p50Ms: number;
  readonly p95Ms: number;
  readonly maxMs: number;
}

/** Outcome of one variant. */
export interface LabResult {
  readonly name: string;
  readonly metrics: Readonly<Record<string, MetricSummary>>;
  readonly timing: StepTiming;
  /** Effective configuration of the run, for reproducing it with `configuration.restore`. */
  readonly configuration: ConfigurationDocument;
}

/**
 * Parameter Lab: runs the same deterministic scene under each variant and
 * reports metric summaries, step timing and the effective configuration.
 * Metric values depend only on the scene and configuration, so a variant
 * re-run reproduces them exactly; timings are machine dependent.
 */
export function runParameterLab<W extends LabWorld>(options: LabOptions<W>): LabResult[] {
  if (!Number.isInteger(options.steps) || options.steps < 1) {
    throw new RangeError("steps must be a positive integer");
  }
  const clock = options.clock ?? defaultClock();
  return options.variants.map((variant) => {
    const world = options.scene();
    world.configuration.transaction(() => {
      if (variant.preset !== undefined) world.configuration.applyPreset(variant.preset);
      variant.configure?.(world);
    });
    const names = Object.keys(options.metrics);
    const sums = new Float64Array(names.length);
    const mins = new Float64Array(names.length).fill(Infinity);
    const maxs = new Float64Array(names.length).fill(-Infinity);
    const lasts = new Float64Array(names.length);
    const times = new Float64Array(options.steps);
    for (let step = 0; step < options.steps; step++) {
      const start = clock();
      world.simulate();
      times[step] = clock() - start;
      names.forEach((name, i) => {
        const value = options.metrics[name]!(world);
        sums[i] = sums[i]! + value;
        mins[i] = Math.min(mins[i]!, value);
        maxs[i] = Math.max(maxs[i]!, value);
        lasts[i] = value;
      });
    }
    const metrics: Record<string, MetricSummary> = {};
    names.forEach((name, i) => {
      metrics[name] = {
        name,
        samples: options.steps,
        last: lasts[i]!,
        min: mins[i]!,
        max: maxs[i]!,
        mean: sums[i]! / options.steps,
      };
    });
    const sorted = times.slice().sort();
    let total = 0;
    for (const t of times) total += t;
    return {
      name: variant.name,
      metrics,
      timing: {
        meanMs: total / options.steps,
        p50Ms: percentile(sorted, 0.5),
        p95Ms: percentile(sorted, 0.95),
        maxMs: sorted[sorted.length - 1]!,
      },
      configuration: world.configuration.snapshot(),
    };
  });
}

/**
 * Markdown table of lab results: one row per variant, the chosen summary
 * statistic per metric and the mean / p95 step time.
 */
export function formatLabResults(
  results: readonly LabResult[],
  statistic: "last" | "min" | "max" | "mean" = "max",
  digits = 4,
): string {
  if (results.length === 0) return "";
  const names = Object.keys(results[0]!.metrics);
  const header = ["variant", ...names.map((n) => `${n} (${statistic})`), "mean ms", "p95 ms"];
  const rows = results.map((r) => [
    r.name,
    ...names.map((n) => r.metrics[n]![statistic].toPrecision(digits)),
    r.timing.meanMs.toFixed(3),
    r.timing.p95Ms.toFixed(3),
  ]);
  const line = (cells: readonly string[]) => `| ${cells.join(" | ")} |`;
  return [line(header), line(header.map(() => "---")), ...rows.map(line)].join("\n");
}
