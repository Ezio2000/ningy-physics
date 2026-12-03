import { ContractError } from "@ningy/physics-core";
import type { SystemScheduler } from "@ningy/physics-ecs";
import { STAGE } from "@ningy/physics-world";

/** A scalar measured on a world, e.g. `maxPenetration` or `kineticEnergy3`. */
export type MetricFunction<W> = (world: W) => number;

/** Summary of one metric over the recorded samples. */
export interface MetricSummary {
  readonly name: string;
  readonly samples: number;
  readonly last: number;
  readonly min: number;
  readonly max: number;
  readonly mean: number;
}

/** Name of the pipeline stage a monitor installs (after `physics.finalize`). */
export const MONITOR_STAGE = "diagnostics.monitor";

class MetricSeries {
  samples = 0;
  sum = 0;
  min = Infinity;
  max = -Infinity;
  last = Number.NaN;
  readonly ring: Float64Array;

  constructor(capacity: number) {
    this.ring = new Float64Array(capacity);
  }

  add(value: number): void {
    this.ring[this.samples % this.ring.length] = value;
    this.samples++;
    this.sum += value;
    this.last = value;
    if (value < this.min) this.min = value;
    if (value > this.max) this.max = value;
  }
}

/**
 * Samples metrics of a world after every sub-step (as a pipeline stage
 * after `physics.finalize`) or on demand. Keeps exact running min / max /
 * mean over all samples and the last `capacity` values for plotting.
 */
export class WorldMonitor<W extends { readonly pipeline: SystemScheduler }> {
  private readonly world: W;
  private readonly metrics: Readonly<Record<string, MetricFunction<W>>>;
  private readonly series = new Map<string, MetricSeries>();
  private isAttached = false;

  constructor(
    world: W,
    metrics: Readonly<Record<string, MetricFunction<W>>>,
    options: { readonly capacity?: number } = {},
  ) {
    const capacity = options.capacity ?? 600;
    if (!Number.isInteger(capacity) || capacity < 1) {
      throw new RangeError("capacity must be a positive integer");
    }
    this.world = world;
    this.metrics = metrics;
    for (const name of Object.keys(metrics)) this.series.set(name, new MetricSeries(capacity));
  }

  /** Samples after every sub-step until {@link detach}. */
  attach(): this {
    if (this.isAttached) return this;
    if (this.world.pipeline.has(MONITOR_STAGE)) {
      throw new ContractError("The world already has a monitor attached");
    }
    this.world.pipeline.add({
      name: MONITOR_STAGE,
      after: [STAGE.finalize],
      run: () => this.sample(),
    });
    this.isAttached = true;
    return this;
  }

  detach(): void {
    if (!this.isAttached) return;
    this.world.pipeline.remove(MONITOR_STAGE);
    this.isAttached = false;
  }

  /** Measures every metric once. */
  sample(): void {
    for (const [name, metric] of Object.entries(this.metrics)) {
      this.series.get(name)!.add(metric(this.world));
    }
  }

  /** The last recorded values of a metric, oldest first. */
  history(name: string): Float64Array {
    const series = this.requireSeries(name);
    const n = Math.min(series.samples, series.ring.length);
    const out = new Float64Array(n);
    const start = series.samples - n;
    for (let i = 0; i < n; i++) out[i] = series.ring[(start + i) % series.ring.length]!;
    return out;
  }

  summary(): MetricSummary[] {
    return [...this.series.entries()].map(([name, s]) => ({
      name,
      samples: s.samples,
      last: s.last,
      min: s.samples > 0 ? s.min : Number.NaN,
      max: s.samples > 0 ? s.max : Number.NaN,
      mean: s.samples > 0 ? s.sum / s.samples : Number.NaN,
    }));
  }

  private requireSeries(name: string): MetricSeries {
    const series = this.series.get(name);
    if (series === undefined) throw new RangeError(`Unknown metric "${name}"`);
    return series;
  }
}
