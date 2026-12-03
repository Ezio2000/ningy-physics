import { ContractError } from "@ningy/physics-core";
import type { SchedulerObserver, SystemScheduler } from "@ningy/physics-ecs";
import { type Clock, defaultClock } from "@ningy/physics-world";

/** Timing of one pipeline stage over the recorded runs. */
export interface StageTiming {
  readonly name: string;
  readonly calls: number;
  readonly totalMs: number;
  readonly meanMs: number;
  /** Percentiles over the most recent `window` runs. */
  readonly p50Ms: number;
  readonly p95Ms: number;
  readonly maxMs: number;
}

class StageRecord {
  calls = 0;
  total = 0;
  max = 0;
  private readonly samples: Float64Array;

  constructor(
    readonly name: string,
    window: number,
  ) {
    this.samples = new Float64Array(window);
  }

  add(ms: number): void {
    this.samples[this.calls % this.samples.length] = ms;
    this.calls++;
    this.total += ms;
    if (ms > this.max) this.max = ms;
  }

  timing(): StageTiming {
    const n = Math.min(this.calls, this.samples.length);
    const sorted = this.samples.slice(0, n).sort();
    return {
      name: this.name,
      calls: this.calls,
      totalMs: this.total,
      meanMs: this.calls > 0 ? this.total / this.calls : 0,
      p50Ms: percentile(sorted, 0.5),
      p95Ms: percentile(sorted, 0.95),
      maxMs: this.max,
    };
  }
}

/** Nearest-rank percentile of an ascending array (0 when empty). */
export function percentile(sorted: ArrayLike<number>, q: number): number {
  if (sorted.length === 0) return 0;
  const index = Math.min(sorted.length - 1, Math.max(0, Math.ceil(q * sorted.length) - 1));
  return sorted[index]!;
}

/**
 * Per-stage timing of a world pipeline (or any ECS scheduler), attached as
 * the scheduler's observer. Each stage keeps totals and a ring of the last
 * `window` durations for percentiles, so long sessions use constant memory.
 */
export class StageProfiler implements SchedulerObserver {
  private readonly records = new Map<string, StageRecord>();
  private readonly clock: Clock;
  private readonly window: number;
  private scheduler: SystemScheduler | undefined;
  private current: StageRecord | undefined;
  private started = 0;

  constructor(options: { readonly clock?: Clock; readonly window?: number } = {}) {
    this.clock = options.clock ?? defaultClock();
    this.window = options.window ?? 600;
    if (!Number.isInteger(this.window) || this.window < 1) {
      throw new RangeError("window must be a positive integer");
    }
  }

  /** Starts observing `scheduler` (e.g. `world.pipeline`). */
  attach(scheduler: SystemScheduler): this {
    if (scheduler.observer !== undefined && scheduler.observer !== this) {
      throw new ContractError("The scheduler already has an observer");
    }
    scheduler.observer = this;
    this.scheduler = scheduler;
    return this;
  }

  detach(): void {
    if (this.scheduler?.observer === this) this.scheduler.observer = undefined;
    this.scheduler = undefined;
  }

  systemStarted(name: string): void {
    let record = this.records.get(name);
    if (record === undefined) {
      record = new StageRecord(name, this.window);
      this.records.set(name, record);
    }
    this.current = record;
    this.started = this.clock();
  }

  systemFinished(): void {
    this.current?.add(this.clock() - this.started);
    this.current = undefined;
  }

  /** Stage timings in first-run order (the pipeline order). */
  report(): StageTiming[] {
    return [...this.records.values()].map((record) => record.timing());
  }

  reset(): void {
    this.records.clear();
  }
}
