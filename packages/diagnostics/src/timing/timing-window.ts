import { integer, nonnegative } from "@ningy/physics-core";
/** Rolling nearest-rank percentiles. The caller owns the clock and selects its units. */
export class TimingWindow {
  private readonly samples: Float64Array;
  private cursor = 0;
  private count = 0;
  constructor(capacity = 120) {
    this.samples = new Float64Array(integer(capacity, 1, 0x7fffffff, "timing window"));
  }
  record(duration: number): void {
    this.samples[this.cursor] = nonnegative(duration, "duration");
    this.cursor = (this.cursor + 1) % this.samples.length;
    this.count = Math.min(this.count + 1, this.samples.length);
  }
  percentiles(): { p50: number; p95: number; p99: number } | undefined {
    if (!this.count) return undefined;
    const sorted = this.samples.slice(0, this.count).sort();
    const at = (p: number) => sorted[Math.ceil(p * this.count) - 1]!;
    return { p50: at(0.5), p95: at(0.95), p99: at(0.99) };
  }
}
