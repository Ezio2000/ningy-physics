import type { PhysicsWorld2D, PhysicsWorld3D, Stage } from "@ningy/physics-world";
import { TimingWindow } from "../timing/timing-window.js";
import { sampleWorld } from "./world.js";
const vector = (v: number | readonly number[]) => (typeof v === "number" ? [v] : v);
function drift(a: readonly number[], b: readonly number[]): number {
  return Math.hypot(...a.map((x, i) => x - b[i]!));
}
/** Combine actual stage durations, dense buffer allocations and changes of physical invariants across samples. */
export class WorldProfiler {
  private readonly stepWindow: TimingWindow;
  private readonly windows = new Map<Stage, TimingWindow>();
  private readonly initial;
  private lastBytes: number;
  private tick: number;
  private elapsed: number;
  constructor(
    private readonly world: PhysicsWorld2D | PhysicsWorld3D,
    readonly capacity = 120,
  ) {
    this.stepWindow = new TimingWindow(capacity);
    this.initial = sampleWorld(world);
    this.lastBytes = Object.values(this.initial.buffers).reduce(
      (sum, b) => sum + b.allocatedBytes,
      0,
    );
    this.tick = world.stepCount;
    this.elapsed = world.time;
  }
  sample() {
    const w = this.world,
      s = sampleWorld(w),
      t = w.stepTimings,
      elapsed = w.time - this.elapsed,
      steps = w.stepCount - this.tick;
    if (t && steps) {
      this.stepWindow.record(t.total);
      for (const [name, duration] of Object.entries(t.stages)) {
        const stage = name as Stage;
        let window = this.windows.get(stage);
        if (!window) {
          window = new TimingWindow(this.capacity);
          this.windows.set(stage, window);
        }
        window.record(duration);
      }
    }
    const buffers = Object.values(s.buffers),
      allocated = buffers.reduce((n, b) => n + b.allocatedBytes, 0),
      total = s.kineticEnergy + s.potentialEnergy;
    const allocationBytesPerSimulatedSecond = elapsed ? (allocated - this.lastBytes) / elapsed : 0;
    this.tick = w.stepCount;
    this.elapsed = w.time;
    this.lastBytes = allocated;
    return {
      ...s,
      stepPercentiles: this.stepWindow.percentiles(),
      stagePercentiles: Object.fromEntries([...this.windows].map(([k, v]) => [k, v.percentiles()])),
      usedBytes: buffers.reduce((n, b) => n + b.usedBytes, 0),
      reservedBytes: buffers.reduce((n, b) => n + b.reservedBytes, 0),
      allocationBytesPerSimulatedSecond,
      energyDrift: total - (this.initial.kineticEnergy + this.initial.potentialEnergy),
      linearMomentumDrift: drift(s.linearMomentum, this.initial.linearMomentum),
      angularMomentumDrift: drift(vector(s.angularMomentum), vector(this.initial.angularMomentum)),
    };
  }
}
