import { integer } from "@ningy/physics-core";
/** Checked-out objects have one owner. Reset is run before an item re-enters the idle pool. */
export class ObjectPool<T extends object> {
  private readonly idle: T[] = [];
  private readonly live = new Set<T>();
  private created = 0;
  private peak = 0;
  constructor(
    private readonly create: () => T,
    private readonly reset: (value: T) => void,
    readonly maxIdle = Number.MAX_SAFE_INTEGER,
  ) {
    integer(maxIdle, 0, Number.MAX_SAFE_INTEGER, "idle pool limit");
  }
  acquire(): T {
    let item = this.idle.pop();
    if (!item) {
      item = this.create();
      if (this.live.has(item)) throw new Error("Pool factory returned a leased object");
      this.created++;
    }
    this.live.add(item);
    this.peak = Math.max(this.peak, this.live.size);
    return item;
  }
  release(item: T): void {
    if (!this.live.has(item)) throw new RangeError("Stale or foreign pooled object");
    this.reset(item);
    this.live.delete(item);
    if (this.idle.length < this.maxIdle) this.idle.push(item);
  }
  trim(): void {
    this.idle.length = 0;
  }
  statistics() {
    return {
      active: this.live.size,
      idle: this.idle.length,
      created: this.created,
      peakActive: this.peak,
    };
  }
}
