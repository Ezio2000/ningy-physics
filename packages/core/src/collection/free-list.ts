import { integer } from "../assertion/numbers.js";
const END = -1,
  LIVE = -2;
export interface FreeListSnapshot {
  readonly slots: number;
  /** Slot indices in next-allocation order. */ readonly free: readonly number[];
}
/** Reusable integer slots with an intrusive LIFO chain and constant-time double-release detection. */
export class FreeList {
  private links = new Int32Array(0);
  private head = END;
  private high = 0;
  private used = 0;
  get size(): number {
    return this.used;
  }
  get slots(): number {
    return this.high;
  }
  allocate(): number {
    let index = this.head;
    if (index === END) {
      index = this.high;
      if (index === 0x7fffffff) throw new RangeError("Slot index exhausted");
      if (index === this.links.length) {
        const next = new Int32Array(Math.min(0x7fffffff, Math.max(8, this.high * 2)));
        next.set(this.links);
        this.links = next;
      }
      this.high++;
    } else this.head = this.links[index]!;
    this.links[index] = LIVE;
    this.used++;
    return index;
  }
  has(index: number): boolean {
    return index >= 0 && index < this.high && this.links[index] === LIVE;
  }
  release(index: number): void {
    if (!this.has(index)) throw new RangeError("Slot is not allocated");
    this.links[index] = this.head;
    this.head = index;
    this.used--;
  }
  snapshot(): FreeListSnapshot {
    const free: number[] = [];
    for (let i = this.head; i !== END; i = this.links[i]!) free.push(i);
    return { slots: this.high, free };
  }
  static fromSnapshot(snapshot: FreeListSnapshot): FreeList {
    const slots = integer(snapshot.slots, 0, 0x7fffffff, "slot count");
    if (!Array.isArray(snapshot.free) || snapshot.free.length > slots)
      throw new RangeError("Invalid free slot sequence");
    const result = new FreeList();
    result.links = new Int32Array(slots).fill(LIVE);
    result.high = result.used = slots;
    for (let n = snapshot.free.length - 1; n >= 0; n--)
      result.release(integer(snapshot.free[n]!, 0, slots - 1, "free slot"));
    return result;
  }
}
