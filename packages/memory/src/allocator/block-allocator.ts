import { integer } from "@ningy/physics-core";
import { alignUp } from "./linear-allocator.js";
export interface MemoryBlock {
  readonly offset: number;
  readonly length: number;
  readonly view: DataView;
}
/** First-fit variable-size allocation; adjacent free ranges coalesce on release. */
export class BlockAllocator {
  readonly buffer: ArrayBuffer;
  private readonly free: { start: number; end: number }[] = [];
  private readonly live = new Set<MemoryBlock>();
  private used = 0;
  private peak = 0;
  constructor(capacity: number) {
    integer(capacity, 1, Number.MAX_SAFE_INTEGER, "block capacity");
    this.buffer = new ArrayBuffer(capacity);
    this.free.push({ start: 0, end: capacity });
  }
  allocate(length: number, alignment = 8): MemoryBlock {
    integer(length, 1, this.buffer.byteLength, "block length");
    integer(alignment, 1, Number.MAX_SAFE_INTEGER, "alignment");
    for (let i = 0; i < this.free.length; i++) {
      const range = this.free[i]!,
        start = alignUp(range.start, alignment),
        end = start + length;
      if (end > range.end) continue;
      const remainder: { start: number; end: number }[] = [];
      if (start > range.start) remainder.push({ start: range.start, end: start });
      if (end < range.end) remainder.push({ start: end, end: range.end });
      const block = Object.freeze({
        offset: start,
        length,
        view: new DataView(this.buffer, start, length),
      });
      this.free.splice(i, 1, ...remainder);
      this.live.add(block);
      this.used += length;
      this.peak = Math.max(this.peak, this.used);
      return block;
    }
    throw new RangeError("No free range fits the requested block");
  }
  release(block: MemoryBlock): void {
    if (!this.live.delete(block)) throw new RangeError("Stale or foreign block");
    let i = 0;
    while (i < this.free.length && this.free[i]!.start < block.offset) i++;
    let start = block.offset,
      end = start + block.length;
    if (i > 0 && this.free[i - 1]!.end === start) {
      start = this.free[--i]!.start;
      this.free.splice(i, 1);
    }
    if (i < this.free.length && this.free[i]!.start === end) {
      end = this.free[i]!.end;
      this.free.splice(i, 1);
    }
    this.free.splice(i, 0, { start, end });
    this.used -= block.length;
  }
  statistics() {
    return {
      capacity: this.buffer.byteLength,
      usedBytes: this.used,
      freeBytes: this.buffer.byteLength - this.used,
      peakBytes: this.peak,
      allocations: this.live.size,
      largestFreeBlock: this.free.reduce((m, r) => Math.max(m, r.end - r.start), 0),
    };
  }
}
