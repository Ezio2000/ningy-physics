import { LinearAllocator } from "./linear-allocator.js";
/** Owner of one scratch buffer. Views expire at rewind/reset or at the end of a scoped call. */
export class ArenaAllocator {
  readonly buffer: ArrayBuffer;
  private readonly linear: LinearAllocator;
  constructor(bytes: number) {
    this.linear = new LinearAllocator(bytes);
    this.buffer = new ArrayBuffer(bytes);
  }
  get usedBytes(): number {
    return this.linear.usedBytes;
  }
  get peakBytes(): number {
    return this.linear.peakBytes;
  }
  allocate(bytes: number, alignment = 8): DataView {
    return new DataView(this.buffer, this.linear.allocate(bytes, alignment), bytes);
  }
  floats(count: number, precision: 32 | 64 = 64): Float32Array | Float64Array {
    if (!Number.isSafeInteger(count) || count < 0 || (precision !== 32 && precision !== 64))
      throw new RangeError("Invalid float allocation");
    const width = precision / 8,
      offset = this.linear.allocate(count * width, width);
    return precision === 32
      ? new Float32Array(this.buffer, offset, count)
      : new Float64Array(this.buffer, offset, count);
  }
  withScratch<T>(work: (arena: this) => T): T {
    const mark = this.linear.mark();
    try {
      return work(this);
    } finally {
      this.linear.rewind(mark);
    }
  }
  reset(): void {
    this.linear.reset();
  }
}
