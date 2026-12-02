import { integer } from "@ningy/physics-core";
export function alignUp(offset: number, alignment: number): number {
  return Math.ceil(offset / alignment) * alignment;
}
/** Bump allocator for byte offsets. Marks delimit nested scratch lifetimes. */
export class LinearAllocator {
  private cursor = 0;
  private peak = 0;
  constructor(readonly capacity: number) {
    integer(capacity, 1, Number.MAX_SAFE_INTEGER, "linear capacity");
  }
  get usedBytes(): number {
    return this.cursor;
  }
  get peakBytes(): number {
    return this.peak;
  }
  allocate(bytes: number, alignment = 1): number {
    integer(bytes, 0, this.capacity, "bytes");
    integer(alignment, 1, Number.MAX_SAFE_INTEGER, "alignment");
    const start = alignUp(this.cursor, alignment),
      end = start + bytes;
    if (end > this.capacity) throw new RangeError("Linear capacity exceeded");
    this.cursor = end;
    this.peak = Math.max(this.peak, end);
    return start;
  }
  mark(): number {
    return this.cursor;
  }
  rewind(mark: number): void {
    this.cursor = integer(mark, 0, this.cursor, "scratch mark");
  }
  reset(): void {
    this.cursor = 0;
  }
}
