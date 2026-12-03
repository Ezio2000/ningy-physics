import {
  type ScalarArrayMap,
  type ScalarType,
  alignUp,
  createView,
  scalarBytes,
} from "../layout/soa-layout.js";

/** Alignment of every allocation, enough for any typed array and 128-bit SIMD lanes. */
export const ALLOCATION_ALIGNMENT = 16;

/**
 * Bump allocator over one fixed `ArrayBuffer`. Allocations are zero-filled
 * typed views that stay valid until the allocator is reset or released past
 * them; individual frees are not supported. Overflow throws because a fixed
 * allocator is sized by its owner; {@link ArenaAllocator} grows instead.
 */
export class LinearAllocator {
  readonly buffer: ArrayBuffer;
  private offset = 0;

  constructor(byteCapacity: number) {
    this.buffer = new ArrayBuffer(alignUp(Math.max(byteCapacity, 1), ALLOCATION_ALIGNMENT));
  }

  get usedBytes(): number {
    return this.offset;
  }

  get capacityBytes(): number {
    return this.buffer.byteLength;
  }

  /** True when `length` elements of `type` fit. */
  canAllocate(type: ScalarType, length: number): boolean {
    return (
      alignUp(this.offset, ALLOCATION_ALIGNMENT) + length * scalarBytes(type) <=
      this.buffer.byteLength
    );
  }

  allocate<K extends ScalarType>(type: K, length: number): ScalarArrayMap[K] {
    const start = alignUp(this.offset, ALLOCATION_ALIGNMENT);
    const end = start + length * scalarBytes(type);
    if (end > this.buffer.byteLength) {
      throw new RangeError(`Linear allocator overflow: ${end} > ${this.buffer.byteLength} bytes`);
    }
    this.offset = end;
    const view = createView(type, this.buffer, start, length);
    view.fill(0);
    return view;
  }

  /** Current position, for scoped release. */
  mark(): number {
    return this.offset;
  }

  /** Frees everything allocated after `mark`; views past it become invalid. */
  release(mark: number): void {
    this.offset = mark;
  }

  reset(): void {
    this.offset = 0;
  }
}
