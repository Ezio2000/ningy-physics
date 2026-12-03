import { DenseArray, ValidationError } from "@ningy/physics-core";
import type { SoaColumns, SoaSchema } from "../layout/soa-layout.js";
import { SoaBuffer, type SoaBufferOptions, type SoaRows } from "../buffer/soa-buffer.js";

/** Plain copy of a {@link BlockAllocator}: blocks below the high-water mark. */
export interface BlockAllocatorState {
  /** 1 for allocated blocks. */
  readonly allocated: Uint8Array;
  /** Free list; the last entry is reused first. */
  readonly freeBlocks: Int32Array;
  readonly rows: SoaRows;
}

/**
 * Fixed-size records with stable indices. Freed blocks are recycled LIFO and
 * the columns may contain holes, which suits linked structures such as tree
 * nodes whose indices are stored inside other records.
 *
 * Invariant: `isAllocated(i)` is true for exactly the indices returned by
 * `allocate` and not yet passed to `free`.
 */
export class BlockAllocator<S extends SoaSchema> {
  private readonly storage: SoaBuffer<S>;
  private readonly freeBlocks = new DenseArray(Int32Array);
  private allocated: Uint8Array;
  private highWater = 0;
  private liveCount = 0;

  constructor(schema: S, options: SoaBufferOptions = {}) {
    this.storage = new SoaBuffer(schema, options);
    this.allocated = new Uint8Array(this.storage.capacity);
  }

  get columns(): SoaColumns<S> {
    return this.storage.columns;
  }

  /** Number of allocated blocks. */
  get size(): number {
    return this.liveCount;
  }

  /** Exclusive upper bound of allocated indices. */
  get blockCount(): number {
    return this.highWater;
  }

  isAllocated(index: number): boolean {
    return this.allocated[index] === 1;
  }

  /** Returns the index of a zero-filled block. */
  allocate(): number {
    let index: number;
    if (this.freeBlocks.length > 0) {
      index = this.freeBlocks.pop();
    } else {
      index = this.highWater++;
      if (this.storage.reserve(index + 1, index)) {
        const flags = new Uint8Array(this.storage.capacity);
        flags.set(this.allocated);
        this.allocated = flags;
      }
    }
    this.storage.zeroRow(index);
    this.allocated[index] = 1;
    this.liveCount++;
    return index;
  }

  /** Precondition: `index` is allocated. */
  free(index: number): void {
    this.allocated[index] = 0;
    this.freeBlocks.push(index);
    this.liveCount--;
  }

  /** Copies the blocks below the high-water mark and the free list (memento). */
  saveState(): BlockAllocatorState {
    return {
      allocated: this.allocated.slice(0, this.highWater),
      freeBlocks: this.freeBlocks.saveState(),
      rows: this.storage.saveRows(this.highWater),
    };
  }

  /** Replaces all blocks with `state` from {@link saveState}; indices are preserved. */
  loadState(state: BlockAllocatorState): void {
    const count = state.allocated.length;
    // A repeated free block would be handed out twice; mark each one as seen.
    const isFree = new Uint8Array(count);
    for (const block of state.freeBlocks) {
      if (!(block >= 0 && block < count) || state.allocated[block] !== 0 || isFree[block] === 1) {
        throw new ValidationError("blocks", "free block out of range, allocated or repeated");
      }
      isFree[block] = 1;
    }
    this.storage.loadRows(state.rows, count);
    if (this.allocated.length < this.storage.capacity) {
      this.allocated = new Uint8Array(this.storage.capacity);
    }
    this.allocated.fill(0);
    this.allocated.set(state.allocated);
    this.freeBlocks.loadState(state.freeBlocks);
    this.highWater = count;
    let live = 0;
    for (let i = 0; i < count; i++) live += state.allocated[i] === 1 ? 1 : 0;
    this.liveCount = live;
  }

  clear(): void {
    this.allocated.fill(0);
    this.freeBlocks.clear();
    this.highWater = 0;
    this.liveCount = 0;
  }

  dispose(): void {
    this.storage.dispose();
  }
}
