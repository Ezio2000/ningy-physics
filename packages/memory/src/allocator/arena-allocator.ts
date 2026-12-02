import { type ScalarArrayMap, type ScalarType, scalarBytes } from "../layout/soa-layout.js";
import { ALLOCATION_ALIGNMENT, LinearAllocator } from "./linear-allocator.js";

/** Position inside an arena: chunk index and byte offset within it. */
export interface ArenaMark {
  readonly chunk: number;
  readonly offset: number;
}

/**
 * Growable scratch memory for per-step temporaries.
 *
 * Allocation bumps through a list of chunks, adding a chunk when the current
 * one is full so existing views stay valid. `reset()` frees everything and,
 * when more than one chunk was needed, replaces them with a single chunk of
 * the combined size, so a steady workload settles into one contiguous buffer
 * and stops allocating after the first frames.
 */
export class ArenaAllocator {
  private chunks: LinearAllocator[];
  private current = 0;

  constructor(initialBytes = 64 * 1024) {
    this.chunks = [new LinearAllocator(initialBytes)];
  }

  /** Total bytes reserved across chunks. */
  get capacityBytes(): number {
    let total = 0;
    for (const chunk of this.chunks) total += chunk.capacityBytes;
    return total;
  }

  get chunkCount(): number {
    return this.chunks.length;
  }

  allocate<K extends ScalarType>(type: K, length: number): ScalarArrayMap[K] {
    let chunk = this.chunks[this.current]!;
    if (!chunk.canAllocate(type, length)) {
      chunk = this.nextChunk(length * scalarBytes(type) + ALLOCATION_ALIGNMENT);
    }
    return chunk.allocate(type, length);
  }

  mark(): ArenaMark {
    return { chunk: this.current, offset: this.chunks[this.current]!.mark() };
  }

  /** Frees allocations made after `mark`. */
  release(mark: ArenaMark): void {
    for (let i = mark.chunk + 1; i <= this.current; i++) this.chunks[i]!.reset();
    this.current = mark.chunk;
    this.chunks[mark.chunk]!.release(mark.offset);
  }

  reset(): void {
    if (this.chunks.length > 1) {
      this.chunks = [new LinearAllocator(this.capacityBytes)];
    } else {
      this.chunks[0]!.reset();
    }
    this.current = 0;
  }

  private nextChunk(minBytes: number): LinearAllocator {
    this.current++;
    const existing = this.chunks[this.current];
    if (existing !== undefined && existing.capacityBytes >= minBytes) {
      existing.reset();
      return existing;
    }
    const size = Math.max(minBytes, this.chunks[this.current - 1]!.capacityBytes * 2);
    const chunk = new LinearAllocator(size);
    this.chunks.splice(this.current, existing === undefined ? 0 : 1, chunk);
    return chunk;
  }
}
