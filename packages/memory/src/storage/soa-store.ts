import type { SoaColumns, SoaSchema } from "../layout/soa-layout.js";
import { SoaBuffer, type SoaBufferOptions } from "../buffer/soa-buffer.js";

/**
 * Dense SoA table: rows `[0, size)` are live and contiguous, so kernels scan
 * columns without gaps. Removal is swap-remove; row numbers are therefore not
 * stable and owners keep their own key → row map (typically a `SparseSet`
 * that mirrors the same swap).
 */
export class SoaStore<S extends SoaSchema> {
  private readonly storage: SoaBuffer<S>;
  private count = 0;

  constructor(schema: S, options: SoaBufferOptions = {}) {
    this.storage = new SoaBuffer(schema, options);
  }

  /** Current columns. Replaced when the store grows. */
  get columns(): SoaColumns<S> {
    return this.storage.columns;
  }

  get schema(): S {
    return this.storage.schema;
  }

  get size(): number {
    return this.count;
  }

  get capacity(): number {
    return this.storage.capacity;
  }

  get byteLength(): number {
    return this.storage.byteLength;
  }

  /** Appends a zero-filled row and returns its index. */
  push(): number {
    const row = this.pushUninitialized();
    this.storage.zeroRow(row);
    return row;
  }

  /**
   * Appends a row without clearing it; it may hold data of a previously
   * removed row. For per-step tables whose producer writes every field it
   * later reads, which saves clearing every column of every row.
   */
  pushUninitialized(): number {
    const row = this.count;
    this.storage.reserve(row + 1, row);
    this.count++;
    return row;
  }

  /**
   * Removes `row` by moving the last row into it. Returns the former index of
   * the moved row; equal to `row` when the removed row was last.
   */
  swapRemove(row: number): number {
    const last = --this.count;
    if (row !== last) this.storage.copyRow(last, row);
    return last;
  }

  copyRow(from: number, to: number): void {
    this.storage.copyRow(from, to);
  }

  swapRows(a: number, b: number): void {
    if (a !== b) this.storage.swapRows(a, b);
  }

  reserve(capacity: number): void {
    this.storage.reserve(capacity, this.count);
  }

  clear(): void {
    this.count = 0;
  }

  dispose(): void {
    this.storage.dispose();
  }
}
