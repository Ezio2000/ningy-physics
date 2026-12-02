import type { NumericTypedArray } from "@ningy/physics-core";
import {
  type FieldLayout,
  type SoaColumns,
  type SoaSchema,
  createColumns,
  describeFields,
  soaByteLength,
} from "../layout/soa-layout.js";
import type { MemoryStatistics } from "./memory-statistics.js";

/** Options shared by SoA-backed containers. */
export interface SoaBufferOptions {
  /** Rows reserved up front. Defaults to 16. */
  readonly initialCapacity?: number;
  /** Receives allocation and release reports. */
  readonly statistics?: MemoryStatistics;
}

/**
 * Columns of a schema laid out in one `ArrayBuffer`.
 *
 * One buffer per record type keeps snapshots to a single copy and lets a
 * future worker backend swap in a `SharedArrayBuffer`. Growth allocates a new
 * buffer and rebuilds `columns`, so callers re-read `columns` after any
 * operation that may grow and never keep a column across structural changes.
 */
export class SoaBuffer<S extends SoaSchema> {
  readonly fields: readonly FieldLayout[];
  private buffer: ArrayBuffer;
  private views: SoaColumns<S>;
  private rows: number;

  constructor(
    readonly schema: S,
    private readonly options: SoaBufferOptions = {},
  ) {
    this.fields = describeFields(schema);
    this.rows = Math.max(1, options.initialCapacity ?? 16);
    this.buffer = this.allocate(this.rows);
    this.views = createColumns<S>(this.fields, this.buffer, this.rows);
  }

  get columns(): SoaColumns<S> {
    return this.views;
  }

  get capacity(): number {
    return this.rows;
  }

  get byteLength(): number {
    return this.buffer.byteLength;
  }

  /**
   * Grows to at least `minCapacity` rows (doubling), preserving rows
   * `[0, usedRows)`. Returns true when the columns were replaced.
   */
  reserve(minCapacity: number, usedRows: number): boolean {
    if (minCapacity <= this.rows) return false;
    let capacity = this.rows;
    while (capacity < minCapacity) capacity *= 2;
    const buffer = this.allocate(capacity);
    const views = createColumns<S>(this.fields, buffer, capacity);
    for (const field of this.fields) {
      const from = this.column(field.name);
      const to = (views as Record<string, NumericTypedArray>)[field.name]!;
      to.set(from.subarray(0, usedRows * field.components));
    }
    this.options.statistics?.recordRelease(this.buffer.byteLength);
    this.buffer = buffer;
    this.views = views;
    this.rows = capacity;
    return true;
  }

  zeroRow(row: number): void {
    for (const field of this.fields) {
      const c = field.components;
      this.column(field.name).fill(0, row * c, row * c + c);
    }
  }

  copyRow(from: number, to: number): void {
    for (const field of this.fields) {
      const c = field.components;
      const column = this.column(field.name);
      column.copyWithin(to * c, from * c, from * c + c);
    }
  }

  swapRows(a: number, b: number): void {
    for (const field of this.fields) {
      const c = field.components;
      const column = this.column(field.name);
      for (let k = 0; k < c; k++) {
        const t = column[a * c + k]!;
        column[a * c + k] = column[b * c + k]!;
        column[b * c + k] = t;
      }
    }
  }

  /** Releases the reported bytes; the buffer must not be used afterwards. */
  dispose(): void {
    this.options.statistics?.recordRelease(this.buffer.byteLength);
  }

  private column(name: string): NumericTypedArray {
    return (this.views as Record<string, NumericTypedArray>)[name]!;
  }

  private allocate(capacity: number): ArrayBuffer {
    const buffer = new ArrayBuffer(soaByteLength(this.fields, capacity));
    this.options.statistics?.recordAllocation(buffer.byteLength);
    return buffer;
  }
}
