import { integer, stateRecord, stateArray, type StateValue } from "@ningy/physics-core";

/** Dense SoA. Views are valid until capacity grows. Structural edits may change row identity. */
export class Float64Columns<Field extends string> {
  private readonly names: readonly Field[];
  private rows = 0;
  private storage: Record<Field, Float64Array>;
  private reserved: number;
  private allocations = 0;
  private allocatedBytes = 0;
  get statistics() {
    return {
      rows: this.rows,
      capacity: this.reserved,
      usedBytes: this.rows * this.names.length * 8,
      reservedBytes: this.byteLength,
      allocations: this.allocations,
      allocatedBytes: this.allocatedBytes,
    };
  }

  constructor(names: readonly Field[], capacity = 16) {
    if (!names.length || new Set(names).size !== names.length)
      throw new Error("Expected unique column names");
    this.names = [...names];
    this.reserved = integer(capacity, 1, 0x7fffffff, "capacity");
    this.storage = this.allocate(capacity);
  }

  get fields(): Readonly<Record<Field, Float64Array>> {
    return this.storage;
  }
  get size(): number {
    return this.rows;
  }
  get capacity(): number {
    return this.reserved;
  }
  get byteLength(): number {
    return this.reserved * this.names.length * 8;
  }

  append(): number {
    if (this.rows === this.reserved) {
      const capacity = this.reserved * 2;
      const next = this.allocate(capacity);
      for (const name of this.names) next[name].set(this.storage[name]);
      this.storage = next;
      this.reserved = capacity;
    }
    const row = this.rows++;
    for (const name of this.names) this.storage[name][row] = 0;
    return row;
  }

  remove(row: number): void {
    integer(row, 0, this.rows - 1, "row");
    const last = --this.rows;
    if (row !== last)
      for (const name of this.names) this.storage[name][row] = this.storage[name][last]!;
  }

  /** Reuse capacity across transient batches. */
  clear(): void {
    this.rows = 0;
  }

  /** Packed little-endian Float64 values, in field order, excluding unused capacity. */
  captureState() {
    const bytes = new Uint8Array(this.rows * this.names.length * 8),
      view = new DataView(bytes.buffer);
    let offset = 0;
    for (const name of this.names)
      for (let i = 0; i < this.rows; i++, offset += 8)
        view.setFloat64(offset, this.storage[name][i]!, true);
    return { fields: [...this.names], rows: this.rows, bytes };
  }
  loadState(
    input: StateValue,
    allow: (field: Field, value: number, row: number) => boolean = (_, v) => Number.isFinite(v),
  ): void {
    const s = stateRecord(input),
      names = stateArray(s.fields);
    if (names.length !== this.names.length || names.some((k, i) => k !== this.names[i]))
      throw new RangeError("Column schema mismatch");
    if (typeof s.rows !== "number" || !(s.bytes instanceof Uint8Array))
      throw new TypeError("Invalid column state");
    const count = integer(s.rows, 0, 0x7fffffff, "column rows"),
      bytes = s.bytes;
    if (bytes.byteLength !== count * this.names.length * 8)
      throw new RangeError("Invalid column byte count");
    const capacity = Math.max(1, count),
      next = this.allocate(capacity),
      view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    let offset = 0;
    for (const name of this.names)
      for (let i = 0; i < count; i++, offset += 8) {
        const value = view.getFloat64(offset, true);
        if (!allow(name, value, i)) throw new RangeError("Invalid saved value for " + name);
        next[name][i] = value;
      }
    this.storage = next;
    this.rows = count;
    this.reserved = capacity;
  }
  private allocate(capacity: number): Record<Field, Float64Array> {
    const buffer = new ArrayBuffer(capacity * this.names.length * 8);
    this.allocations++;
    this.allocatedBytes += buffer.byteLength;
    // Create all named views with a stable property layout for the numerical kernels.
    return Object.freeze(
      Object.fromEntries(
        this.names.map((name, i) => [name, new Float64Array(buffer, i * capacity * 8, capacity)]),
      ),
    ) as Record<Field, Float64Array>;
  }
}
