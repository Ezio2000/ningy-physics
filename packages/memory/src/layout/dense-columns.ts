import {
  integer,
  stateRecord,
  stateArray,
  type StateValue,
  type RealArray,
} from "@ningy/physics-core";
export type StoragePrecision = "float64" | "float32" | "mixed";
/** Aggregate budget for the live backing buffers of one simulation. Growth replaces the old reservation. */
export class BufferBudget {
  private used = 0;
  constructor(readonly limit = Number.MAX_SAFE_INTEGER) {
    integer(limit, 1, Number.MAX_SAFE_INTEGER, "buffer budget");
  }
  get reservedBytes(): number {
    return this.used;
  }
  fits(previous: number, next: number): boolean {
    return this.used - previous + next <= this.limit;
  }
  check(previous: number, next: number): void {
    if (!this.fits(previous, next)) throw new RangeError("Physics buffer budget exceeded");
  }
  replace(previous: number, next: number): void {
    this.used += next - previous;
  }
}
export interface ColumnOptions {
  readonly capacity?: number;
  readonly growthFactor?: number;
  readonly chunkSize?: number;
  readonly budget?: BufferBudget;
}
export interface RealColumnOptions extends ColumnOptions {
  readonly precision?: StoragePrecision;
}
export interface ColumnStatistics {
  readonly rows: number;
  readonly capacity: number;
  readonly usedBytes: number;
  readonly reservedBytes: number;
  readonly allocations: number;
  readonly allocatedBytes: number;
}
interface Format<T> {
  width: number;
  view: (buffer: ArrayBuffer, offset: number, n: number) => T;
  accepts?: (value: number) => boolean;
}
const f64: Format<Float64Array> = { width: 8, view: (b, o, n) => new Float64Array(b, o, n) },
  f32: Format<Float32Array> = {
    width: 4,
    view: (b, o, n) => new Float32Array(b, o, n),
    accepts: (v) => !Number.isFinite(v) || Number.isFinite(Math.fround(v)),
  },
  u32: Format<Uint32Array> = {
    width: 4,
    view: (b, o, n) => new Uint32Array(b, o, n),
    accepts: (v) => Number.isInteger(v) && v >= 0 && v <= 0xffffffff,
  };
/** Dense, field-major numeric storage. Structural edits invalidate borrowed views or change row identities. */
class DenseColumns<Field extends string, T extends RealArray | Uint32Array> {
  private readonly names: readonly Field[];
  private readonly formats: Format<T>[];
  private readonly offsets: number[];
  private readonly stride: number;
  private rows = 0;
  private reserved: number;
  private storage: Record<Field, T>;
  private allocations = 0;
  private allocatedBytes = 0;
  private readonly growth: number;
  private readonly chunk: number;
  private readonly budget: BufferBudget | undefined;
  constructor(
    names: readonly Field[],
    input: number | ColumnOptions,
    format: (k: Field) => Format<T>,
  ) {
    const options = typeof input === "number" ? { capacity: input } : input;
    if (!names.length || new Set(names).size !== names.length)
      throw new Error("Expected unique column names");
    this.names = [...names];
    this.formats = names.map(format);
    this.offsets = Array(names.length);
    let stride = 0;
    // Place wide fields first so all views stay aligned even at odd capacities. Public field order stays stable.
    for (const width of [8, 4])
      for (let i = 0; i < names.length; i++)
        if (this.formats[i]!.width === width) {
          this.offsets[i] = stride;
          stride += width;
        }
    this.stride = stride;
    this.growth = options.growthFactor ?? 2;
    if (!Number.isFinite(this.growth) || this.growth <= 1)
      throw new RangeError("Growth factor must exceed one");
    this.chunk = integer(options.chunkSize ?? 1, 1, 0x7fffffff, "column chunk");
    this.budget = options.budget;
    this.reserved = integer(options.capacity ?? 16, 1, 0x7fffffff, "capacity");
    this.storage = this.allocate(this.reserved, 0);
    this.budget?.replace(0, this.byteLength);
  }
  get fields(): Readonly<Record<Field, T>> {
    return this.storage;
  }
  get size(): number {
    return this.rows;
  }
  get capacity(): number {
    return this.reserved;
  }
  get byteLength(): number {
    return this.reserved * this.stride;
  }
  get statistics(): ColumnStatistics {
    return {
      rows: this.rows,
      capacity: this.reserved,
      usedBytes: this.rows * this.stride,
      reservedBytes: this.byteLength,
      allocations: this.allocations,
      allocatedBytes: this.allocatedBytes,
    };
  }
  reserve(capacity: number): void {
    integer(capacity, 1, 0x7fffffff, "capacity");
    if (capacity <= this.reserved) return;
    const previous = this.byteLength,
      next = this.allocate(capacity, previous);
    for (const name of this.names) next[name].set(this.storage[name].subarray(0, this.rows));
    this.storage = next;
    this.reserved = capacity;
    this.budget?.replace(previous, this.byteLength);
  }
  ensureAdditional(count = 1): void {
    const required = this.rows + count;
    if (required <= this.reserved) return;
    const preferred = Math.min(
      0x7fffffff,
      Math.ceil(Math.max(required, this.reserved * this.growth) / this.chunk) * this.chunk,
    );
    this.reserve(
      this.budget && !this.budget.fits(this.byteLength, preferred * this.stride)
        ? required
        : preferred,
    );
  }
  append(): number {
    if (this.rows === this.reserved) this.ensureAdditional();
    const i = this.rows++;
    for (const name of this.names) this.storage[name][i] = 0;
    return i;
  }
  remove(row: number): void {
    integer(row, 0, this.rows - 1, "row");
    const last = --this.rows;
    if (row !== last)
      for (const name of this.names) this.storage[name][row] = this.storage[name][last]!;
  }
  clear(): void {
    this.rows = 0;
  }
  /** Canonical little-endian float64 representation, independent of storage widths and over-allocation. */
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
    const capacity = Math.max(this.reserved, count, 1),
      previous = this.byteLength,
      view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    let offset = 0;
    for (let n = 0; n < this.names.length; n++) {
      const name = this.names[n]!,
        accepts = this.formats[n]!.accepts;
      for (let i = 0; i < count; i++, offset += 8) {
        const v = view.getFloat64(offset, true);
        if (!allow(name, v, i) || (accepts && !accepts(v)))
          throw new RangeError("Invalid saved value for " + name);
      }
    }
    const next = capacity === this.reserved ? this.storage : this.allocate(capacity, previous);
    offset = 0;
    for (const name of this.names)
      for (let i = 0; i < count; i++, offset += 8) next[name][i] = view.getFloat64(offset, true);
    this.storage = next;
    this.reserved = capacity;
    this.rows = count;
    this.budget?.replace(previous, this.byteLength);
  }
  private allocate(capacity: number, previous: number): Record<Field, T> {
    const bytes = capacity * this.stride;
    this.budget?.check(previous, bytes);
    const buffer = new ArrayBuffer(bytes);
    const result = Object.freeze(
      Object.fromEntries(
        this.names.map((name, i) => [
          name,
          this.formats[i]!.view(buffer, this.offsets[i]! * capacity, capacity),
        ]),
      ),
    ) as Record<Field, T>;
    this.allocations++;
    this.allocatedBytes += bytes;
    return result;
  }
}
export class Float64Columns<Field extends string> extends DenseColumns<Field, Float64Array> {
  constructor(fields: readonly Field[], options: number | ColumnOptions = 16) {
    super(fields, options, () => f64);
  }
}
export type IndexedFloat64Fields<Field extends string, Index extends Field> = {
  readonly [K in Field]: K extends Index ? Uint32Array : Float64Array;
};
/** Keeps stable integer indices and double-precision physical fields in one aligned buffer. */
export class IndexedFloat64Columns<Field extends string, Index extends Field> extends DenseColumns<
  Field,
  Float64Array | Uint32Array
> {
  constructor(
    fields: readonly Field[],
    indices: readonly Index[],
    options: number | ColumnOptions = 16,
  ) {
    const indexed = new Set<Field>(indices);
    if (indexed.size !== indices.length || indices.some((field) => !fields.includes(field)))
      throw new RangeError("Expected unique index columns from the field schema");
    super(fields, options, (field) => (indexed.has(field) ? u32 : f64));
  }
  override get fields(): IndexedFloat64Fields<Field, Index> {
    return super.fields as IndexedFloat64Fields<Field, Index>;
  }
}
export class RealColumns<Field extends string> extends DenseColumns<Field, RealArray> {
  assertRepresentable(field: Field, value: number, strictlyPositive = false): void {
    const v = this.fields[field] instanceof Float32Array ? Math.fround(value) : value;
    if (!Number.isFinite(v) || (strictlyPositive && v <= 0))
      throw new RangeError("Value outside storage precision for " + field);
  }
  readonly precision: StoragePrecision;
  constructor(
    fields: readonly Field[],
    options: number | RealColumnOptions = 16,
    wide: readonly string[] = [],
  ) {
    const mode = typeof options === "number" ? "float64" : (options.precision ?? "float64");
    if (!["float64", "float32", "mixed"].includes(mode))
      throw new RangeError("Unknown storage precision");
    const keep = new Set(wide);
    super(fields, options, (k) =>
      mode === "float64" || (mode === "mixed" && keep.has(k)) ? f64 : f32,
    );
    this.precision = mode;
  }
}
