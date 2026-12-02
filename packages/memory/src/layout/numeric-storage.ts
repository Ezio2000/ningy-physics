import { integer, hasOwnKey } from "@ningy/physics-core";
import { alignUp } from "../allocator/linear-allocator.js";
export const numericTypes = {
  i8: Int8Array,
  u8: Uint8Array,
  i16: Int16Array,
  u16: Uint16Array,
  i32: Int32Array,
  u32: Uint32Array,
  f32: Float32Array,
  f64: Float64Array,
} as const;
export type NumericKind = keyof typeof numericTypes;
export type NumericSchema = Readonly<Record<string, NumericKind>>;
export type NumericArray = InstanceType<(typeof numericTypes)[NumericKind]>;
export type LayoutKind = "soa" | "aos" | "aosoa";
export interface StorageOptions {
  readonly layout?: LayoutKind;
  readonly capacity?: number;
  readonly blockSize?: number;
  readonly growthFactor?: number;
  readonly budgetBytes?: number;
}
/** One numeric field in a repeating block layout. Indices and strides are in scalar elements. */
export class NumericField {
  constructor(
    readonly array: NumericArray,
    readonly base: number,
    readonly stride: number,
    readonly lanes: number,
    readonly blockStride: number,
  ) {}
  offset(row: number): number {
    return (
      this.base + Math.floor(row / this.lanes) * this.blockStride + (row % this.lanes) * this.stride
    );
  }
  /** Row must be a live dense row in the owning store. */
  read(row: number): number {
    return this.array[this.offset(row)]!;
  }
  write(row: number, value: number): void {
    this.array[this.offset(row)] = value;
  }
}
type Fields<S extends NumericSchema> = { readonly [K in keyof S]: NumericField };
export class NumericStorage<S extends NumericSchema> {
  readonly schema: S;
  readonly layout: LayoutKind;
  readonly blockSize: number;
  readonly growthFactor: number;
  readonly budgetBytes: number;
  private readonly names: (keyof S & string)[];
  private count = 0;
  private reserved: number;
  private storage: { buffer: ArrayBuffer; fields: Fields<S> };
  private growths = 0;
  constructor(schema: S, options: StorageOptions = {}) {
    this.schema = Object.freeze({ ...schema });
    this.names = Object.keys(schema);
    if (!this.names.length || this.names.some((k) => !hasOwnKey(numericTypes, schema[k]!)))
      throw new TypeError("Invalid numeric schema");
    this.layout = options.layout ?? "soa";
    if (!["soa", "aos", "aosoa"].includes(this.layout))
      throw new RangeError("Unknown field layout");
    this.blockSize = integer(options.blockSize ?? 16, 1, 0x7fffffff, "block size");
    this.growthFactor = options.growthFactor ?? 2;
    if (!Number.isFinite(this.growthFactor) || this.growthFactor <= 1)
      throw new RangeError("Growth factor must exceed one");
    this.budgetBytes = integer(
      options.budgetBytes ?? Number.MAX_SAFE_INTEGER,
      1,
      Number.MAX_SAFE_INTEGER,
      "memory budget",
    );
    this.reserved = integer(options.capacity ?? 16, 1, 0x7fffffff, "capacity");
    this.storage = this.allocate(this.reserved);
  }
  get size(): number {
    return this.count;
  }
  get capacity(): number {
    return this.reserved;
  }
  get buffer(): ArrayBuffer {
    return this.storage.buffer;
  }
  get fields(): Fields<S> {
    return this.storage.fields;
  }
  reserve(capacity: number): void {
    integer(capacity, 1, 0x7fffffff, "capacity");
    if (capacity <= this.reserved) return;
    const next = this.allocate(capacity);
    for (const name of this.names) {
      const old = this.fields[name],
        field = next.fields[name];
      for (let i = 0; i < this.count; i++) field.write(i, old.read(i));
    }
    this.storage = next;
    this.reserved = capacity;
    this.growths++;
  }
  append(): number {
    if (this.count === this.reserved) {
      const preferred = Math.min(0x7fffffff, Math.ceil(this.reserved * this.growthFactor));
      const needed = this.count + 1;
      this.reserve(this.byteCount(preferred) <= this.budgetBytes ? preferred : needed);
    }
    const row = this.count++;
    for (const name of this.names) this.fields[name].write(row, 0);
    return row;
  }
  remove(row: number): void {
    integer(row, 0, this.count - 1, "row");
    const last = --this.count;
    if (row !== last)
      for (const name of this.names) {
        const f = this.fields[name];
        f.write(row, f.read(last));
      }
  }
  statistics() {
    const payload = this.names.reduce(
      (sum, k) => sum + numericTypes[this.schema[k]!].BYTES_PER_ELEMENT,
      0,
    );
    return {
      size: this.count,
      capacity: this.reserved,
      usedBytes: this.count * payload,
      reservedBytes: this.buffer.byteLength,
      growths: this.growths,
    };
  }
  private layoutOf(capacity: number) {
    const lanes = this.layout === "soa" ? capacity : this.layout === "aos" ? 1 : this.blockSize;
    let bytes = 0,
      alignment = 1;
    const offsets: number[] = [];
    for (const k of this.names) {
      const width = numericTypes[this.schema[k]!].BYTES_PER_ELEMENT;
      bytes = alignUp(bytes, width);
      offsets.push(bytes);
      bytes += lanes * width;
      alignment = Math.max(alignment, width);
    }
    const blockBytes = alignUp(bytes, alignment);
    return { offsets, lanes, blockBytes, bytes: blockBytes * Math.ceil(capacity / lanes) };
  }
  private byteCount(capacity: number): number {
    return this.layoutOf(capacity).bytes;
  }
  private allocate(capacity: number) {
    const { offsets, lanes, blockBytes, bytes } = this.layoutOf(capacity);
    if (bytes > this.budgetBytes) throw new RangeError("Numeric storage exceeds memory budget");
    const buffer = new ArrayBuffer(bytes);
    const fields = Object.freeze(
      Object.fromEntries(
        this.names.map((name, i) => {
          const Type = numericTypes[this.schema[name]!],
            width = Type.BYTES_PER_ELEMENT;
          return [
            name,
            new NumericField(new Type(buffer), offsets[i]! / width, 1, lanes, blockBytes / width),
          ];
        }),
      ),
    ) as Fields<S>;
    return { buffer, fields };
  }
}
