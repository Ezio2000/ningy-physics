import { ContractError, ValidationError } from "../assertion/assert.js";
import type { NumericTypedArray, TypedArrayConstructor } from "../types/typed-array.js";
import { decodeUtf8, encodeUtf8 } from "./utf8.js";

/**
 * Plain state data: what `saveState` methods return and the codec writes.
 * Objects must be plain (`Object.prototype` or null prototype); class
 * instances are only accepted through a {@link StateCodecExtension}.
 */
export type StateValue =
  | undefined
  | null
  | boolean
  | number
  | string
  | NumericTypedArray
  | readonly StateValue[]
  | { readonly [key: string]: StateValue };

/**
 * Encodes instances of a class that state refers to by reference (for
 * example collision shapes, which are immutable flyweights). An object
 * reached twice is written once and decoded as one shared object.
 */
export interface StateCodecExtension {
  /** Unique name written to the data, e.g. "shape3". */
  readonly tag: string;
  matches(value: object): boolean;
  encode(value: object): StateValue;
  /** Rebuilds the object; `data` is untrusted and must be validated. */
  decode(data: unknown): object;
}

/** Format identifier "NGYS" and version of the container. */
const MAGIC = [0x4e, 0x47, 0x59, 0x53] as const;
const FORMAT_VERSION = 1;
const MAX_DEPTH = 64;

const TAG_UNDEFINED = 0;
const TAG_NULL = 1;
const TAG_FALSE = 2;
const TAG_TRUE = 3;
const TAG_NUMBER = 4;
const TAG_STRING = 5;
const TAG_ARRAY = 6;
const TAG_OBJECT = 7;
/** Typed arrays: TAG_TYPED + index into TYPED_ARRAYS. */
const TAG_TYPED = 8;
const TAG_EXTENSION = 24;
const TAG_REFERENCE = 25;

const TYPED_ARRAYS = [
  Float64Array,
  Float32Array,
  Int32Array,
  Uint32Array,
  Int16Array,
  Uint16Array,
  Int8Array,
  Uint8Array,
] as const;

const IS_LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1;

/**
 * Serializes plain state to a self-describing little-endian binary format:
 * the magic "NGYS", a u16 format version, then one tagged value. Numbers
 * are IEEE-754 doubles, so state round-trips bit for bit (including NaN
 * payloads of typed arrays, −0 and ±∞).
 */
export function encodeState(
  value: StateValue | object,
  extensions: readonly StateCodecExtension[] = [],
): Uint8Array {
  const writer = new Writer();
  for (const byte of MAGIC) writer.u8(byte);
  writer.u16(FORMAT_VERSION);
  const references = new Map<object, number>();
  const write = (v: unknown, depth: number): void => {
    if (depth > MAX_DEPTH) throw new ContractError("State is nested too deeply to encode");
    if (v === undefined) return writer.u8(TAG_UNDEFINED);
    if (v === null) return writer.u8(TAG_NULL);
    if (v === false) return writer.u8(TAG_FALSE);
    if (v === true) return writer.u8(TAG_TRUE);
    if (typeof v === "number") {
      writer.u8(TAG_NUMBER);
      return writer.f64(v);
    }
    if (typeof v === "string") {
      writer.u8(TAG_STRING);
      return writer.bytes(encodeUtf8(v));
    }
    if (typeof v !== "object") throw new ContractError(`Cannot encode a ${typeof v} in state`);
    if (ArrayBuffer.isView(v)) {
      const kind = TYPED_ARRAYS.findIndex((ctor) => v instanceof ctor);
      if (kind < 0) throw new ContractError(`Cannot encode ${v.constructor.name} in state`);
      writer.u8(TAG_TYPED + kind);
      return writer.typed(v as NumericTypedArray);
    }
    if (Array.isArray(v)) {
      writer.u8(TAG_ARRAY);
      writer.u32(v.length);
      for (const item of v) write(item, depth + 1);
      return;
    }
    const prototype = Object.getPrototypeOf(v) as unknown;
    if (prototype === Object.prototype || prototype === null) {
      const keys = Object.keys(v);
      writer.u8(TAG_OBJECT);
      writer.u32(keys.length);
      for (const key of keys) {
        writer.bytes(encodeUtf8(key));
        write((v as Record<string, unknown>)[key], depth + 1);
      }
      return;
    }
    const seen = references.get(v);
    if (seen !== undefined) {
      writer.u8(TAG_REFERENCE);
      return writer.u32(seen);
    }
    const extension = extensions.find((e) => e.matches(v));
    if (extension === undefined) {
      throw new ContractError(`No state codec extension for ${v.constructor.name}`);
    }
    writer.u8(TAG_EXTENSION);
    writer.bytes(encodeUtf8(extension.tag));
    write(extension.encode(v), depth + 1);
    // Numbered after its data so references inside it cannot point to it.
    references.set(v, references.size);
  };
  write(value, 0);
  return writer.finish();
}

/**
 * Decodes data written by {@link encodeState}. The input is untrusted:
 * truncated or malformed data, unknown tags, excessive nesting and
 * unknown extensions throw `ValidationError`.
 */
export function decodeState(
  bytes: Uint8Array,
  extensions: readonly StateCodecExtension[] = [],
): unknown {
  const reader = new Reader(bytes);
  for (const byte of MAGIC) {
    if (reader.u8() !== byte) throw new ValidationError("state", "not Ningy state data");
  }
  const version = reader.u16();
  if (version !== FORMAT_VERSION) {
    throw new ValidationError("state", `unsupported state format version ${version}`);
  }
  const objects: object[] = [];
  const read = (depth: number): unknown => {
    if (depth > MAX_DEPTH) throw new ValidationError("state", "nested too deeply");
    const tag = reader.u8();
    switch (tag) {
      case TAG_UNDEFINED:
        return undefined;
      case TAG_NULL:
        return null;
      case TAG_FALSE:
        return false;
      case TAG_TRUE:
        return true;
      case TAG_NUMBER:
        return reader.f64();
      case TAG_STRING:
        return decodeUtf8(reader.bytes());
      case TAG_ARRAY: {
        const count = reader.count(1);
        const items: unknown[] = [];
        for (let i = 0; i < count; i++) items.push(read(depth + 1));
        return items;
      }
      case TAG_OBJECT: {
        const count = reader.count(5);
        const object: Record<string, unknown> = Object.create(null) as Record<string, unknown>;
        for (let i = 0; i < count; i++) {
          const key = decodeUtf8(reader.bytes());
          object[key] = read(depth + 1);
        }
        return object;
      }
      case TAG_EXTENSION: {
        const name = decodeUtf8(reader.bytes());
        const extension = extensions.find((e) => e.tag === name);
        if (extension === undefined) {
          throw new ValidationError("state", `unknown extension "${name}"`);
        }
        const object = extension.decode(read(depth + 1));
        objects.push(object);
        return object;
      }
      case TAG_REFERENCE: {
        const index = reader.u32();
        const object = objects[index];
        if (object === undefined) throw new ValidationError("state", "dangling reference");
        return object;
      }
      default: {
        const kind = tag - TAG_TYPED;
        const ctor = TYPED_ARRAYS[kind];
        if (ctor === undefined) throw new ValidationError("state", `unknown tag ${tag}`);
        return reader.typed(ctor as TypedArrayConstructor<NumericTypedArray>);
      }
    }
  };
  const value = read(0);
  if (!reader.isAtEnd) throw new ValidationError("state", "trailing bytes after the state");
  return value;
}

class Writer {
  private buffer = new Uint8Array(1024);
  private view = new DataView(this.buffer.buffer);
  private length = 0;

  u8(value: number): void {
    this.reserve(1);
    this.buffer[this.length++] = value;
  }

  u16(value: number): void {
    this.reserve(2);
    this.view.setUint16(this.length, value, true);
    this.length += 2;
  }

  u32(value: number): void {
    this.reserve(4);
    this.view.setUint32(this.length, value, true);
    this.length += 4;
  }

  f64(value: number): void {
    this.reserve(8);
    this.view.setFloat64(this.length, value, true);
    this.length += 8;
  }

  /** Length-prefixed raw bytes. */
  bytes(data: Uint8Array): void {
    this.u32(data.length);
    this.reserve(data.length);
    this.buffer.set(data, this.length);
    this.length += data.length;
  }

  /** Element count, then the elements little-endian. */
  typed(array: NumericTypedArray): void {
    this.u32(array.length);
    const size = array.BYTES_PER_ELEMENT;
    this.reserve(array.length * size);
    if (IS_LITTLE_ENDIAN) {
      this.buffer.set(
        new Uint8Array(array.buffer, array.byteOffset, array.byteLength),
        this.length,
      );
    } else {
      const source = new DataView(array.buffer, array.byteOffset, array.byteLength);
      for (let i = 0; i < array.byteLength; i += size) {
        for (let b = 0; b < size; b++)
          this.buffer[this.length + i + b] = source.getUint8(i + size - 1 - b);
      }
    }
    this.length += array.byteLength;
  }

  finish(): Uint8Array {
    return this.buffer.slice(0, this.length);
  }

  private reserve(extra: number): void {
    if (this.length + extra <= this.buffer.length) return;
    let capacity = this.buffer.length * 2;
    while (capacity < this.length + extra) capacity *= 2;
    const next = new Uint8Array(capacity);
    next.set(this.buffer.subarray(0, this.length));
    this.buffer = next;
    this.view = new DataView(next.buffer);
  }
}

class Reader {
  private readonly view: DataView;
  private offset = 0;

  constructor(private readonly data: Uint8Array) {
    this.view = new DataView(data.buffer, data.byteOffset, data.byteLength);
  }

  get isAtEnd(): boolean {
    return this.offset === this.data.length;
  }

  u8(): number {
    this.require(1);
    return this.data[this.offset++]!;
  }

  u16(): number {
    this.require(2);
    const value = this.view.getUint16(this.offset, true);
    this.offset += 2;
    return value;
  }

  u32(): number {
    this.require(4);
    const value = this.view.getUint32(this.offset, true);
    this.offset += 4;
    return value;
  }

  f64(): number {
    this.require(8);
    const value = this.view.getFloat64(this.offset, true);
    this.offset += 8;
    return value;
  }

  /** A count of items each taking at least `minBytes`, checked against the remaining data. */
  count(minBytes: number): number {
    const count = this.u32();
    this.require(count * minBytes);
    return count;
  }

  bytes(): Uint8Array {
    const length = this.u32();
    this.require(length);
    const out = this.data.slice(this.offset, this.offset + length);
    this.offset += length;
    return out;
  }

  typed(ctor: TypedArrayConstructor<NumericTypedArray>): NumericTypedArray {
    const length = this.u32();
    const size = ctor.BYTES_PER_ELEMENT;
    this.require(length * size);
    const out = new ctor(length);
    const target = new Uint8Array(out.buffer);
    if (IS_LITTLE_ENDIAN) {
      target.set(this.data.subarray(this.offset, this.offset + length * size));
    } else {
      for (let i = 0; i < length * size; i += size) {
        for (let b = 0; b < size; b++) target[i + b] = this.data[this.offset + i + size - 1 - b]!;
      }
    }
    this.offset += length * size;
    return out;
  }

  private require(bytes: number): void {
    if (this.offset + bytes > this.data.length) {
      throw new ValidationError("state", "data is truncated");
    }
  }
}
