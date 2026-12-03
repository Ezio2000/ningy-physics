import { copyStateValue, type StateValue } from "@ningy/physics-core";
const MAGIC = 0x5350474e,
  VERSION = 1;
class Writer {
  bytes = new Uint8Array(256);
  view = new DataView(this.bytes.buffer);
  at = 0;
  space(n: number): void {
    const end = this.at + n;
    if (end > 0xffffffff) throw new RangeError("Binary state exceeds its format");
    if (end > this.bytes.length) {
      const next = new Uint8Array(Math.max(end, Math.min(0xffffffff, 2 * this.bytes.length)));
      next.set(this.bytes);
      this.bytes = next;
      this.view = new DataView(next.buffer);
    }
  }
  u8(v: number): void {
    this.space(1);
    this.bytes[this.at++] = v;
  }
  u32(v: number): void {
    this.space(4);
    this.view.setUint32(this.at, v, true);
    this.at += 4;
  }
  string(s: string): void {
    this.u32(s.length);
    this.space(s.length * 2);
    for (let i = 0; i < s.length; i++, this.at += 2)
      this.view.setUint16(this.at, s.charCodeAt(i), true);
  }
  node(v: StateValue): void {
    if (v === null) {
      this.u8(0);
      return;
    }
    if (typeof v === "boolean") {
      this.u8(v ? 2 : 1);
      return;
    }
    if (typeof v === "number") {
      this.u8(3);
      this.space(8);
      this.view.setFloat64(this.at, v, true);
      this.at += 8;
      return;
    }
    if (typeof v === "string") {
      this.u8(4);
      this.string(v);
      return;
    }
    if (v instanceof Uint8Array) {
      this.u8(5);
      this.u32(v.length);
      this.space(v.length);
      this.bytes.set(v, this.at);
      this.at += v.length;
      return;
    }
    if (Array.isArray(v)) {
      this.u8(6);
      this.u32(v.length);
      for (const value of v) this.node(value);
      return;
    }
    this.u8(7);
    const obj = v as Readonly<Record<string, StateValue>>,
      keys = Object.keys(obj).sort();
    this.u32(keys.length);
    for (const k of keys) {
      this.string(k);
      this.node(obj[k]!);
    }
  }
}
/** Canonical little-endian encoding. UTF-16 code units preserve all JavaScript string values. */
export function encodeBinary(value: unknown): Uint8Array {
  const writer = new Writer();
  writer.u32(MAGIC);
  writer.u8(VERSION);
  writer.node(copyStateValue(value));
  return writer.bytes.slice(0, writer.at);
}
class Reader {
  readonly view: DataView;
  at = 0;
  constructor(private readonly bytes: Uint8Array) {
    this.view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  }
  private take(n: number): number {
    const begin = this.at;
    if (n > this.bytes.length - begin) throw new RangeError("Truncated binary snapshot");
    this.at += n;
    return begin;
  }
  u8(): number {
    return this.bytes[this.take(1)]!;
  }
  u32(): number {
    return this.view.getUint32(this.take(4), true);
  }
  string(): string {
    const n = this.u32(),
      begin = this.take(2 * n);
    let s = "";
    for (let i = 0; i < n; i++) s += String.fromCharCode(this.view.getUint16(begin + 2 * i, true));
    return s;
  }
  node(): StateValue {
    switch (this.u8()) {
      case 0:
        return null;
      case 1:
        return false;
      case 2:
        return true;
      case 3: {
        const n = this.view.getFloat64(this.take(8), true);
        // Older embedded engines can hash an integer read as a double differently from the same slot index.
        // Math.trunc preserves signed zero and the exact value of every integral binary64 number.
        return Number.isInteger(n) ? Math.trunc(n) : n;
      }
      case 4:
        return this.string();
      case 5: {
        const n = this.u32(),
          i = this.take(n);
        return this.bytes.slice(i, i + n);
      }
      case 6: {
        const n = this.u32();
        if (n > this.bytes.length - this.at) throw new RangeError("Invalid array length");
        const values: StateValue[] = [];
        for (let i = 0; i < n; i++) values.push(this.node());
        return values;
      }
      case 7: {
        const n = this.u32();
        if (n > (this.bytes.length - this.at) / 5) throw new RangeError("Invalid record length");
        const value: Record<string, StateValue> = Object.create(null);
        let prev: string | undefined;
        for (let i = 0; i < n; i++) {
          const k = this.string();
          if (prev !== undefined && k <= prev) throw new Error("Unsorted or duplicate binary key");
          prev = k;
          value[k] = this.node();
        }
        return value;
      }
      default:
        throw new TypeError("Unknown binary state tag");
    }
  }
}
export function decodeBinary(bytes: Uint8Array): StateValue {
  const r = new Reader(bytes);
  if (r.u32() !== MAGIC || r.u8() !== VERSION) throw new Error("Unsupported binary state format");
  const value = r.node();
  if (r.at !== bytes.length) throw new RangeError("Trailing binary data");
  return value;
}
