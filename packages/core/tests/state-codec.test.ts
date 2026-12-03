import { describe, expect, it } from "vitest";
import {
  ContractError,
  DenseArray,
  HandleTable,
  SparseSet,
  type StateCodecExtension,
  ValidationError,
  decodeState,
  decodeUtf8,
  encodeState,
  encodeUtf8,
} from "@ningy/physics-core";

class Token {
  constructor(readonly label: string) {}
}

const tokenCodec: StateCodecExtension = {
  tag: "token",
  matches: (value) => value instanceof Token,
  encode: (value) => (value as Token).label,
  decode: (data) => {
    if (typeof data !== "string") throw new ValidationError("token", "expected a label");
    return new Token(data);
  },
};

describe("state codec", () => {
  it("round-trips plain state bit for bit", () => {
    const nan = new Float64Array([NaN]);
    new DataView(nan.buffer).setUint32(0, 0x7ff80001, true);
    const state = {
      numbers: [0, -0, 1.5, -Infinity, Infinity, Number.MIN_VALUE, 2 ** 53],
      flags: [true, false, null, undefined],
      text: "Ningy 物理 🚀",
      nested: { deep: { deeper: [[1, [2]], {}] } },
      f64: new Float64Array([1 / 3, -2.5e-300]),
      nan,
      f32: new Float32Array([0.1]),
      i32: new Int32Array([-1, 2 ** 31 - 1]),
      u32: new Uint32Array([2 ** 32 - 1]),
      i16: new Int16Array([-32768]),
      u16: new Uint16Array([65535]),
      i8: new Int8Array([-128]),
      u8: new Uint8Array([255, 0]),
    };
    const decoded = decodeState(encodeState(state)) as typeof state;
    expect(decoded.numbers).toEqual(state.numbers);
    expect(Object.is(decoded.numbers[1], -0)).toBe(true);
    expect(decoded.flags).toEqual(state.flags);
    expect(decoded.text).toBe(state.text);
    expect(decoded.nested).toEqual(state.nested);
    for (const key of ["f64", "f32", "i32", "u32", "i16", "u16", "i8", "u8"] as const) {
      expect(decoded[key]).toBeInstanceOf(state[key].constructor);
      expect([...decoded[key]]).toEqual([...state[key]]);
    }
    // NaN payload preserved.
    expect(new Uint8Array(decoded.nan.buffer)).toEqual(new Uint8Array(state.nan.buffer));
    // Re-encoding the decoded state gives the same bytes.
    expect(encodeState(decoded)).toEqual(encodeState(state));
  });

  it("encodes extension objects once and restores shared references", () => {
    const shared = new Token("box");
    const decoded = decodeState(encodeState([shared, new Token("ball"), shared], [tokenCodec]), [
      tokenCodec,
    ]) as Token[];
    expect(decoded.map((t) => t.label)).toEqual(["box", "ball", "box"]);
    expect(decoded[0]).toBe(decoded[2]);
    expect(decoded[0]).not.toBe(decoded[1]);
    expect(() => encodeState([shared])).toThrow(ContractError);
    expect(() => encodeState({ map: new Map() })).toThrow(ContractError);
    expect(() => encodeState({ f: () => 1 } as never)).toThrow(ContractError);
  });

  it("rejects malformed data", () => {
    const bytes = encodeState({ a: [1, 2, 3], b: "text" });
    expect(() => decodeState(bytes.slice(0, bytes.length - 1))).toThrow(ValidationError);
    expect(() => decodeState(new Uint8Array([1, 2, 3, 4, 1, 0, 0]))).toThrow(ValidationError);
    const version = bytes.slice();
    version[4] = 99;
    expect(() => decodeState(version)).toThrow(ValidationError);
    const trailing = new Uint8Array(bytes.length + 1);
    trailing.set(bytes);
    expect(() => decodeState(trailing)).toThrow(ValidationError);
    const tag = bytes.slice();
    tag[6] = 200;
    expect(() => decodeState(tag)).toThrow(ValidationError);
    // A huge declared array length fails before allocating.
    const huge = new Uint8Array([0x4e, 0x47, 0x59, 0x53, 1, 0, 6, 0xff, 0xff, 0xff, 0x7f]);
    expect(() => decodeState(huge)).toThrow(ValidationError);
    // Unknown extension and dangling reference.
    const token = encodeState(new Token("x"), [tokenCodec]);
    expect(() => decodeState(token)).toThrow(ValidationError);
    expect(() =>
      decodeState(new Uint8Array([0x4e, 0x47, 0x59, 0x53, 1, 0, 25, 0, 0, 0, 0])),
    ).toThrow(ValidationError);
    // Nesting beyond the limit.
    let deep: unknown = 1;
    for (let i = 0; i < 70; i++) deep = [deep];
    expect(() => encodeState(deep as never)).toThrow(ContractError);
  });

  it("encodes UTF-8 like the platform encoder and rejects invalid sequences", () => {
    for (const text of ["", "ascii", "é", "物理", "🚀 a\u{10FFFF}", "\uD800 lone"]) {
      expect(encodeUtf8(text)).toEqual(new TextEncoder().encode(text));
      expect(decodeUtf8(encodeUtf8(text))).toBe(new TextDecoder().decode(encodeUtf8(text)));
    }
    for (const invalid of [
      [0xc0, 0x80],
      [0xe0, 0x80, 0x80],
      [0xed, 0xa0, 0x80],
      [0xff],
      [0xe4, 0xb8],
    ]) {
      expect(() => decodeUtf8(new Uint8Array(invalid))).toThrow(ValidationError);
    }
  });
});

describe("container mementos", () => {
  it("restores a handle table so the same handles are reissued", () => {
    const table = new HandleTable<"t">(2);
    const a = table.allocate();
    const b = table.allocate();
    table.allocate();
    table.release(b);
    const saved = table.saveState();
    const next = [table.allocate(), table.allocate()];
    table.release(a);
    table.loadState(saved);
    expect(table.size).toBe(2);
    expect(table.isAlive(a)).toBe(true);
    expect(table.isAlive(b)).toBe(false);
    expect([table.allocate(), table.allocate()]).toEqual(next);
    const fresh = new HandleTable<"t">(1);
    fresh.loadState(saved);
    expect([fresh.allocate(), fresh.allocate()]).toEqual(next);
    expect(() =>
      fresh.loadState({
        generations: new Uint32Array(1),
        alive: new Uint8Array(1).fill(1),
        freeSlots: new Int32Array([0]),
      }),
    ).toThrow(ValidationError);
  });

  it("restores sparse sets and dense arrays", () => {
    const set = new SparseSet(2);
    for (const key of [5, 1, 9]) set.insert(key);
    set.remove(1);
    const saved = set.saveState();
    set.insert(1);
    set.remove(5);
    set.loadState(saved);
    expect([set.keyAt(0), set.keyAt(1)]).toEqual([5, 9]);
    expect(set.has(1)).toBe(false);
    expect(set.rowOf(9)).toBe(1);
    expect(() => set.loadState(new Float64Array([3, 3]))).toThrow(ValidationError);

    const list = new DenseArray(Int32Array, 1);
    list.push(4);
    list.push(7);
    const values = list.saveState();
    list.push(8);
    list.loadState(values);
    expect(list.length).toBe(2);
    list.push(1);
    expect([...list.data.subarray(0, list.length)]).toEqual([4, 7, 1]);
  });
});
