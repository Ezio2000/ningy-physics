import { expect, it } from "vitest";
import { Float64Columns, IndexedFloat64Columns, ArenaAllocator } from "@ningy/physics-memory";
it("restores integer identifiers from canonical Float64 archives without truncating invalid input", () => {
  const fields = ["key", "x"] as const;
  const old = new Float64Columns(fields, 3),
    compact = new IndexedFloat64Columns(fields, ["key"], 3);
  old.append();
  old.fields.key[0] = 0xfffffffe;
  old.fields.x[0] = -0;
  const saved = old.captureState();
  compact.loadState(saved);
  expect(compact.fields.key).toBeInstanceOf(Uint32Array);
  expect(compact.fields.x).toBeInstanceOf(Float64Array);
  expect(compact.fields.key[0]).toBe(0xfffffffe);
  expect(Object.is(compact.fields.x[0], -0)).toBe(true);
  expect(compact.byteLength).toBe(36);
  expect(compact.captureState()).toEqual(saved);
  for (const bad of [-1, 0.5, 0x100000000]) {
    const corrupted = { ...saved, bytes: saved.bytes.slice() };
    new DataView(corrupted.bytes.buffer).setFloat64(0, bad, true);
    expect(() => compact.loadState(corrupted)).toThrow(/key/);
    expect(compact.captureState()).toEqual(saved);
  }
});
it("grows a shared aligned buffer and compacts every field consistently", () => {
  const a = new Float64Columns(["x", "mass"], 1);
  a.append();
  a.fields.x[0] = 7;
  a.append();
  a.fields.mass[1] = 3;
  expect(a.fields.x.buffer).toBe(a.fields.mass.buffer);
  expect(a.byteLength).toBe(32);
  expect(a.fields.x[0]).toBe(7);
  a.remove(0);
  expect(a.fields.mass[0]).toBe(3);
  a.append();
  expect(a.fields.mass[1]).toBe(0);
});
it("preserves the arena cursor on allocation failure", () => {
  const arena = new ArenaAllocator(16);
  arena.allocate(1);
  expect(arena.allocate(4).byteOffset).toBe(8);
  expect(() => arena.allocate(10)).toThrow();
  expect(arena.usedBytes).toBe(12);
  arena.reset();
  expect(arena.allocate(16).byteOffset).toBe(0);
});
