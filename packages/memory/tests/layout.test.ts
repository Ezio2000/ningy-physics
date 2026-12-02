import { expect, it } from "vitest";
import { Float64Columns, ArenaAllocator } from "@ningy/physics-memory";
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
