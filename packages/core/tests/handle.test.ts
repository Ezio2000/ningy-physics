import { describe, expect, it } from "vitest";
import {
  HANDLE_INDEX_LIMIT,
  HandleTable,
  MAX_HANDLE_INDEX,
  NULL_HANDLE,
  ValidationError,
  handleGeneration,
  handleIndex,
  packHandle,
} from "@ningy/physics-core";

describe("handle packing", () => {
  it("round-trips index and generation up to 2^53", () => {
    const cases: [number, number][] = [
      [0, 0],
      [1, 0],
      [MAX_HANDLE_INDEX, 0],
      [12345, 1],
      [MAX_HANDLE_INDEX, 2 ** 29 - 1],
    ];
    for (const [index, generation] of cases) {
      const h = packHandle(index, generation);
      expect(Number.isSafeInteger(h)).toBe(true);
      expect(handleIndex(h)).toBe(index);
      expect(handleGeneration(h)).toBe(generation);
    }
  });

  it("keeps fresh handles in the small-integer range", () => {
    expect(packHandle(HANDLE_INDEX_LIMIT - 1, 63)).toBeLessThan(2 ** 30);
  });
});

describe("HandleTable", () => {
  it("rejects a saved state whose free list repeats a slot", () => {
    const table = new HandleTable<"entity">(2);
    const state = {
      generations: new Uint32Array([1, 0]),
      alive: new Uint8Array([0, 1]),
      freeSlots: new Int32Array([0, 0]),
    };
    expect(() => table.loadState(state)).toThrow(ValidationError);
    expect(table.size).toBe(0);
  });

  it("recycles slots LIFO with a bumped generation and rejects stale handles", () => {
    const table = new HandleTable<"entity">(2);
    const a = table.allocate();
    const b = table.allocate();
    table.release(a);
    const c = table.allocate();
    expect(handleIndex(c)).toBe(handleIndex(a));
    expect(handleGeneration(c)).toBe(handleGeneration(a) + 1);
    expect(table.isAlive(a)).toBe(false);
    expect(table.isAlive(c)).toBe(true);
    expect(table.isAlive(b)).toBe(true);
    expect(table.handleAt(handleIndex(a))).toBe(c);
    expect(() => table.release(a)).toThrow(RangeError);
    expect(table.size).toBe(2);
  });

  it("grows beyond the initial capacity", () => {
    const table = new HandleTable<"body">(1);
    const handles = Array.from({ length: 1000 }, () => table.allocate());
    expect(new Set(handles).size).toBe(1000);
    expect(handles.every((h) => table.isAlive(h))).toBe(true);
    expect(table.slotCount).toBe(1000);
  });

  it("rejects sentinel and out-of-range values", () => {
    const table = new HandleTable<"entity">();
    table.allocate();
    expect(table.isAlive(NULL_HANDLE)).toBe(false);
    expect(table.isAlive(packHandle(500, 0))).toBe(false);
    expect(table.handleAt(-1)).toBeUndefined();
  });

  it("invalidates every handle on clear", () => {
    const table = new HandleTable<"entity">();
    const handles = [table.allocate(), table.allocate(), table.allocate()];
    table.clear();
    expect(table.size).toBe(0);
    expect(handles.some((h) => table.isAlive(h))).toBe(false);
    const reused = table.allocate();
    expect(handleGeneration(reused)).toBe(1);
  });
});
