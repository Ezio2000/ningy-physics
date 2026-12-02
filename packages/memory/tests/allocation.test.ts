import { it, expect } from "vitest";
import {
  ArenaAllocator,
  LinearAllocator,
  BlockAllocator,
  BufferPool,
  ObjectPool,
  NumericStorage,
  ChunkStorage,
} from "@ningy/physics-memory";
it("aligns nested scratch and unwinds allocation on exceptions", () => {
  const linear = new LinearAllocator(32);
  expect(linear.allocate(3)).toBe(0);
  const mark = linear.mark();
  expect(linear.allocate(8, 8)).toBe(8);
  linear.rewind(mark);
  expect(linear.usedBytes).toBe(3);
  expect(linear.peakBytes).toBe(16);
  const arena = new ArenaAllocator(32);
  arena.allocate(4);
  expect(() =>
    arena.withScratch((s) => {
      expect(s.floats(2, 64).byteOffset).toBe(8);
      throw new Error("fail");
    }),
  ).toThrow();
  expect(arena.usedBytes).toBe(4);
});
it("reuses split block ranges and fully coalesces alignment padding", () => {
  const pool = new BlockAllocator(64),
    a = pool.allocate(3),
    b = pool.allocate(16, 16),
    c = pool.allocate(8, 1);
  expect([a.offset, b.offset, c.offset]).toEqual([0, 16, 3]);
  const before = pool.statistics();
  expect(() => pool.allocate(40)).toThrow();
  expect(pool.statistics()).toEqual(before);
  pool.release(b);
  pool.release(a);
  pool.release(c);
  expect(pool.statistics().largestFreeBlock).toBe(64);
  expect(() => pool.release(c)).toThrow();
  expect(pool.allocate(64).offset).toBe(0);
});
it("enforces lease ownership and reuses size classes within a byte budget", () => {
  const buffers = new BufferPool(100),
    a = buffers.acquire(50),
    b = buffers.acquire(33);
  expect([a.byteLength, b.byteLength]).toEqual([64, 33]);
  expect(() => buffers.acquire(5)).toThrow();
  buffers.release(a);
  expect(buffers.acquire(60)).toBe(a);
  buffers.release(b);
  expect(() => buffers.release(b)).toThrow();
  const pool = new ObjectPool(
      () => ({ x: 0 }),
      (v) => {
        v.x = 0;
      },
      1,
    ),
    value = pool.acquire();
  value.x = 10;
  pool.release(value);
  const again = pool.acquire();
  expect(again).toBe(value);
  expect(again.x).toBe(0);
});
it.each(["aos", "soa", "aosoa"] as const)(
  "keeps mixed-precision fields aligned and coherent after growth and swap removal in %s",
  (layout) => {
    const s = new NumericStorage(
      { tag: "u8", x: "f32", mass: "f64" },
      { capacity: 3, layout, blockSize: 2, growthFactor: 1.5, budgetBytes: 4096 },
    );
    for (let n = 0; n < 17; n++) {
      const i = s.append();
      s.fields.tag.write(i, 250 + i);
      s.fields.x.write(i, i + 0.1);
      s.fields.mass.write(i, i + 0.00000001);
    }
    const bytes = new DataView(s.buffer);
    for (let i = 0; i < 17; i++) {
      expect(s.fields.tag.read(i)).toBe((250 + i) & 255);
      expect(s.fields.x.read(i)).toBe(Math.fround(i + 0.1));
      expect(bytes.getFloat64(8 * s.fields.mass.offset(i), true)).toBe(i + 0.00000001);
    }
    s.remove(4);
    expect(s.fields.mass.read(4)).toBe(16 + 0.00000001);
    const old = s.buffer;
    expect(() => s.reserve(10000)).toThrow();
    expect(s.buffer).toBe(old);
    expect(s.size).toBe(16);
  },
);
it("keeps chunk views stable and moves a row across chunk boundaries", () => {
  const store = new ChunkStorage({ x: "f64", flags: "u32" }, 2);
  store.append();
  let first: Float64Array | undefined;
  store.forEachChunk((c) => {
    first = c.fields.x.array as Float64Array;
  });
  for (let i = 1; i < 5; i++) {
    store.append();
    store.write(i, "x", i * 2);
  }
  expect(first![1]).toBe(2);
  store.remove(0);
  expect(store.read(0, "x")).toBe(8);
  expect(store.chunkCount).toBe(2);
  store.trim();
  expect(store.statistics().reservedChunks).toBe(2);
});
