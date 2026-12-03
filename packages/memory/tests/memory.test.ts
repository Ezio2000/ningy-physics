import { describe, expect, it } from "vitest";
import {
  ArenaAllocator,
  BlockAllocator,
  COLUMN_ALIGNMENT,
  EntityRows,
  LinearAllocator,
  MemoryStatistics,
  ObjectPool,
  SoaStore,
  describeFields,
  soaByteLength,
} from "@ningy/physics-memory";
import { type Entity, ValidationError } from "@ningy/physics-core";

const bodySchema = {
  position: { type: "f64", components: 3 },
  inverseMass: "f64",
  flags: "u8",
} as const;

describe("SoA layout", () => {
  it("aligns each column to a cache line", () => {
    const fields = describeFields(bodySchema);
    expect(fields.map((f) => [f.name, f.components])).toEqual([
      ["position", 3],
      ["inverseMass", 1],
      ["flags", 1],
    ]);
    // 3 rows: 72 B -> 128, 24 B -> 64, 3 B -> 64.
    expect(soaByteLength(fields, 3)).toBe(4 * COLUMN_ALIGNMENT);
  });

  it("rejects invalid component counts", () => {
    expect(() => describeFields({ bad: { type: "f32", components: 0 } })).toThrow(RangeError);
  });
});

describe("SoaStore", () => {
  it("keeps typed columns, swap-removes and preserves rows on growth", () => {
    const statistics = new MemoryStatistics();
    const store = new SoaStore(bodySchema, { initialCapacity: 2, statistics });
    for (let i = 0; i < 5; i++) {
      const row = store.push();
      const { position, inverseMass, flags } = store.columns;
      position[row * 3 + 1] = i;
      inverseMass[row] = 1 / (i + 1);
      flags[row] = i;
    }
    expect(store.capacity).toBe(8);
    expect(statistics.allocationCount).toBe(3);
    expect(statistics.reservedBytes).toBe(store.byteLength);
    expect(store.swapRemove(1)).toBe(4);
    const { position, flags } = store.columns;
    expect(position[1 * 3 + 1]).toBe(4);
    expect(flags[1]).toBe(4);
    expect(store.size).toBe(4);
    store.swapRows(0, 1);
    expect(store.columns.flags[0]).toBe(4);
    const row = store.push();
    expect(store.columns.position[row * 3 + 1]).toBe(0);
    store.columns.flags[row] = 9;
    store.swapRemove(row);
    expect(store.columns.flags[store.pushUninitialized()]).toBe(9);
  });
});

describe("BlockAllocator", () => {
  it("keeps indices stable and recycles freed blocks", () => {
    const nodes = new BlockAllocator(
      { parent: "i32", aabb: { type: "f32", components: 6 } },
      {
        initialCapacity: 1,
      },
    );
    const a = nodes.allocate();
    const b = nodes.allocate();
    nodes.columns.parent[b] = a;
    const c = nodes.allocate();
    expect([a, b, c]).toEqual([0, 1, 2]);
    expect(nodes.columns.parent[b]).toBe(a);
    nodes.free(b);
    expect(nodes.isAllocated(b)).toBe(false);
    expect(nodes.allocate()).toBe(b);
    expect(nodes.columns.parent[b]).toBe(0);
    expect(nodes.size).toBe(3);
    expect(nodes.blockCount).toBe(3);
  });
});

describe("LinearAllocator and ArenaAllocator", () => {
  it("aligns allocations and releases to marks", () => {
    const linear = new LinearAllocator(64);
    const a = linear.allocate("u8", 3);
    const mark = linear.mark();
    const b = linear.allocate("f64", 2);
    expect(a.byteOffset).toBe(0);
    expect(b.byteOffset).toBe(16);
    expect(() => linear.allocate("f64", 8)).toThrow(RangeError);
    linear.release(mark);
    expect(linear.usedBytes).toBe(3);
  });

  it("grows by chunks and coalesces on reset", () => {
    const arena = new ArenaAllocator(32);
    const first = arena.allocate("f64", 2);
    first[0] = 7;
    const second = arena.allocate("f64", 100);
    expect(arena.chunkCount).toBe(2);
    expect(first[0]).toBe(7);
    expect(second.length).toBe(100);
    const total = arena.capacityBytes;
    arena.reset();
    expect(arena.chunkCount).toBe(1);
    expect(arena.capacityBytes).toBe(total);
    const mark = arena.mark();
    arena.allocate("f32", 10);
    arena.release(mark);
    expect(arena.allocate("f32", 1).byteOffset).toBe(0);
  });
});

describe("ObjectPool", () => {
  it("reuses released objects after resetting them", () => {
    let created = 0;
    const pool = new ObjectPool(
      () => ({ id: created++, value: 0 }),
      (item) => {
        item.value = 0;
      },
      1,
    );
    const item = pool.acquire();
    item.value = 5;
    pool.release(item);
    const again = pool.acquire();
    expect(again).toBe(item);
    expect(again.value).toBe(0);
    pool.acquire();
    expect(created).toBe(2);
  });
});

describe("mementos", () => {
  const SCHEMA = { position: { type: "f64", components: 3 }, flags: "u8" } as const;

  it("restores SoA store rows and rejects mismatched columns", () => {
    const store = new SoaStore(SCHEMA, { initialCapacity: 2 });
    for (let i = 0; i < 3; i++) {
      const row = store.push();
      store.columns.position.set([i, i + 0.5, -i - 1], row * 3);
      store.columns.flags[row] = i + 1;
    }
    const saved = store.saveState();
    store.swapRemove(0);
    store.columns.position[0] = 99;
    const restored = new SoaStore(SCHEMA, { initialCapacity: 1 });
    for (const target of [store, restored]) {
      target.loadState(saved);
      expect(target.size).toBe(3);
      expect([...target.columns.position.subarray(0, 9)]).toEqual([
        0, 0.5, -1, 1, 1.5, -2, 2, 2.5, -3,
      ]);
      expect([...target.columns.flags.subarray(0, 3)]).toEqual([1, 2, 3]);
    }
    expect(() => store.loadState({ size: 3, rows: { position: new Float64Array(9) } })).toThrow(
      ValidationError,
    );
    expect(() =>
      store.loadState({
        size: 3,
        rows: { position: new Float32Array(9), flags: new Uint8Array(3) },
      }),
    ).toThrow(ValidationError);
  });

  it("restores entity rows and advances their version", () => {
    const rows = new EntityRows(2);
    rows.insert(10 as Entity, 1);
    rows.insert(20 as Entity, 2);
    const saved = rows.saveState();
    rows.remove(10 as Entity);
    const version = rows.version;
    rows.loadState(saved);
    expect(rows.version).toBeGreaterThan(version);
    expect(rows.entityAt(0)).toBe(10);
    expect(rows.changedTick(1)).toBe(2);
  });

  it("restores block allocators with their indices and free list", () => {
    const blocks = new BlockAllocator(SCHEMA, { initialCapacity: 1 });
    const a = blocks.allocate();
    const b = blocks.allocate();
    blocks.allocate();
    blocks.columns.flags[a] = 7;
    blocks.free(b);
    const saved = blocks.saveState();
    blocks.free(a);
    const fresh = new BlockAllocator(SCHEMA);
    for (const target of [blocks, fresh]) {
      target.loadState(saved);
      expect(target.size).toBe(2);
      expect(target.isAllocated(b)).toBe(false);
      expect(target.columns.flags[a]).toBe(7);
      expect(target.allocate()).toBe(b);
    }
  });

  it("rejects a block allocator state whose free list repeats a block", () => {
    const blocks = new BlockAllocator(SCHEMA);
    const source = new BlockAllocator(SCHEMA);
    source.allocate();
    source.allocate();
    const state = {
      ...source.saveState(),
      allocated: new Uint8Array([0, 1]),
      freeBlocks: new Int32Array([0, 0]),
    };
    expect(() => blocks.loadState(state)).toThrow(ValidationError);
    expect(blocks.size).toBe(0);
  });
});
