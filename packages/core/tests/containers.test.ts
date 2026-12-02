import { expect, it } from "vitest";
import {
  BinaryHeap,
  PriorityQueue,
  BitSet,
  BitMask,
  DenseArray,
  SparseSet,
  FreeList,
  RingBuffer,
  ResourceScope,
  SeededRandom,
  HandleTable,
  hashBytes,
} from "@ningy/physics-core";
it("retains exact heap ordering, including FIFO priorities", () => {
  const r = new SeededRandom(563),
    heap = new BinaryHeap<number>((a, b) => a - b),
    numbers = Array.from({ length: 2048 }, () => r.nextUint32() % 43);
  for (const n of numbers) heap.push(n);
  expect(numbers.map(() => heap.pop())).toEqual(numbers.sort((a, b) => a - b));
  expect(() => heap.pop()).toThrow();
  const queue = new PriorityQueue<string>();
  queue.enqueue("late", 2);
  queue.enqueue("a", 1);
  queue.enqueue("b", 1);
  expect([queue.dequeue(), queue.dequeue(), queue.dequeue()]).toEqual(["a", "b", "late"]);
});
it("supports signed high mask bits and exact sparse set algebra", () => {
  const a = new BitSet(),
    b = new BitSet();
  for (const n of [0, 31, 32, 64, 97]) a.add(n);
  for (const n of [31, 64, 1024]) b.add(n);
  expect(a.intersects(b)).toBe(true);
  expect(a.containsAll(b)).toBe(false);
  a.union(b);
  expect(a.containsAll(b)).toBe(true);
  a.intersect(b);
  a.delete(64);
  expect([...a]).toEqual([31, 1024]);
  expect(BitMask.of(31, 0)).toBe(0x80000001);
  expect(BitMask.contains(0xffffffff, 0x80000000)).toBe(true);
});
it("compacts dense values and recycles FIFO and free-list slots", () => {
  const values = new DenseArray<string>();
  for (const s of ["a", "b", "c"]) values.append(s);
  expect(values.remove(0)).toBe("a");
  expect([...values]).toEqual(["c", "b"]);
  const sparse = new SparseSet<string>();
  sparse.set(21, "a");
  sparse.set(30, "b");
  sparse.remove(21);
  expect(sparse.get(30)).toBe("b");
  const ring = new RingBuffer<number>(2);
  ring.push(1);
  ring.push(2);
  expect(() => ring.push(3)).toThrow();
  ring.overwrite(3);
  expect([...ring]).toEqual([2, 3]);
  expect(ring.shift()).toBe(2);
  ring.clear();
  expect(() => ring.shift()).toThrow();
  const free = new FreeList();
  for (let i = 0; i < 8; i++) free.allocate();
  free.release(3);
  free.release(5);
  const copy = FreeList.fromSnapshot(free.snapshot());
  expect([copy.allocate(), copy.allocate(), copy.allocate()]).toEqual([5, 3, 8]);
});
it("restores generations and rejects malformed snapshots without changing live identities", () => {
  const t = new HandleTable<"body">(),
    ids = Array.from({ length: 5 }, () => t.allocate());
  t.release(ids[1]!);
  t.release(ids[3]!);
  const snapshot = t.snapshot();
  const expected = t.allocate();
  expect(() => t.restore({ ...snapshot, free: [1, 1] })).toThrow();
  expect(t.has(expected)).toBe(true);
  t.restore(JSON.parse(JSON.stringify(snapshot)));
  expect(t.has(expected)).toBe(false);
  expect(t.has(ids[0]!)).toBe(false);
  expect(t.at(0)?.generation).toBe(0);
  const next = t.allocate();
  expect([next.index, next.generation]).toEqual([expected.index, expected.generation]);
});
it("hashes incremental byte streams and unwinds resources even after a disposal error", () => {
  const bytes = Uint8Array.of(104, 101, 108, 108, 111);
  expect(hashBytes(bytes)).toBe(0x4f9f2cab);
  expect(hashBytes(bytes.subarray(2), hashBytes(bytes.subarray(0, 2)))).toBe(hashBytes(bytes));
  const scope = new ResourceScope(),
    order: number[] = [];
  scope.own({
    dispose() {
      order.push(1);
    },
  });
  scope.own({
    dispose() {
      order.push(2);
      throw new Error("failed");
    },
  });
  expect(() => scope.dispose()).toThrow(AggregateError);
  scope.dispose();
  expect(order).toEqual([2, 1]);
});
