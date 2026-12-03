import { describe, expect, it } from "vitest";
import {
  BinaryHeap,
  ContractError,
  DenseArray,
  PriorityQueue,
  RingBuffer,
  SeededRandom,
  SparseSet,
  packHandle,
} from "@ningy/physics-core";

describe("SparseSet", () => {
  it("matches a Map reference under random inserts and removals", () => {
    const rng = new SeededRandom(7);
    const set = new SparseSet(2);
    const reference = new Map<number, number>();
    for (let step = 0; step < 5000; step++) {
      const index = rng.int(0, 300);
      const key = packHandle(index, rng.int(0, 3));
      const present = [...reference.keys()].find((k) => k % 2 ** 24 === index);
      if (present === undefined) {
        set.insert(key);
        reference.set(key, 1);
      } else {
        expect(set.remove(present)).toBeGreaterThanOrEqual(0);
        reference.delete(present);
      }
      expect(set.size).toBe(reference.size);
    }
    for (let row = 0; row < set.size; row++) {
      const key = set.keyAt(row);
      expect(reference.has(key)).toBe(true);
      expect(set.rowOf(key)).toBe(row);
    }
  });

  it("rejects stale keys that share a slot index", () => {
    const set = new SparseSet();
    const live = packHandle(3, 2);
    set.insert(live);
    expect(set.has(packHandle(3, 1))).toBe(false);
    expect(set.remove(packHandle(3, 1))).toBe(-1);
    expect(() => set.insert(packHandle(3, 4))).toThrow(ContractError);
  });

  it("reports the row vacated by swap-remove", () => {
    const set = new SparseSet();
    for (const key of [10, 20, 30]) set.insert(key);
    expect(set.remove(10)).toBe(0);
    expect(set.keyAt(0)).toBe(30);
    expect(set.size).toBe(2);
    set.swapRows(0, 1);
    expect(set.rowOf(20)).toBe(0);
    expect(set.rowOf(30)).toBe(1);
  });
});

describe("DenseArray", () => {
  it("grows, swap-removes and resizes with zero fill", () => {
    const array = new DenseArray(Float64Array, 1);
    for (let i = 0; i < 10; i++) array.push(i);
    expect(array.length).toBe(10);
    expect(array.swapRemove(2)).toBe(9);
    expect(array.get(2)).toBe(9);
    array.resize(12);
    expect(array.get(11)).toBe(0);
    expect(array.pop()).toBe(0);
  });
});

describe("RingBuffer", () => {
  it("preserves FIFO order across wrap-around and growth", () => {
    const queue = new RingBuffer<number>(4);
    const expected: number[] = [];
    let next = 0;
    const rng = new SeededRandom(3);
    for (let i = 0; i < 2000; i++) {
      if (rng.nextFloat() < 0.6) {
        queue.push(next);
        expected.push(next++);
      } else {
        expect(queue.shift()).toBe(expected.shift());
      }
      expect(queue.size).toBe(expected.length);
      expect(queue.peek()).toBe(expected[0]);
    }
  });
});

describe("BinaryHeap and PriorityQueue", () => {
  it("pops in sorted order", () => {
    const rng = new SeededRandom(11);
    const heap = new BinaryHeap<number>((a, b) => a - b);
    const values = Array.from({ length: 500 }, () => rng.int(0, 100));
    for (const v of values) heap.push(v);
    const popped: number[] = [];
    while (heap.size > 0) popped.push(heap.pop()!);
    expect(popped).toEqual([...values].sort((a, b) => a - b));
  });

  it("is stable for equal priorities", () => {
    const queue = new PriorityQueue<string>();
    queue.push("b1", 2);
    queue.push("a", 1);
    queue.push("b2", 2);
    queue.push("b3", 2);
    expect([queue.pop(), queue.pop(), queue.pop(), queue.pop()]).toEqual(["a", "b1", "b2", "b3"]);
  });
});
