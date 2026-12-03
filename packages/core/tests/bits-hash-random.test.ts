import { describe, expect, it } from "vitest";
import {
  BitSet,
  SeededRandom,
  bitMaskHas,
  bitMaskOf,
  bitMasksOverlap,
  fnv1a32,
  mixInt32,
  pairKeyFirst,
  pairKeySecond,
  popCount32,
  unorderedPairKey,
} from "@ningy/physics-core";

describe("BitSet", () => {
  it("tracks membership, counts and iteration", () => {
    const bits = new BitSet(8);
    for (const b of [0, 5, 31, 32, 200]) bits.add(b);
    expect(bits.has(200)).toBe(true);
    expect(bits.has(199)).toBe(false);
    expect(bits.count()).toBe(5);
    const seen: number[] = [];
    for (let b = bits.nextSetBit(0); b >= 0; b = bits.nextSetBit(b + 1)) seen.push(b);
    expect(seen).toEqual([0, 5, 31, 32, 200]);
    bits.delete(31);
    expect(bits.has(31)).toBe(false);
  });

  it("supports set algebra", () => {
    const a = new BitSet();
    const b = new BitSet();
    [1, 2, 3].forEach((x) => a.add(x));
    [2, 3, 100].forEach((x) => b.add(x));
    expect(a.intersects(b)).toBe(true);
    const c = new BitSet();
    c.add(2);
    expect(a.containsAll(c)).toBe(true);
    expect(c.containsAll(a)).toBe(false);
    a.unionWith(b);
    expect(a.count()).toBe(4);
    a.intersectWith(c);
    expect(a.count()).toBe(1);
  });

  it("treats the top bit of each word as an ordinary member in containsAll", () => {
    const set = new BitSet();
    [31, 63, 95].forEach((x) => set.add(x));
    expect(set.containsAll(set)).toBe(true);
    const subset = new BitSet();
    subset.add(63);
    expect(set.containsAll(subset)).toBe(true);
    const other = new BitSet();
    [31, 64].forEach((x) => other.add(x));
    expect(set.containsAll(other)).toBe(false);
  });

  it("computes population counts", () => {
    expect(popCount32(0)).toBe(0);
    expect(popCount32(0xffffffff)).toBe(32);
    expect(popCount32(0b1011)).toBe(3);
  });
});

describe("bit masks", () => {
  it("builds and tests masks including bit 31", () => {
    const mask = bitMaskOf(0, 31);
    expect(mask).toBe(0x80000001);
    expect(bitMaskHas(mask, 31)).toBe(true);
    expect(bitMasksOverlap(mask, bitMaskOf(31))).toBe(true);
    expect(bitMasksOverlap(mask, bitMaskOf(4))).toBe(false);
  });
});

describe("hashing", () => {
  it("builds order-independent exact pair keys", () => {
    const key = unorderedPairKey(2 ** 24 - 1, 7);
    expect(key).toBe(unorderedPairKey(7, 2 ** 24 - 1));
    expect(pairKeyFirst(key)).toBe(7);
    expect(pairKeySecond(key)).toBe(2 ** 24 - 1);
  });

  it("produces known FNV-1a and bijective mix values", () => {
    expect(fnv1a32(new TextEncoder().encode("a"))).toBe(0xe40c292c);
    const seen = new Set<number>();
    for (let i = 0; i < 1000; i++) seen.add(mixInt32(i));
    expect(seen.size).toBe(1000);
  });
});

describe("SeededRandom", () => {
  it("is reproducible and restorable", () => {
    const a = new SeededRandom(42);
    const b = new SeededRandom(42);
    const first = Array.from({ length: 10 }, () => a.nextUint32());
    expect(Array.from({ length: 10 }, () => b.nextUint32())).toEqual(first);
    const state = a.saveState();
    const next = a.nextFloat();
    b.restoreState(state);
    expect(b.nextFloat()).toBe(next);
  });

  it("has a plausible uniform mean and normal variance", () => {
    const rng = new SeededRandom(9);
    let sum = 0;
    let sumSquares = 0;
    const n = 20000;
    for (let i = 0; i < n; i++) {
      sum += rng.nextFloat();
      const g = rng.gaussian();
      sumSquares += g * g;
    }
    expect(sum / n).toBeCloseTo(0.5, 1);
    expect(sumSquares / n).toBeCloseTo(1, 1);
  });

  it("keeps int() inside its half-open range", () => {
    const rng = new SeededRandom(5);
    for (let i = 0; i < 1000; i++) {
      const v = rng.int(-3, 4);
      expect(v).toBeGreaterThanOrEqual(-3);
      expect(v).toBeLessThan(4);
    }
  });
});
