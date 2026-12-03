import { growTypedArray } from "../collection/dense-array.js";

/** Population count of a 32-bit word (SWAR). */
export function popCount32(word: number): number {
  let v = word - ((word >>> 1) & 0x55555555);
  v = (v & 0x33333333) + ((v >>> 2) & 0x33333333);
  return (Math.imul((v + (v >>> 4)) & 0x0f0f0f0f, 0x01010101) >>> 24) & 0xff;
}

/** Growable set of non-negative integers stored as packed 32-bit words. */
export class BitSet {
  private words: Uint32Array;

  constructor(initialBits = 64) {
    this.words = new Uint32Array(Math.max(1, Math.ceil(initialBits / 32)));
  }

  has(bit: number): boolean {
    const word = bit >>> 5;
    return word < this.words.length && (this.words[word]! & (1 << (bit & 31))) !== 0;
  }

  add(bit: number): void {
    const word = bit >>> 5;
    if (word >= this.words.length) this.words = growTypedArray(this.words, word + 1, Uint32Array);
    this.words[word] = this.words[word]! | (1 << (bit & 31));
  }

  delete(bit: number): void {
    const word = bit >>> 5;
    if (word < this.words.length) {
      this.words[word] = this.words[word]! & ~(1 << (bit & 31));
    }
  }

  /** Number of set bits. */
  count(): number {
    let total = 0;
    for (const word of this.words) total += popCount32(word);
    return total;
  }

  /** Smallest set bit `>= from`, or -1. */
  nextSetBit(from: number): number {
    let word = from >>> 5;
    if (word >= this.words.length) return -1;
    let bits = this.words[word]! & (~0 << (from & 31));
    for (;;) {
      if (bits !== 0) return word * 32 + (31 - Math.clz32(bits & -bits));
      if (++word >= this.words.length) return -1;
      bits = this.words[word]!;
    }
  }

  /** In-place intersection. */
  intersectWith(other: BitSet): void {
    const n = this.words.length;
    for (let i = 0; i < n; i++) {
      this.words[i] = this.words[i]! & (other.words[i] ?? 0);
    }
  }

  /** In-place union. */
  unionWith(other: BitSet): void {
    if (other.words.length > this.words.length) {
      this.words = growTypedArray(this.words, other.words.length, Uint32Array);
    }
    const n = other.words.length;
    for (let i = 0; i < n; i++) {
      this.words[i] = this.words[i]! | other.words[i]!;
    }
  }

  /** True when every bit of `other` is also set here. */
  containsAll(other: BitSet): boolean {
    const n = other.words.length;
    for (let i = 0; i < n; i++) {
      // Test for missing bits: `&` yields a signed int32 while a Uint32Array
      // element is unsigned, so comparing `mine & theirs` to `theirs` fails for bit 31.
      if ((other.words[i]! & ~(this.words[i] ?? 0)) !== 0) return false;
    }
    return true;
  }

  /** True when at least one bit is set in both sets. */
  intersects(other: BitSet): boolean {
    const n = Math.min(this.words.length, other.words.length);
    for (let i = 0; i < n; i++) {
      if ((this.words[i]! & other.words[i]!) !== 0) return true;
    }
    return false;
  }

  clear(): void {
    this.words.fill(0);
  }
}
