import { integer } from "../assertion/numbers.js";
export const BitMask = {
  of(...bits: number[]): number {
    let mask = 0;
    for (const bit of bits) mask |= 1 << integer(bit, 0, 31, "bit");
    return mask >>> 0;
  },
  overlaps(a: number, b: number): boolean {
    return (a & b) !== 0;
  },
  contains(mask: number, required: number): boolean {
    return (mask & required) >>> 0 === required >>> 0;
  },
};
/** Dynamically sized membership mask. Iteration visits set bits in ascending order. */
export class BitSet {
  private words = new Uint32Array(0);
  private ensure(n: number): void {
    if (n > this.words.length) {
      const next = new Uint32Array(Math.max(n, 2 * this.words.length, 1));
      next.set(this.words);
      this.words = next;
    }
  }
  add(bit: number): void {
    integer(bit, 0, 0x7fffffff, "bit");
    const w = bit >>> 5;
    this.ensure(w + 1);
    this.words[w] = this.words[w]! | (1 << (bit & 31));
  }
  delete(bit: number): void {
    integer(bit, 0, 0x7fffffff, "bit");
    const w = bit >>> 5;
    if (w < this.words.length) this.words[w] = this.words[w]! & ~(1 << (bit & 31));
  }
  has(bit: number): boolean {
    integer(bit, 0, 0x7fffffff, "bit");
    return !!((this.words[bit >>> 5] ?? 0) & (1 << (bit & 31)));
  }
  clear(): void {
    this.words.fill(0);
  }
  intersects(other: BitSet): boolean {
    for (let i = 0; i < Math.min(this.words.length, other.words.length); i++)
      if (this.words[i]! & other.words[i]!) return true;
    return false;
  }
  containsAll(other: BitSet): boolean {
    for (let i = 0; i < other.words.length; i++)
      if (!BitMask.contains(this.words[i] ?? 0, other.words[i]!)) return false;
    return true;
  }
  union(other: BitSet): void {
    this.ensure(other.words.length);
    for (let i = 0; i < other.words.length; i++) this.words[i] = this.words[i]! | other.words[i]!;
  }
  intersect(other: BitSet): void {
    for (let i = 0; i < this.words.length; i++)
      this.words[i] = this.words[i]! & (other.words[i] ?? 0);
  }
  *[Symbol.iterator](): IterableIterator<number> {
    for (let i = 0; i < this.words.length; i++) {
      let word = this.words[i]!;
      while (word) {
        const b = 31 - Math.clz32(word & -word);
        yield 32 * i + b;
        word = (word & (word - 1)) >>> 0;
      }
    }
  }
}
