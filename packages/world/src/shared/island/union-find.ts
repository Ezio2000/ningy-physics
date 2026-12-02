import { growTypedArray } from "@ningy/physics-core";

/**
 * Disjoint sets over dense indices with union by size and path halving;
 * near-constant amortized time per operation. Used to group bodies into
 * islands of interacting bodies each step.
 */
export class UnionFind {
  private parent = new Int32Array(64);
  private sizes = new Int32Array(64);
  private count = 0;

  /** Makes `n` singleton sets `0 … n−1`. */
  reset(n: number): void {
    this.parent = growTypedArray(this.parent, n, Int32Array);
    this.sizes = growTypedArray(this.sizes, n, Int32Array);
    for (let i = 0; i < n; i++) {
      this.parent[i] = i;
      this.sizes[i] = 1;
    }
    this.count = n;
  }

  get setCount(): number {
    return this.count;
  }

  find(i: number): number {
    const parent = this.parent;
    while (parent[i] !== i) {
      const grand = parent[parent[i]!]!;
      parent[i] = grand;
      i = grand;
    }
    return i;
  }

  union(a: number, b: number): void {
    let ra = this.find(a);
    let rb = this.find(b);
    if (ra === rb) return;
    if (this.sizes[ra]! < this.sizes[rb]!) {
      const t = ra;
      ra = rb;
      rb = t;
    }
    this.parent[rb] = ra;
    this.sizes[ra] = this.sizes[ra]! + this.sizes[rb]!;
    this.count--;
  }
}
