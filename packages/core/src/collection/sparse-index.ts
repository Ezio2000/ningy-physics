/** Bidirectional sparse/dense mapping. Deletion swaps the last key into the vacated row. */
export class SparseIndex {
  private sparse = new Uint32Array(0);
  private dense = new Uint32Array(0);
  private count = 0;
  private revision = 0;
  reserve(capacity: number): void {
    if (!Number.isSafeInteger(capacity) || capacity < 1 || capacity >= 0xffffffff)
      throw new RangeError("Invalid sparse capacity");
    this.sparse = this.grow(this.sparse, capacity);
    this.dense = this.grow(this.dense, capacity);
  }
  get version(): number {
    return this.revision;
  }

  get size(): number {
    return this.count;
  }

  rowOf(key: number): number {
    return (this.sparse[key] ?? 0) - 1;
  }

  keyAt(row: number): number {
    if (!Number.isInteger(row) || row < 0 || row >= this.count)
      throw new RangeError("Invalid dense row");
    return this.dense[row]!;
  }

  add(key: number): number {
    if (!Number.isInteger(key) || key < 0 || key >= 0xffffffff)
      throw new RangeError("Invalid sparse key");
    if (this.rowOf(key) !== -1) throw new Error("Duplicate sparse key");
    this.sparse = this.grow(this.sparse, key + 1);
    this.dense = this.grow(this.dense, this.count + 1);
    this.revision++;
    const row = this.count++;
    this.dense[row] = key;
    this.sparse[key] = row + 1;
    return row;
  }

  remove(key: number): number {
    const row = this.rowOf(key);
    if (row === -1) return -1;
    this.revision++;
    const moved = this.dense[--this.count]!;
    this.dense[row] = moved;
    this.sparse[moved] = row + 1;
    this.sparse[key] = 0;
    return row;
  }

  keys(): number[] {
    return Array.from(this.dense.subarray(0, this.count));
  }
  restoreKeys(input: unknown, expected: number, validate?: (key: number) => void): void {
    if (!Array.isArray(input) || input.length !== expected)
      throw new RangeError("Invalid sparse key count");
    const next = new SparseIndex();
    for (const key of input) {
      if (typeof key !== "number") throw new TypeError("Invalid sparse key");
      validate?.(key);
      next.add(key);
    }
    this.sparse = next.sparse;
    this.dense = next.dense;
    this.count = next.count;
    this.revision++;
  }
  reorder(keys: readonly number[]): void {
    if (
      keys.length !== this.size ||
      new Set(keys).size !== this.size ||
      keys.some((k) => this.rowOf(k) < 0)
    )
      throw new RangeError("Invalid dense permutation");
    for (let i = 0; i < keys.length; i++) {
      const k = keys[i]!;
      this.dense[i] = k;
      this.sparse[k] = i + 1;
    }
    this.revision++;
  }
  private grow(array: Uint32Array<ArrayBuffer>, required: number): Uint32Array<ArrayBuffer> {
    if (required <= array.length) return array;
    const next = new Uint32Array(Math.max(required, 8, array.length * 2));
    next.set(array);
    return next;
  }
}
