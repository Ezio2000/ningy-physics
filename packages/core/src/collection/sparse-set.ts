import { ValidationError, assert } from "../assertion/assert.js";
import { handleIndex } from "../handle/handle.js";
import { growTypedArray } from "./dense-array.js";

/**
 * Maps handle-like keys to dense rows `[0, size)`.
 *
 * Keys are packed handles (see `Handle`) or plain integers below 2^24, which
 * are handles of generation 0. The sparse array is indexed by the key's slot
 * index and the dense array stores the full key, so a stale handle that
 * shares a slot with a live one is rejected by `has` without extra state.
 *
 * Removal is O(1) swap-remove: the last row moves into the vacated row.
 * Owners of parallel per-row data mirror that move (see {@link remove}).
 */
export class SparseSet {
  private sparse: Int32Array;
  private keys: Float64Array;
  private count = 0;

  constructor(initialCapacity = 16) {
    const capacity = Math.max(1, initialCapacity);
    this.sparse = new Int32Array(capacity).fill(-1);
    this.keys = new Float64Array(capacity);
  }

  get size(): number {
    return this.count;
  }

  /** Allocated dense capacity. */
  get capacity(): number {
    return this.keys.length;
  }

  has(key: number): boolean {
    return this.rowOf(key) >= 0;
  }

  /** Dense row of `key`, or -1 when absent. */
  rowOf(key: number): number {
    const index = handleIndex(key);
    if (index >= this.sparse.length) return -1;
    const row = this.sparse[index]!;
    return row >= 0 && this.keys[row] === key ? row : -1;
  }

  /** Key stored in `row`. Precondition: `row < size`. */
  keyAt(row: number): number {
    return this.keys[row]!;
  }

  /**
   * Appends `key` and returns its row. Precondition: no key with the same slot
   * index is present (owners remove a stale key before its slot is reused).
   */
  insert(key: number): number {
    const index = handleIndex(key);
    if (index >= this.sparse.length) this.growSparse(index + 1);
    assert(this.sparse[index]! < 0, `Slot ${index} is already present`);
    if (this.count === this.keys.length) this.reserve(this.count + 1);
    const row = this.count++;
    this.keys[row] = key;
    this.sparse[index] = row;
    return row;
  }

  /**
   * Removes `key` and returns the row it occupied, or -1 when absent. After the
   * call the former last row (now at index `size`) has moved into the returned
   * row; parallel arrays must copy `size` → returned row when they differ.
   */
  remove(key: number): number {
    const row = this.rowOf(key);
    if (row < 0) return -1;
    const last = --this.count;
    const lastKey = this.keys[last]!;
    this.keys[row] = lastKey;
    this.sparse[handleIndex(lastKey)] = row;
    this.sparse[handleIndex(key)] = -1;
    return row;
  }

  /** Exchanges two rows so owners can impose an order (e.g. awake bodies first). */
  swapRows(a: number, b: number): void {
    const keyA = this.keys[a]!;
    const keyB = this.keys[b]!;
    this.keys[a] = keyB;
    this.keys[b] = keyA;
    this.sparse[handleIndex(keyA)] = b;
    this.sparse[handleIndex(keyB)] = a;
  }

  reserve(capacity: number): void {
    this.keys = growTypedArray(this.keys, capacity, Float64Array);
  }

  /** Copies the keys in row order (memento). */
  saveState(): Float64Array {
    return this.keys.slice(0, this.count);
  }

  /** Replaces the contents with keys from {@link saveState}, keeping their rows. */
  loadState(keys: Float64Array): void {
    this.clear();
    for (const key of keys) {
      if (!(key >= 0) || !Number.isInteger(key) || this.has(key)) {
        throw new ValidationError("keys", "expected distinct non-negative integer keys");
      }
      const index = handleIndex(key);
      if (index < this.sparse.length && this.sparse[index]! >= 0) {
        throw new ValidationError("keys", "two keys share a slot");
      }
      this.insert(key);
    }
  }

  clear(): void {
    for (let row = 0; row < this.count; row++) {
      this.sparse[handleIndex(this.keys[row]!)] = -1;
    }
    this.count = 0;
  }

  private growSparse(minLength: number): void {
    const oldLength = this.sparse.length;
    this.sparse = growTypedArray(this.sparse, minLength, Int32Array);
    this.sparse.fill(-1, oldLength);
  }
}
