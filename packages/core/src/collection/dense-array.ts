import { integer } from "../assertion/numbers.js";
import { SparseIndex } from "./sparse-index.js";
/** Packed mutable values. Swap removal invalidates row positions. */
export class DenseArray<T> {
  private readonly values: T[] = [];
  get size(): number {
    return this.values.length;
  }
  append(value: T): number {
    return this.values.push(value) - 1;
  }
  at(row: number): T {
    return this.values[integer(row, 0, this.size - 1, "row")]!;
  }
  set(row: number, value: T): void {
    this.values[integer(row, 0, this.size - 1, "row")] = value;
  }
  remove(row: number): T {
    const value = this.at(row),
      last = this.values.pop()!;
    if (row < this.size) this.values[row] = last;
    return value;
  }
  [Symbol.iterator](): IterableIterator<T> {
    return this.values.values();
  }
}
/** Generic sparse set with value rows compacted in exactly the same order as the index. */
export class SparseSet<T> {
  readonly index = new SparseIndex();
  private readonly values = new DenseArray<T>();
  set(key: number, value: T): void {
    const row = this.index.rowOf(key);
    if (row >= 0) this.values.set(row, value);
    else {
      this.index.add(key);
      this.values.append(value);
    }
  }
  get(key: number): T | undefined {
    const i = this.index.rowOf(key);
    return i < 0 ? undefined : this.values.at(i);
  }
  remove(key: number): void {
    const row = this.index.remove(key);
    if (row >= 0) this.values.remove(row);
  }
}
