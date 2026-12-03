import type { NumericTypedArray, TypedArrayConstructor } from "../types/typed-array.js";

/**
 * Returns `array` when it already holds `minLength` elements, otherwise a new
 * array of the same type with at least doubled capacity and the old contents
 * copied in. Doubling keeps the amortized cost of repeated growth O(1).
 */
export function growTypedArray<T extends NumericTypedArray>(
  array: T,
  minLength: number,
  ctor: TypedArrayConstructor<T>,
): T {
  if (array.length >= minLength) return array;
  let capacity = Math.max(array.length, 4);
  while (capacity < minLength) capacity *= 2;
  const next = new ctor(capacity);
  next.set(array);
  return next;
}

/**
 * Growable list over a contiguous typed array. Elements `[0, length)` are
 * valid; capacity beyond `length` is zero-filled scratch. `data` is replaced on
 * growth, so callers must re-read it after any operation that adds elements.
 */
export class DenseArray<T extends NumericTypedArray> {
  private storage: T;
  private count = 0;

  constructor(
    private readonly ctor: TypedArrayConstructor<T>,
    initialCapacity = 16,
  ) {
    this.storage = new ctor(Math.max(1, initialCapacity));
  }

  /** Backing array; valid for indices below {@link length}. */
  get data(): T {
    return this.storage;
  }

  get length(): number {
    return this.count;
  }

  get capacity(): number {
    return this.storage.length;
  }

  /** Ensures capacity for `capacity` elements without changing the length. */
  reserve(capacity: number): void {
    this.storage = growTypedArray(this.storage, capacity, this.ctor);
  }

  /** Sets the length, zero-filling newly exposed elements. */
  resize(length: number): void {
    this.reserve(length);
    if (length > this.count) this.storage.fill(0, this.count, length);
    this.count = length;
  }

  /** Copies the elements `[0, length)` (memento). */
  saveState(): T {
    return this.storage.slice(0, this.count) as T;
  }

  /** Replaces the elements with `values` from {@link saveState}. */
  loadState(values: ArrayLike<number>): void {
    this.reserve(values.length);
    for (let i = 0; i < values.length; i++) this.storage[i] = values[i]!;
    if (values.length < this.count) this.storage.fill(0, values.length, this.count);
    this.count = values.length;
  }

  push(value: number): number {
    if (this.count === this.storage.length) this.reserve(this.count + 1);
    this.storage[this.count] = value;
    return this.count++;
  }

  /** Removes and returns the last element. Precondition: `length > 0`. */
  pop(): number {
    return this.storage[--this.count]!;
  }

  /** Reads element `index`. Precondition: `index < length`. */
  get(index: number): number {
    return this.storage[index]!;
  }

  set(index: number, value: number): void {
    this.storage[index] = value;
  }

  /**
   * Removes element `index` in O(1) by moving the last element into its place.
   * Returns the index the moved element came from (equal to `index` when the
   * removed element was last).
   */
  swapRemove(index: number): number {
    const last = --this.count;
    this.storage[index] = this.storage[last]!;
    return last;
  }

  clear(): void {
    this.count = 0;
  }
}
