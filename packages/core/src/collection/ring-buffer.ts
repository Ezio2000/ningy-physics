import { integer } from "../assertion/numbers.js";
/** Bounded FIFO. Normal insertion rejects overflow; overwrite explicitly evicts the oldest value. */
export class RingBuffer<T> {
  private readonly buffer: (T | undefined)[];
  private start = 0;
  private count = 0;
  constructor(readonly capacity: number) {
    integer(capacity, 1, 0x7fffffff, "ring capacity");
    this.buffer = new Array(capacity);
  }
  get size(): number {
    return this.count;
  }
  push(value: T): void {
    if (this.count === this.capacity) throw new RangeError("Ring buffer full");
    this.buffer[(this.start + this.count) % this.capacity] = value;
    this.count++;
  }
  overwrite(value: T): void {
    if (this.count === this.capacity) this.shift();
    this.push(value);
  }
  at(i: number): T {
    return this.buffer[(this.start + integer(i, 0, this.count - 1, "ring index")) % this.capacity]!;
  }
  shift(): T {
    if (!this.count) throw new RangeError("Ring buffer empty");
    const value = this.buffer[this.start]!;
    this.buffer[this.start] = undefined;
    this.start = (this.start + 1) % this.capacity;
    this.count--;
    return value;
  }
  popBack(): T {
    if (!this.count) throw new RangeError("Ring buffer empty");
    const slot = (this.start + --this.count) % this.capacity,
      value = this.buffer[slot]!;
    this.buffer[slot] = undefined;
    return value;
  }
  clear(): void {
    this.buffer.fill(undefined);
    this.count = 0;
    this.start = 0;
  }
  *[Symbol.iterator](): IterableIterator<T> {
    for (let i = 0; i < this.count; i++) yield this.buffer[(this.start + i) % this.capacity]!;
  }
}
