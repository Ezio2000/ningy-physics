import { finite } from "../assertion/numbers.js";
/** Binary min-heap. A negative comparison orders a value closer to the root. */
export class BinaryHeap<T> {
  private readonly heap: T[] = [];
  constructor(private readonly compare: (a: T, b: T) => number) {}
  get size(): number {
    return this.heap.length;
  }
  peek(): T | undefined {
    return this.heap[0];
  }
  push(value: T): void {
    let i = this.heap.length;
    this.heap.push(value);
    while (i > 0) {
      const parent = Math.floor((i - 1) / 2),
        top = this.heap[parent]!;
      if (this.compare(value, top) >= 0) break;
      this.heap[i] = top;
      i = parent;
    }
    this.heap[i] = value;
  }
  pop(): T {
    if (!this.size) throw new RangeError("Empty heap");
    const root = this.heap[0]!,
      last = this.heap.pop()!;
    if (!this.size) return root;
    let i = 0;
    while (2 * i + 1 < this.size) {
      let child = 2 * i + 1;
      if (child + 1 < this.size && this.compare(this.heap[child + 1]!, this.heap[child]!) < 0)
        child++;
      if (this.compare(last, this.heap[child]!) <= 0) break;
      this.heap[i] = this.heap[child]!;
      i = child;
    }
    this.heap[i] = last;
    return root;
  }
}
/** Lower numeric priority dequeues first. Ties retain insertion order. */
export class PriorityQueue<T> {
  private readonly heap = new BinaryHeap<{ value: T; priority: number; sequence: number }>(
    (a, b) => a.priority - b.priority || a.sequence - b.sequence,
  );
  private sequence = 0;
  get size(): number {
    return this.heap.size;
  }
  enqueue(value: T, priority: number): void {
    finite(priority, "priority");
    if (!this.size) this.sequence = 0;
    this.heap.push({ value, priority, sequence: this.sequence++ });
  }
  dequeue(): T {
    return this.heap.pop().value;
  }
  peek(): T | undefined {
    return this.heap.peek()?.value;
  }
}
