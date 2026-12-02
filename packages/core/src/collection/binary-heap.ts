/** Negative when `a` must be popped before `b`. */
export type Comparator<T> = (a: T, b: T) => number;

/** Array-backed binary min-heap ordered by a comparator. */
export class BinaryHeap<T> {
  private readonly items: T[] = [];

  constructor(private readonly compare: Comparator<T>) {}

  get size(): number {
    return this.items.length;
  }

  peek(): T | undefined {
    return this.items[0];
  }

  push(item: T): void {
    const items = this.items;
    let i = items.length;
    items.push(item);
    while (i > 0) {
      const parent = (i - 1) >> 1;
      const parentItem = items[parent]!;
      if (this.compare(item, parentItem) >= 0) break;
      items[i] = parentItem;
      i = parent;
    }
    items[i] = item;
  }

  pop(): T | undefined {
    const items = this.items;
    const top = items[0];
    const last = items.pop();
    if (items.length === 0 || last === undefined) return top;
    const n = items.length;
    let i = 0;
    for (;;) {
      const left = 2 * i + 1;
      if (left >= n) break;
      const right = left + 1;
      const child = right < n && this.compare(items[right]!, items[left]!) < 0 ? right : left;
      const childItem = items[child]!;
      if (this.compare(childItem, last) >= 0) break;
      items[i] = childItem;
      i = child;
    }
    items[i] = last;
    return top;
  }

  clear(): void {
    this.items.length = 0;
  }
}

interface QueueEntry<T> {
  readonly priority: number;
  readonly sequence: number;
  readonly value: T;
}

/**
 * Min-priority queue that pops equal priorities in insertion order, which
 * keeps schedules and event orders deterministic.
 */
export class PriorityQueue<T> {
  private readonly heap = new BinaryHeap<QueueEntry<T>>(
    (a, b) => a.priority - b.priority || a.sequence - b.sequence,
  );
  private sequence = 0;

  get size(): number {
    return this.heap.size;
  }

  push(value: T, priority: number): void {
    this.heap.push({ priority, sequence: this.sequence++, value });
  }

  pop(): T | undefined {
    return this.heap.pop()?.value;
  }

  peekPriority(): number | undefined {
    return this.heap.peek()?.priority;
  }

  clear(): void {
    this.heap.clear();
    this.sequence = 0;
  }
}
