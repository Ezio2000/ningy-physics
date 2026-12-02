/**
 * Recycles objects to keep allocation out of hot paths. `reset` restores a
 * released object to its initial state before it can be acquired again.
 * Ownership: an acquired object belongs to the caller until released, and a
 * released object must not be used.
 */
export class ObjectPool<T> {
  private readonly items: T[] = [];

  constructor(
    private readonly create: () => T,
    private readonly reset: (item: T) => void = () => {},
    prewarm = 0,
  ) {
    for (let i = 0; i < prewarm; i++) this.items.push(create());
  }

  /** Objects ready to be acquired without allocation. */
  get available(): number {
    return this.items.length;
  }

  acquire(): T {
    return this.items.pop() ?? this.create();
  }

  release(item: T): void {
    this.reset(item);
    this.items.push(item);
  }
}
