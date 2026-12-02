declare const handleKind: unique symbol;

/** Stable identity for one allocation in its owning table. Use the original handle object. */
export interface Handle<Kind extends string> {
  readonly index: number;
  readonly generation: number;
  readonly [handleKind]: Kind;
}

/** Recycles slots in LIFO order. Equal slot numbers from different tables never alias. */
export class HandleTable<Kind extends string> {
  private readonly live: (Handle<Kind> | undefined)[] = [];
  private readonly generations: number[] = [];
  private readonly free: number[] = [];
  private count = 0;

  get size(): number {
    return this.count;
  }

  allocate(): Handle<Kind> {
    const index = this.free.pop() ?? this.live.length;
    const generation = this.generations[index] ?? 0;
    const handle = Object.freeze({ index, generation }) as Handle<Kind>;
    this.live[index] = handle;
    this.count++;
    return handle;
  }

  has(handle: Handle<Kind>): boolean {
    return this.live[handle.index] === handle;
  }

  require(handle: Handle<Kind>): number {
    if (!this.has(handle)) throw new RangeError("Stale or foreign handle");
    return handle.index;
  }

  at(index: number): Handle<Kind> | undefined {
    return this.live[index];
  }

  release(handle: Handle<Kind>): void {
    const index = this.require(handle);
    this.live[index] = undefined;
    this.generations[index] = handle.generation + 1;
    this.free.push(index);
    this.count--;
  }
}
