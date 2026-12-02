import { DenseArray, type Entity, SparseSet } from "@ningy/physics-core";

/**
 * Entity → row index with per-row change ticks, shared by the sparse-set
 * storages through composition. `remove` reports the swap so the owner can
 * mirror it in its data arrays.
 */
export class EntityRows {
  private readonly set: SparseSet;
  private readonly ticks: DenseArray<Uint32Array>;
  private revision = 0;

  constructor(initialCapacity: number) {
    this.set = new SparseSet(initialCapacity);
    this.ticks = new DenseArray(Uint32Array, initialCapacity);
  }

  get size(): number {
    return this.set.size;
  }

  get version(): number {
    return this.revision;
  }

  has(entity: Entity): boolean {
    return this.set.has(entity);
  }

  rowOf(entity: Entity): number {
    return this.set.rowOf(entity);
  }

  entityAt(row: number): Entity {
    return this.set.keyAt(row) as Entity;
  }

  insert(entity: Entity, tick: number): number {
    const row = this.set.insert(entity);
    this.ticks.push(tick);
    this.revision++;
    return row;
  }

  /**
   * Removes `entity`. Returns `-1` when absent, otherwise the vacated row;
   * the former last row (index `size` after the call) moved into it.
   */
  remove(entity: Entity): number {
    const row = this.set.remove(entity);
    if (row < 0) return -1;
    this.ticks.swapRemove(row);
    this.revision++;
    return row;
  }

  changedTick(row: number): number {
    return this.ticks.get(row);
  }

  markChanged(row: number, tick: number): void {
    this.ticks.set(row, tick);
  }
}
